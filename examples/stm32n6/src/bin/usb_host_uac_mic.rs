#![no_std]
#![no_main]

//! USB host: record from a USB microphone on USB1_OTG_HS (NUCLEO-N657X0-Q, USB Type-C
//! connector CN8): a UAC 1.0 or 2.0 microphone, a headset, or the microphone of a webcam.
//!
//! Every second, it logs how many samples came in, how many packets were lost, and the peak and
//! RMS level of the first channel.
//!
//! CN8 only gets 5 V on VBUS once the board's USB-C protection chip closes its provider gate.
//! Its enable pin is PA7 and it listens on I2C2 (PB10/PB11), UM3417 §7.10; it accepts the
//! TCPP03-M20 commands.
//!
//! The OTG core's DMA writes the packets to `RING` and the other transfers to `DMA_BUF`; the
//! driver keeps the D-cache coherent with them.

use defmt::*;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::i2c::I2c;
use embassy_stm32::rcc::mux::Otgphysel;
use embassy_stm32::rcc::{
    CpuClk, Hse, HseMode, Hsediv2sel, IcConfig, Icint, Icsel, Pll, Plldivm, Pllpdiv, Pllsel, SupplyConfig, SysClk,
};
use embassy_stm32::time::Hertz;
use embassy_stm32::usb::{HostDriver, HostInterruptHandler};
use embassy_stm32::{Config, bind_interrupts, peripherals};
use embassy_time::{Instant, Timer};
use embassy_usb::class::uac::host::{RateRange, StreamKind, UacError, UacHost};
use embassy_usb::host::{BusRoute, BusState};
use panic_probe as _;
use static_cell::StaticCell;

bind_interrupts!(struct Irqs {
    USB1_OTG_HS => HostInterruptHandler<peripherals::USB1_OTG_HS>;
});

/// The sample rate to record at, if the microphone offers it; else its highest.
const PREFERRED_RATE: u32 = 48_000;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    // the N6 bootloader boots the app with interrupts disabled
    unsafe { cortex_m::interrupt::enable() }

    let mut cp = unwrap!(cortex_m::Peripherals::take());
    cp.SCB.enable_icache();
    cp.SCB.enable_dcache(&mut cp.CPUID);

    let mut config = Config::default();
    {
        // The Nucleo uses an external SMPS by default (UM3417 §7.4.3).
        config.rcc.supply_config = SupplyConfig::External;
        // HS PHY reference clock: 24 MHz from the 48 MHz HSE crystal, halved, straight from
        // the oscillator. Through the RCC clock gate (all other sources), each CPU sleep
        // entry or exit disturbs the PHY, and it loses packets.
        config.rcc.hse = Some(Hse {
            freq: Hertz(48_000_000),
            mode: HseMode::Oscillator,
        });
        config.rcc.hse_div2_osc = Hsediv2sel::Div2;
        config.rcc.mux.otgphy1sel = Otgphysel::HseDiv2Osc;
        // CPU at 800 MHz, buses at 200 MHz: PLL1 = HSI 64 MHz / 4 * 50.
        config.rcc.pll1 = Some(Pll::Oscillator {
            source: Pllsel::Hsi,
            divm: Plldivm::Div4,
            fractional: 0,
            divn: 50,
            divp1: Pllpdiv::Div1,
            divp2: Pllpdiv::Div1,
        });
        config.rcc.ic1 = Some(IcConfig {
            source: Icsel::Pll1,
            divider: Icint::Div1,
        });
        let sys_ic = IcConfig {
            source: Icsel::Pll1,
            divider: Icint::Div4,
        };
        config.rcc.ic2 = Some(sys_ic);
        config.rcc.ic6 = Some(sys_ic);
        config.rcc.ic11 = Some(sys_ic);
        config.rcc.cpu = CpuClk::Ic1;
        config.rcc.sys = SysClk::Ic2;
    }
    let p = embassy_stm32::init(config);

    // Source VBUS on CN8: enable the protection chip, then close its provider gate drivers
    // (TCPP03-M20 register 0).
    let _tcpp_en = Output::new(p.PA7, Level::High, Speed::Low);
    Timer::after_millis(10).await;
    let mut i2c = I2c::new_blocking(p.I2C2, p.PB10, p.PB11, Default::default());
    const TCPP03_ADDR: u8 = 0x68 >> 1;
    unwrap!(i2c.blocking_write(TCPP03_ADDR, &[0x00, 0b0001_1100]));

    // The OTG core's DMA moves the data: the frame list, and 512 B per host channel for its
    // descriptor and bounce buffer. Aligned to 512 B, as the driver needs it.
    #[repr(align(512))]
    struct DmaBuf([u8; 512 + 16 * 512]);
    static DMA_BUF: StaticCell<DmaBuf> = StaticCell::new();
    let dma_buf = &mut DMA_BUF.init(DmaBuf([0; 512 + 16 * 512])).0;
    let driver = HostDriver::new_hs_host_dedicated_pins(p.USB1_OTG_HS, Irqs).with_dma(dma_buf);
    static BUS_STATE: BusState = BusState::new();
    let (mut bus_ctrl, bus) = embassy_usb::host::bus(driver, &BUS_STATE);
    info!("USB host ready, plug in a microphone");

    // The packets the DMA receives while the samples of the previous ones are handled: 1 ms
    // packets of up to 512 bytes, see `UacHost::start_recording`.
    static RING: StaticCell<[u8; 16 * 1024]> = StaticCell::new();
    let ring = RING.init([0; 16 * 1024]);
    loop {
        let speed = bus_ctrl.wait_for_connection().await;
        let mut cfg_buf = [0u8; 2048];
        let (enum_info, cfg_len) = match bus.enumerate(BusRoute::Direct(speed), &mut cfg_buf).await {
            Ok(r) => r,
            Err(e) => {
                error!("enumeration failed: {:?}", e);
                continue;
            }
        };
        info!(
            "device {:04x}:{:04x} at {:?}",
            enum_info.device_desc.vendor_id, enum_info.device_desc.product_id, speed
        );

        let mut mic = match UacHost::new(&bus, &cfg_buf[..cfg_len], &enum_info) {
            Ok(m) => m,
            Err(e) => {
                error!("no audio function: {:?}", e);
                continue;
            }
        };
        let Some(rec) = mic.info().recording.clone() else {
            error!("no microphone");
            continue;
        };
        info!(
            "UAC {:?}: streaming interface {}, input terminal {:?}, feature unit {:?}",
            mic.info().version,
            rec.interface,
            rec.terminal,
            rec.feature_unit
        );
        for f in rec.formats() {
            info!(
                "  alt {}: {} channels, {} bits in {} bytes, {} B per packet",
                f.alt,
                f.channels,
                f.bit_resolution,
                f.subframe_size,
                f.endpoint.packet_size()
            );
        }
        let format = *unwrap!(rec.formats().next());

        let mut rates = [RateRange::default(); 8];
        let n = match mic.sample_rates(StreamKind::Recording, &format, &mut rates).await {
            Ok(n) => n,
            Err(e) => {
                error!("reading the sample rates failed: {:?}", e);
                continue;
            }
        };
        for r in &rates[..n] {
            info!("  rates {}..{} Hz, step {}", r.min, r.max, r.res);
        }
        let rate = if rates[..n].iter().any(|r| r.contains(PREFERRED_RATE)) {
            PREFERRED_RATE
        } else {
            rates[..n].iter().map(|r| r.max).max().unwrap_or(0)
        };

        // Unmute, and report the gain; not every microphone has these controls.
        match mic.set_mute(StreamKind::Recording, false).await {
            Ok(()) | Err(UacError::NoControl) => {}
            Err(e) => warn!("unmuting failed: {:?}", e),
        }
        match (
            mic.volume(StreamKind::Recording).await,
            mic.volume_range(StreamKind::Recording).await,
        ) {
            (Ok(v), Ok((min, max, res))) => info!("gain {} dB/256, range {}..{} in steps of {}", v, min, max, res),
            (Err(e), _) | (_, Err(e)) => info!("no gain control: {:?}", e),
        }

        let mut stream = match mic.start_recording(&format, rate, &mut ring[..]).await {
            Ok(s) => s,
            Err(e) => {
                error!("start failed: {:?}", e);
                continue;
            }
        };
        info!("recording at {} Hz", rate);

        let (frame_bytes, width) = (format.frame_bytes(), format.subframe_size as usize);
        let (mut frames, mut lost, mut peak, mut sum_sq, mut t0) = (0u32, 0u32, 0u16, 0u64, Instant::now());
        loop {
            match stream.read().await {
                Ok(samples) => {
                    // The first channel's samples, their top 16 bits.
                    for frame in samples.chunks_exact(frame_bytes) {
                        let s = i16::from_le_bytes([frame[width - 2], frame[width - 1]]);
                        peak = peak.max(s.unsigned_abs());
                        sum_sq += (s as i64 * s as i64) as u64;
                    }
                    frames += (samples.len() / frame_bytes) as u32;
                }
                Err(UacError::Lost) => lost += 1,
                Err(e) => {
                    warn!("stream ended: {:?}", e);
                    break;
                }
            }
            if t0.elapsed().as_millis() >= 1000 {
                let rms = (sum_sq / frames.max(1) as u64).isqrt();
                info!(
                    "{} samples/s, {} lost packets | peak {} rms {} (of 32767)",
                    frames, lost, peak, rms
                );
                (frames, lost, peak, sum_sq, t0) = (0, 0, 0, 0, Instant::now());
            }
        }
        drop(stream);
        let _ = mic.stop(StreamKind::Recording).await; // fails harmlessly if the microphone is gone
        info!("microphone removed");
    }
}
