#![no_std]
#![no_main]

//! USB host: play a tone on USB headphones or speakers on USB1_OTG_HS (NUCLEO-N657X0-Q, USB
//! Type-C connector CN8): a UAC 1.0 or 2.0 device, such as a USB-C headset or a sound card.
//!
//! It sets the device's volume to [`VOLUME`] if it can, and plays a 440 Hz tone at
//! [`AMPLITUDE`], quiet on purpose, on every channel. Every second, it logs how many sample
//! frames went out: a device with a feedback endpoint sets that rate.
//!
//! CN8 only gets 5 V on VBUS once the board's USB-C protection chip closes its provider gate.
//! Its enable pin is PA7 and it listens on I2C2 (PB10/PB11), UM3417 §7.10; it accepts the
//! TCPP03-M20 commands.
//!
//! The OTG core's DMA sends the queued packets from `RING`, and the other transfers through
//! `DMA_BUF`; the driver keeps the D-cache coherent with them.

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

/// The sample rate to play at, if the device offers it; else its highest.
const PREFERRED_RATE: u32 = 48_000;
/// The tone's frequency, in Hz.
const TONE: f32 = 440.0;
/// The tone's peak, of 32767: about -24 dBFS.
const AMPLITUDE: f32 = 2000.0;
/// The device volume to set, in 1/256 dB (-20 dB), or its lowest if it doesn't go that low.
const VOLUME: i16 = -20 * 256;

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
    info!("USB host ready, plug in headphones");

    // The packets queued for the device, and those of its feedback endpoint if it has one; see
    // `UacHost::start_playback`. At full speed, 1 ms packets of up to 512 bytes: about 12 ms of
    // audio after the descriptor list.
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

        let mut uac = match UacHost::new(&bus, &cfg_buf[..cfg_len], &enum_info) {
            Ok(u) => u,
            Err(e) => {
                error!("no audio function: {:?}", e);
                continue;
            }
        };
        let Some(play) = uac.info().playback.clone() else {
            error!("no playback stream");
            continue;
        };
        info!(
            "UAC {:?}: streaming interface {}, output terminal {:?}, feature unit {:?}",
            uac.info().version,
            play.interface,
            play.terminal,
            play.feature_unit
        );
        for f in play.formats() {
            info!(
                "  alt {}: {} channels, {} bits in {} bytes, {} B per packet, feedback {:?}, lock delay {:?}",
                f.alt,
                f.channels,
                f.bit_resolution,
                f.subframe_size,
                f.endpoint.packet_size(),
                f.feedback_endpoint.map(|e| e.endpoint_address),
                f.lock_delay
            );
        }
        // 16 to 32 bit samples, on as many channels as there are: a mono format may play on one
        // side only.
        let Some(format) = play
            .formats()
            .filter(|f| (2..=4).contains(&f.subframe_size))
            .max_by_key(|f| f.channels)
            .copied()
        else {
            error!("no 16 to 32 bit format");
            continue;
        };

        let mut rates = [RateRange::default(); 8];
        let n = match uac.sample_rates(StreamKind::Playback, &format, &mut rates).await {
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

        // Unmute at a low volume; not every device has these controls.
        match uac.volume_range(StreamKind::Playback).await {
            Ok((min, max, res)) => {
                let volume = VOLUME.clamp(min, max);
                info!(
                    "volume range {}..{} in steps of {}, setting {} dB/256",
                    min, max, res, volume
                );
                if let Err(e) = uac.set_volume(StreamKind::Playback, volume).await {
                    warn!("setting the volume failed: {:?}", e);
                }
                match uac.volume(StreamKind::Playback).await {
                    Ok(v) => info!("volume {} dB/256", v),
                    Err(e) => warn!("reading the volume failed: {:?}", e),
                }
            }
            Err(e) => info!("no volume control: {:?}", e),
        }
        match uac.set_mute(StreamKind::Playback, false).await {
            Ok(()) | Err(UacError::NoControl) => {}
            Err(e) => warn!("unmuting failed: {:?}", e),
        }

        let mut stream = match uac.start_playback(&format, rate, &mut ring[..]).await {
            Ok(s) => s,
            Err(e) => {
                error!("start failed: {:?}", e);
                continue;
            }
        };
        info!("playing {} Hz at {} Hz", TONE, rate);

        let (frame_bytes, width, channels) = (
            format.frame_bytes(),
            format.subframe_size as usize,
            format.channels as usize,
        );
        let step = TONE / rate as f32;
        let (mut phase, mut frames, mut t0) = (0.0f32, 0u32, Instant::now());
        let result = stream
            .run(|buf| {
                for frame in buf.chunks_exact_mut(frame_bytes) {
                    let s = (sine(phase) * AMPLITUDE) as i32;
                    // The sample in the top 16 bits of the subframe, little endian.
                    let bytes = (s << 16).to_le_bytes();
                    for ch in 0..channels {
                        let at = ch * width;
                        frame[at..at + width].copy_from_slice(&bytes[4 - width..]);
                    }
                    phase += step;
                    if phase >= 1.0 {
                        phase -= 1.0;
                    }
                }
                frames += (buf.len() / frame_bytes) as u32;
                if t0.elapsed().as_millis() >= 1000 {
                    info!("{} frames/s", frames);
                    (frames, t0) = (0, Instant::now());
                }
            })
            .await;
        warn!("stream ended: {:?}", result);
        drop(stream);
        let _ = uac.stop(StreamKind::Playback).await; // fails harmlessly if the device is gone
        info!("device removed");
    }
}

/// sin(2 pi x) for x in 0..1, to within 0.2% (Bhaskara I).
fn sine(x: f32) -> f32 {
    let (x, sign) = if x < 0.5 { (x, 1.0) } else { (x - 0.5, -1.0) };
    let p = x * (0.5 - x);
    sign * 16.0 * p / (1.25 - 4.0 * p)
}
