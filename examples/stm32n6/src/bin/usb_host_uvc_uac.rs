#![no_std]
#![no_main]

//! USB host: stream video and audio from a webcam on USB1_OTG_HS (NUCLEO-N657X0-Q, USB Type-C
//! connector CN8): MJPEG frames from its UVC function, and the samples of its microphone from
//! its UAC function, at the same time. Every second, it logs the frame rate, and the samples
//! received and the level of the microphone.
//!
//! The video is handled as in `usb_host_uvc`, the audio as in `usb_host_uac_mic`: two
//! isochronous IN streams on two host channels, each with its own ring.
//!
//! CN8 only gets 5 V on VBUS once the board's USB-C protection chip closes its provider
//! gate. Its enable pin is PA7 and it listens on I2C2 (PB10/PB11), UM3417 §7.10; it
//! accepts the TCPP03-M20 commands. On the STM32N6570-DK the chip uses PA4 and I2C2 on
//! PD14/PD4 (UM3300 §7.9).
//!
//! The CPU copies no video data. The OTG core's DMA writes the isochronous packets to a ring,
//! and `read_frame_held` leaves a frame's payloads there, telling only where they are. Only if
//! the frame is good does HPDMA1 gather them into the frame buffer, from a linked list with an
//! item per payload. The CPU only reads the payload headers: a 1920x1080 MJPEG stream at
//! 30 fps and a 16 kHz mono microphone take about 3.5% of it at 800 MHz, 3.2% without the
//! microphone.
//!
//! With the microphone on, a camera tested here drops a video packet a few times a second,
//! always in the microframe of an audio packet, and so loses a third of its frames. That
//! doesn't depend on the order the streams start in or on the frame size.
//!
//! The ring and the frame buffer take AXISRAM3..6 and the cache AXI RAM after them, 2 MB from
//! 0x34200000 that `memory.x` leaves free; `main` switches them on. The ring has to hold a whole
//! frame, a 3 KB slot per microframe, so it is sized for 19 fps or more. The other transfers
//! use `DMA_BUF`; the driver keeps the D-cache coherent with them and the ring.
//!
//! The core runs the isochronous channel from a descriptor list that the interrupt handler
//! refills every 8 microframes, so the CPU clock and the log level decide whether it keeps
//! up. Run with `DEFMT_LOG=info`: the `trace` level of `.cargo/config.toml` logs every
//! packet and loses most of them.
//!
//! The camera may sit behind USB hubs: the example takes the first device that isn't a hub.
//! After a camera behind a hub is unplugged, replug the hub to start over.

use defmt::*;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_futures::select::{Either, select};
use embassy_stm32::dma::linked_list::{ItemConfig, LinearItem, LinkedListItem, Table};
use embassy_stm32::dma::{TransferCompleteMode, TransferOptions};
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::i2c::I2c;
use embassy_stm32::rcc::mux::Otgphysel;
use embassy_stm32::rcc::{
    CpuClk, Hse, HseMode, Hsediv2sel, IcConfig, Icint, Icsel, Pll, Plldivm, Pllpdiv, Pllsel, SupplyConfig, SysClk,
};
use embassy_stm32::time::Hertz;
use embassy_stm32::usb::{HostDriver, HostInterruptHandler};
use embassy_stm32::{Config, bind_interrupts, peripherals};
use embassy_time::{Duration, Instant, Timer};
use embassy_usb::class::hub::host::{HubEvent, HubHandler};
use embassy_usb::class::uac::host::{RateRange, RecordingStream, StreamKind, UacError, UacFormat, UacHost};
use embassy_usb::class::uvc::PixelFormat;
use embassy_usb::class::uvc::host::{FrameInfo, HeldPiece, UvcHost};
use embassy_usb::driver::host::UsbHostAllocator;
use embassy_usb::host::handler::{EnumerationInfo, HandlerEvent};
use embassy_usb::host::{BusHandle, BusRoute, BusState};
use panic_probe as _;
use static_cell::StaticCell;

bind_interrupts!(struct Irqs {
    USB1_OTG_HS => HostInterruptHandler<peripherals::USB1_OTG_HS>;
    HPDMA1_CHANNEL0 => embassy_stm32::dma::InterruptHandler<peripherals::HPDMA1_CH0>;
});

/// AXISRAM3..6 (4 x 448 KB) and the cache AXI RAM (256 KB), the largest contiguous RAM: the
/// isochronous ring first, then the frame buffer. A frame takes a ring slot (3 KB) per
/// microframe whatever its size, 266 at 30 fps, and the ring holds those that come in while
/// the DMA gathers it too. A 640x480 YUYV frame takes 600 KB.
const RING_BASE: usize = 0x3420_0000;
const RING_LEN: usize = 1280 * 1024;
const FRAME_BUF_BASE: usize = RING_BASE + RING_LEN;
const FRAME_BUF_LEN: usize = 768 * 1024;
/// Most payloads of a frame: one per microframe at 15 fps and more.
const MAX_PIECES: usize = 1024;

/// The gathering DMA's linked list. Aligned to its size so that it doesn't cross a 64 KB
/// boundary, as the channel takes the upper half of every item's address from `LBAR`.
#[repr(C, align(32768))]
struct Gather(Table<LinearItem, MAX_PIECES>);

/// The video frame size to stream, if the camera offers it as MJPEG; else its smallest MJPEG.
const FRAME_SIZE: (u16, u16) = (1920, 1080);
/// The sample rate to record at, if the microphone offers it; else its highest.
const PREFERRED_RATE: u32 = 48_000;

/// USB device class of hubs (USB 2.0 §11.23.1).
const HUB_CLASS: u8 = 0x09;
/// Hub tiers to descend at most.
const MAX_HUB_DEPTH: usize = 4;
/// A hub has reported everything attached to it once it stays quiet this long.
const PORT_QUIET: Duration = Duration::from_millis(1500);

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    // the N6 bootloader boots the app with interrupts disabled
    unsafe { cortex_m::interrupt::enable() }

    // The caches are off after the boot ROM. Without the D-cache, the CPU can't keep up with the
    // stream; the driver keeps it coherent with what the DMA writes.
    let mut cp = unwrap!(cortex_m::Peripherals::take());
    cp.SCB.enable_icache();
    cp.SCB.enable_dcache(&mut cp.CPUID);

    let mut config = Config::default();
    {
        // The Nucleo uses an external SMPS by default (UM3417 §7.4.3).
        config.rcc.supply_config = SupplyConfig::External;
        // HS PHY reference clock: 24 MHz from the 48 MHz HSE crystal, halved, straight from
        // the oscillator. Through the RCC clock gate (all other sources), each CPU sleep
        // entry or exit disturbs the PHY, and it loses packets. A reference derived from the
        // HSI RC oscillator works, but its jitter corrupted 3-7% of the camera's microframes.
        config.rcc.hse = Some(Hse {
            freq: Hertz(48_000_000),
            mode: HseMode::Oscillator,
        });
        config.rcc.hse_div2_osc = Hsediv2sel::Div2;
        config.rcc.mux.otgphy1sel = Otgphysel::HseDiv2Osc;
        // CPU at 800 MHz, AXI at 400 MHz, AHB and APB at 200 MHz: PLL1 = HSI 64 MHz / 4 * 50.
        // At the 64 MHz default the driver misses most microframes.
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
            divider: Icint::Div2,
        };
        config.rcc.ic2 = Some(sys_ic);
        config.rcc.ic6 = Some(sys_ic);
        config.rcc.ic11 = Some(sys_ic);
        config.rcc.cpu = CpuClk::Ic1;
        config.rcc.sys = SysClk::Ic2;
    }
    let p = embassy_stm32::init(config);

    // The OTG core's DMA reaches the SRAM non-secure (CID 1, privileged). `init` lets that
    // through RISAF3, in front of AXISRAM2, but leaves RISAF6, in front of AXISRAM3..6, closed
    // to it. Open RISAF6 the same way: region 0 secure for CIDs 0..3, region 1 non-secure for
    // all.
    let risaf = embassy_stm32::pac::RISAF6;
    risaf.reg_cidcfgr(0).write(|w| {
        for i in 0..4 {
            w.set_rdenc(i, true);
            w.set_wrenc(i, true);
        }
    });
    risaf.reg_endr(0).write(|w| w.set_baddend(0xFFFF_FFFF));
    risaf.reg_cfgr(0).write(|w| {
        w.set_bren(true);
        w.set_sec(true);
    });
    risaf.reg_cidcfgr(1).write(|w| {
        for i in 0..8 {
            w.set_rdenc(i, true);
            w.set_wrenc(i, true);
        }
    });
    risaf.reg_endr(1).write(|w| w.set_baddend(0xFFFF_FFFF));
    risaf.reg_cfgr(1).write(|w| {
        w.set_bren(true);
        w.set_sec(false);
    });

    let mut gather_dma = embassy_stm32::dma::Channel::new(p.HPDMA1_CH0, Irqs);
    // Secure, with the CPU's CID: else the RISAFs drop the channel's accesses to the SRAM.
    embassy_stm32::rcc::promote_hpdma1_channel(0);
    embassy_stm32::rcc::promote_hpdma1_channel_cid(0);
    static GATHER: StaticCell<Gather> = StaticCell::new();
    let gather = &mut GATHER.init(Gather(Table::new([LinearItem::default(); MAX_PIECES]))).0;

    // Source VBUS on CN8: enable the protection chip, then close its provider gate drivers
    // (TCPP03-M20 register 0).
    let _tcpp_en = Output::new(p.PA7, Level::High, Speed::Low);
    Timer::after_millis(10).await;
    let mut i2c = I2c::new_blocking(p.I2C2, p.PB10, p.PB11, Default::default());
    const TCPP03_ADDR: u8 = 0x68 >> 1;
    unwrap!(i2c.blocking_write(TCPP03_ADDR, &[0x00, 0b0001_1100]));

    // These RAMs are off after reset.
    embassy_stm32::pac::RCC.memenr().modify(|w| {
        w.set_axisram3en(true);
        w.set_axisram4en(true);
        w.set_axisram5en(true);
        w.set_axisram6en(true);
        w.set_cacheaxiramen(true);
    });
    // Safety: these regions are outside every section in memory.x and used by nothing else.
    let iso_ring: &'static mut [u8] = unsafe { core::slice::from_raw_parts_mut(RING_BASE as *mut u8, RING_LEN) };
    let frame_buf: &'static mut [u8] =
        unsafe { core::slice::from_raw_parts_mut(FRAME_BUF_BASE as *mut u8, FRAME_BUF_LEN) };

    // The OTG core's DMA moves the data: the frame list, and 512 B per host channel for its
    // descriptor and bounce buffer.
    // Aligned to 512 B, as the driver needs it: it would lose the bytes before the alignment.
    #[repr(align(512))]
    struct DmaBuf([u8; 512 + 16 * 512]);
    static DMA_BUF: StaticCell<DmaBuf> = StaticCell::new();
    let dma_buf = &mut DMA_BUF.init(DmaBuf([0; 512 + 16 * 512])).0;
    let driver = HostDriver::new_hs_host_dedicated_pins(p.USB1_OTG_HS, Irqs).with_dma(dma_buf);
    static BUS_STATE: BusState = BusState::new();
    let (mut bus_ctrl, bus) = embassy_usb::host::bus(driver, &BUS_STATE);
    info!("USB host ready, plug in a webcam");

    // The microphone's packets, see `UacHost::start_recording`.
    static MIC_RING: StaticCell<[u8; 16 * 1024]> = StaticCell::new();
    let mic_ring = MIC_RING.init([0; 16 * 1024]);

    loop {
        let speed = bus_ctrl.wait_for_connection().await;
        let mut cfg_buf = [0u8; 2048]; // webcam config descriptors are often > 1 KB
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
        let Some((enum_info, cfg_len)) = find_behind_hubs(&bus, enum_info, cfg_len, &mut cfg_buf).await else {
            error!("no device found behind the hubs");
            continue;
        };

        let mut cam = match UvcHost::new(&bus, &cfg_buf[..cfg_len], &enum_info) {
            Ok(c) => c,
            Err(e) => {
                error!("not a UVC camera: {:?}", e);
                continue;
            }
        };
        for f in cam.info().frames() {
            info!(
                "  fmt {} frame {}: {:?} {}x{} @ {} fps max",
                f.format_index,
                f.frame_index,
                f.pixel_format,
                f.width,
                f.height,
                10_000_000 / f.min_interval.max(1)
            );
        }

        // FRAME_SIZE MJPEG if offered, else the smallest MJPEG, else the first frame.
        let frame: FrameInfo = match cam
            .find_frame(PixelFormat::Mjpeg, FRAME_SIZE.0, FRAME_SIZE.1)
            .or_else(|| {
                cam.info()
                    .frames()
                    .filter(|f| f.pixel_format == PixelFormat::Mjpeg)
                    .min_by_key(|f| f.width as u32 * f.height as u32)
                    .copied()
            }) {
            Some(f) => f,
            None => *unwrap!(cam.info().frames().next()),
        };
        info!("streaming {:?} {}x{}", frame.pixel_format, frame.width, frame.height);

        let mut stream = match cam.start(&frame, None, &mut *iso_ring).await {
            Ok(s) => s,
            Err(e) => {
                error!("start failed: {:?}", e);
                continue;
            }
        };

        // The microphone of the same device, if it has one.
        let mut mic = match UacHost::new(&bus, &cfg_buf[..cfg_len], &enum_info) {
            Ok(m) => Some(m),
            Err(e) => {
                warn!("no microphone: {:?}", e);
                None
            }
        };
        let mut mic_stream = None;
        if let Some(mic) = mic.as_mut() {
            mic_stream = start_mic(mic, &mut mic_ring[..]).await;
        }

        let video = async {
            let mut pieces = [HeldPiece::EMPTY; MAX_PIECES];
            let (mut frames, mut bad, mut t0) = (0u32, 0u32, Instant::now());
            loop {
                match stream.read_frame_held(&mut pieces).await {
                    Ok(held) => {
                        let f = *held.frame();
                        // Gather only good frames, with one DMA run.
                        let mut ok = !f.error && f.len > 0 && f.len <= frame_buf.len();
                        if ok {
                            let dst = frame_buf.as_mut_ptr();
                            let (mut n, mut at) = (0, 0);
                            for piece in held.pieces() {
                                gather.items[n] = gather_item(piece, unsafe { dst.add(at) });
                                at += piece.len();
                                n += 1;
                            }
                            for i in 0..n - 1 {
                                let next = gather.offset_address(i + 1);
                                gather.items[i].link_to(next);
                            }
                            gather.items[n - 1].unlink();
                            cp.SCB.clean_dcache_by_slice(&gather.items[..n]);
                            unsafe { gather_dma.linked_list(gather, TransferOptions::default()) }.await;
                            // The DMA wrote the frame: drop what the D-cache holds of its first line, to
                            // check the JPEG marker. Hand the frame to a DMA or the JPEG codec as it is;
                            // before the CPU reads more of it, invalidate that too.
                            unsafe { cp.SCB.invalidate_dcache_by_slice(&mut frame_buf[..32]) };
                            let jpeg = &frame_buf[..f.len];
                            ok = frame.pixel_format != PixelFormat::Mjpeg
                                || (jpeg.starts_with(&[0xFF, 0xD8]) && f.len > 2);
                        }
                        if ok {
                            frames += 1;
                        } else {
                            bad += 1;
                        }
                        // Hand `jpeg` to the hardware JPEG decoder, an SD card, the network, ...
                        if t0.elapsed().as_millis() >= 1000 {
                            info!("video: {} fps, {} bad, last frame {} B", frames, bad, f.len);
                            (frames, bad, t0) = (0, 0, Instant::now());
                        }
                    }
                    Err(e) => {
                        warn!("video stream ended: {:?}", e);
                        break;
                    }
                }
            }
        };
        let audio = async {
            let Some((stream, format)) = mic_stream.as_mut() else {
                return;
            };
            let (frame_bytes, width) = (format.frame_bytes(), format.subframe_size as usize);
            let (mut samples_n, mut lost, mut peak, mut sum_sq, mut t0) = (0u32, 0u32, 0u16, 0u64, Instant::now());
            loop {
                match stream.read().await {
                    Ok(samples) => {
                        // The first channel's samples, their top 16 bits.
                        for frame in samples.chunks_exact(frame_bytes) {
                            let s = i16::from_le_bytes([frame[width - 2], frame[width - 1]]);
                            peak = peak.max(s.unsigned_abs());
                            sum_sq += (s as i64 * s as i64) as u64;
                        }
                        samples_n += (samples.len() / frame_bytes) as u32;
                    }
                    Err(UacError::Lost) => lost += 1,
                    Err(e) => {
                        warn!("audio stream ended: {:?}", e);
                        break;
                    }
                }
                if t0.elapsed().as_millis() >= 1000 {
                    let rms = (sum_sq / samples_n.max(1) as u64).isqrt();
                    info!(
                        "audio: {} samples/s, {} lost packets | peak {} rms {} (of 32767)",
                        samples_n, lost, peak, rms
                    );
                    (samples_n, lost, peak, sum_sq, t0) = (0, 0, 0, 0, Instant::now());
                }
            }
        };
        join(video, audio).await;

        drop(mic_stream);
        if let Some(mic) = mic.as_mut() {
            let _ = mic.stop(StreamKind::Recording).await; // fails harmlessly if the camera is gone
        }
        drop(stream);
        let _ = cam.stop().await; // fails harmlessly if the camera is gone
        info!("camera removed");
    }
}

/// Start recording from `mic`: its first format, at [`PREFERRED_RATE`] if it offers it, else
/// at its highest rate.
async fn start_mic<'d, 'r, A: UsbHostAllocator<'d> + Clone + 'r>(
    mic: &mut UacHost<'d, A>,
    ring: &'r mut [u8],
) -> Option<(RecordingStream<'d, 'r, A>, UacFormat)>
where
    'd: 'r,
{
    let format = *mic.info().recording.as_ref()?.formats().next()?;
    let mut rates = [RateRange::default(); 8];
    let n = match mic.sample_rates(StreamKind::Recording, &format, &mut rates).await {
        Ok(n) => n,
        Err(e) => {
            error!("reading the sample rates failed: {:?}", e);
            return None;
        }
    };
    let rate = if rates[..n].iter().any(|r| r.contains(PREFERRED_RATE)) {
        PREFERRED_RATE
    } else {
        rates[..n].iter().map(|r| r.max).max()?
    };
    // Not every microphone can be muted.
    match mic.set_mute(StreamKind::Recording, false).await {
        Ok(()) | Err(UacError::NoControl) => {}
        Err(e) => warn!("unmuting failed: {:?}", e),
    }
    match mic.start_recording(&format, rate, ring).await {
        Ok(stream) => {
            info!(
                "recording {} channels of {} bits at {} Hz",
                format.channels, format.bit_resolution, rate
            );
            Some((stream, format))
        }
        Err(e) => {
            error!("starting the microphone failed: {:?}", e);
            None
        }
    }
}

/// The item of the gather that copies `src` to `dst`: on the AXI port, in bursts of 8, whole
/// words from the source when it can. Only the last item of the list interrupts.
fn gather_item(src: &[u8], dst: *mut u8) -> LinearItem {
    use embassy_stm32::pac::gpdma::vals::{Ap, Dw, Pam};
    let mut config = ItemConfig::default();
    config.transfer_complete_mode = TransferCompleteMode::LastLinkedListItem;
    let mut item = unsafe { LinearItem::new_copy(src.as_ptr(), dst, src.len(), true, true, config) };
    let tr1 = &mut item.item.tr1;
    // The channel is secure, and an item's TR1 replaces the channel's.
    tr1.set_ssec(true);
    tr1.set_dsec(true);
    tr1.set_sap(Ap::Port0);
    tr1.set_dap(Ap::Port0);
    tr1.set_sbl_1(7);
    tr1.set_dbl_1(7);
    tr1.set_pam(Pam::Pack);
    if src.as_ptr() as usize % 4 == 0 && src.len() % 4 == 0 {
        tr1.set_sdw(Dw::Word);
    }
    item
}

/// If `info` is a hub, walk its ports, and those of hubs behind it, for the first device that
/// isn't a hub. Its configuration descriptor ends up in `cfg_buf`.
///
/// The hub handlers are dropped once a device is found, which frees their pipes for the camera;
/// the hubs keep their ports enabled.
async fn find_behind_hubs<'d, A: UsbHostAllocator<'d>>(
    bus: &BusHandle<'d, A>,
    mut info: EnumerationInfo,
    mut cfg_len: usize,
    cfg_buf: &mut [u8],
) -> Option<(EnumerationInfo, usize)> {
    for _ in 0..MAX_HUB_DEPTH {
        if info.device_desc.device_class != HUB_CLASS {
            return Some((info, cfg_len));
        }
        let mut hub = match HubHandler::<_, 7>::try_register(bus, &info).await {
            Ok(h) => h,
            Err(e) => {
                error!("hub registration failed: {:?}", e);
                return None;
            }
        };
        // The first hub behind this one, in case no other device is attached.
        let mut next_hub = None;
        loop {
            let event = match select(hub.wait_for_event(), Timer::after(PORT_QUIET)).await {
                Either::First(Ok(event)) => event,
                Either::First(Err(e)) => {
                    error!("hub event failed: {:?}", e);
                    return None;
                }
                Either::Second(_) => break,
            };
            let HandlerEvent::HandlerEvent(HubEvent::DeviceDetected { port, speed }) = event else {
                continue;
            };
            match hub.enumerate_port(cfg_buf, port, speed).await {
                Ok((child, len)) => {
                    info!(
                        "  hub port {}: {:04x}:{:04x} at {:?}",
                        port,
                        child.device_desc.vendor_id,
                        child.device_desc.product_id,
                        child.speed()
                    );
                    if child.device_desc.device_class != HUB_CLASS {
                        return Some((child, len));
                    }
                    if next_hub.is_none() {
                        next_hub = Some((child, len));
                    }
                }
                Err(e) => error!("hub port {}: enumeration failed: {:?}", port, e),
            }
        }
        (info, cfg_len) = next_hub?;
    }
    None
}
