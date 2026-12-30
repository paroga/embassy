#![no_std]
#![no_main]

//! Camera → ISP → overlay → H.264 encoder (VENC) → USB, as a UVC camera or as USB Ethernet, on
//! the STM32N6570-DK with the MB1854 camera module (Sony IMX335).
//!
//! The picture is that of `camera_h264_udp.rs`: Pipe1 of the DCMIPP turns the sensor's
//! 2592x1944 raw Bayer into 1920x1080 NV12 with its ISP, and writes it into a ring of 128 lines
//! that the encoder reads 16 lines at a time as Pipe1 finishes them. Here the CPU draws the
//! overlay of `overlay.rs` (the uptime, the frame number and the frame rate, and a bouncing box)
//! into each band of 16 lines between the two: after Pipe1 wrote the band, before the encoder
//! reads it. The overlay covers few bands, and only those take any CPU time.
//!
//! The H.264 stream goes out on USB1_OTG_HS, the USB Type-C port for USB1, in one of two ways,
//! which the USER button picks at reset:
//!
//! - Released: a USB Video Class camera, which streams H.264 at 1920x1080 and 30 fps over an
//!   isochronous endpoint, 1024 bytes per microframe. Linux (`uvcvideo`), macOS and Windows have
//!   a driver for it. Watch it with:
//!
//!   ```text
//!   ffplay -f v4l2 -input_format h264 -video_size 1920x1080 -framerate 30 /dev/videoN
//!   ```
//!
//!   with the board's video device, which `v4l2-ctl --list-devices` names `Camera H.264`.
//!
//!   Next to the camera, it is a USB Audio Class microphone that plays the test tone of
//!   `test_tone.rs`: 48 kHz stereo, 1 kHz on the left and 500 Hz on the right, an octave
//!   higher while the USER button is pressed. The border of the box of the overlay turns from
//!   blue to red then too. Watch and listen to both, with little delay, with:
//!
//!   ```text
//!   ffmpeg -hide_banner -loglevel error \
//!     -fflags nobuffer -flags low_delay -use_wallclock_as_timestamps 1 \
//!     -f v4l2 -input_format h264 -video_size 1920x1080 -framerate 30 -i /dev/videoN \
//!     -fflags nobuffer -use_wallclock_as_timestamps 1 -fragment_size 1024 \
//!     -f pulse -i alsa_input.usb-Embassy_Camera_H.264_12345678-02.analog-stereo \
//!     -map 0:v -map 1:a -c:v copy -c:a pcm_s16le -max_interleave_delta 0 -flush_packets 1 \
//!     -f nut - \
//!   | ffplay -hide_banner -fflags nobuffer -flags low_delay -probesize 32 -analyzeduration 0 \
//!     -framedrop -sync ext -volume 20 -
//!   ```
//!
//!   ffplay opens one input, so ffmpeg puts the two together. Both are timestamped as they
//!   arrive, so they share one clock; the sound server hands over the audio every 5.3 ms
//!   (`-fragment_size 1024`, 256 samples) instead of every 50 ms; the muxer and ffplay pass on
//!   each packet at once, and ffplay shows each frame as it comes (`-sync ext`). The tone is
//!   loud: hence `-volume 20`. `pactl list short sources | grep Embassy` names the microphone.
//!
//!   And it sends the presses of the USER button over the isochronous endpoint of a
//!   vendor-specific function, with a control and a streaming interface like an audio one,
//!   timestamped in the clock of the video frames (see `button_events.rs`). Watch them with
//!   `python3 button-events.py`.
//!
//!   The host sets the bitrate the encoder aims for, or a fixed QP, over a vendor-specific
//!   Extension Unit of the camera, and reads the QP and the bitrate the encoder gets (see
//!   `rate_control.rs`):
//!
//!   ```text
//!   python3 camera-controls.py                         # show them
//!   python3 camera-controls.py bitrate=8000            # aim for 8 Mbit/s
//!   python3 camera-controls.py qp=35                   # a fixed QP, or 0 for the rate control
//!   ```
//!
//!   Or all of it in one window, the video, the sound, the button and the rate control, with
//!   `cargo run --release` in `examples/stm32n6-camera-gui`.
//!
//! - Held: a CDC-NCM network adapter: Linux (`cdc_ncm`), macOS and Windows 10 and later have a
//!   driver for it. The board is `192.168.7.2`, and its DHCP server leases the PC `192.168.7.1`,
//!   its only address, so the PC's interface comes up on its own. The H.264 Annex B byte stream
//!   goes to the PC as UDP datagrams, like `usb_host_uvc_udp.rs` (see there for the protocol),
//!   port 5000. Watch it with:
//!
//!   ```text
//!   python3 uvc-udp-recv.py --mjpeg | ffplay -fflags nobuffer -flags low_delay -framedrop \
//!       -probesize 32 -analyzeduration 0 -framerate 60 -f h264 -i -
//!   ```
//!
//! The encoder only runs while somebody takes its frames: while the host streams from the UVC
//! camera, or once the NCM link is up. The camera and the ISP run all the time, so the exposure
//! and the white balance are right from the first frame.
//!
//! The capture, the overlay and the encode run in an `InterruptExecutor`, ahead of USB, the
//! network and the sensor control in thread mode.
//!
//! Build with `DEFMT_LOG=info`: the trace logging of the default `.cargo/config.toml` stalls
//! the CPU on the debug probe.

#[path = "../button_events.rs"]
mod button_events;
#[path = "../imx335.rs"]
mod imx335;
#[path = "../isp.rs"]
mod isp;
#[path = "../overlay.rs"]
mod overlay;
#[path = "../rate_control.rs"]
mod rate_control;
#[path = "../test_tone.rs"]
mod test_tone;

use core::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use cortex_m::peripheral::MPU;
use cortex_m_rt::entry;
use defmt::*;
use defmt_rtt as _;
use embassy_executor::{Executor, InterruptExecutor, Spawner};
use embassy_futures::select::{Either, select};
use embassy_net::iface::dhcpv4_server::DhcpServerConfig;
use embassy_net::udp::UdpSocket;
use embassy_net::wire::{IpCidr, Ipv4Addr, Ipv4Cidr, ListenSocketAddr, SocketAddr};
use embassy_net::{Stack, StackStorage, StaticPool};
use embassy_stm32::csi::{self, Csi, LaneCount};
use embassy_stm32::dcmipp::{
    self, BayerPattern, CropConfig, Dcmipp, DemosaicFilters, DownsizeConfig, InputSource, Pipe1, Pipe1Config,
    PixelFormat, RgbGains,
};
use embassy_stm32::exti::{self, ExtiInput};
use embassy_stm32::gpio::{Level, Output, Pull, Speed};
use embassy_stm32::i2c::I2c;
use embassy_stm32::interrupt::{InterruptExt, Priority};
use embassy_stm32::mode::Async;
use embassy_stm32::peripherals::DCMIPP;
use embassy_stm32::rcc::mux::{Dcmippsel, Otgphysel};
use embassy_stm32::rcc::{
    CpuClk, Hse, HseMode, Hsediv2sel, IcConfig, Icint, Icsel, Pll, Plldivm, Pllpdiv, Pllsel, SupplyConfig, SysClk,
};
use embassy_stm32::rif::{RifMaster, RifMasterAttributes, RifPeripheral, RifPeripheralAttributes};
use embassy_stm32::time::Hertz;
use embassy_stm32::usb::Driver;
use embassy_stm32::venc::{Entropy, FrameType, H264Config, H264Mode, Nv12Ring, Venc};
use embassy_stm32::{Config, Peripherals, bind_interrupts, interrupt, pac, peripherals, usb, venc};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, TICK_HZ, Timer};
use embassy_usb::class::cdc_ncm::device::embassy_net::{Device, Runner, State as NetState};
use embassy_usb::class::cdc_ncm::device::{CdcNcmClass, Config as CdcNcmConfig, State};
use embassy_usb::class::uac::device::source::{AudioSource, State as UacState};
use embassy_usb::class::uvc::device::{
    Camera, Config as UvcConfig, Format, Frame as UvcFrame, PayloadTimestamp, PixelFormat as UvcPixelFormat,
    State as UvcState,
};
use embassy_usb::driver::EndpointError;
use embassy_usb::{Builder, UsbDevice, UsbDeviceSpeed};
use panic_probe as _;
use static_cell::{ConstStaticCell, StaticCell};

use crate::imx335::Imx335;
use crate::isp::{Exposure, Isp, Limits, Tuning};
use crate::overlay::Overlay;
use crate::rate_control::RateControl;

bind_interrupts!(struct Irqs {
    USB1_OTG_HS => usb::InterruptHandler<peripherals::USB1_OTG_HS>;
    EXTI13 => exti::InterruptHandler<peripherals::EXTI13>;
    VENC => venc::InterruptHandler<peripherals::VENC>;
    CSI => csi::InterruptHandler<peripherals::CSI>;
    DCMIPP => dcmipp::InterruptHandler<DCMIPP>;
});

type UsbDriver = Driver<'static, peripherals::USB1_OTG_HS>;
type Encoder = Venc<'static, peripherals::VENC, H264Mode<'static>>;

const MTU: usize = 1514;
const LOCAL_IP: Ipv4Addr = Ipv4Addr::new(192, 168, 7, 2);
/// The PC's address: the DHCP server's only one.
const PEER_IP: Ipv4Addr = Ipv4Addr::new(192, 168, 7, 1);
const UDP_PORT: u16 = 5000;
/// Payload bytes per datagram, after the 12-byte header: one Ethernet frame each.
const CHUNK: usize = 1460;

const SENSOR_W: u16 = 2592;
const SENSOR_H: u16 = 1944;
/// The 16:9 band of the sensor, which Pipe1 downsizes to the output.
const CROP_H: u16 = SENSOR_W / 16 * 9;
const WIDTH: u16 = 1920;
const HEIGHT: u16 = 1080;
const W: usize = WIDTH as usize;
const FPS: u32 = 30;
/// MIPI CSI-2 data rate per lane: the IMX335 2-lane RAW10 mode with a 24 MHz INCK.
const CSI_RATE_MBPS: u32 = 1600;
/// Macroblock rows of a frame.
const ROWS: u32 = HEIGHT.div_ceil(16) as u32;

const ENTROPY: Entropy = Entropy::Cabac;
const QP: u8 = 30;

// Memory, all in AXISRAM3..6 behind RISAF6, which the DCMIPP and the VENC reach.
/// The end of AXISRAM6: the buffers are at the end of it, down from there.
const RAM_END: usize = 0x343C_0000;
const MB_INFO: usize = (VRING - MB_INFO_LEN) & !4095;
const MB_INFO_LEN: usize = H264Mode::intra_buffer_len(WIDTH, HEIGHT, ENTROPY);
/// The encoder's input ring: 8 macroblock rows, 128 lines, NV12, which Pipe1 writes.
const DEPTH: u16 = 4;
const SLOTS: usize = 2 * DEPTH as usize;
const RING_LINES: u16 = 16 * SLOTS as u16;
const VRING: usize = (OUT_BASE - VRING_Y_LEN - VRING_UV_LEN) & !4095;
const VRING_Y_LEN: usize = Nv12Ring::y_len(WIDTH, DEPTH);
const VRING_UV_LEN: usize = Nv12Ring::uv_len(WIDTH, DEPTH);
const OUT_BUFS: [usize; 2] = [OUT_BASE, OUT_BASE + OUT_LEN];
const OUT_BASE: usize = RAM_END - 2 * OUT_LEN;
const OUT_LEN: usize = 256 * 1024;
const _: () = core::assert!(MB_INFO >= 0x3420_0000);
const _: () = core::assert!(RING_LINES.is_power_of_two() && RING_LINES <= 128);
// The bands of the ring are 16 lines of `W` bytes, and 8 of chroma.
const _: () = core::assert!(W % 16 == 0 && VRING_Y_LEN == SLOTS * 16 * W && VRING_UV_LEN == SLOTS * 8 * W);

/// The IMX335's black level, in 8 bits: 50 in 10 bits, its default, which `isp_task` checks.
const BLACK_LEVEL: u8 = 12;

/// An encoded frame in buffer `buf` of `OUT_BUFS`.
#[derive(Format)]
struct Frame {
    buf: usize,
    len: usize,
    number: u32,
    /// When the sensor started sending it.
    start: Instant,
}

/// The frame interval the UVC camera offers.
static INTERVALS: [u32; 1] = [UvcFrame::interval_for_fps(FPS)];
/// The frame size the UVC camera offers.
static FRAMES: [UvcFrame<'static>; 1] = [UvcFrame::new(WIDTH, HEIGHT, &INTERVALS).with_max_frame_size(OUT_LEN as u32)];
/// The format the UVC camera offers.
static FORMATS: [Format<'static>; 1] = [Format::new(UvcPixelFormat::H264, &FRAMES)];

/// Encoded frames for `udp_task` or `uvc_task`.
static TO_SEND: Channel<CriticalSectionRawMutex, Frame, 2> = Channel::new();
/// The output buffers `udp_task` or `uvc_task` is done with.
static FREE_OUT: Channel<CriticalSectionRawMutex, usize, 2> = Channel::new();
/// Pipe1 and the encoder, set up, from `isp_task` to `video_task`.
static VIDEO: Signal<CriticalSectionRawMutex, (Pipe1<'static, DCMIPP>, Encoder)> = Signal::new();
/// Pipe1 streams: the sensor may start.
static STREAMING: Signal<CriticalSectionRawMutex, ()> = Signal::new();
/// The statistics of the last frame, and its bad pixel count, for `isp_task`.
static STATS: Signal<CriticalSectionRawMutex, ([u32; 3], u16)> = Signal::new();
/// White balance gains from `isp_task`, for Pipe1.
static GAINS: Signal<CriticalSectionRawMutex, RgbGains> = Signal::new();
/// Somebody takes the encoded frames: the encoder runs.
static SUBSCRIBED: AtomicBool = AtomicBool::new(false);
/// `SUBSCRIBED` changed.
static SUBSCRIBED_CHANGED: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// UVC: each frame goes to `uvc_task` as soon as the encoder starts it, which sends it as the
/// encoder finishes its slices, see `PROGRESS`. Otherwise once it is done.
static SLICED: AtomicBool = AtomicBool::new(false);
/// How far the encoder is with the frame in each of `OUT_BUFS`, while `SLICED`: the bytes done,
/// whole slices, and `DONE` once it ended, or `FAILED`.
static PROGRESS: [AtomicUsize; 2] = [AtomicUsize::new(0), AtomicUsize::new(0)];
const DONE: usize = 1 << 30;
const FAILED: usize = 1 << 31;
/// `PROGRESS` changed.
static PROGRESS_CHANGED: Signal<CriticalSectionRawMutex, ()> = Signal::new();
/// Tell `uvc_task` how far the encoder is with the frame in buffer `buf`.
fn publish(buf: usize, progress: usize) {
    PROGRESS[buf].store(progress, Ordering::Release);
    PROGRESS_CHANGED.signal(());
}

/// Start or stop the encoder.
fn set_subscribed(on: bool) {
    SUBSCRIBED.store(on, Ordering::Release);
    SUBSCRIBED_CHANGED.signal(());
}

/// `len` bytes at `addr`, in one of the buffers above.
///
/// Safety: the buffer must be owned by the caller: taken from `FREE_OUT` or received in a
/// `Frame`, and not handed on yet, or used by nothing else.
unsafe fn buf(addr: usize, len: usize) -> &'static mut [u8] {
    unsafe { core::slice::from_raw_parts_mut(addr as *mut u8, len) }
}

// ===== Capture, overlay and encode =====

/// Encode the frames that Pipe1 streams, forever.
#[embassy_executor::task]
async fn video_task() -> ! {
    let (mut pipe1, mut enc) = VIDEO.wait().await;
    info!("encoder ready, H.264 level {}", enc.level());
    rate_control::report_hardware(enc.hardware_config());
    // Safety: the ring is outside every section in memory.x and used by nothing else. Pipe1
    // writes it, `encode` draws the overlay into it, and the encoder reads it.
    let (y, uv) = unsafe { (buf(VRING, VRING_Y_LEN), buf(VRING + VRING_Y_LEN, VRING_UV_LEN)) };
    let planes = [y.as_mut_ptr(), uv.as_mut_ptr()];
    let mut vring = Nv12Ring::new(y, uv, DEPTH);
    // Safety: the ring lives forever. The encoder reads only the bands `encode` pushed, and
    // `encode` touches only those that Pipe1 finished.
    unsafe { pipe1.start_streaming(planes, RING_LINES, 16) };
    STREAMING.signal(());

    let mut rc = RateControl::new(QP, FPS, OUT_LEN);
    let mut stats = Stats::default();
    let mut next = 1u32;
    loop {
        if !SUBSCRIBED.load(Ordering::Acquire) {
            // Nobody takes the frames: only keep the ISP steering, at the end of each frame.
            if let Either::First(pos) = select(pipe1.wait_position(next, u32::MAX), SUBSCRIBED_CHANGED.wait()).await {
                next = pos.frame + 1;
                steer(&mut pipe1, pos.frame);
            }
            continue;
        }
        let out = FREE_OUT.receive().await;
        // The start of the next frame, or of the one going on.
        let start = pipe1.wait_position(next, 0).await;
        let number = start.frame;
        next = number + 1;
        if start.events + 1 >= SLOTS as u32 {
            // Too late for this one: the encoder would start a ring behind.
            stats.late += 1;
            unwrap!(FREE_OUT.try_send(out));
            continue;
        }
        let t0 = Instant::now();
        let qp = rc.next_qp(FrameType::Idr);
        unwrap!(enc.set_qp(qp));
        unwrap!(enc.set_options(rate_control::options()));
        let sliced = SLICED.load(Ordering::Relaxed);
        unwrap!(enc.set_slice_rows(if sliced { rate_control::slice_rows() } else { 0 }));
        if sliced {
            // `uvc_task` sends it as the encoder goes.
            PROGRESS[out].store(0, Ordering::Relaxed);
            unwrap!(TO_SEND.try_send(Frame {
                buf: out,
                len: 0,
                number,
                start: t0,
            }));
        }
        // The box turns red while the USER button is pressed.
        let color = if button_events::pressed() {
            overlay::RED
        } else {
            overlay::BLUE
        };
        let overlay = Overlay::new(W, HEIGHT as usize, number, stats.fps).with_box_color(color);
        // Safety: taken from `FREE_OUT`.
        let dst = unsafe { buf(OUT_BUFS[out], OUT_LEN) };
        let result = encode(
            &mut pipe1,
            &mut enc,
            &mut vring,
            &overlay,
            dst,
            number,
            sliced.then_some(out),
        )
        .await;
        let t1 = Instant::now();
        steer(&mut pipe1, number);
        let us = (t1 - t0).as_micros() as u32;
        stats.frame(&result, qp, us);
        if let Ok(len) = result {
            rate_control::report_frame(enc.frame_stats(), len, us);
        }
        rc.done(
            FrameType::Idr,
            result.as_ref().ok().copied(),
            matches!(
                result,
                Err(Failed::Encoder(venc::Error::OutputFull | venc::Error::InputOverrun))
            ),
        );
        match result {
            Ok(len) if sliced => publish(out, DONE | len),
            Ok(len) => unwrap!(TO_SEND.try_send(Frame {
                buf: out,
                len,
                number,
                start: t0,
            })),
            Err(e) => {
                if stats.errors < 5 {
                    warn!("frame {}: {:?}", number, e);
                }
                if sliced {
                    // `uvc_task` has it, and drops it.
                    publish(out, FAILED);
                } else {
                    unwrap!(FREE_OUT.try_send(out));
                }
            }
        }
        stats.log();
    }
}

/// Hand the statistics of frame `number` to `isp_task`, if Pipe1 finished it, and apply the
/// white balance gains that `isp_task` sent.
fn steer(pipe1: &mut Pipe1<'static, DCMIPP>, number: u32) {
    let pos = pipe1.position();
    if pos.frame == number && pos.done {
        let bad_pixels = pipe1.bad_pixel_count();
        STATS.signal((pipe1.statistics(), bad_pixels));
    }
    if let Some(g) = GAINS.try_take() {
        pipe1.set_exposure(Some(g));
    }
}

/// Why a frame failed.
#[derive(Format)]
enum Failed {
    /// Pipe1 dropped pixels.
    Overrun,
    /// A next frame started before this one ended.
    Lost,
    Encoder(venc::Error),
}

/// Encode frame `number` from the ring as Pipe1 writes it, with `overlay` drawn in.
async fn encode(
    pipe1: &mut Pipe1<'static, DCMIPP>,
    enc: &mut Encoder,
    vring: &mut Nv12Ring<'_>,
    overlay: &Overlay,
    dst: &mut [u8],
    number: u32,
    stream_to: Option<usize>,
) -> Result<usize, Failed> {
    let mut frame = enc.begin_rows(vring, FrameType::Idr, dst).map_err(Failed::Encoder)?;
    let mut overrun = false;
    let mut published = 0;
    for row in 0..ROWS {
        let pos = pipe1.wait_position(number, row + 1).await;
        if pos.frame != number {
            return Err(Failed::Lost);
        }
        // The encoder ends the frame on what Pipe1 wrote: stopping it in the middle of a
        // frame could hang the bus.
        overrun |= pos.overrun;
        // Pipe1 wrote the band, and the encoder reads it only once it is pushed. Pipe1 is at
        // most a ring ahead, or `push_written` reports the overrun.
        let slot = row as usize % SLOTS;
        // Safety: the band of `row` in the ring, which nothing else touches now. The ring is
        // non-cacheable: the encoder reads what the CPU wrote.
        let (y, uv) = unsafe {
            (
                buf(VRING + slot * 16 * W, 16 * W),
                buf(VRING + VRING_Y_LEN + slot * 8 * W, 8 * W),
            )
        };
        overlay.draw(row as usize * 16, y, uv);
        cortex_m::asm::dsb();
        frame.push_written().map_err(Failed::Encoder)?;
        if let Some(out) = stream_to {
            let ready = frame.ready();
            if ready > published {
                published = ready;
                publish(out, ready);
            }
        }
    }
    if let Some(out) = stream_to {
        // The slices still in the encoder, as it finishes them.
        while !frame.is_done() {
            let ready = frame.wait_ready().await.map_err(Failed::Encoder)?;
            if ready > published && !frame.is_done() {
                published = ready;
                publish(out, ready);
            }
        }
    }
    let len = frame.finish().await.map_err(Failed::Encoder)?;
    if overrun { Err(Failed::Overrun) } else { Ok(len) }
}

/// Frame counts of the last second.
#[derive(Default)]
struct Stats {
    since: Option<Instant>,
    /// The frame rate of the second before.
    fps: u32,
    frames: u32,
    errors: u32,
    late: u32,
    bytes: usize,
    qp: u8,
    last_us: u32,
    max_us: u32,
}

impl Stats {
    fn frame(&mut self, result: &Result<usize, Failed>, qp: u8, us: u32) {
        match result {
            Ok(len) => {
                self.frames += 1;
                self.bytes += len;
            }
            Err(_) => self.errors += 1,
        }
        self.qp = qp;
        self.last_us = us;
        self.max_us = self.max_us.max(us);
    }

    fn log(&mut self) {
        let now = Instant::now();
        let since = *self.since.get_or_insert(now);
        if now - since >= Duration::from_secs(1) {
            rate_control::report_kbps((self.bytes * 8 / 1000) as u32);
            info!(
                "video: {} fps, {} bad, {} late, {} kbit/s, QP {}; frame {} us, max {} us",
                self.frames,
                self.errors,
                self.late,
                self.bytes * 8 / 1000,
                self.qp,
                self.last_us,
                self.max_us
            );
            *self = Self {
                since: Some(now),
                fps: self.frames,
                ..Default::default()
            };
        }
    }
}

// ===== Sensor and ISP =====

/// Set up the sensor, Pipe1 and the encoder, then steer the exposure and the white balance.
#[embassy_executor::task]
async fn isp_task(p: SensorPeripherals, enc: Encoder) -> ! {
    let mut i2c_cfg = embassy_stm32::i2c::Config::default();
    i2c_cfg.frequency = Hertz::khz(400);
    let i2c = I2c::new_blocking(p.i2c, p.scl, p.sda, i2c_cfg);
    let pwr_en = Output::new(p.pwr_en, Level::Low, Speed::Low);
    let nrst = Output::new(p.nrst, Level::Low, Speed::Low);
    let mut cam = Imx335::new(i2c, pwr_en, nrst);
    unwrap!(cam.power_on().await);
    unwrap!(cam.init().await);
    let black = unwrap!(cam.black_level());
    info!("imx335: ready, black level {} of 1023", black);

    let limits = Limits {
        min_lines: imx335::MIN_EXPOSURE_LINES,
        max_lines: imx335::MAX_EXPOSURE_LINES,
        // The analog gain: the sensor adds digital gain above 30 dB.
        max_gain_db_x10: 300,
        gain_step_db_x10: 3,
    };
    let tuning = Tuning {
        black_level: BLACK_LEVEL,
        target: 46.0,
        ccm: None,
        demosaic: DemosaicFilters {
            edge: 6,
            line_h: 4,
            line_v: 4,
            peak: 2,
        },
        bad_pixels: Some(0),
    };
    let start = Exposure {
        lines: 2000,
        gain_db_x10: 0,
    };
    unwrap!(cam.set_exposure(start.lines, start.gain_db_x10));
    let mut isp = Isp::new(tuning, limits, start);

    let mut csi = Csi::new(p.csi, Irqs, csi::Config::new(LaneCount::Two, CSI_RATE_MBPS));
    let dcmipp = Dcmipp::new(p.dcmipp, Irqs);
    let (_pipe0, mut pipe1, _pipe2) = dcmipp.split();
    let mut cfg = Pipe1Config::new(InputSource::Csi, PixelFormat::Yuv420SemiPlanar, WIDTH);
    // NV12: U before V.
    cfg.swap_rb = true;
    cfg.demosaic = Some(BayerPattern::Rggb);
    cfg.crop = Some(CropConfig {
        origin: (0, (SENSOR_H - CROP_H) / 2),
        size: (SENSOR_W, CROP_H),
    });
    cfg.downsize = Some(DownsizeConfig {
        input: (SENSOR_W, CROP_H),
        output: (WIDTH, HEIGHT),
    });
    pipe1.configure(&cfg);
    isp.configure(&mut pipe1);
    VIDEO.signal((pipe1, enc));

    STREAMING.wait().await;
    csi.start();
    unwrap!(cam.start_streaming().await);
    info!("imx335: streaming");

    let pixels = SENSOR_W as u32 * SENSOR_H as u32;
    let mut last_log = Instant::now();
    loop {
        let (stats, bad_pixels) = STATS.wait().await;
        let update = isp.update(stats, pixels);
        if let Some(g) = update.gains {
            GAINS.signal(g);
        }
        if let Some(e) = update.exposure {
            if let Err(e) = cam.set_exposure(e.lines, e.gain_db_x10) {
                warn!("imx335: {:?}", e);
            }
        }
        if last_log.elapsed() >= Duration::from_secs(1) {
            last_log = Instant::now();
            let [r, g, b] = isp.means();
            let (e, wb) = (isp.exposure(), isp.gains());
            info!(
                "isp: exposure {} lines, gain {} dB/10; means R {} G {} B {}; wb R {} B {}; bad pixels {}",
                e.lines,
                e.gain_db_x10,
                r as u32,
                g as u32,
                b as u32,
                (wb.r * 100.0) as u32,
                (wb.b * 100.0) as u32,
                bad_pixels
            );
        }
    }
}

/// What `isp_task` needs of the peripherals.
struct SensorPeripherals {
    i2c: embassy_stm32::Peri<'static, peripherals::I2C1>,
    scl: embassy_stm32::Peri<'static, peripherals::PH9>,
    sda: embassy_stm32::Peri<'static, peripherals::PC1>,
    pwr_en: embassy_stm32::Peri<'static, peripherals::PC8>,
    nrst: embassy_stm32::Peri<'static, peripherals::PD2>,
    csi: embassy_stm32::Peri<'static, peripherals::CSI>,
    dcmipp: embassy_stm32::Peri<'static, DCMIPP>,
}

// ===== USB and network =====

static EXECUTOR: InterruptExecutor = InterruptExecutor::new();

#[interrupt]
unsafe fn SPI5() {
    unsafe { EXECUTOR.on_interrupt() }
}

#[embassy_executor::task]
async fn usb_task(mut device: UsbDevice<'static, UsbDriver>) -> ! {
    device.run().await
}

#[embassy_executor::task]
async fn usb_ncm_task(class: Runner<'static, UsbDriver>) -> ! {
    class.run().await
}

/// Keep the stack running.
#[embassy_executor::task]
async fn net_task(mut runner: embassy_net::Runner<'static>) -> ! {
    runner.run().await
}

/// Send the encoded frames, then give their buffers back.
#[embassy_executor::task]
async fn udp_task(stack: Stack<'static>) -> ! {
    let mut socket = unwrap!(UdpSocket::new(stack));
    unwrap!(socket.bind(UDP_PORT, ListenSocketAddr::UNSPECIFIED));
    let peer = SocketAddr::new(PEER_IP.into(), UDP_PORT);
    let mut datagram = [0u8; 12 + CHUNK];
    loop {
        let frame = TO_SEND.receive().await;
        // Safety: received in a `Frame`.
        let data = unsafe { buf(OUT_BUFS[frame.buf], frame.len) };
        for (i, chunk) in data.chunks(CHUNK).enumerate() {
            datagram[0..4].copy_from_slice(&frame.number.to_le_bytes());
            datagram[4..8].copy_from_slice(&((i * CHUNK) as u32).to_le_bytes());
            datagram[8..12].copy_from_slice(&(frame.len as u32).to_le_bytes());
            datagram[12..12 + chunk.len()].copy_from_slice(chunk);
            if let Err(e) = socket.send_slice(&datagram[..12 + chunk.len()], peer).await {
                warn!("send failed: {:?}", e);
                break;
            }
        }
        unwrap!(FREE_OUT.try_send(frame.buf));
    }
}

/// Play the test tone while the host records from the microphone.
#[embassy_executor::task]
async fn uac_task(audio: AudioSource<'static, UsbDriver>) -> ! {
    let AudioSource {
        mut stream,
        control_monitor,
    } = audio;
    test_tone::play(&mut stream, &control_monitor, button_events::pressed).await
}

/// Queue the changes of the USER button, timestamped in the clock of the UVC camera.
#[embassy_executor::task]
async fn button_task(button: ExtiInput<'static, Async>) -> ! {
    button_events::watch(button, uvc_clock).await
}

/// Send the changes of the USER button while the host listens.
#[embassy_executor::task]
async fn button_events_task(endpoint: <UsbDriver as embassy_usb::driver::Driver<'static>>::EndpointIn) -> ! {
    button_events::send(endpoint, uvc_clock).await
}

/// The clock of the UVC timestamps: embassy-time ticks, wrapping at 32 bits.
fn uvc_clock() -> u32 {
    Instant::now().as_ticks() as u32
}

/// Run the encoder while the host streams, and send its frames, then give their buffers back.
#[embassy_executor::task]
async fn uvc_task(mut camera: Camera<'static, UsbDriver>) -> ! {
    loop {
        // A frame the encoder finished after the host stopped goes back unsent.
        if let Either::Second(frame) = select(camera.wait_streaming(), TO_SEND.receive()).await {
            release(frame.buf).await;
            continue;
        }
        rate_control::sync(&camera);
        info!("UVC: streaming");
        set_subscribed(true);
        loop {
            let frame = TO_SEND.receive().await;
            rate_control::sync(&camera);
            // `wait_streaming` returns at once while the host streams.
            let mut sent = embassy_futures::poll_once(camera.wait_streaming()).is_ready();
            if sent {
                sent = send_frame(&mut camera, &frame).await.is_ok();
            }
            release(frame.buf).await;
            if !sent {
                break;
            }
        }
        set_subscribed(false);
        info!("UVC: stopped");
    }
}

/// Send `frame` as the encoder finishes its slices, see `PROGRESS`.
async fn send_frame(camera: &mut Camera<'static, UsbDriver>, frame: &Frame) -> Result<(), EndpointError> {
    // Presented at the time it was captured, in the clock of the SCRs.
    let ts = PayloadTimestamp {
        pts: frame.start.as_ticks() as u32,
        scr_stc: None,
    };
    let mut writer = camera.start_frame_with_timestamp(ts);
    let mut sent = 0;
    loop {
        let progress = PROGRESS[frame.buf].load(Ordering::Acquire);
        let ready = progress & !(DONE | FAILED);
        if ready > sent {
            // Safety: received in a `Frame`; the encoder is done with these bytes.
            let data = unsafe { buf(OUT_BUFS[frame.buf] + sent, ready - sent) };
            writer.write(data).await?;
            sent = ready;
        } else if progress & FAILED != 0 {
            // The host drops what it got of it.
            return writer.abort().await;
        } else if progress & DONE != 0 {
            return writer.finish().await;
        } else {
            PROGRESS_CHANGED.wait().await;
        }
    }
}

/// Give buffer `buf` back to the encoder, once it is done with it.
async fn release(buf: usize) {
    while PROGRESS[buf].load(Ordering::Acquire) & (DONE | FAILED) == 0 {
        PROGRESS_CHANGED.wait().await;
    }
    unwrap!(FREE_OUT.try_send(buf));
}

/// Bring up USB, as a camera or a network adapter, and hand the sensor and the encoder to
/// `isp_task`.
#[embassy_executor::task]
async fn main_task(spawner: Spawner, p: Peripherals) {
    // Safety: this region is outside every section in memory.x and used by nothing else.
    let mb_info = unsafe { buf(MB_INFO, MB_INFO_LEN) };
    let cfg = H264Config {
        width: WIDTH,
        height: HEIGHT,
        fps_num: FPS,
        fps_den: 1,
        qp: QP,
        intra_qp_delta: 0,
        entropy: ENTROPY,
    };
    let enc = unwrap!(Venc::new_h264_intra(p.VENC, Irqs, cfg, mb_info));
    let sensor = SensorPeripherals {
        i2c: p.I2C1,
        scl: p.PH9,
        sda: p.PC1,
        pwr_en: p.PC8,
        nrst: p.PD2,
        csi: p.CSI,
        dcmipp: p.DCMIPP,
    };
    spawner.spawn(unwrap!(isp_task(sensor, enc)));

    // The USER button connects PC13 to 3.3 V while it is pressed.
    let button = ExtiInput::new_async(p.PC13, p.EXTI13, Pull::Down, Irqs);
    Timer::after_millis(1).await;
    let ncm = button.is_high();
    info!("USB: {}", if ncm { "CDC-NCM" } else { "UVC" });

    // The OTG core's DMA moves the data, to and from these buffers: a packet for each
    // endpoint, and the rest in equal shares for the bulk ones.
    #[repr(align(32))]
    struct DmaBuffer([u8; 6 * 1024]);
    static DMA_BUFFER: ConstStaticCell<DmaBuffer> = ConstStaticCell::new(DmaBuffer([0; 6 * 1024]));
    let mut usb_config = embassy_stm32::usb::Config::default();
    // The board may be powered from the ST-LINK, not from this port: leave VBUS detection off.
    usb_config.vbus_detection = false;
    let driver =
        Driver::new_hs_dedicated_pins(p.USB1_OTG_HS, Irqs, &mut [], usb_config).with_dma(&mut DMA_BUFFER.take().0);

    let mut config = embassy_usb::Config::new(0xc0de, 0xcafe);
    config.manufacturer = Some("Embassy");
    config.product = Some(if ncm { "Camera H.264 network" } else { "Camera H.264" });
    config.serial_number = Some("12345678");
    config.max_power = 100;
    config.max_packet_size_0 = 64;

    static CONFIG_DESC: StaticCell<[u8; 1024]> = StaticCell::new();
    static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 128]> = StaticCell::new();
    let mut builder = Builder::new(
        driver,
        config,
        &mut CONFIG_DESC.init([0; 1024])[..],
        &mut BOS_DESC.init([0; 256])[..],
        &mut [], // no msos descriptors
        &mut CONTROL_BUF.init([0; 128])[..],
    );

    if !ncm {
        static UVC_STATE: StaticCell<UvcState<'static>> = StaticCell::new();
        // Timestamped in embassy-time ticks, for the host to map them to its own clock.
        let config = UvcConfig::new(&FORMATS, UsbDeviceSpeed::High)
            .with_packets_per_microframe(3)
            .with_clock(TICK_HZ as u32, uvc_clock)
            .with_extension_unit(rate_control::extension_unit());
        let camera = Camera::new(&mut builder, UVC_STATE.init(UvcState::new()), config);
        static UAC_STATE: StaticCell<UacState<'static>> = StaticCell::new();
        let audio = test_tone::new(&mut builder, UAC_STATE.init(UacState::new()));
        static EVENTS_STATE: StaticCell<button_events::State> = StaticCell::new();
        let events = button_events::new(
            &mut builder,
            EVENTS_STATE.init(button_events::State::new()),
            TICK_HZ as u32,
        );
        // The frames go out as they are encoded.
        SLICED.store(true, Ordering::Relaxed);
        spawner.spawn(unwrap!(usb_task(builder.build())));
        spawner.spawn(unwrap!(uvc_task(camera)));
        spawner.spawn(unwrap!(button_task(button)));
        spawner.spawn(unwrap!(button_events_task(events)));
        spawner.spawn(unwrap!(uac_task(audio)));
        return;
    }

    // Locally administered addresses. The board's, and the one the PC's side of the link takes.
    let our_mac_addr = [0x02, 0x00, 0x00, 0x00, 0x00, 0x02];
    let host_mac_addr = [0x02, 0x00, 0x00, 0x00, 0x00, 0x01];

    // NTBs of 16 KB, which carry up to 32 Ethernet frames per USB transfer.
    static STATE: StaticCell<State<'static, { 2 * 16384 + 32 }>> = StaticCell::new();
    let class = CdcNcmClass::new(&mut builder, STATE.init(State::new()), CdcNcmConfig::new(host_mac_addr));
    let usb = builder.build();
    spawner.spawn(unwrap!(usb_task(usb)));

    static NET_STATE: StaticCell<NetState<4, 4>> = StaticCell::new();
    let (runner, device) = class.into_embassy_net_device::<4, 4>(NET_STATE.init(NetState::new()), our_mac_addr, MTU);
    spawner.spawn(unwrap!(usb_ncm_task(runner)));

    static STACK: StaticCell<StackStorage> = StaticCell::new();
    static POOL: ConstStaticCell<StaticPool> = ConstStaticCell::new(StaticPool::new());
    // Fixed seed: this example needs no entropy.
    let (stack, runner) = Stack::new(STACK.init(StackStorage::new()), POOL.take(), 0x0123_4567_89ab_cdef);
    static DEVICE: StaticCell<Device<'static>> = StaticCell::new();
    let iface = unwrap!(stack.add_iface_borrowed(DEVICE.init(device)));
    unwrap!(iface.add_ip_addr(IpCidr::V4(Ipv4Cidr::new(LOCAL_IP, 24))));
    unwrap!(iface.set_dhcpv4_server(Some(DhcpServerConfig::new(PEER_IP, PEER_IP))));
    spawner.spawn(unwrap!(net_task(runner)));
    iface.wait_link_up().await;
    info!("USB link up, {} -> {}:{}", LOCAL_IP, PEER_IP, UDP_PORT);
    spawner.spawn(unwrap!(udp_task(stack)));
    set_subscribed(true);
}

// ===== Setup =====

/// Make the `(base, len)` regions Normal non-cacheable, with MPU regions 0.., and enable the
/// MPU with the default map for the rest. Bases and lengths must be multiples of 32 bytes.
fn configure_noncacheable(mpu: &mut MPU, regions: &[(usize, usize)]) {
    const MAIR_NORMAL_NC: u32 = 0x44;
    unsafe {
        mpu.ctrl.write(0);
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
        // Attribute 0: Normal, non-cacheable.
        let mair0 = mpu.mair[0].read();
        mpu.mair[0].write((mair0 & !0xFF) | MAIR_NORMAL_NC);
        for (i, &(base, len)) in regions.iter().enumerate() {
            let (base, limit) = (base as u32, (base + len - 1) as u32);
            mpu.rnr.write(i as u32);
            // BASE | SH = non-shareable | AP = read/write at any privilege | XN.
            mpu.rbar.write((base & !0x1F) | (0b01 << 1) | 1);
            // LIMIT | AttrIndx = 0 | EN.
            mpu.rlar.write((limit & !0x1F) | 1);
        }
        // PRIVDEFENA | ENABLE.
        mpu.ctrl.write((1 << 2) | 1);
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
    }
}

/// Let every access through `risaf`: region 0 secure for CIDs 0..3, region 1 non-secure for
/// all.
fn open_risaf(risaf: pac::risaf::Risaf) {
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
}

#[entry]
fn main() -> ! {
    // the N6 bootloader boots the app with interrupts disabled
    unsafe { cortex_m::interrupt::enable() }

    let mut cp = unwrap!(cortex_m::Peripherals::take());

    // The encoder's input ring, non-cacheable: Pipe1 writes it, the CPU draws into it, the
    // encoder reads it. Set up before the D-cache is on, so that it holds none of its lines.
    configure_noncacheable(&mut cp.MPU, &[(VRING, VRING_Y_LEN + VRING_UV_LEN)]);

    // The caches are off after the boot ROM. The drivers keep the D-cache coherent with what
    // the DMAs write.
    cp.SCB.enable_icache();
    cp.SCB.enable_dcache(&mut cp.CPUID);

    let mut config = Config::default();
    {
        // The DK supplies VCORE from an external SMPS (UM3300 Table 6).
        config.rcc.supply_config = SupplyConfig::External;
        // HS PHY reference clock: 24 MHz from the 48 MHz HSE crystal, halved, straight from
        // the oscillator, as in `usb_ethernet.rs`.
        config.rcc.hse = Some(Hse {
            freq: Hertz(48_000_000),
            mode: HseMode::Oscillator,
        });
        config.rcc.hse_div2_osc = Hsediv2sel::Div2;
        config.rcc.mux.otgphy1sel = Otgphysel::HseDiv2Osc;
        // CPU at 800 MHz, AXI at 400 MHz: PLL1 = HSI 64 MHz / 4 * 50.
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
        // DCMIPP at 266 MHz.
        config.rcc.ic17 = Some(IcConfig {
            source: Icsel::Pll1,
            divider: Icint::Div3,
        });
        config.rcc.mux.dcmippsel = Dcmippsel::Ic17;
        // The CSI D-PHY's configuration clock.
        config.rcc.ic18 = Some(IcConfig {
            source: Icsel::Pll1,
            divider: Icint::Div60,
        });
    }
    let p = embassy_stm32::init(config);

    // The DMAs of the DCMIPP and the VENC reach the SRAM secure, with CID 1. Open RISAF6, in
    // front of AXISRAM3..6, to them.
    RifMaster::Dcmipp.set_attributes(&RifMasterAttributes::new(1, true, true));
    RifPeripheral::Dcmipp.set_attributes(&RifPeripheralAttributes::new(true, true));
    open_risaf(pac::RISAF6);

    // These RAMs are off after reset.
    pac::RCC.memenr().modify(|w| {
        w.set_axisram3en(true);
        w.set_axisram4en(true);
        w.set_axisram5en(true);
        w.set_axisram6en(true);
    });
    // And shut down, unless the boot ROM powered them: the buffers are at the end of
    // AXISRAM6.
    pac::RCC.ahb2ensr().write(|w| w.set_ramcfgens(true));
    for n in 2..6 {
        pac::RAMCFG.axisramcr(n).modify(|w| w.set_sramsd(false));
    }

    for b in 0..2 {
        unwrap!(FREE_OUT.try_send(b));
    }

    // The capture, the overlay and the encode preempt USB, the network and the sensor control.
    interrupt::SPI5.set_priority(Priority::P6);
    let spawner = EXECUTOR.start(interrupt::SPI5);
    spawner.spawn(unwrap!(video_task()));

    static THREAD: StaticCell<Executor> = StaticCell::new();
    THREAD
        .init(Executor::new())
        .run(|spawner| spawner.spawn(unwrap!(main_task(spawner, p))))
}
