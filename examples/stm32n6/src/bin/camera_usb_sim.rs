#![no_std]
#![no_main]

//! `camera_h264_usb.rs` without a camera, on the NUCLEO-N657X0-Q: a simulated camera →
//! overlay → H.264 encoder (VENC) → USB, as a UVC camera or as USB Ethernet.
//!
//! The SysTick exception stands in for the camera and Pipe1 of the DCMIPP: at 30 fps, it writes
//! each frame into the encoder's ring of 128 lines a band of 16 lines at a time, over a 20 ms
//! readout, without waiting for the encoder, as Pipe1 does, and counts the bands as Pipe1's line
//! events. The picture is a luma ramp that scrolls, Y = x + 2y + 4 * frame, over colour bands,
//! four across and four down; it stops while the host sets control 33 of `rate_control.rs` to
//! 0. As in `camera_h264_usb.rs`, the CPU draws the overlay of
//! `overlay.rs` into each band once it is written, and the encoder reads the band once it is
//! pushed (`RowFrame::push_written`). The writes of the SysTick take about 17 % of the CPU,
//! which the DCMIPP does by DMA on the camera board. The rest takes about 3 % streaming over
//! UVC, and 5 % over CDC-NCM.
//!
//! The H.264 stream goes out on USB1_OTG_HS, the USB Type-C connector CN8, in one of two ways,
//! which the USER button B1 picks at reset:
//!
//! - Held: a CDC-NCM network adapter. The board is `192.168.7.2`, and its DHCP server leases the
//!   PC `192.168.7.1`, its only address. The board sends the H.264 Annex B byte stream, an IDR
//!   frame first, to the one client connected to TCP port 5000, and takes commands on port 5001,
//!   a line each: `get` and `set` the controls of `rate_control.rs` by their selector, `sizes`
//!   and `size WxH` for the frame size, `button` for the USER button (see `tcp_control_task`).
//!   It answers multicast DNS for `n6-camera.local`, and makes the
//!   stream known as the DNS-SD service `Camera H.264._n6-camera._tcp.local`, with the port of
//!   the commands in its TXT record, `control=5001` (see `mdns_task`). Watch it with:
//!
//!   ```text
//!   ffplay -fflags nobuffer -flags low_delay -framedrop -probesize 32 -analyzeduration 0 \
//!       -f h264 tcp://n6-camera.local:5000
//!   ```
//!
//!   and set it with, e.g., `echo "set 1 8000" | nc -q 1 n6-camera.local 5001`.
//!
//!   TCP port 5002 has the video together with the test tone of `test_tone.rs`, uncompressed, as
//!   a live fragmented MP4 (see `fmp4.rs`). It starts anew for each client. Watch and listen to
//!   it, or record it, with:
//!
//!   ```text
//!   ffplay -fflags nobuffer -flags low_delay -probesize 100000 -analyzeduration 0 -volume 20 \
//!       tcp://n6-camera.local:5002
//!   nc n6-camera.local 5002 > camera.mp4
//!   ```
//!
//!   Without `-sync ext`, which breaks the playback of this one. The MP4 ends when the frame size
//!   changes: connect again for the new one.
//!
//!   One client at a time gets a stream, on either port: the next waits until it is gone.
//!
//!   Next to the network adapter, the board is an MTP device, like a phone: file managers show its
//!   1.1 MB of storage in RAM, and copy files to it and from it (see `mtp.rs`). The command
//!   `record` puts an MP4 file of the video and the tone there. The storage holds about 3 s at
//!   640x360 with P frames, but less than half a second at 1920x1080: the recording ends once it
//!   is full, and a new one needs room.
//!
//!   ```text
//!   printf 'size 640x360\nrecord 2\n' | nc -q 1 n6-camera.local 5001
//!   mtp-files                                # or a file manager, reloaded: clip-1.mp4
//!   ```
//!
//! - Released, the default: a USB Video Class camera, which streams H.264 at 30 fps over an
//!   isochronous endpoint, up to two packets of 1024 bytes per microframe, or as many as
//!   `UVC_PACKETS` says, 1 to 3, in the environment of the build. There is no MTP
//!   here, for which the USB core's FIFO has no room left. It offers 1920x1080, the default,
//!   1440x1080, 1280x720, 800x600, 640x360 and 320x240 (see `SIZES`): IDR frames only, or for
//!   the sizes whose reference frames fit into the memory, 640x360 and 320x240, an IDR frame a
//!   second and P frames. Watch it with:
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
//! The encoder only runs while somebody takes its frames: while the host streams from the UVC
//! camera, or while a client is connected to TCP port 5000 or 5002.
//!
//! It only fits into the memory with link-time optimization, and the trace logging of the default
//! `.cargo/config.toml` stalls the CPU on the debug probe, so run it with:
//!
//! ```text
//! DEFMT_LOG=info cargo run --profile release-lto --features camera-usb-sim --bin camera_usb_sim
//! ```

#[path = "../button_events.rs"]
mod button_events;
#[path = "../fmp4.rs"]
mod fmp4;
#[path = "../mtp.rs"]
#[allow(dead_code)]
mod mtp;
#[path = "../overlay.rs"]
mod overlay;
#[path = "../rate_control.rs"]
mod rate_control;
#[path = "../test_tone.rs"]
mod test_tone;

use core::convert::Infallible;
use core::net::{Ipv4Addr as CoreIpv4Addr, Ipv6Addr};
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering};

use cortex_m::peripheral::MPU;
use cortex_m::peripheral::syst::SystClkSource;
use cortex_m_rt::{entry, exception};
use defmt::*;
use defmt_rtt as _;
use edge_mdns::buf::VecBufAccess;
use edge_mdns::domain::base::Ttl;
use edge_mdns::host::{Host, Service, ServiceAnswers};
use edge_mdns::{HostAnswersMdnsHandler, io as mdns_io};
use edge_nal::UdpSplit;
use embassy_executor::{Executor, InterruptExecutor, Spawner};
use embassy_futures::select::{Either, select};
use embassy_net::iface::dhcpv4_server::DhcpServerConfig;
use embassy_net::tcp::{TcpListener, TcpSocket};
use embassy_net::wire::{IpCidr, Ipv4Addr, Ipv4Cidr};
use embassy_net::{Stack, StackStorage, StaticPool};
use embassy_stm32::exti::{self, ExtiInput};
use embassy_stm32::gpio::Pull;
use embassy_stm32::interrupt::{InterruptExt, Priority};
use embassy_stm32::mode::Async;
use embassy_stm32::rcc::mux::Otgphysel;
use embassy_stm32::rcc::{
    CpuClk, Hse, HseMode, Hsediv2sel, IcConfig, Icint, Icsel, Pll, Plldivm, Pllpdiv, Pllsel, SupplyConfig, SysClk,
};
use embassy_stm32::time::Hertz;
use embassy_stm32::usb::Driver;
use embassy_stm32::venc::{Entropy, FrameType, H264Config, H264Mode, Nv12Ring, Venc};
use embassy_stm32::{Config, Peripherals, bind_interrupts, interrupt, pac, peripherals, usb, venc};
use embassy_sync::blocking_mutex::raw::{CriticalSectionRawMutex, NoopRawMutex};
use embassy_sync::channel::Channel;
use embassy_sync::mutex::Mutex;
use embassy_sync::signal::Signal;
use embassy_sync::waitqueue::AtomicWaker;
use embassy_time::{Duration, Instant, TICK_HZ, Timer};
use embassy_usb::class::cdc_ncm::device::embassy_net::{Device, Runner, State as NetState};
use embassy_usb::class::cdc_ncm::device::{CdcNcmClass, Config as CdcNcmConfig, State};
use embassy_usb::class::mtp::{Config as MtpConfig, MtpClass, State as MtpState, format};
use embassy_usb::class::uac::device::source::{AudioSource, State as UacState};
use embassy_usb::class::uvc::device::{
    Camera, Config as UvcConfig, Format, Frame as UvcFrame, PayloadTimestamp, PixelFormat as UvcPixelFormat,
    State as UvcState,
};
use embassy_usb::driver::EndpointError;
use embassy_usb::{Builder, UsbDevice, UsbDeviceSpeed};
use embedded_io_async::Write;
use panic_probe as _;
use static_cell::{ConstStaticCell, StaticCell};

use crate::mtp::{Recording, Responder, SharedStore, Store};
use crate::overlay::Overlay;
use crate::rate_control::RateControl;

bind_interrupts!(struct Irqs {
    USB1_OTG_HS => usb::InterruptHandler<peripherals::USB1_OTG_HS>;
    EXTI13 => exti::InterruptHandler<peripherals::EXTI13>;
    VENC => venc::InterruptHandler<peripherals::VENC>;
});

type UsbDriver = Driver<'static, peripherals::USB1_OTG_HS>;
type Encoder = Venc<'static, peripherals::VENC, H264Mode<'static>>;

const MTU: usize = 1514;
const LOCAL_IP: Ipv4Addr = Ipv4Addr::new(192, 168, 7, 2);
/// The PC's address: the DHCP server's only one.
const PEER_IP: Ipv4Addr = Ipv4Addr::new(192, 168, 7, 1);
/// The TCP port of the H.264 stream, that of the controls, and that of the MP4 stream.
const VIDEO_PORT: u16 = 5000;
const CONTROL_PORT: u16 = 5001;
const MP4_PORT: u16 = 5002;
/// The name the board answers to in multicast DNS, `n6-camera.local`, and the DNS-SD service
/// of its stream, `Camera H.264._n6-camera._tcp.local`.
const MDNS_HOSTNAME: &str = "n6-camera";
const MDNS_SERVICE: &str = "_n6-camera";
/// The board's IPv6 link-local address, which the stack derives from its MAC address.
const LINK_LOCAL_IP: Ipv6Addr = Ipv6Addr::new(0xfe80, 0, 0, 0, 0, 0xff, 0xfe00, 2);
/// The send buffer of the stream: the window the PC may leave unacknowledged.
const VIDEO_TX_LEN: usize = 32 * 1024;

/// The largest frame, which the buffers are for: the first of `SIZES`.
const WIDTH: u16 = 1920;
const HEIGHT: u16 = 1080;
const W: usize = WIDTH as usize;
/// The frame sizes the UVC camera offers, the largest first: the default. Those whose reference
/// frames fit into `REF_LEN` bytes are IDR and P frames, an IDR frame a second; the larger ones
/// IDR frames only.
const SIZES: [(u16, u16); 6] = [
    (WIDTH, HEIGHT),
    (1440, 1080),
    (1280, 720),
    (800, 600),
    (640, 360),
    (320, 240),
];
const FPS: u32 = 30;
/// Packets of 1024 bytes per microframe of the UVC camera's isochronous endpoint, 1 to 3: the
/// environment variable `UVC_PACKETS` at build time, or 2. More packets deliver a frame sooner.
/// With 3, a Samsung SM-X200 tablet suspended and reset the bus every few minutes.
const UVC_PACKETS: u8 = match option_env!("UVC_PACKETS") {
    None => 2,
    Some(packets) => match packets.as_bytes() {
        b"1" => 1,
        b"2" => 2,
        b"3" => 3,
        _ => core::panic!("UVC_PACKETS must be 1, 2 or 3"),
    },
};
/// Macroblock rows of the largest frame.
const ROWS: u32 = HEIGHT.div_ceil(16) as u32;

/// A stream started: the next frame an IDR frame, for its decoder to start from.
static IDR_REQUEST: AtomicBool = AtomicBool::new(false);
/// The frame size the host picked, `width << 16 | height`, for `video_task`.
static SIZE: AtomicU32 = AtomicU32::new(pack(WIDTH, HEIGHT));

const fn pack(width: u16, height: u16) -> u32 {
    (width as u32) << 16 | height as u32
}

const fn unpack(size: u32) -> (u16, u16) {
    ((size >> 16) as u16, size as u16)
}

/// Macroblock rows of a frame `height` lines high.
const fn rows(height: u16) -> u32 {
    height.div_ceil(16) as u32
}

/// The entropy coding at the start, which the host may change: also that of the larger buffers.
const ENTROPY: Entropy = Entropy::Cabac;
const QP: u8 = 30;

/// The files for MTP: AXISRAM1, and the lower half of AXISRAM2, which `memory.x` leaves free. The
/// first `MTP_TRANSFER_LEN` bytes are the buffer for the transfers.
const MTP_BASE: usize = 0x3406_4000;
const MTP_LEN: usize = 0x3418_0000 - MTP_BASE;
const MTP_TRANSFER_LEN: usize = 16 * 1024;

// Memory for the video, all in AXISRAM3..6 behind RISAF6, which the VENC reaches.
/// The end of AXISRAM6: the buffers are at the end of it, down from there.
const RAM_END: usize = 0x343C_0000;
/// The encoder's buffer: its reference frames, or only the macroblock info, below the ring.
const REF_BASE: usize = 0x3420_0000;
const REF_LEN: usize = VRING - REF_BASE;
/// The encoder's input ring: 8 macroblock rows, 128 lines, NV12, which the simulated camera
/// writes.
const DEPTH: u16 = 4;
const SLOTS: usize = 2 * DEPTH as usize;
const VRING: usize = (OUT_BASE - VRING_Y_LEN - VRING_UV_LEN) & !4095;
const VRING_Y_LEN: usize = Nv12Ring::y_len(WIDTH, DEPTH);
const VRING_UV_LEN: usize = Nv12Ring::uv_len(WIDTH, DEPTH);
const OUT_BUFS: [usize; 2] = [OUT_BASE, OUT_BASE + OUT_LEN];
const OUT_BASE: usize = RAM_END - 2 * OUT_LEN;
const OUT_LEN: usize = 256 * 1024;
const _: () = core::assert!(H264Mode::intra_buffer_len(WIDTH, HEIGHT, ENTROPY) <= REF_LEN);
// The bands of the ring are 16 lines of `W` bytes, and 8 of chroma.
const _: () = core::assert!(W % 16 == 0 && VRING_Y_LEN == SLOTS * 16 * W && VRING_UV_LEN == SLOTS * 8 * W);

/// An encoded frame in buffer `buf` of `OUT_BUFS`.
#[derive(Format)]
struct Frame {
    buf: usize,
    len: usize,
    number: u32,
    /// When the sensor started sending it.
    start: Instant,
    /// Its width and height.
    size: (u16, u16),
}

/// The frame interval the UVC camera offers.
static INTERVALS: [u32; 1] = [UvcFrame::interval_for_fps(FPS)];
/// The frame sizes the UVC camera offers: `SIZES`.
static FRAMES: [UvcFrame<'static>; SIZES.len()] = {
    let mut frames = [UvcFrame::new(WIDTH, HEIGHT, &INTERVALS); SIZES.len()];
    let mut i = 0;
    while i < SIZES.len() {
        frames[i] = UvcFrame::new(SIZES[i].0, SIZES[i].1, &INTERVALS).with_max_frame_size(OUT_LEN as u32);
        i += 1;
    }
    frames
};
/// The format the UVC camera offers.
static FORMATS: [Format<'static>; 1] = [Format::new(UvcPixelFormat::H264, &FRAMES)];

/// Encoded frames for `tcp_video_task` or `uvc_task`.
static TO_SEND: Channel<CriticalSectionRawMutex, Frame, 2> = Channel::new();
/// The output buffers `tcp_video_task` or `uvc_task` is done with.
static FREE_OUT: Channel<CriticalSectionRawMutex, usize, 2> = Channel::new();
/// The encoder, set up, from `main_task` to `video_task`.
static VIDEO: Signal<CriticalSectionRawMutex, Encoder> = Signal::new();
/// Somebody takes the encoded frames: the encoder runs.
static SUBSCRIBED: AtomicBool = AtomicBool::new(false);
/// `SUBSCRIBED` changed.
static SUBSCRIBED_CHANGED: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// UVC: each frame goes to `uvc_task` as soon as the encoder starts it, which sends it as the
/// encoder finishes its slices, see `PROGRESS`. Otherwise once it is done.
static STREAMING: AtomicBool = AtomicBool::new(false);
/// How far the encoder is with the frame in each of `OUT_BUFS`, while `STREAMING`: the bytes
/// done, whole slices, and `DONE` once it ended, or `FAILED`.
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
    if on {
        IDR_REQUEST.store(true, Ordering::Relaxed);
    }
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

// ===== Simulated camera =====

/// The time the camera takes to send a frame.
const READOUT_US: u32 = 20_000;
/// The SysTick counts CPU cycles.
const CPU_HZ: u32 = 800_000_000;
/// Frames started.
static SIM_FRAME: AtomicU32 = AtomicU32::new(0);
/// Bands of the frame written.
static SIM_EVENTS: AtomicU32 = AtomicU32::new(0);
/// SysTick periods per frame: a band each, then the vertical blanking.
static SIM_TICKS: AtomicU32 = AtomicU32::new(0);
static SIM_WAKER: AtomicWaker = AtomicWaker::new();
/// The SysTick period of the frame.
static mut TICK: u32 = 0;
/// The size of the frame being written, from `SIM_SIZE` as it starts.
static mut SIM_FRAME_SIZE: (u16, u16) = (WIDTH, HEIGHT);
/// How far the picture has moved, in frames: it stops while the host says so.
static mut SIM_PHASE: u32 = 0;
/// The size of the next frames, `pack`ed: up to `WIDTH` x `HEIGHT`.
static SIM_SIZE: AtomicU32 = AtomicU32::new(pack(WIDTH, HEIGHT));
/// A luma line, from which each line of the picture is copied at an offset.
static mut TEMPLATE: [u8; W + 256] = [0; W + 256];
/// The chroma lines of the four colour bands down the picture.
static mut UV_LINE: [[u8; W]; 4] = [[0; W]; 4];

/// Write the next band of the frame into the ring, as Pipe1 would.
#[exception]
fn SysTick() {
    // Safety: only this handler uses these, after `main` set them up.
    let tick = unsafe { &mut *(&raw mut TICK) };
    let ticks = SIM_TICKS.load(Ordering::Relaxed);
    let band = *tick;
    *tick = if band + 1 >= ticks { 0 } else { band + 1 };
    let size = unsafe { &mut *(&raw mut SIM_FRAME_SIZE) };
    if band == 0 {
        // Before the frame counts as started: see `set_sim_size`.
        *size = unpack(SIM_SIZE.load(Ordering::Acquire));
    }
    let (width, height) = (size.0 as usize, size.1);
    if band >= rows(height) {
        // The vertical blanking: longer for smaller frames, as the bands come at the same pace.
        return;
    }
    if band == 0 {
        SIM_EVENTS.store(0, Ordering::Relaxed);
        SIM_FRAME.fetch_add(1, Ordering::Release);
    }
    let height = height as usize;
    // Safety: only the SysTick uses it.
    let phase = unsafe { &mut *(&raw mut SIM_PHASE) };
    if band == 0 && rate_control::moving() {
        *phase = phase.wrapping_add(1);
    }
    let f = *phase;
    let slot = band as usize % SLOTS;
    let template = unsafe { &*(&raw const TEMPLATE) };
    let uv_lines = unsafe { &*(&raw const UV_LINE) };
    for l in 0..16 {
        let y = band as usize * 16 + l;
        if y >= height {
            break;
        }
        let off = (2 * y + 4 * f as usize) % 256;
        let dst = (VRING + (slot * 16 + l) * width) as *mut u8;
        unsafe { core::ptr::copy_nonoverlapping(template.as_ptr().add(off), dst, width) };
    }
    for l in 0..8 {
        let yc = band as usize * 8 + l;
        if yc >= height / 2 {
            break;
        }
        let dst = (VRING + VRING_Y_LEN + (slot * 8 + l) * width) as *mut u8;
        // Four colour bands down the picture.
        let color = (yc * 8 / height).min(3);
        unsafe { core::ptr::copy_nonoverlapping(uv_lines[color].as_ptr(), dst, width) };
    }
    cortex_m::asm::dsb();
    SIM_EVENTS.fetch_add(1, Ordering::Release);
    SIM_WAKER.wake();
}

/// Make the simulated camera write frames of `width` x `height` from the next one on, and
/// return the number of the first such frame.
fn set_sim_size(width: u16, height: u16) -> u32 {
    SIM_SIZE.store(pack(width, height), Ordering::Release);
    // The SysTick takes the size before it counts a frame as started: the next one has it, or
    // the one after, if one started meanwhile.
    SIM_FRAME.load(Ordering::Acquire).wrapping_add(1)
}

/// The frame the simulated camera writes, and the bands of it written: `Pipe1::position`.
fn sim_position() -> (u32, u32) {
    critical_section::with(|_| (SIM_FRAME.load(Ordering::Acquire), SIM_EVENTS.load(Ordering::Acquire)))
}

/// Wait until `events` bands of `frame` are written, or a later frame started:
/// `Pipe1::wait_position`.
async fn sim_wait(frame: u32, events: u32) -> (u32, u32) {
    core::future::poll_fn(|cx| {
        SIM_WAKER.register(cx.waker());
        let (f, e) = sim_position();
        let ahead = f.wrapping_sub(frame) as i32;
        if ahead > 0 || (ahead == 0 && e >= events) {
            core::task::Poll::Ready((f, e))
        } else {
            core::task::Poll::Pending
        }
    })
    .await
}

// ===== Capture, overlay and encode =====

/// Encode the frames that the simulated camera writes, while somebody takes them.
#[embassy_executor::task]
async fn video_task() -> ! {
    let mut enc = VIDEO.wait().await;
    info!("encoder ready, H.264 level {}", enc.level());
    rate_control::report_hardware(enc.hardware_config());
    // Safety: the ring is outside every section in memory.x and used by nothing else. The
    // SysTick writes it, `encode` draws the overlay into it, and the encoder reads it.
    let (y, uv) = unsafe { (buf(VRING, VRING_Y_LEN), buf(VRING + VRING_Y_LEN, VRING_UV_LEN)) };
    let mut vring = Nv12Ring::new(y, uv, DEPTH);
    let mut size = (WIDTH, HEIGHT);
    let mut entropy = ENTROPY;
    let mut rc = RateControl::new(QP, FPS, OUT_LEN);
    // An IDR frame every `gop` frames: 1 for IDR frames only.
    let mut gop = 1;
    // Frames since the last IDR frame, or 0 for an IDR frame next.
    let mut since_idr = 0;
    let mut stats = Stats::default();
    let mut next = 1u32;
    loop {
        if !SUBSCRIBED.load(Ordering::Acquire) {
            SUBSCRIBED_CHANGED.wait().await;
            continue;
        }
        let want = (unpack(SIZE.load(Ordering::Relaxed)), rate_control::entropy());
        if want != (size, entropy) {
            (size, entropy) = want;
            enc = resize(enc, size, entropy);
            // The ring holds bands of the new width.
            let (w, h) = size;
            let (y, uv) = unsafe {
                (
                    buf(VRING, Nv12Ring::y_len(w, DEPTH)),
                    buf(VRING + VRING_Y_LEN, Nv12Ring::uv_len(w, DEPTH)),
                )
            };
            vring = Nv12Ring::new(y, uv, DEPTH);
            next = set_sim_size(w, h);
            // From the start: the QPs of another size don't fit this one.
            rc = RateControl::new(QP, FPS, OUT_LEN);
            rc.set_gop(gop);
            since_idr = 0;
            info!(
                "video: {}x{}, H.264 level {}, {}, {}",
                w,
                h,
                enc.level(),
                entropy,
                if p_frames(size, entropy) {
                    "IDR and P frames"
                } else {
                    "IDR frames only"
                }
            );
        }
        let out = FREE_OUT.receive().await;
        let (number, events) = sim_wait(next, 0).await;
        next = number + 1;
        if events + 1 >= SLOTS as u32 {
            // Too late for this one: the encoder would start a ring behind.
            stats.late += 1;
            unwrap!(FREE_OUT.try_send(out));
            continue;
        }
        let t0 = Instant::now();
        // The GOP the host set, where P frames fit.
        let want = if p_frames(size, entropy) {
            rate_control::gop()
        } else {
            1
        };
        if want != gop {
            gop = want;
            rc.set_gop(gop);
            since_idr %= gop;
            rate_control::report_gop(gop);
        }
        // The host's request first, so that it doesn't wait for the next stream.
        if rate_control::take_idr_request() | IDR_REQUEST.swap(false, Ordering::Relaxed) {
            since_idr = 0;
        }
        let opts = rate_control::options();
        let old = enc.options();
        if (opts.transform_8x8, opts.chroma_qp_offset, opts.constrained_intra)
            != (old.transform_8x8, old.chroma_qp_offset, old.constrained_intra)
        {
            // New SPS and PPS: the encoder makes it an IDR frame.
            since_idr = 0;
        }
        unwrap!(enc.set_options(opts));
        let kind = if since_idr == 0 { FrameType::Idr } else { FrameType::P };
        since_idr = (since_idr + 1) % gop;
        let qp = rc.next_qp(kind);
        unwrap!(enc.set_qp(qp));
        let streaming = STREAMING.load(Ordering::Relaxed);
        unwrap!(enc.set_slice_rows(if streaming { rate_control::slice_rows() } else { 0 }));
        if streaming {
            // `uvc_task` sends it as the encoder goes.
            PROGRESS[out].store(0, Ordering::Relaxed);
            unwrap!(TO_SEND.try_send(Frame {
                buf: out,
                len: 0,
                number,
                start: t0,
                size,
            }));
        }
        // The box turns red while the USER button is pressed.
        let color = if button_events::pressed() {
            overlay::RED
        } else {
            overlay::BLUE
        };
        let overlay = Overlay::new(size.0 as usize, size.1 as usize, number, stats.fps).with_box_color(color);
        // Safety: taken from `FREE_OUT`.
        let dst = unsafe { buf(OUT_BUFS[out], OUT_LEN) };
        let result = encode(
            &mut enc,
            &mut vring,
            size,
            kind,
            &overlay,
            dst,
            number,
            streaming.then_some(out),
        )
        .await;
        let result = result.map(|len| end_frame(out, len));
        let t1 = Instant::now();
        let us = (t1 - t0).as_micros() as u32;
        stats.frame(&result, qp, us);
        if let Ok(len) = result {
            rate_control::report_frame(enc.frame_stats(), len, us);
        }
        if result.is_err() {
            // The encoder makes the next one an IDR frame: count from there.
            since_idr = 0;
        }
        rc.done(
            kind,
            result.as_ref().ok().copied(),
            matches!(
                result,
                Err(Failed::Encoder(venc::Error::OutputFull | venc::Error::InputOverrun))
            ),
        );
        match result {
            Ok(len) if streaming => publish(out, DONE | len),
            Ok(len) => unwrap!(TO_SEND.try_send(Frame {
                buf: out,
                len,
                number,
                start: t0,
                size,
            })),
            Err(e) => {
                if stats.errors < 5 {
                    warn!("frame {}: {:?}", number, e);
                }
                if streaming {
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

/// The encoder's configuration for frames of `(width, height)`.
fn h264_config((width, height): (u16, u16), entropy: Entropy) -> H264Config {
    H264Config {
        width,
        height,
        fps_num: FPS,
        fps_den: 1,
        qp: QP,
        intra_qp_delta: 0,
        entropy,
    }
}

/// Whether frames of `size` can be P frames: whether their reference frames fit.
const fn p_frames((width, height): (u16, u16), entropy: Entropy) -> bool {
    H264Mode::buffer_len(width, height, entropy) <= REF_LEN
}

/// Set the encoder up for frames of `size`: IDR and P frames if they fit, else IDR frames only.
fn resize(enc: Encoder, size: (u16, u16), entropy: Entropy) -> Encoder {
    // Through JPEG, which frees the buffer, for the new mode to take it.
    let enc = enc.into_jpeg();
    // Safety: as in `main_task`; the encoder that had it is gone.
    let buffer = unsafe { buf(REF_BASE, REF_LEN) };
    let enc = if p_frames(size, entropy) {
        enc.into_h264(h264_config(size, entropy), buffer)
    } else {
        enc.into_h264_intra(h264_config(size, entropy), buffer)
    };
    match enc {
        Ok(enc) => enc,
        Err((_, e)) => defmt::panic!("encoder for {}x{}: {:?}", size.0, size.1, e),
    }
}

/// An access unit delimiter: the start of the next frame, after each frame. A decoder that
/// finds the frames in the byte stream, as ffmpeg's H.264 parser, sees the end of one as soon as
/// it is complete, and not only when the next starts, a frame later.
const AUD: [u8; 6] = [0, 0, 0, 1, 0x09, 0xF0];

/// Put `AUD` after the frame of `len` bytes in buffer `out`, if it fits, and return the length
/// with it.
fn end_frame(out: usize, len: usize) -> usize {
    // The slice sizes are at the end of the buffer, in far fewer than 1 KB.
    if len + AUD.len() > OUT_LEN - 1024 {
        return len;
    }
    let at = OUT_BUFS[out] + len;
    // Safety: in buffer `out`, which the caller holds, after the frame.
    unsafe { buf(at, AUD.len()) }.copy_from_slice(&AUD);
    // To the RAM, for the USB DMA: whole cache lines.
    let start = at & !31;
    let end = (at + AUD.len()).next_multiple_of(32);
    // Safety: only the cache maintenance of the SCB, which nothing else does meanwhile.
    unsafe {
        cortex_m::Peripherals::steal()
            .SCB
            .clean_dcache_by_address(start, end - start)
    };
    len + AUD.len()
}

/// Why a frame failed.
#[derive(Format)]
enum Failed {
    /// A next frame started before this one ended.
    Lost,
    Encoder(venc::Error),
}

/// Encode frame `number` from the ring as the simulated camera writes it, with `overlay` drawn
/// in.
async fn encode(
    enc: &mut Encoder,
    vring: &mut Nv12Ring<'_>,
    (width, height): (u16, u16),
    kind: FrameType,
    overlay: &Overlay,
    dst: &mut [u8],
    number: u32,
    stream_to: Option<usize>,
) -> Result<usize, Failed> {
    let mut frame = enc.begin_rows(vring, kind, dst).map_err(Failed::Encoder)?;
    let mut published = 0;
    let w = width as usize;
    for row in 0..rows(height) {
        let (f, _) = sim_wait(number, row + 1).await;
        if f != number {
            return Err(Failed::Lost);
        }
        // The encoder reads the band only once it is pushed.
        let slot = row as usize % SLOTS;
        // Safety: the band of `row` in the ring, which nothing else touches now. The ring is
        // non-cacheable: the encoder reads what the CPU wrote.
        let (y, uv) = unsafe {
            (
                buf(VRING + slot * 16 * w, 16 * w),
                buf(VRING + VRING_Y_LEN + slot * 8 * w, 8 * w),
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
    frame.finish().await.map_err(Failed::Encoder)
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

/// Give back the buffers of the frames nobody takes.
fn drop_frames() {
    while let Ok(frame) = TO_SEND.try_receive() {
        unwrap!(FREE_OUT.try_send(frame.buf));
    }
}

/// What `tcp_video_task` sends.
#[derive(Clone, Copy, Format)]
enum Container {
    /// The H.264 byte stream.
    H264,
    /// A fragmented MP4 of the video and the test tone.
    Mp4,
}

/// Held while a client gets the frames, which go to one at a time.
static STREAM: Mutex<CriticalSectionRawMutex, ()> = Mutex::new(());

/// Send the stream to one client of `port` at a time, the encoder running only while one is
/// connected: an IDR frame first, then the frames as they are encoded.
#[embassy_executor::task(pool_size = 2)]
async fn tcp_video_task(
    stack: Stack<'static>,
    port: u16,
    container: Container,
    tx: &'static mut [u8; VIDEO_TX_LEN],
) -> ! {
    let mut rx = [0u8; 256];
    let mut listener = unwrap!(TcpListener::new(stack));
    unwrap!(listener.listen(port));
    loop {
        let Ok(token) = listener.accept().await else {
            continue;
        };
        let mut socket = unwrap!(TcpSocket::new(stack, &mut rx[..], &mut tx[..]));
        socket.set_timeout(Some(Duration::from_secs(5)));
        socket.set_nagle_enabled(false);
        if socket.accept(token).await.is_err() {
            continue;
        }
        let stream = STREAM.lock().await;
        info!("TCP: {} stream to a client", container);
        // Frames of before, if any, are not for this client.
        drop_frames();
        set_subscribed(true);
        let mut mp4 = None;
        loop {
            let mut ignored = [0u8; 64];
            let frame = match select(TO_SEND.receive(), socket.read(&mut ignored)).await {
                Either::First(frame) => frame,
                // What the client sends is ignored; it closed, or failed.
                Either::Second(Ok(n)) if n > 0 => continue,
                Either::Second(_) => break,
            };
            let sent = match container {
                Container::H264 => {
                    // Safety: received in a `Frame`.
                    let data = unsafe { buf(OUT_BUFS[frame.buf], frame.len) };
                    socket.write_all(data).await.map_err(|_| Ended::Client)
                }
                Container::Mp4 => send_mp4(&mut socket, &mut mp4, &frame).await,
            };
            unwrap!(FREE_OUT.try_send(frame.buf));
            match sent {
                Ok(()) => {}
                Err(Ended::Client) => break,
                Err(Ended::Format) => {
                    // The fragments sent are whole: end the file after them.
                    info!("TCP: the video's format changed, end of the MP4");
                    socket.close();
                    let _ = socket.flush().await;
                    break;
                }
            }
        }
        set_subscribed(false);
        info!("TCP: client gone");
        socket.abort();
        let _ = socket.flush().await;
        // The frame the encoder may still finish.
        Timer::after_millis(100).await;
        drop_frames();
        drop(stream);
    }
}

/// Why a stream ended.
enum Ended {
    /// The client closed the connection, or it failed.
    Client,
    /// The frame size or the encoder's options changed, which an MP4 can't follow.
    Format,
}

/// An MP4 stream to a client.
struct Mp4 {
    muxer: fmp4::Muxer,
    tone: test_tone::Tone,
    /// When its first frame started.
    start: Instant,
}

/// Send `frame`, and the tone of the same time, as a fragment of `mp4`, which the first IDR frame
/// starts.
async fn send_mp4<W: Write>(out: &mut W, mp4: &mut Option<Mp4>, frame: &Frame) -> Result<(), Ended> {
    // Safety: received in a `Frame`.
    let data: &[u8] = unsafe { buf(OUT_BUFS[frame.buf], frame.len) };
    let mut header = [0u8; fmp4::HEADER_LEN];
    if mp4.is_none() {
        let Some(muxer) = fmp4::Muxer::new(data, frame.size, test_tone::SAMPLE_RATE_HZ, 2) else {
            return Ok(());
        };
        let len = muxer.init_segment(&mut header);
        out.write_all(&header[..len]).await.map_err(|_| Ended::Client)?;
        *mp4 = Some(Mp4 {
            muxer,
            tone: test_tone::Tone::default(),
            start: frame.start,
        });
    }
    let mp4 = unwrap!(mp4.as_mut());
    let elapsed = (frame.start - mp4.start).as_micros();
    let fragment = mp4
        .muxer
        .fragment(data, elapsed, 1_000_000 / FPS, &mut header)
        .map_err(|_| Ended::Format)?;
    let gone = |_| Ended::Client;
    out.write_all(&header[..fragment.header_len]).await.map_err(gone)?;
    for nal in fmp4::sample_nals(data) {
        out.write_all(&(nal.len() as u32).to_be_bytes()).await.map_err(gone)?;
        out.write_all(nal).await.map_err(gone)?;
    }
    let mut left = fragment.audio_frames;
    let mut samples = [0u8; 1024];
    while left > 0 {
        let n = left.min(samples.len() / 4);
        mp4.tone.fill(&mut samples[..n * 4], button_events::pressed(), false);
        out.write_all(&samples[..n * 4]).await.map_err(gone)?;
        left -= n;
    }
    Ok(())
}

/// The seconds to record, from `command` to `record_task`.
static RECORD: Signal<CriticalSectionRawMutex, u32> = Signal::new();

/// Record MP4 files into the MTP storage. As `tcp_video_task`, it gets the frames for itself.
#[embassy_executor::task]
async fn record_task(store: &'static SharedStore) -> ! {
    let mut number = 0;
    loop {
        let seconds = RECORD.wait().await;
        let stream = STREAM.lock().await;
        number += 1;
        let mut name = heapless::String::<24>::new();
        let _ = core::fmt::Write::write_fmt(&mut name, format_args!("clip-{number}.mp4"));
        let Ok(mut file) = Recording::start(store, &name, format::MP4).await else {
            warn!("no room for a recording");
            continue;
        };
        info!("recording {}, {} s", name, seconds);
        drop_frames();
        set_subscribed(true);
        let end = Timer::after_secs(seconds.into());
        let mut end = core::pin::pin!(end);
        let mut mp4 = None;
        // The whole fragments.
        let mut len = 0;
        while let Either::First(frame) = select(TO_SEND.receive(), &mut end).await {
            let sent = send_mp4(&mut file, &mut mp4, &frame).await;
            unwrap!(FREE_OUT.try_send(frame.buf));
            if sent.is_err() {
                info!("the storage is full, or the video's format changed");
                break;
            }
            len = file.len().await;
        }
        set_subscribed(false);
        file.finish(len).await;
        info!("recorded {}, {} bytes", name, len);
        // The frame the encoder may still finish.
        Timer::after_millis(100).await;
        drop_frames();
        drop(stream);
    }
}

#[embassy_executor::task]
async fn mtp_task(mut responder: Responder<UsbDriver>) -> ! {
    responder.run().await
}

/// The controls of `rate_control.rs`, the frame size and the button over TCP: a command a line,
/// an answer a line.
///
/// ```text
/// get <selector>          -> <value>
/// set <selector> <value>  -> ok
/// sizes                   -> 1920x1080 1440x1080 ...
/// size                    -> <width>x<height>
/// size <width>x<height>   -> ok          (the next frames)
/// button                  -> <1 if pressed, else 0> <presses>
/// record <seconds>        -> ok          (an MP4 file for MTP; not while a client gets the stream)
/// ```
///
/// Anything else, or a command that fails, gets `error`.
#[embassy_executor::task]
async fn tcp_control_task(stack: Stack<'static>) -> ! {
    static RX: StaticCell<[u8; 512]> = StaticCell::new();
    static TX: StaticCell<[u8; 512]> = StaticCell::new();
    let (rx, tx) = (RX.init([0; 512]), TX.init([0; 512]));
    let mut listener = unwrap!(TcpListener::new(stack));
    unwrap!(listener.listen(CONTROL_PORT));
    loop {
        let Ok(token) = listener.accept().await else {
            continue;
        };
        let mut socket = unwrap!(TcpSocket::new(stack, &mut rx[..], &mut tx[..]));
        socket.set_nagle_enabled(false);
        if socket.accept(token).await.is_err() {
            continue;
        }
        let mut line = [0u8; 64];
        let mut len = 0;
        'client: loop {
            let mut chunk = [0u8; 64];
            let n = match socket.read(&mut chunk).await {
                Ok(n) if n > 0 => n,
                _ => break,
            };
            for &b in &chunk[..n] {
                if b != b'\n' {
                    // Too long: kept short, and answered with an error.
                    if len < line.len() {
                        line[len] = b;
                    }
                    len += 1;
                    continue;
                }
                let mut answer = heapless::String::<160>::new();
                let text = core::str::from_utf8(&line[..len.min(line.len())]).unwrap_or("");
                if len > line.len() || command(text.trim(), &mut answer).is_err() {
                    answer.clear();
                    let _ = answer.push_str("error");
                }
                let _ = answer.push('\n');
                len = 0;
                if socket.write_all(answer.as_bytes()).await.is_err() {
                    break 'client;
                }
            }
        }
        // The client may have closed right after its command: it still gets the answer.
        socket.set_timeout(Some(Duration::from_secs(5)));
        socket.close();
        let _ = socket.flush().await;
    }
}

/// Carry out a command of `tcp_control_task`, the answer into `answer`.
fn command(text: &str, answer: &mut heapless::String<160>) -> Result<(), ()> {
    use core::fmt::Write as _;
    let mut words = text.split_ascii_whitespace();
    let number = |w: Option<&str>| w.and_then(|w| w.parse::<u32>().ok()).ok_or(());
    match words.next() {
        Some("get") => {
            let selector = u8::try_from(number(words.next())?).map_err(|_| ())?;
            core::write!(answer, "{}", rate_control::get(selector).ok_or(())?).map_err(|_| ())
        }
        Some("set") => {
            let selector = u8::try_from(number(words.next())?).map_err(|_| ())?;
            rate_control::set(selector, number(words.next())?)?;
            answer.push_str("ok").map_err(|_| ())
        }
        Some("sizes") => {
            for (i, (w, h)) in SIZES.iter().enumerate() {
                let sep = if i == 0 { "" } else { " " };
                core::write!(answer, "{sep}{w}x{h}").map_err(|_| ())?;
            }
            Ok(())
        }
        Some("size") => match words.next() {
            None => {
                let (w, h) = unpack(SIZE.load(Ordering::Relaxed));
                core::write!(answer, "{w}x{h}").map_err(|_| ())
            }
            Some(size) => {
                let (w, h) = size.split_once('x').ok_or(())?;
                let size = (number(Some(w))?, number(Some(h))?);
                let &(w, h) = SIZES
                    .iter()
                    .find(|&&(w, h)| (u32::from(w), u32::from(h)) == size)
                    .ok_or(())?;
                SIZE.store(pack(w, h), Ordering::Relaxed);
                answer.push_str("ok").map_err(|_| ())
            }
        },
        Some("button") => core::write!(
            answer,
            "{} {}",
            button_events::pressed() as u8,
            button_events::presses()
        )
        .map_err(|_| ()),
        Some("record") => {
            let seconds = number(words.next())?;
            if !(1..=60).contains(&seconds) || STREAM.try_lock().is_err() {
                return Err(());
            }
            RECORD.signal(seconds);
            answer.push_str("ok").map_err(|_| ())
        }
        _ => Err(()),
    }
}

/// A xorshift generator for edge-mdns's answer delays, which need no good randomness.
struct XorShift(u64);

impl rand_core::TryRng for XorShift {
    type Error = Infallible;

    fn try_next_u32(&mut self) -> Result<u32, Infallible> {
        Ok(self.try_next_u64()? as u32)
    }

    fn try_next_u64(&mut self) -> Result<u64, Infallible> {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        Ok(self.0)
    }

    fn try_fill_bytes(&mut self, dst: &mut [u8]) -> Result<(), Infallible> {
        for chunk in dst.chunks_mut(8) {
            let x = self.try_next_u64()?.to_le_bytes();
            chunk.copy_from_slice(&x[..chunk.len()]);
        }
        Ok(())
    }
}

/// Answer multicast DNS for `n6-camera.local`, and make the stream known by DNS-SD: the
/// service `_n6-camera._tcp` on port 5000, with the port of the commands in its TXT record,
/// `control=5001`. `avahi-browse -r _n6-camera._tcp` finds it.
#[embassy_executor::task]
async fn mdns_task(stack: Stack<'static>) -> ! {
    let udp = edge_nal_embassy::Udp::new(stack);
    let mut socket =
        unwrap!(mdns_io::bind(&udp, mdns_io::DEFAULT_SOCKET, Some(CoreIpv4Addr::UNSPECIFIED), Some(0)).await);
    let (recv, send) = socket.split();
    let host = Host {
        hostname: MDNS_HOSTNAME,
        ipv4: LOCAL_IP,
        ipv6: LINK_LOCAL_IP,
        ttl: Ttl::from_secs(120),
    };
    let service = Service {
        name: "Camera H.264",
        priority: 0,
        weight: 0,
        service: MDNS_SERVICE,
        protocol: "_tcp",
        port: VIDEO_PORT,
        service_subtypes: &[],
        txt_kvs: &[("control", "5001"), ("codec", "h264"), ("board", "NUCLEO-N657X0-Q")],
    };
    let (recv_buf, send_buf) = (
        VecBufAccess::<NoopRawMutex, 1500>::new(),
        VecBufAccess::<NoopRawMutex, 1500>::new(),
    );
    // Signals that the host's data changed. The addresses here are fixed.
    let signal = Signal::<NoopRawMutex, ()>::new();
    let mdns = mdns_io::Mdns::<_, _, _, _, _, NoopRawMutex>::new(
        Some(CoreIpv4Addr::UNSPECIFIED),
        Some(0),
        recv,
        send,
        &recv_buf,
        &send_buf,
        XorShift(0x2545_f491_4f6c_dd1d),
        &signal,
    );
    let e = mdns
        .run(HostAnswersMdnsHandler::new(ServiceAnswers::new(&host, &service)))
        .await;
    defmt::panic!("mdns: {:?}", defmt::Debug2Format(&e));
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
        let frame = camera.settings().frame;
        SIZE.store(pack(frame.width, frame.height), Ordering::Relaxed);
        info!("UVC: streaming {}x{}", frame.width, frame.height);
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

/// Start the simulated camera, hand the encoder to `video_task`, and bring up USB, as a camera
/// or a network adapter.
#[embassy_executor::task]
async fn main_task(spawner: Spawner, p: Peripherals) {
    // Safety: this region is outside every section in memory.x and used by nothing else.
    let buffer = unsafe { buf(REF_BASE, REF_LEN) };
    let enc = unwrap!(Venc::new_h264_intra(
        p.VENC,
        Irqs,
        h264_config((WIDTH, HEIGHT), ENTROPY),
        buffer
    ));
    // The simulated camera: a SysTick period per band, ahead of everything else.
    // Safety: `main` handed out no other part of the core peripherals that this changes.
    let mut cp = unsafe { cortex_m::Peripherals::steal() };
    unsafe {
        cp.SCB
            .set_priority(cortex_m::peripheral::scb::SystemHandler::SysTick, 0)
    };
    cp.SYST.set_clock_source(SystClkSource::Core);
    let band_cyc = (READOUT_US as u64 * (CPU_HZ / 1_000_000) as u64 / ROWS as u64) as u32;
    SIM_TICKS.store(CPU_HZ / FPS / band_cyc, Ordering::Relaxed);
    cp.SYST.set_reload(band_cyc - 1);
    cp.SYST.clear_current();
    cp.SYST.enable_interrupt();
    cp.SYST.enable_counter();
    VIDEO.signal(enc);

    // The USER button B1 connects PC13 to 3.3 V while it is pressed.
    let button = ExtiInput::new_async(p.PC13, p.EXTI13, Pull::Down, Irqs);
    Timer::after_millis(1).await;
    // Held: a network adapter; else a camera.
    let ncm = button.is_high();
    info!("USB: {}", if ncm { "CDC-NCM" } else { "UVC" });

    // The OTG core's DMA moves the data, to and from these buffers: a packet for each
    // endpoint, and the rest in equal shares for the bulk ones.
    #[repr(align(32))]
    struct DmaBuffer([u8; 10 * 1024]);
    static DMA_BUFFER: ConstStaticCell<DmaBuffer> = ConstStaticCell::new(DmaBuffer([0; 10 * 1024]));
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
    static MSOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 128]> = StaticCell::new();
    let mut builder = Builder::new(
        driver,
        config,
        &mut CONFIG_DESC.init([0; 1024])[..],
        &mut BOS_DESC.init([0; 256])[..],
        &mut MSOS_DESC.init([0; 256])[..],
        &mut CONTROL_BUF.init([0; 128])[..],
    );

    spawner.spawn(unwrap!(button_task(button)));
    if !ncm {
        static UVC_STATE: StaticCell<UvcState<'static>> = StaticCell::new();
        // Timestamped in embassy-time ticks, for the host to map them to its own clock.
        let config = UvcConfig::new(&FORMATS, UsbDeviceSpeed::High)
            .with_packets_per_microframe(UVC_PACKETS)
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
        STREAMING.store(true, Ordering::Relaxed);
        spawner.spawn(unwrap!(usb_task(builder.build())));
        spawner.spawn(unwrap!(uvc_task(camera)));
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
    // Next to it, the recordings. Windows picks its MTP driver by the MS OS descriptor.
    static MTP_STATE: StaticCell<MtpState<'static>> = StaticCell::new();
    let mtp = MtpClass::new(
        &mut builder,
        MTP_STATE.init(MtpState::new()),
        MtpConfig::new().with_msos(true),
    );
    // Safety: this memory is outside every section in memory.x and used by nothing else.
    let (transfer, files) = unsafe { buf(MTP_BASE, MTP_LEN) }.split_at_mut(MTP_TRANSFER_LEN);
    static STORE: StaticCell<SharedStore> = StaticCell::new();
    let store = STORE.init(SharedStore::new(Store::new(files)));
    spawner.spawn(unwrap!(mtp_task(Responder::new(mtp, store, "Camera H.264", transfer))));
    spawner.spawn(unwrap!(record_task(store)));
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
    spawner.spawn(unwrap!(mdns_task(stack)));
    iface.wait_link_up().await;
    info!(
        "USB link up: the stream on tcp://{}:{}, as MP4 on port {}, the controls on port {}",
        LOCAL_IP, VIDEO_PORT, MP4_PORT, CONTROL_PORT
    );
    static TX: ConstStaticCell<[[u8; VIDEO_TX_LEN]; 2]> = ConstStaticCell::new([[0; VIDEO_TX_LEN]; 2]);
    let [h264_tx, mp4_tx] = TX.take();
    spawner.spawn(unwrap!(tcp_video_task(stack, VIDEO_PORT, Container::H264, h264_tx)));
    spawner.spawn(unwrap!(tcp_video_task(stack, MP4_PORT, Container::Mp4, mp4_tx)));
    spawner.spawn(unwrap!(tcp_control_task(stack)));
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

    // The encoder's input ring, non-cacheable: the CPU writes it and draws into it, the encoder
    // reads it. Set up before the D-cache is on, so that it holds none of its lines.
    configure_noncacheable(&mut cp.MPU, &[(VRING, VRING_Y_LEN + VRING_UV_LEN)]);

    // The caches are off after the boot ROM. The drivers keep the D-cache coherent with what
    // the DMAs write.
    cp.SCB.enable_icache();
    cp.SCB.enable_dcache(&mut cp.CPUID);

    let mut config = Config::default();
    {
        // The Nucleo uses an external SMPS by default.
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
    }
    let p = embassy_stm32::init(config);

    // The VENC's DMA reaches the SRAM secure, with CID 1: open RISAF6, in front of
    // AXISRAM3..6, to it.
    open_risaf(pac::RISAF6);

    // These RAMs are off after reset.
    pac::RCC.memenr().modify(|w| {
        w.set_axisram1en(true);
        w.set_axisram3en(true);
        w.set_axisram4en(true);
        w.set_axisram5en(true);
        w.set_axisram6en(true);
    });
    // And shut down, unless the boot ROM powered them.
    pac::RCC.ahb2ensr().write(|w| w.set_ramcfgens(true));
    for n in [0, 2, 3, 4, 5] {
        pac::RAMCFG.axisramcr(n).modify(|w| w.set_sramsd(false));
    }

    // The picture. Safety: the SysTick, which reads these, does not run yet.
    let template = unsafe { &mut *(&raw mut TEMPLATE) };
    for (i, b) in template.iter_mut().enumerate() {
        *b = i as u8;
    }
    let uvl = unsafe { &mut *(&raw mut UV_LINE) };
    for (row, line) in uvl.iter_mut().enumerate() {
        for x in 0..W / 2 {
            line[2 * x] = 64 + 32 * ((2 * x / 240) % 4) as u8;
            line[2 * x + 1] = 96 + 32 * row as u8;
        }
    }

    for b in 0..2 {
        unwrap!(FREE_OUT.try_send(b));
    }

    // The overlay and the encode preempt USB and the network.
    interrupt::SPI5.set_priority(Priority::P6);
    let spawner = EXECUTOR.start(interrupt::SPI5);
    spawner.spawn(unwrap!(video_task()));

    static THREAD: StaticCell<Executor> = StaticCell::new();
    THREAD
        .init(Executor::new())
        .run(|spawner| spawner.spawn(unwrap!(main_task(spawner, p))))
}
