#![no_std]
#![no_main]

//! USB webcam → H.264 encoder (VENC) → Ethernet, on the NUCLEO-N657X0-Q.
//!
//! Streams 640x480 YUY2 from a UVC webcam on USB1_OTG_HS (USB Type-C connector CN8), draws the
//! uptime, the frame number, the frame rate and a moving box into each frame, encodes it to
//! H.264 with the VENC hardware encoder, and sends the Annex B byte stream over the on-board
//! Ethernet port as UDP datagrams, like `usb_host_uvc_udp.rs` (see there for the protocol and
//! the addresses). Watch it with:
//!
//! ```text
//! python3 uvc-udp-recv.py --mjpeg | ffplay -fflags nobuffer -flags low_delay -framedrop \
//!     -probesize 32 -analyzeduration 0 -framerate 60 -f h264 -i -
//! ```
//!
//! ffplay takes raw H.264 to be 25 fps unless told otherwise, and the camera sends 30: it would
//! fall further and further behind. At 60 it shows each frame as it arrives. The stream has
//! no B-frames and says so (`max_num_reorder_frames` 0), so the decoder holds none back.
//!
//! The encoder is `embassy_stm32::venc::Venc`, in H.264 mode,, at a fixed QP. It runs in thread mode,
//! where drawing the overlay takes the CPU, and the USB host and the network run in an
//! `InterruptExecutor` that preempts it.
//!
//! The encoder needs the input frame and two reference frames in RAM. The Nucleo has no
//! external RAM, so 640x480 is the largest the camera sends uncompressed that fits.
//!
//! Each 640x480 frame takes the VENC about 3 ms, so all of the camera's 30 fps go out.

use core::fmt::Write as _;

use cortex_m::peripheral::MPU;
use cortex_m_rt::entry;
use defmt::*;
use defmt_rtt as _;
use embassy_executor::{Executor, InterruptExecutor, Spawner};
use embassy_futures::select::{Either, select};
use embassy_net::udp::UdpSocket;
use embassy_net::wire::{IpCidr, Ipv4Addr, Ipv4Cidr, ListenSocketAddr, SocketAddr};
use embassy_net::{Stack, StackStorage, StaticPool};
use embassy_stm32::eth::{Ethernet, GenericPhy, PacketQueue, Sma};
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::i2c::I2c;
use embassy_stm32::interrupt::{InterruptExt, Priority};
use embassy_stm32::peripherals::{ETH_SMA, ETH1};
use embassy_stm32::rcc::mux::Otgphysel;
use embassy_stm32::rcc::{
    CpuClk, Hse, HseMode, Hsediv2sel, IcConfig, Icint, Icsel, Pll, Plldivm, Pllpdiv, Pllsel, SupplyConfig, SysClk,
};
use embassy_stm32::time::Hertz;
use embassy_stm32::usb::{HostDriver, HostInterruptHandler};
use embassy_stm32::venc::{Entropy, FrameType, H264Config, H264Mode, Picture, Venc};
use embassy_stm32::{Config, Peripherals, bind_interrupts, eth, interrupt, pac, peripherals, venc};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer};
use embassy_usb::class::hub::host::{HubEvent, HubHandler};
use embassy_usb::class::uvc::PixelFormat;
use embassy_usb::class::uvc::host::{FrameInfo, UvcHost};
use embassy_usb::driver::host::UsbHostAllocator;
use embassy_usb::host::handler::{EnumerationInfo, HandlerEvent};
use embassy_usb::host::{BusHandle, BusRoute, BusState};
use panic_probe as _;
use static_cell::{ConstStaticCell, StaticCell};

bind_interrupts!(struct Irqs {
    USB1_OTG_HS => HostInterruptHandler<peripherals::USB1_OTG_HS>;
    ETH1 => eth::InterruptHandler<ETH1>;
    VENC => venc::InterruptHandler<peripherals::VENC>;
});

type Device = Ethernet<'static, ETH1, GenericPhy<Sma<'static, ETH_SMA>>>;

const LOCAL_IP: Ipv4Addr = Ipv4Addr::new(192, 168, 137, 2);
const PEER_IP: Ipv4Addr = Ipv4Addr::new(192, 168, 137, 1);
const UDP_PORT: u16 = 5000;
/// Bytes of a frame per datagram: 1500 - 20 (IPv4) - 8 (UDP) - 12 (header).
const CHUNK: usize = 1460;

/// The frame size to stream, YUY2.
const WIDTH: u16 = 640;
const HEIGHT: u16 = 480;
const FRAME_LEN: usize = WIDTH as usize * HEIGHT as usize * 2;
/// The camera's frame rate, and an IDR frame, with the SPS and PPS before it, once a second.
const FPS: u32 = 30;
const GOP: u32 = 30;
/// The quantizer of P frames, 0..=51: higher is smaller and blurrier. IDR frames get 3 less.
/// CAVLC: a constrained baseline stream, which every decoder takes.
const ENTROPY: Entropy = Entropy::Cavlc;
const QP: u8 = 28;

// The memory, all outside the sections of `memory.x`. The VENC reaches AXISRAM1..6, but not
// FLEXRAM or the NPU cache RAM: it reads zeros there.
//
// - AXISRAM1, 0x3406_4000..0x3410_0000: an input frame.
// - AXISRAM2, the 512 KB `memory.x` leaves free: the isochronous ring and an output buffer.
// - AXISRAM3..6, 0x3420_0000..0x343C_0000: the encoder's reference frames, the other input
//   frame and the other output buffer.
//
// They are cacheable: the encoder driver keeps the D-cache coherent with what the VENC reads
// and writes.

/// The two input buffers, for the camera's YUY2 frames.
const IN_BUFS: [usize; 2] = [0x3406_4000, HW_POOL + HW_POOL_LEN];
/// The isochronous ring, in AXISRAM2.
const RING_BASE: usize = 0x3410_0000;
const RING_LEN: usize = 384 * 1024;
/// The two output buffers, for the encoded frames.
const OUT_BUFS: [usize; 2] = [IN_BUFS[1] + FRAME_LEN, RING_BASE + RING_LEN];
/// At 4 Mbit/s, a frame takes 17 KB on average, an IDR frame a few times that.
const OUT_LEN: usize = 128 * 1024;
/// The encoder's reference frames: 640x480 takes 956 KB.
const HW_POOL: usize = 0x3420_0000;
const HW_POOL_LEN: usize = 1024 * 1024;
const _: () = core::assert!(H264Mode::buffer_len(WIDTH, HEIGHT, ENTROPY) <= HW_POOL_LEN);

/// USB device class of hubs (USB 2.0 §11.23.1).
const HUB_CLASS: u8 = 0x09;
/// Hub tiers to descend at most.
const MAX_HUB_DEPTH: usize = 4;
/// A hub has reported everything attached to it once it stays quiet this long.
const PORT_QUIET: Duration = Duration::from_millis(1500);

/// A frame in buffer `buf` of `IN_BUFS` or `OUT_BUFS`.
#[derive(Format)]
struct Frame {
    buf: usize,
    len: usize,
    number: u32,
}

/// Camera frames for the encoder.
static TO_ENCODE: Channel<CriticalSectionRawMutex, Frame, 2> = Channel::new();
/// The input buffers the encoder is done with.
static FREE_IN: Channel<CriticalSectionRawMutex, usize, 2> = Channel::new();
/// Encoded frames for `udp_task`.
static TO_SEND: Channel<CriticalSectionRawMutex, Frame, 2> = Channel::new();
/// The output buffers `udp_task` is done with.
static FREE_OUT: Channel<CriticalSectionRawMutex, usize, 2> = Channel::new();

type Encoder = Venc<'static, peripherals::VENC, H264Mode<'static>>;
/// The encoder, from `usb_task`, which owns the peripherals, to `encoder_task`.
static ENCODER: Signal<CriticalSectionRawMutex, Encoder> = Signal::new();

/// `len` bytes at `addr`, in one of the buffers above.
///
/// Safety: the buffer must be owned by the caller: taken from a `FREE_*` channel or received
/// in a `Frame`, and not handed on yet.
unsafe fn buf(addr: usize, len: usize) -> &'static mut [u8] {
    unsafe { core::slice::from_raw_parts_mut(addr as *mut u8, len) }
}

// ===== The encoder =====

/// Encode the camera's frames, forever.
#[embassy_executor::task]
async fn encoder_task() -> ! {
    let mut enc = ENCODER.wait().await;
    info!("encoder ready, H.264 level {}", enc.level());
    // Frames since the last IDR frame; `GOP` starts a new one.
    let mut in_gop = GOP;
    let (mut done, mut bad, mut dropped, mut bytes) = (0u32, 0u32, 0u32, 0usize);
    let (mut busy, mut t0) = (Duration::from_ticks(0), Instant::now());
    // The output frame rate of the last second, for the overlay.
    let mut fps = 0;
    loop {
        let frame = TO_ENCODE.receive().await;
        let Ok(out) = FREE_OUT.try_receive() else {
            // Both output buffers are still being sent.
            unwrap!(FREE_IN.try_send(frame.buf));
            dropped += 1;
            continue;
        };
        let start = Instant::now();
        let img = unsafe { buf(IN_BUFS[frame.buf], FRAME_LEN) };
        draw_overlay(img, frame.number, fps);
        let kind = if in_gop >= GOP {
            in_gop = 0;
            FrameType::Idr
        } else {
            FrameType::P
        };
        // An IDR frame comes with the SPS and PPS before it.
        let result = enc
            .encode(Picture::Yuyv(img), kind, unsafe { buf(OUT_BUFS[out], OUT_LEN) })
            .await;
        unwrap!(FREE_IN.try_send(frame.buf));
        let last = start.elapsed();
        busy += last;
        match result {
            Ok(len) => {
                in_gop += 1;
                bytes += len;
                unwrap!(TO_SEND.try_send(Frame {
                    buf: out,
                    len,
                    number: frame.number
                }));
                done += 1;
            }
            Err(e) => {
                warn!("encode failed: {}", e);
                unwrap!(FREE_OUT.try_send(out));
                // The encoder starts again with an IDR frame.
                in_gop = GOP;
                bad += 1;
            }
        }
        if t0.elapsed().as_millis() >= 1000 {
            info!(
                "encoder: {} fps, {} bad, {} dropped, {} kbit/s; busy {} ms/s, last {} us",
                done,
                bad,
                dropped,
                bytes * 8 / 1000,
                busy.as_millis(),
                last.as_micros()
            );
            fps = done;
            (done, bad, dropped, bytes, busy, t0) = (0, 0, 0, 0, Duration::from_ticks(0), Instant::now());
        }
    }
}

// ===== Overlay =====

/// Luma and chroma of the overlay colors.
const WHITE: (u8, u8, u8) = (235, 128, 128);
const BLACK: (u8, u8, u8) = (16, 128, 128);
const RED: (u8, u8, u8) = (81, 90, 240);
/// Glyph scale: 5x7 glyphs drawn at 10x14 pixels.
const SCALE: usize = 2;
/// Size of the moving box, and the width of its border.
const BOX: (usize, usize, usize) = (80, 60, 4);

/// Draw the overlay into the YUY2 frame: a text line at the top left with the uptime, the
/// frame number and the output frame rate, and a box that bounces around the image.
fn draw_overlay(img: &mut [u8], number: u32, fps: u32) {
    let ms = Instant::now().as_millis();
    let mut text = heapless::String::<48>::new();
    let _ = core::write!(
        text,
        "T {:02}:{:02}:{:02}.{:03} #{} FPS {}",
        ms / 3_600_000,
        ms / 60_000 % 60,
        ms / 1000 % 60,
        ms % 1000,
        number,
        fps
    );
    let (tw, th) = (text.len() * 6 * SCALE + SCALE, 9 * SCALE);
    fill(img, 8, 8, tw, th, BLACK);
    draw_text(img, 8 + SCALE, 8 + SCALE, &text, WHITE);

    let (w, h) = (WIDTH as usize, HEIGHT as usize);
    let x = bounce(number as usize * 5, w - BOX.0);
    let y = bounce(number as usize * 3, h - BOX.1);
    let (bw, bh, b) = BOX;
    fill(img, x, y, bw, b, RED);
    fill(img, x, y + bh - b, bw, b, RED);
    fill(img, x, y, b, bh, RED);
    fill(img, x + bw - b, y, b, bh, RED);
}

/// `t` folded back and forth into `0..=max`.
fn bounce(t: usize, max: usize) -> usize {
    let t = t % (2 * max);
    if t <= max { t } else { 2 * max - t }
}

/// Paint the rectangle at `(x0, y0)`, clipped to the image. In YUY2, a pair of pixels shares
/// its chroma: `Y0 U Y1 V`.
fn fill(img: &mut [u8], x0: usize, y0: usize, w: usize, h: usize, color: (u8, u8, u8)) {
    fill_luma(img, x0, y0, w, h, color.0);
    let (x1, y1) = ((x0 + w).min(WIDTH as usize), (y0 + h).min(HEIGHT as usize));
    for y in y0..y1 {
        let row = &mut img[y * WIDTH as usize * 2..][..WIDTH as usize * 2];
        for pair in row[x0 / 2 * 4..x1.div_ceil(2) * 4].chunks_exact_mut(4) {
            pair[1] = color.1;
            pair[3] = color.2;
        }
    }
}

/// Paint the luma of the rectangle at `(x0, y0)`, clipped to the image.
fn fill_luma(img: &mut [u8], x0: usize, y0: usize, w: usize, h: usize, luma: u8) {
    let (x1, y1) = ((x0 + w).min(WIDTH as usize), (y0 + h).min(HEIGHT as usize));
    for y in y0..y1 {
        let row = &mut img[y * WIDTH as usize * 2..][..WIDTH as usize * 2];
        for x in x0..x1 {
            row[x * 2] = luma;
        }
    }
}

/// Draw `text` with its top left corner at `(x0, y0)`. Only the luma changes, so the text
/// takes the chroma of what is under it.
fn draw_text(img: &mut [u8], x0: usize, y0: usize, text: &str, color: (u8, u8, u8)) {
    for (i, c) in text.bytes().enumerate() {
        let gx = x0 + i * 6 * SCALE;
        for (row, bits) in glyph(c).iter().enumerate() {
            for col in 0..5 {
                if bits & (0x10 >> col) != 0 {
                    fill_luma(img, gx + col * SCALE, y0 + row * SCALE, SCALE, SCALE, color.0);
                }
            }
        }
    }
}

/// The 5x7 glyph of `c`, one row per byte, the leftmost pixel in bit 4. Blank for the
/// characters the overlay doesn't use.
fn glyph(c: u8) -> [u8; 7] {
    match c {
        b'0' => [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
        b'1' => [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
        b'2' => [0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F],
        b'3' => [0x1F, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0E],
        b'4' => [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
        b'5' => [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
        b'6' => [0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E],
        b'7' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
        b'8' => [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
        b'9' => [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C],
        b':' => [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00],
        b'.' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C],
        b'#' => [0x0A, 0x0A, 0x1F, 0x0A, 0x1F, 0x0A, 0x0A],
        b'F' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        b'P' => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
        b'S' => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
        b'T' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        _ => [0; 7],
    }
}

// ===== USB and the network, in the interrupt executor =====

static EXECUTOR: InterruptExecutor = InterruptExecutor::new();

#[interrupt]
unsafe fn SPI5() {
    unsafe { EXECUTOR.on_interrupt() }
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

/// The interrupt executor hands out a `SendSpawner`, for `Send` tasks only: this one gets the
/// executor's plain `Spawner` and starts `usb_task` with it.
#[embassy_executor::task]
async fn start_task(p: Peripherals, packets: &'static mut PacketQueue<8, 8>) {
    // Safety: polled by the interrupt executor.
    let spawner = unsafe { Spawner::for_current_executor() }.await;
    spawner.spawn(unwrap!(usb_task(spawner, p, packets)));
}

#[embassy_executor::task]
async fn usb_task(spawner: Spawner, p: Peripherals, packets: &'static mut PacketQueue<8, 8>) {
    // Safety: this region is outside every section in memory.x and used by nothing else.
    let buffers = unsafe { buf(HW_POOL, HW_POOL_LEN) };
    let cfg = H264Config {
        width: WIDTH,
        height: HEIGHT,
        fps_num: FPS,
        fps_den: 1,
        qp: QP,
        intra_qp_delta: -3,
        entropy: ENTROPY,
    };
    ENCODER.signal(unwrap!(Venc::new_h264(p.VENC, Irqs, cfg, buffers)));

    // Ethernet: the LAN8742A PHY at address 0, over RMII.
    let mac_addr = [0x00, 0x00, 0xDE, 0xCA, 0xFF, 0xEE];
    let device = unwrap!(Ethernet::new(
        packets, p.ETH1, p.PF7,  // RMII_REF_CLK
        p.PF10, // RMII_CRS_DV
        p.PF14, // RMII_RXD0
        p.PF15, // RMII_RXD1
        p.PF12, // RMII_TXD0
        p.PF13, // RMII_TXD1
        p.PF11, // RMII_TX_EN
        mac_addr, p.ETH_SMA, p.PF4,  // MDIO
        p.PG11, // MDC
        Irqs,
    ));
    static STACK: StaticCell<StackStorage> = StaticCell::new();
    // Aligned to the cache line, as the Ethernet driver needs it with the D-cache on, and sized
    // in whole cache lines for a full Ethernet frame.
    static POOL: ConstStaticCell<StaticPool<1536, 16, 32>> = ConstStaticCell::new(StaticPool::new());
    // Fixed seed: this example needs no entropy.
    let seed = 0x0123_4567_89ab_cdef;
    let (stack, runner) = embassy_net::Stack::new(STACK.init(StackStorage::new()), POOL.take(), seed);
    static DEVICE: StaticCell<Device> = StaticCell::new();
    let iface = unwrap!(stack.add_iface_borrowed(DEVICE.init(device)));
    unwrap!(iface.add_ip_addr(IpCidr::V4(Ipv4Cidr::new(LOCAL_IP, 24))));
    spawner.spawn(unwrap!(net_task(runner)));
    spawner.spawn(unwrap!(udp_task(stack)));

    // Source VBUS on CN8: enable the protection chip, then close its provider gate drivers
    // (TCPP03-M20 register 0).
    let _tcpp_en = Output::new(p.PA7, Level::High, Speed::Low);
    Timer::after_millis(10).await;
    let mut i2c = I2c::new_blocking(p.I2C2, p.PB10, p.PB11, Default::default());
    const TCPP03_ADDR: u8 = 0x68 >> 1;
    unwrap!(i2c.blocking_write(TCPP03_ADDR, &[0x00, 0b0001_1100]));

    // Safety: this region is outside every section in memory.x and used by nothing else.
    let iso_ring: &'static mut [u8] = unsafe { buf(RING_BASE, RING_LEN) };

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
    info!("USB host ready, plug in a UVC camera");

    let mut number = 0u32;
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

        let Some(frame): Option<FrameInfo> = cam.find_frame(PixelFormat::Yuy2, WIDTH, HEIGHT) else {
            error!("the camera has no {}x{} YUY2 format", WIDTH, HEIGHT);
            continue;
        };
        info!("streaming {:?} {}x{}", frame.pixel_format, frame.width, frame.height);

        let mut stream = match cam.start(&frame, None, &mut *iso_ring).await {
            Ok(s) => s,
            Err(e) => {
                error!("start failed: {:?}", e);
                continue;
            }
        };

        let (mut frames, mut bad, mut dropped, mut t0) = (0u32, 0u32, 0u32, Instant::now());
        loop {
            // Copy the frame into a free input buffer, or drop it if there is none.
            let input = FREE_IN.try_receive().ok();
            let result = match input {
                Some(b) => {
                    let dst = unsafe { buf(IN_BUFS[b], FRAME_LEN) };
                    stream
                        .read_frame_with(FRAME_LEN, async |at, data| {
                            dst[at..at + data.len()].copy_from_slice(data)
                        })
                        .await
                }
                None => stream.read_frame_with(FRAME_LEN, async |_, _| {}).await,
            };
            let f = match result {
                Ok(f) => f,
                Err(e) => {
                    warn!("stream ended: {:?}", e);
                    if let Some(b) = input {
                        unwrap!(FREE_IN.try_send(b));
                    }
                    break;
                }
            };
            match input {
                // Only whole frames: the encoder reads `FRAME_LEN` bytes regardless.
                Some(b) if !f.error && f.len == FRAME_LEN => {
                    frames += 1;
                    unwrap!(TO_ENCODE.try_send(Frame {
                        buf: b,
                        len: f.len,
                        number
                    }));
                    number = number.wrapping_add(1);
                }
                Some(b) => {
                    bad += 1;
                    unwrap!(FREE_IN.try_send(b));
                }
                None => dropped += 1,
            }
            if t0.elapsed().as_millis() >= 1000 {
                info!(
                    "camera: {} fps, {} bad, {} dropped, last frame {} B",
                    frames, bad, dropped, f.len
                );
                (frames, bad, dropped, t0) = (0, 0, 0, Instant::now());
            }
        }
        drop(stream);
        let _ = cam.stop().await; // fails harmlessly if the camera is gone
        info!("camera removed");
    }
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

// ===== Setup =====

/// ARMv8-M MPU regions are 32-byte granular.
#[repr(C, align(32))]
struct Aligned<T>(T);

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

    // The Ethernet descriptors, non-cacheable. Set up before the D-cache is on, so that it
    // holds none of their lines.
    static PACKETS: StaticCell<Aligned<PacketQueue<8, 8>>> = StaticCell::new();
    let packets = PACKETS.init(Aligned(PacketQueue::new()));
    configure_noncacheable(
        &mut cp.MPU,
        &[(packets as *const _ as usize, core::mem::size_of_val(packets))],
    );

    // The caches are off after the boot ROM. The drivers keep the D-cache coherent with what
    // the DMAs write.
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

    // The OTG core's and the VENC's DMA reach the SRAM secure, with CID 1. `init` lets that
    // through RISAF3, in front of AXISRAM2, but leaves the others closed to them: open RISAF2,
    // in front of AXISRAM1, and RISAF6, in front of AXISRAM3..6, the same way.
    open_risaf(pac::RISAF2);
    open_risaf(pac::RISAF6);

    // These RAMs are off after reset.
    pac::RCC.memenr().modify(|w| {
        w.set_axisram3en(true);
        w.set_axisram4en(true);
        w.set_axisram5en(true);
        w.set_axisram6en(true);
        w.set_axisram1en(true);
    });

    for b in 0..2 {
        unwrap!(FREE_IN.try_send(b));
        unwrap!(FREE_OUT.try_send(b));
    }

    // USB and the network preempt the encoder.
    interrupt::SPI5.set_priority(Priority::P6);
    let spawner = EXECUTOR.start(interrupt::SPI5);
    spawner.spawn(unwrap!(start_task(p, &mut packets.0)));

    static THREAD: StaticCell<Executor> = StaticCell::new();
    THREAD
        .init(Executor::new())
        .run(|spawner| spawner.spawn(unwrap!(encoder_task())))
}
