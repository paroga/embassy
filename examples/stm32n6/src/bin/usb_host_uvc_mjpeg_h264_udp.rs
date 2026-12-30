#![no_std]
#![no_main]

//! USB webcam (1080p MJPEG) → JPEG decode → overlay → H.264 encoder (VENC) → Ethernet, on the
//! NUCLEO-N657X0-Q.
//!
//! Streams 1920x1080 MJPEG from a UVC webcam on USB1_OTG_HS (USB Type-C connector CN8),
//! decodes each frame with the hardware JPEG codec, draws the uptime, the frame number, the
//! frame rate and a moving box into it, encodes it to H.264 with the VENC and sends the Annex B
//! byte stream over the on-board Ethernet port as UDP datagrams, like `usb_host_uvc_udp.rs`
//! (see there for the protocol and the addresses). Watch it with:
//!
//! ```text
//! python3 uvc-udp-recv.py --mjpeg | ffplay -fflags nobuffer -flags low_delay -framedrop \
//!     -probesize 32 -analyzeduration 0 -framerate 60 -f h264 -i -
//! ```
//!
//! A whole 1080p frame takes 3 MB in NV12 and the Nucleo has 4.2 MB of SRAM, so no frame is
//! ever whole: the decode and the encode run at once, a band of 16 lines at a time.
//! `Jpeg::decode_rows` hands each MCU row (16 lines of 4:2:0) to the CPU as the codec decodes
//! it, and it goes to NV12, straight into the next slot of the encoder's input ring: a DMA
//! channel with 2D addressing (`McuLuma`) moves the luma, two thirds of the bytes, while the
//! CPU interleaves the chroma (`mcu_to_nv12_chroma`). The overlay is drawn into that band, and
//! `RowFrame::push_uncached` lets the VENC read it, from the ring, which is non-cacheable.
//!
//! Every frame is an IDR frame: the encoder keeps no reference frames, which would take 6 MB.
//! So the stream takes more bandwidth than with P frames: about 3x at the same QP. The QP
//! keeps the frames near `TARGET`: a fixed QP gives frames from 15 KB, in the dark, to more
//! than the output buffer holds, while the scene blurs. See `RateControl`.
//!
//! The decode and encode run in thread mode, and the USB host and the network run in an
//! `InterruptExecutor` that preempts them.
//!
//! Build with `DEFMT_LOG=info`: under `probe-rs run`, the trace logging of the default
//! `.cargo/config.toml` stalls the CPU on the debug probe, and most frames are lost.

#[path = "../overlay.rs"]
mod overlay;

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
use embassy_stm32::jpeg::{ChromaSubsampling, ColorSpace, ImageInfo, Jpeg, McuLuma, mcu_to_nv12_chroma};
use embassy_stm32::mode::Async;
use embassy_stm32::peripherals::{ETH_SMA, ETH1, JPEG};
use embassy_stm32::rcc::mux::Otgphysel;
use embassy_stm32::rcc::{
    CpuClk, Hse, HseMode, Hsediv2sel, IcConfig, Icint, Icsel, Pll, Plldivm, Pllpdiv, Pllsel, SupplyConfig, SysClk,
};
use embassy_stm32::time::Hertz;
use embassy_stm32::usb::{HostDriver, HostInterruptHandler};
use embassy_stm32::venc::{Entropy, FrameType, H264Config, H264Mode, Nv12Ring, Venc};
use embassy_stm32::{Config, Peripherals, bind_interrupts, dma, eth, interrupt, jpeg, pac, peripherals, venc};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer, with_timeout};
use embassy_usb::class::hub::host::{HubEvent, HubHandler};
use embassy_usb::class::uvc::PixelFormat;
use embassy_usb::class::uvc::host::{FrameInfo, UvcHost};
use embassy_usb::driver::host::UsbHostAllocator;
use embassy_usb::host::handler::{EnumerationInfo, HandlerEvent};
use embassy_usb::host::{BusHandle, BusRoute, BusState};
use panic_probe as _;
use static_cell::{ConstStaticCell, StaticCell};

use crate::overlay::Overlay;

bind_interrupts!(struct Irqs {
    USB1_OTG_HS => HostInterruptHandler<peripherals::USB1_OTG_HS>;
    ETH1 => eth::InterruptHandler<ETH1>;
    VENC => venc::InterruptHandler<peripherals::VENC>;
    JPEG => jpeg::InterruptHandler<JPEG>;
    HPDMA1_CHANNEL12 => dma::InterruptHandler<peripherals::HPDMA1_CH12>;
    HPDMA1_CHANNEL13 => dma::InterruptHandler<peripherals::HPDMA1_CH13>;
    HPDMA1_CHANNEL14 => dma::InterruptHandler<peripherals::HPDMA1_CH14>;
});

type Device = Ethernet<'static, ETH1, GenericPhy<Sma<'static, ETH_SMA>>>;

const LOCAL_IP: Ipv4Addr = Ipv4Addr::new(192, 168, 137, 2);
const PEER_IP: Ipv4Addr = Ipv4Addr::new(192, 168, 137, 1);
const UDP_PORT: u16 = 5000;
/// Bytes of a frame per datagram: 1500 - 20 (IPv4) - 8 (UDP) - 12 (header).
const CHUNK: usize = 1460;

/// The frame size to stream, MJPEG.
const WIDTH: u16 = 1920;
const HEIGHT: u16 = 1080;
const W: usize = WIDTH as usize;
const H: usize = HEIGHT as usize;
/// The camera's frame rate.
const FPS: u32 = 30;
/// The quantizer, 0..=51: higher is smaller and blurrier. The first frame's, and the range the
/// rate control keeps it in.
/// CABAC: a main profile stream, smaller than a CAVLC (constrained baseline) one.
const ENTROPY: Entropy = Entropy::Cabac;
const QP: u8 = 30;
const QP_MIN: u8 = 24;
const QP_MAX: u8 = 45;
/// The size the rate control aims the encoded frames at: 24 Mbit/s at 30 fps, with room for
/// a frame 2.5 times larger in the output buffer.
const TARGET: usize = 100 * 1024;

// The memory, all outside the sections of `memory.x`. The VENC reaches AXISRAM1..6, but not
// FLEXRAM; the codec's DMA reaches all of them.
//
// - FLEXRAM and AXISRAM1, 0x3400_0000..0x3410_0000: an input frame.
// - AXISRAM2, the 512 KB `memory.x` leaves free: the isochronous ring and the MCU ring.
// - AXISRAM3..6 and the cache AXI RAM, 0x3420_0000..0x3440_0000: the encoder's macroblock
//   info, its input ring, the output buffers and the other input frame.
//
// They are cacheable, the drivers keeping the D-cache coherent with what the DMAs read and
// write, but for the encoder's input ring: the DMA writes the luma there and the CPU the
// chroma and the overlay, for the encoder to read, and the cache maintenance of all that costs
// more CPU time than writing it uncached.

/// The two input buffers, for the camera's JPEG frames.
const IN_BUFS: [usize; 2] = [0x3400_0000, OUT_BUFS[1] + OUT_LEN];
const IN_LEN: usize = 1024 * 1024;
/// The isochronous ring, in AXISRAM2: a 3104-byte slot per microframe, about 13 ms of the
/// stream at its peak rate of 3072 bytes per microframe, more at the camera's usual rate.
const RING_BASE: usize = 0x3410_0000;
const RING_LEN: usize = 416 * 1024;
/// How long the USB loop waits for a free input buffer when a frame starts: the camera
/// sometimes sends two frames 10 ms apart, when the video task still has both buffers, one of
/// them for up to 12 ms more.
const BUF_WAIT: Duration = Duration::from_millis(12);
/// The codec's output: two MCU rows, 46 KB each.
const MCU_RING: usize = RING_BASE + RING_LEN;
const MCU_RING_LEN: usize = 2 * (W / 16) * 384;
/// The encoder's macroblock info.
const MB_INFO: usize = 0x3420_0000;
const MB_INFO_LEN: usize = H264Mode::intra_buffer_len(WIDTH, HEIGHT, ENTROPY);
/// The encoder's input ring: two bands of 16 lines, NV12.
const DEPTH: u16 = 1;
const VRING: usize = (MB_INFO + MB_INFO_LEN).next_multiple_of(4096);
const VRING_Y_LEN: usize = Nv12Ring::y_len(WIDTH, DEPTH);
const VRING_UV_LEN: usize = Nv12Ring::uv_len(WIDTH, DEPTH);
/// The two output buffers, for the encoded frames. At QP 30, a detailed 1080p IDR frame takes
/// about 150 KB, and more than 248 KB while the camera moves.
const OUT_BUFS: [usize; 2] = [OUT_BASE, OUT_BASE + OUT_LEN];
const OUT_BASE: usize = VRING + VRING_Y_LEN + VRING_UV_LEN;
const OUT_LEN: usize = 248 * 1024;
const _: () = core::assert!(MCU_RING + MCU_RING_LEN <= 0x3418_0000);
const _: () = core::assert!(IN_BUFS[1] + IN_LEN <= 0x3440_0000);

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

/// Camera frames for `video_task`.
static TO_DECODE: Channel<CriticalSectionRawMutex, Frame, 2> = Channel::new();
/// The input buffers `video_task` is done with.
static FREE_IN: Channel<CriticalSectionRawMutex, usize, 2> = Channel::new();
/// Encoded frames for `udp_task`.
static TO_SEND: Channel<CriticalSectionRawMutex, Frame, 2> = Channel::new();
/// The output buffers `udp_task` is done with.
static FREE_OUT: Channel<CriticalSectionRawMutex, usize, 2> = Channel::new();

type Encoder = Venc<'static, peripherals::VENC, H264Mode<'static>>;
type Codec = Jpeg<'static, JPEG, Async>;
/// The codec, the luma DMA and the encoder, from `usb_task`, which owns the peripherals, to
/// `video_task`.
static CODECS: Signal<CriticalSectionRawMutex, (Codec, McuLuma<'static>, Encoder)> = Signal::new();

/// `len` bytes at `addr`, in one of the buffers above.
///
/// Safety: the buffer must be owned by the caller: taken from a `FREE_*` channel or received
/// in a `Frame`, and not handed on yet.
unsafe fn buf(addr: usize, len: usize) -> &'static mut [u8] {
    unsafe { core::slice::from_raw_parts_mut(addr as *mut u8, len) }
}

// ===== Decode and encode =====

/// Decode the camera's frames and encode them again, forever.
#[embassy_executor::task]
async fn video_task() -> ! {
    let (mut codec, mut luma, mut enc) = CODECS.wait().await;
    info!("encoder ready, H.264 level {}", enc.level());
    // Safety: these regions are outside every section in memory.x and used by nothing else.
    let mcu_ring = unsafe { buf(MCU_RING, MCU_RING_LEN) };
    let mut vring = Nv12Ring::new(
        unsafe { buf(VRING, VRING_Y_LEN) },
        unsafe { buf(VRING + VRING_Y_LEN, VRING_UV_LEN) },
        DEPTH,
    );
    let (mut done, mut bad, mut dropped, mut bytes) = (0u32, 0u32, 0u32, 0usize);
    let (mut busy, mut t0) = (Duration::from_ticks(0), Instant::now());
    // The output frame rate of the last second, for the overlay.
    let mut fps = 0;
    let mut rc = RateControl { last: None };
    loop {
        let frame = TO_DECODE.receive().await;
        let Ok(out) = FREE_OUT.try_receive() else {
            // Both output buffers are still being sent.
            unwrap!(FREE_IN.try_send(frame.buf));
            dropped += 1;
            continue;
        };
        let start = Instant::now();
        let jpeg = unsafe { buf(IN_BUFS[frame.buf], frame.len) };
        let dst = unsafe { buf(OUT_BUFS[out], OUT_LEN) };
        let overlay = Overlay::new(W, H, frame.number, fps);
        let qp = rc.qp(frame.len);
        unwrap!(enc.set_qp(qp));
        let result = transcode(
            &mut codec, &mut luma, &mut enc, &mut vring, mcu_ring, jpeg, dst, &overlay,
        )
        .await;
        unwrap!(FREE_IN.try_send(frame.buf));
        rc.done(frame.len, qp, &result);
        let last = start.elapsed();
        busy += last;
        match result {
            Ok(len) => {
                bytes += len;
                unwrap!(TO_SEND.try_send(Frame {
                    buf: out,
                    len,
                    number: frame.number
                }));
                done += 1;
            }
            Err(_) => {
                unwrap!(FREE_OUT.try_send(out));
                bad += 1;
            }
        }
        if t0.elapsed().as_millis() >= 1000 {
            info!(
                "video: {} fps, {} bad, {} dropped, {} kbit/s, QP {}; busy {} ms/s, last {} us",
                done,
                bad,
                dropped,
                bytes * 8 / 1000,
                enc.qp(),
                busy.as_millis(),
                last.as_micros()
            );
            fps = done;
            (done, bad, dropped, bytes, busy, t0) = (0, 0, 0, 0, Duration::from_ticks(0), Instant::now());
        }
    }
}

/// Picks the QP of each frame, from the last frame: the size of its JPEG image, and that of
/// the H.264 frame at its QP. The frame's size goes with that of its JPEG image, and halves
/// for a QP 6 higher, roughly; so a frame's own JPEG image gives the change of scene before it
/// is encoded, and the QP goes up at once. It comes down by 2 per frame at most.
struct RateControl {
    /// The JPEG size, the H.264 size and the QP of the last frame that was encoded, or that
    /// didn't fit, at more than `OUT_LEN`.
    last: Option<(usize, usize, u8)>,
}

impl RateControl {
    fn qp(&self, jpeg_len: usize) -> u8 {
        let Some((last_jpeg, last_len, last_qp)) = self.last else {
            return QP;
        };
        // The size at `last_qp`. 2^(1/6) is about 9/8.
        let mut size = (last_len as u64 * jpeg_len as u64 / last_jpeg.max(1) as u64) as usize;
        let mut qp = last_qp;
        while size > TARGET * 9 / 8 && qp < QP_MAX {
            size = size * 8 / 9;
            qp += 1;
        }
        while size * 9 / 8 <= TARGET && qp > QP_MIN && qp + 2 > last_qp {
            size = size * 9 / 8;
            qp -= 1;
        }
        qp
    }

    fn done(&mut self, jpeg_len: usize, qp: u8, result: &Result<usize, Failed>) {
        match *result {
            Ok(len) => self.last = Some((jpeg_len, len, qp)),
            Err(Failed::Encode(venc::Error::OutputFull)) => self.last = Some((jpeg_len, OUT_LEN * 3 / 2, qp)),
            Err(_) => {}
        }
    }
}

/// Why [`transcode`] failed.
enum Failed {
    /// The frame isn't a JPEG image the pipeline takes.
    Input,
    Encode(venc::Error),
}

/// Decode `jpeg` and encode it into `dst` as an IDR frame, with the overlay drawn in. Returns
/// the length of the encoded frame.
#[allow(clippy::too_many_arguments)]
async fn transcode(
    codec: &mut Codec,
    luma: &mut McuLuma<'_>,
    enc: &mut Encoder,
    vring: &mut Nv12Ring<'_>,
    mcu_ring: &mut [u8],
    jpeg: &[u8],
    dst: &mut [u8],
    overlay: &Overlay,
) -> Result<usize, Failed> {
    let info = match ImageInfo::parse(jpeg) {
        Ok(info)
            if (info.width, info.height) == (WIDTH, HEIGHT)
                && info.color_space == ColorSpace::YCbCr
                && info.subsampling == ChromaSubsampling::S420 =>
        {
            info
        }
        Ok(info) => {
            warn!("unsupported frame: {}x{}", info.width, info.height);
            return Err(Failed::Input);
        }
        Err(e) => {
            warn!("bad frame: {:?}", e);
            return Err(Failed::Input);
        }
    };
    let mut frame = match enc.begin_rows(vring, FrameType::Idr, dst) {
        Ok(f) => f,
        Err(e) => {
            warn!("encode failed: {:?}", e);
            return Err(Failed::Encode(e));
        }
    };
    let mut pushed = Ok(());
    let decoded = codec
        .decode_rows(jpeg, mcu_ring, async |row, mcu| {
            if pushed.is_err() {
                return;
            }
            // The ring is non-cacheable: nothing to clean.
            pushed = frame
                .push_uncached(async |y, uv| {
                    // Can't fail: `info` was checked, and the slot holds an MCU row.
                    let Ok(xfer) = luma.start(&info, mcu, &mut *y, W) else {
                        return;
                    };
                    let _ = mcu_to_nv12_chroma(&info, row, mcu, &mut *uv, W);
                    xfer.await;
                    overlay.draw(row * 16, y, uv);
                })
                .await;
        })
        .await;
    if let Err(e) = decoded {
        // Dropping `frame` stops the encoder.
        warn!("decode failed: {:?}", e);
        return Err(Failed::Input);
    }
    if let Err(e) = pushed {
        warn!("encode failed: {:?}", e);
        return Err(Failed::Encode(e));
    }
    frame.finish().await.map_err(|e| {
        warn!("encode failed: {:?}", e);
        Failed::Encode(e)
    })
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
    // The codec's DMA channels, and that of the luma: secure, with the CPU's CID, else the
    // RISAFs drop their accesses to the SRAM. Channels 12 to 15 have 64-byte FIFOs, for
    // 32-byte bursts, and 2D addressing.
    for ch in [12, 13, 14] {
        embassy_stm32::rcc::promote_hpdma1_channel(ch);
        embassy_stm32::rcc::promote_hpdma1_channel_cid(ch);
    }
    let codec = Jpeg::new(p.JPEG, p.HPDMA1_CH12, p.HPDMA1_CH13, Irqs);
    let luma = McuLuma::new(dma::Channel::new(p.HPDMA1_CH14, Irqs));
    CODECS.signal((codec, luma, enc));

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

        let Some(frame): Option<FrameInfo> = cam.find_frame(PixelFormat::Mjpeg, WIDTH, HEIGHT) else {
            error!("the camera has no {}x{} MJPEG format", WIDTH, HEIGHT);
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
            // Copy the frame into a free input buffer, or drop it if there is none: taken when
            // the frame starts, after waiting for one while the ring holds the stream.
            let (mut input, mut started) = (None, false);
            let result = stream
                .read_frame_with(IN_LEN, async |at, data| {
                    if !started {
                        started = true;
                        input = with_timeout(BUF_WAIT, FREE_IN.receive()).await.ok();
                    }
                    if let Some(b) = input {
                        let dst = unsafe { buf(IN_BUFS[b], IN_LEN) };
                        dst[at..at + data.len()].copy_from_slice(data);
                    }
                })
                .await;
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
                Some(b) if !f.error && f.len > 2 && unsafe { buf(IN_BUFS[b], 2) } == [0xFF, 0xD8] => {
                    frames += 1;
                    unwrap!(TO_DECODE.try_send(Frame {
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

    // The Ethernet descriptors and the encoder's input ring, non-cacheable. Set up before the
    // D-cache is on, so that it holds none of their lines.
    static PACKETS: StaticCell<Aligned<PacketQueue<8, 8>>> = StaticCell::new();
    let packets = PACKETS.init(Aligned(PacketQueue::new()));
    configure_noncacheable(
        &mut cp.MPU,
        &[
            (packets as *const _ as usize, core::mem::size_of_val(packets)),
            (VRING, VRING_Y_LEN + VRING_UV_LEN),
        ],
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

    // The DMAs of the OTG core, the VENC and the codec reach the SRAM secure, with CID 1.
    // `init` lets that through RISAF3, in front of AXISRAM2, but leaves the others closed to
    // them: open RISAF2, in front of AXISRAM1, and RISAF6, in front of AXISRAM3..6, the same
    // way.
    open_risaf(pac::RISAF2);
    open_risaf(pac::RISAF6);

    // These RAMs are off after reset.
    pac::RCC.memenr().modify(|w| {
        w.set_axisram3en(true);
        w.set_axisram4en(true);
        w.set_axisram5en(true);
        w.set_axisram6en(true);
        w.set_axisram1en(true);
        w.set_flexramen(true);
        w.set_cacheaxiramen(true);
    });

    for b in 0..2 {
        unwrap!(FREE_IN.try_send(b));
        unwrap!(FREE_OUT.try_send(b));
    }

    // USB and the network preempt the decode and the encode.
    interrupt::SPI5.set_priority(Priority::P6);
    let spawner = EXECUTOR.start(interrupt::SPI5);
    spawner.spawn(unwrap!(start_task(p, &mut packets.0)));

    static THREAD: StaticCell<Executor> = StaticCell::new();
    THREAD
        .init(Executor::new())
        .run(|spawner| spawner.spawn(unwrap!(video_task())))
}
