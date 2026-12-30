#![no_std]
#![no_main]

//! USB webcam → JPEG decode → overlay → JPEG encode → Ethernet, on the NUCLEO-N657X0-Q.
//!
//! Streams 1280x720 MJPEG from a UVC webcam on USB1_OTG_HS (USB Type-C connector CN8),
//! decodes every frame with the hardware JPEG codec, draws the uptime, the frame number, the
//! frame rate and a moving box into it, encodes it again and sends it over the on-board
//! Ethernet port as UDP datagrams, like `usb_host_uvc_udp.rs` (see there for the protocol,
//! the addresses, and how to watch the stream with `uvc-udp-recv.py`).
//!
//! The decoded image stays in the codec's MCU order (8x8 blocks, see `embassy_stm32::jpeg`):
//! the overlay is drawn there, with `ImageInfo::luma_offset` and `chroma_offset`, so the
//! image is never converted to planes.
//!
//! Three tasks work on different frames at once: the USB loop copies a frame from the
//! isochronous ring into a free input buffer, `jpeg_task` decodes, draws and encodes it into
//! a free output buffer, and `udp_task` sends that. A frame that finds no free buffer is
//! dropped. All of the camera's 30 fps go out.
//!
//! A 720p decode takes 7-12 ms, about 1 ms per 36 KB of the camera's JPEG: the codec's
//! Huffman decoder sets the pace. The encode takes about 7.5 ms. The codec's DMA uses HPDMA1
//! channels 12 and 13, whose 64-byte FIFOs allow 32-byte bursts; on channels 0-11 the encode
//! takes twice as long.
//!
//! Build with `DEFMT_LOG=info`: under `probe-rs run`, the trace logging of the default
//! `.cargo/config.toml` stalls the CPU on the debug probe, and most frames are lost.

use core::fmt::Write as _;

use cortex_m::peripheral::MPU;
use defmt::*;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_net::udp::UdpSocket;
use embassy_net::wire::{IpCidr, Ipv4Addr, Ipv4Cidr, ListenSocketAddr, SocketAddr};
use embassy_net::{Stack, StackStorage, StaticPool};
use embassy_stm32::eth::{Ethernet, GenericPhy, PacketQueue, Sma};
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::i2c::I2c;
use embassy_stm32::jpeg::{ColorSpace, EncodeConfig, ImageInfo, Jpeg};
use embassy_stm32::mode::Async;
use embassy_stm32::peripherals::{ETH_SMA, ETH1, JPEG};
use embassy_stm32::rcc::mux::Otgphysel;
use embassy_stm32::rcc::{
    CpuClk, Hse, HseMode, Hsediv2sel, IcConfig, Icint, Icsel, Pll, Plldivm, Pllpdiv, Pllsel, SupplyConfig, SysClk,
};
use embassy_stm32::time::Hertz;
use embassy_stm32::usb::{HostDriver, HostInterruptHandler};
use embassy_stm32::{Config, bind_interrupts, eth, peripherals};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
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
    JPEG => embassy_stm32::jpeg::InterruptHandler<JPEG>;
    HPDMA1_CHANNEL12 => embassy_stm32::dma::InterruptHandler<peripherals::HPDMA1_CH12>;
    HPDMA1_CHANNEL13 => embassy_stm32::dma::InterruptHandler<peripherals::HPDMA1_CH13>;
    ETH1 => eth::InterruptHandler<ETH1>;
});

type Device = Ethernet<'static, ETH1, GenericPhy<Sma<'static, ETH_SMA>>>;

const LOCAL_IP: Ipv4Addr = Ipv4Addr::new(192, 168, 137, 2);
const PEER_IP: Ipv4Addr = Ipv4Addr::new(192, 168, 137, 1);
const UDP_PORT: u16 = 5000;
/// Bytes of a frame per datagram: 1500 - 20 (IPv4) - 8 (UDP) - 12 (header).
const CHUNK: usize = 1460;

/// The frame size to stream, MJPEG.
const WIDTH: u16 = 1280;
const HEIGHT: u16 = 720;
/// Quality of the encoded frames, 1..=100.
const QUALITY: u8 = 80;

/// The decoded image, MCU-ordered: 1280x720 4:2:0 takes 1.32 MB, in AXISRAM3..6.
const MCU_BUF: usize = 0x3420_0000;
const MCU_LEN: usize = 1280 * 720 * 3 / 2;
/// The two input buffers, for the camera's JPEG frames: after the MCU buffer, the rest of
/// AXISRAM6 with the cache AXI RAM after it; and FLEXRAM with AXISRAM1 after it. The
/// camera's 1280x720 frames take up to about 700 KB on a detailed scene.
const IN_BUFS: [usize; 2] = [0x3435_2000, 0x3400_0000];
const IN_LEN: usize = 696 * 1024;
/// The isochronous ring, in the first 512 KB of AXISRAM2, which `memory.x` leaves free: a
/// 3104-byte slot per microframe, so it holds about 12 ms of the stream. While the codec
/// decodes, its interrupt feeds the input and leaves the USB loop little CPU time for about
/// 8 ms.
const RING_BASE: usize = 0x3410_0000;
const RING_LEN: usize = 384 * 1024;
/// The two output buffers, for the encoded frames, in the rest of AXISRAM1.
const OUT_BUFS: [usize; 2] = [IN_BUFS[1] + IN_LEN, IN_BUFS[1] + IN_LEN + OUT_LEN];
const OUT_LEN: usize = 164 * 1024;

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

/// Camera frames for `jpeg_task`.
static TO_DECODE: Channel<CriticalSectionRawMutex, Frame, 2> = Channel::new();
/// The input buffers `jpeg_task` is done with.
static FREE_IN: Channel<CriticalSectionRawMutex, usize, 2> = Channel::new();
/// Encoded frames for `udp_task`.
static TO_SEND: Channel<CriticalSectionRawMutex, Frame, 2> = Channel::new();
/// The output buffers `udp_task` is done with.
static FREE_OUT: Channel<CriticalSectionRawMutex, usize, 2> = Channel::new();

/// `len` bytes at `addr`, in one of the buffers above.
///
/// Safety: the buffer must be owned by the caller: taken from a `FREE_*` channel or received
/// in a `Frame`, and not handed on yet.
unsafe fn buf(addr: usize, len: usize) -> &'static mut [u8] {
    unsafe { core::slice::from_raw_parts_mut(addr as *mut u8, len) }
}

/// Keep the stack running.
#[embassy_executor::task]
async fn net_task(mut runner: embassy_net::Runner<'static>) -> ! {
    runner.run().await
}

/// Decode the camera frames, draw the overlay and encode them again.
#[embassy_executor::task]
async fn jpeg_task(mut codec: Jpeg<'static, JPEG, Async>) -> ! {
    let mcu = unsafe { buf(MCU_BUF, MCU_LEN) };
    let (mut done, mut fps, mut t0) = (0u32, 0u32, Instant::now());
    let (mut bad, mut dropped, mut busy) = (0u32, 0u32, Duration::from_ticks(0));
    let mut quality = QUALITY;
    loop {
        let frame = TO_DECODE.receive().await;
        let start = Instant::now();
        let jpeg = unsafe { buf(IN_BUFS[frame.buf], frame.len) };
        let decoded = match ImageInfo::parse(jpeg) {
            Ok(info) if info.color_space == ColorSpace::YCbCr && info.mcu_buffer_len() <= MCU_LEN => {
                codec.decode(jpeg, mcu).await
            }
            Ok(_) => Err(embassy_stm32::jpeg::Error::Unsupported),
            Err(e) => Err(e),
        };
        unwrap!(FREE_IN.try_send(frame.buf));
        let info = match decoded {
            Ok(info) => info,
            Err(e) => {
                warn!("decode failed: {:?}", e);
                bad += 1;
                continue;
            }
        };
        let decode_time = start.elapsed();

        draw_overlay(&info, mcu, frame.number, fps);

        let Ok(out) = FREE_OUT.try_receive() else {
            // Both output buffers are still being sent.
            dropped += 1;
            continue;
        };
        let cfg = EncodeConfig {
            width: info.width,
            height: info.height,
            color_space: info.color_space,
            subsampling: info.subsampling,
            quality,
        };
        let dst = unsafe { buf(OUT_BUFS[out], OUT_LEN) };
        let encode_start = Instant::now();
        let result = codec.encode(&mcu[..info.mcu_buffer_len()], &cfg, dst).await;
        let encode_time = encode_start.elapsed();
        match result {
            Ok(len) => {
                let number = frame.number;
                unwrap!(TO_SEND.try_send(Frame { buf: out, len, number }));
                done += 1;
            }
            Err(e) => {
                warn!("encode failed at quality {}: {:?}", quality, e);
                if e == embassy_stm32::jpeg::Error::OutputTooSmall {
                    // Too much detail for the buffer: encode the next frames smaller.
                    quality = (quality - 5).max(10);
                }
                unwrap!(FREE_OUT.try_send(out));
                bad += 1;
            }
        }
        busy += start.elapsed();
        if t0.elapsed().as_millis() >= 1000 {
            info!(
                "{} fps out, {} bad, {} dropped; codec busy {} ms/s, last decode {} us, encode {} us",
                done,
                bad,
                dropped,
                busy.as_millis(),
                decode_time.as_micros(),
                encode_time.as_micros()
            );
            fps = done;
            (done, bad, dropped, busy, t0) = (0, 0, 0, Duration::from_ticks(0), Instant::now());
        }
    }
}

/// Send the encoded frames, then give their buffers back.
#[embassy_executor::task]
async fn udp_task(stack: Stack<'static>) -> ! {
    let mut socket = unwrap!(UdpSocket::new(stack));
    unwrap!(socket.bind(UDP_PORT, ListenSocketAddr::UNSPECIFIED));
    let peer = SocketAddr::new(PEER_IP.into(), UDP_PORT);
    let mut datagram = [0u8; 12 + CHUNK];
    let (mut bytes, mut t0) = (0usize, Instant::now());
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
        bytes += frame.len;
        if t0.elapsed().as_millis() >= 1000 {
            info!("sent {} kB/s", bytes / 1024);
            (bytes, t0) = (0, Instant::now());
        }
    }
}

// ===== Overlay =====

/// Luma and chroma of the overlay colors.
const WHITE: (u8, u8, u8) = (235, 128, 128);
const BLACK: (u8, u8, u8) = (16, 128, 128);
const RED: (u8, u8, u8) = (81, 90, 240);
/// Glyph scale: 5x7 glyphs drawn at 15x21 pixels.
const SCALE: usize = 3;
/// Size of the moving box, and the width of its border.
const BOX: (usize, usize, usize) = (160, 120, 6);

/// Draw the overlay into the MCU-ordered image: a text line at the top left with the uptime,
/// the frame number and the output frame rate, and a box that bounces around the image.
fn draw_overlay(info: &ImageInfo, mcu: &mut [u8], number: u32, fps: u32) {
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
    fill(info, mcu, 16, 16, tw, th, BLACK);
    draw_text(info, mcu, 16 + SCALE, 16 + SCALE, &text, WHITE);

    let (w, h) = (info.width as usize, info.height as usize);
    let x = bounce(number as usize * 7, w - BOX.0);
    let y = bounce(number as usize * 5, h - BOX.1);
    let (bw, bh, b) = BOX;
    fill(info, mcu, x, y, bw, b, RED);
    fill(info, mcu, x, y + bh - b, bw, b, RED);
    fill(info, mcu, x, y, b, bh, RED);
    fill(info, mcu, x + bw - b, y, b, bh, RED);
}

/// `t` folded back and forth into `0..=max`.
fn bounce(t: usize, max: usize) -> usize {
    let t = t % (2 * max);
    if t <= max { t } else { 2 * max - t }
}

/// Paint the rectangle at `(x0, y0)`, clipped to the image.
fn fill(info: &ImageInfo, mcu: &mut [u8], x0: usize, y0: usize, w: usize, h: usize, color: (u8, u8, u8)) {
    fill_luma(info, mcu, x0, y0, w, h, color.0);
    // One Cb and one Cr sample per `sx` x `sy` pixels.
    let (sx, sy) = (info.mcu_width() / 8, info.mcu_height() / 8);
    let (x1, y1) = ((x0 + w).min(info.width as usize), (y0 + h).min(info.height as usize));
    for y in (y0 / sy * sy..y1).step_by(sy) {
        for x in (x0 / sx * sx..x1).step_by(sx) {
            let c = info.chroma_offset(x, y);
            mcu[c] = color.1;
            mcu[c + 64] = color.2;
        }
    }
}

/// Draw `text` with its top left corner at `(x0, y0)`. Only the luma changes, so the text
/// takes the chroma of what is under it.
fn draw_text(info: &ImageInfo, mcu: &mut [u8], x0: usize, y0: usize, text: &str, color: (u8, u8, u8)) {
    for (i, c) in text.bytes().enumerate() {
        let gx = x0 + i * 6 * SCALE;
        for (row, bits) in glyph(c).iter().enumerate() {
            for col in 0..5 {
                if bits & (0x10 >> col) != 0 {
                    fill_luma(info, mcu, gx + col * SCALE, y0 + row * SCALE, SCALE, SCALE, color.0);
                }
            }
        }
    }
}

/// Paint the luma of the rectangle at `(x0, y0)`, clipped to the image: a row of a block at a
/// time, as those are contiguous.
fn fill_luma(info: &ImageInfo, mcu: &mut [u8], x0: usize, y0: usize, w: usize, h: usize, luma: u8) {
    let (x1, y1) = ((x0 + w).min(info.width as usize), (y0 + h).min(info.height as usize));
    for y in y0..y1 {
        let mut x = x0;
        while x < x1 {
            let n = (8 - x % 8).min(x1 - x);
            let at = info.luma_offset(x, y);
            mcu[at..at + n].fill(luma);
            x += n;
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

/// ARMv8-M MPU regions are 32-byte granular.
#[repr(C, align(32))]
struct Aligned<T>(T);

/// Make `[base, base + len)` Normal non-cacheable with MPU region 0, and enable the MPU with
/// the default map for the rest. `base` must be 32-byte aligned.
fn configure_noncacheable(mpu: &mut MPU, base: u32, len: usize) {
    const MAIR_NORMAL_NC: u32 = 0x44;
    let limit = base + len as u32 - 1;
    unsafe {
        mpu.ctrl.write(0);
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
        // Attribute 0: Normal, non-cacheable.
        let mair0 = mpu.mair[0].read();
        mpu.mair[0].write((mair0 & !0xFF) | MAIR_NORMAL_NC);
        mpu.rnr.write(0);
        // BASE | SH = non-shareable | AP = read/write at any privilege | XN.
        mpu.rbar.write((base & !0x1F) | (0b01 << 1) | 1);
        // LIMIT | AttrIndx = 0 | EN.
        mpu.rlar.write((limit & !0x1F) | 1);
        // PRIVDEFENA | ENABLE.
        mpu.ctrl.write((1 << 2) | 1);
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    // the N6 bootloader boots the app with interrupts disabled
    unsafe { cortex_m::interrupt::enable() }

    let mut cp = unwrap!(cortex_m::Peripherals::take());

    // The Ethernet descriptors, non-cacheable. Set up before the D-cache is on, so that it
    // holds none of their lines.
    static PACKETS: StaticCell<Aligned<PacketQueue<8, 8>>> = StaticCell::new();
    let packets = PACKETS.init(Aligned(PacketQueue::new()));
    configure_noncacheable(&mut cp.MPU, packets as *const _ as u32, core::mem::size_of_val(packets));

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

    // Ethernet: the LAN8742A PHY at address 0, over RMII.
    let mac_addr = [0x00, 0x00, 0xDE, 0xCA, 0xFF, 0xEE];
    let device = unwrap!(Ethernet::new(
        &mut packets.0,
        p.ETH1,
        p.PF7,  // RMII_REF_CLK
        p.PF10, // RMII_CRS_DV
        p.PF14, // RMII_RXD0
        p.PF15, // RMII_RXD1
        p.PF12, // RMII_TXD0
        p.PF13, // RMII_TXD1
        p.PF11, // RMII_TX_EN
        mac_addr,
        p.ETH_SMA,
        p.PF4,  // MDIO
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
    for b in 0..2 {
        unwrap!(FREE_IN.try_send(b));
        unwrap!(FREE_OUT.try_send(b));
    }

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

    // These RAMs are off after reset.
    embassy_stm32::pac::RCC.memenr().modify(|w| {
        w.set_axisram3en(true);
        w.set_axisram4en(true);
        w.set_axisram5en(true);
        w.set_axisram6en(true);
        w.set_cacheaxiramen(true);
        w.set_flexramen(true);
        w.set_axisram1en(true);
    });

    // The codec's DMA channels: secure, with the CPU's CID, else the RISAFs drop their
    // accesses to the SRAM.
    for ch in [12, 13] {
        embassy_stm32::rcc::promote_hpdma1_channel(ch);
        embassy_stm32::rcc::promote_hpdma1_channel_cid(ch);
    }
    let codec = Jpeg::new(p.JPEG, p.HPDMA1_CH12, p.HPDMA1_CH13, Irqs);
    spawner.spawn(unwrap!(jpeg_task(codec)));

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
            // Copy the frame into a free input buffer, or drop it if there is none.
            let input = FREE_IN.try_receive().ok();
            let result = match input {
                Some(b) => {
                    let dst = unsafe { buf(IN_BUFS[b], IN_LEN) };
                    stream
                        .read_frame_with(IN_LEN, async |at, data| dst[at..at + data.len()].copy_from_slice(data))
                        .await
                }
                None => stream.read_frame_with(IN_LEN, async |_, _| {}).await,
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
