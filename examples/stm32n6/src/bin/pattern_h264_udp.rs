#![no_std]
#![no_main]

//! Test pattern → overlay → H.264 encoder (VENC) → Ethernet, on the NUCLEO-N657X0-Q.
//!
//! Draws a 1920x1080 test pattern at 30 fps: colour bars at 75 %, a luma ramp and a black and
//! white checkerboard, which scroll sideways, draws the uptime, the frame number, the frame
//! rate and a moving box into it, encodes it to H.264 with the VENC and sends the Annex B byte
//! stream over the on-board Ethernet port as UDP datagrams, like `usb_host_uvc_udp.rs` (see
//! there for the protocol and the addresses). Watch it with:
//!
//! ```text
//! python3 uvc-udp-recv.py --mjpeg | ffplay -fflags nobuffer -flags low_delay -framedrop \
//!     -probesize 32 -analyzeduration 0 -framerate 60 -f h264 -i -
//! ```
//!
//! The DCMIPP of the N6 has no test pattern generator, so the CPU draws the pattern. No frame
//! is ever whole: the CPU draws it a band of 16 lines at a time into the encoder's input
//! ring, NV12, and the encoder reads each band as soon as it is drawn (`RowFrame::push`).
//!
//! Every frame is an IDR frame, as the encoder keeps no reference frames, which would take
//! 6 MB. The QP keeps the frames near `TARGET`.
//!
//! Build with `DEFMT_LOG=info`: the trace logging of the default `.cargo/config.toml` stalls
//! the CPU on the debug probe.

#[path = "../overlay.rs"]
mod overlay;

use cortex_m::peripheral::MPU;
use cortex_m_rt::entry;
use defmt::*;
use defmt_rtt as _;
use embassy_executor::{Executor, Spawner};
use embassy_net::udp::UdpSocket;
use embassy_net::wire::{IpCidr, Ipv4Addr, Ipv4Cidr, ListenSocketAddr, SocketAddr};
use embassy_net::{Stack, StackStorage, StaticPool};
use embassy_stm32::eth::{Ethernet, GenericPhy, PacketQueue, Sma};
use embassy_stm32::peripherals::{ETH_SMA, ETH1};
use embassy_stm32::rcc::{CpuClk, IcConfig, Icint, Icsel, Pll, Plldivm, Pllpdiv, Pllsel, SupplyConfig, SysClk};
use embassy_stm32::venc::{Entropy, FrameType, H264Config, H264Mode, Nv12Ring, Venc};
use embassy_stm32::{Config, Peripherals, bind_interrupts, eth, pac, peripherals, venc};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Instant, Ticker};
use panic_probe as _;
use static_cell::{ConstStaticCell, StaticCell};

use crate::overlay::Overlay;

bind_interrupts!(struct Irqs {
    ETH1 => eth::InterruptHandler<ETH1>;
    VENC => venc::InterruptHandler<peripherals::VENC>;
});

type Device = Ethernet<'static, ETH1, GenericPhy<Sma<'static, ETH_SMA>>>;
type Encoder = Venc<'static, peripherals::VENC, H264Mode<'static>>;

const LOCAL_IP: Ipv4Addr = Ipv4Addr::new(192, 168, 137, 2);
const PEER_IP: Ipv4Addr = Ipv4Addr::new(192, 168, 137, 1);
const UDP_PORT: u16 = 5000;
/// Payload bytes per datagram, after the 12-byte header: one Ethernet frame each.
const CHUNK: usize = 1460;

const WIDTH: u16 = 1920;
const HEIGHT: u16 = 1080;
const W: usize = WIDTH as usize;
const H: usize = HEIGHT as usize;
const FPS: u32 = 30;

const ENTROPY: Entropy = Entropy::Cabac;
const QP: u8 = 30;
const QP_MIN: u8 = 20;
const QP_MAX: u8 = 45;
/// Bytes per frame the QP aims for: about 24 Mbit/s.
const TARGET: usize = 100 * 1024;

// Memory, all in AXISRAM3..6 behind RISAF6, which the VENC reaches.
const MB_INFO: usize = 0x3420_0000;
const MB_INFO_LEN: usize = H264Mode::intra_buffer_len(WIDTH, HEIGHT, ENTROPY);
/// The encoder's input ring: two bands of 16 lines, NV12.
const DEPTH: u16 = 1;
const VRING: usize = (MB_INFO + MB_INFO_LEN).next_multiple_of(4096);
const VRING_Y_LEN: usize = Nv12Ring::y_len(WIDTH, DEPTH);
const VRING_UV_LEN: usize = Nv12Ring::uv_len(WIDTH, DEPTH);
const OUT_BUFS: [usize; 2] = [OUT_BASE, OUT_BASE + OUT_LEN];
const OUT_BASE: usize = VRING + VRING_Y_LEN + VRING_UV_LEN;
const OUT_LEN: usize = 256 * 1024;
const _: () = core::assert!(OUT_BUFS[1] + OUT_LEN <= 0x343C_0000);

/// An encoded frame in buffer `buf` of `OUT_BUFS`.
#[derive(Format)]
struct Frame {
    buf: usize,
    len: usize,
    number: u32,
}

/// Encoded frames for `udp_task`.
static TO_SEND: Channel<CriticalSectionRawMutex, Frame, 2> = Channel::new();
/// The output buffers `udp_task` is done with.
static FREE_OUT: Channel<CriticalSectionRawMutex, usize, 2> = Channel::new();

/// `len` bytes at `addr`, in one of the buffers above.
///
/// Safety: the buffer must be owned by the caller: taken from `FREE_OUT` or received in a
/// `Frame`, and not handed on yet, or used by nothing else.
unsafe fn buf(addr: usize, len: usize) -> &'static mut [u8] {
    unsafe { core::slice::from_raw_parts_mut(addr as *mut u8, len) }
}

// ===== Pattern =====

/// Y, Cb, Cr of the 75 % colour bars, BT.601 limited range: white, yellow, cyan, green,
/// magenta, red, blue.
const BARS: [(u8, u8, u8); 7] = [
    (180, 128, 128),
    (162, 44, 142),
    (131, 156, 44),
    (112, 72, 58),
    (84, 184, 198),
    (65, 100, 212),
    (35, 212, 114),
];
/// The pattern's sections: the bars down to `RAMP_TOP`, the ramp down to `CHECKS_TOP`, then
/// the checkerboard.
const RAMP_TOP: usize = H * 2 / 3;
const CHECKS_TOP: usize = H * 5 / 6;
/// Size of a square of the checkerboard.
const CHECK: usize = 30;
/// Pixels the pattern scrolls per frame.
const SPEED: usize = 4;

/// A line of each section of the pattern, for one frame: luma and interleaved chroma.
struct Pattern {
    bars: ([u8; W], [u8; W]),
    ramp: ([u8; W], [u8; W]),
    /// The two rows of the checkerboard.
    checks: [[u8; W]; 2],
    /// Neutral chroma.
    gray: [u8; W],
}

impl Pattern {
    const fn new() -> Self {
        Self {
            bars: ([0; W], [0; W]),
            ramp: ([0; W], [0; W]),
            checks: [[0; W]; 2],
            gray: [128; W],
        }
    }

    /// Draw the lines of frame `number`.
    fn set_frame(&mut self, number: u32) {
        let shift = number as usize * SPEED;
        for x in 0..W {
            let sx = (x + shift) % W;
            let (y, cb, cr) = BARS[sx * BARS.len() / W];
            self.bars.0[x] = y;
            self.bars.1[x] = if x % 2 == 0 { cb } else { cr };
            self.ramp.0[x] = 16 + (219 * ((x + W - shift % W) % W) / (W - 1)) as u8;
            self.ramp.1[x] = 128;
            let check = (x + shift) / CHECK % 2 == 0;
            self.checks[0][x] = if check { 235 } else { 16 };
            self.checks[1][x] = if check { 16 } else { 235 };
        }
    }

    /// Draw the band of 16 lines from line `top`: its luma in `y` and its chroma in `uv`, `W`
    /// bytes per line.
    fn draw(&self, top: usize, y: &mut [u8], uv: &mut [u8]) {
        for (i, line) in y.chunks_exact_mut(W).enumerate() {
            let row = top + i;
            if row >= H {
                break;
            }
            line.copy_from_slice(match row {
                r if r < RAMP_TOP => &self.bars.0,
                r if r < CHECKS_TOP => &self.ramp.0,
                r => &self.checks[(r - CHECKS_TOP) / CHECK % 2],
            });
        }
        for (i, line) in uv.chunks_exact_mut(W).enumerate() {
            let row = top + 2 * i;
            if row >= H {
                break;
            }
            line.copy_from_slice(if row < RAMP_TOP { &self.bars.1 } else { &self.gray });
        }
    }
}

// ===== Encode =====

/// Draw and encode the frames, at `FPS`, forever.
#[embassy_executor::task]
async fn video_task(mut enc: Encoder) -> ! {
    info!("encoder ready, H.264 level {}", enc.level());
    // Safety: the ring is outside every section in memory.x and used by nothing else.
    let (y, uv) = unsafe { (buf(VRING, VRING_Y_LEN), buf(VRING + VRING_Y_LEN, VRING_UV_LEN)) };
    let mut vring = Nv12Ring::new(y, uv, DEPTH);
    static PATTERN: StaticCell<Pattern> = StaticCell::new();
    let pattern = PATTERN.init(Pattern::new());

    let mut rc = RateControl { qp: QP };
    let mut stats = Stats::default();
    let mut ticker = Ticker::every(Duration::from_hz(FPS as u64));
    let mut number = 0u32;
    loop {
        ticker.next().await;
        let out = FREE_OUT.receive().await;
        number += 1;
        let t0 = Instant::now();
        pattern.set_frame(number);
        let overlay = Overlay::new(W, H, number, stats.fps);
        unwrap!(enc.set_qp(rc.qp));
        // Safety: taken from `FREE_OUT`.
        let dst = unsafe { buf(OUT_BUFS[out], OUT_LEN) };
        let result = enc
            .encode_rows(&mut vring, FrameType::Idr, dst, async |row, y, uv| {
                let top = row as usize * 16;
                pattern.draw(top, y, uv);
                overlay.draw(top, y, uv);
            })
            .await;
        stats.frame(&result, rc.qp, (Instant::now() - t0).as_micros() as u32);
        rc.done(&result);
        match result {
            Ok(len) => unwrap!(TO_SEND.try_send(Frame { buf: out, len, number })),
            Err(e) => {
                warn!("frame {}: {:?}", number, e);
                unwrap!(FREE_OUT.try_send(out));
            }
        }
        stats.log();
    }
}

/// Keeps the frames near `TARGET` bytes: one QP step is about 12 % of the size.
struct RateControl {
    qp: u8,
}

impl RateControl {
    fn done(&mut self, result: &Result<usize, venc::Error>) {
        let step: i8 = match result {
            Ok(len) if *len > TARGET * 2 => 3,
            Ok(len) if *len > TARGET * 5 / 4 => 1,
            Ok(len) if *len < TARGET / 2 => -2,
            Ok(len) if *len < TARGET * 4 / 5 => -1,
            Ok(_) => 0,
            Err(venc::Error::OutputFull) => 4,
            Err(_) => 0,
        };
        self.qp = self.qp.saturating_add_signed(step).clamp(QP_MIN, QP_MAX);
    }
}

/// Frame counts of the last second.
#[derive(Default)]
struct Stats {
    since: Option<Instant>,
    /// The frame rate of the second before.
    fps: u32,
    frames: u32,
    errors: u32,
    bytes: usize,
    qp: u8,
    last_us: u32,
    max_us: u32,
}

impl Stats {
    fn frame(&mut self, result: &Result<usize, venc::Error>, qp: u8, us: u32) {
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
            info!(
                "video: {} fps, {} bad, {} kbit/s, QP {}; frame {} us, max {} us",
                self.frames,
                self.errors,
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

// ===== Network =====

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

/// Bring up the encoder and the network.
#[embassy_executor::task]
async fn main_task(spawner: Spawner, p: Peripherals, packets: &'static mut PacketQueue<8, 8>) {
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
    let (stack, runner) = Stack::new(STACK.init(StackStorage::new()), POOL.take(), 0x0123_4567_89ab_cdef);
    static DEVICE: StaticCell<Device> = StaticCell::new();
    let iface = unwrap!(stack.add_iface_borrowed(DEVICE.init(device)));
    unwrap!(iface.add_ip_addr(IpCidr::V4(Ipv4Cidr::new(LOCAL_IP, 24))));
    spawner.spawn(unwrap!(net_task(runner)));
    iface.wait_link_up().await;
    info!("link up, {} -> {}:{}", LOCAL_IP, PEER_IP, UDP_PORT);
    spawner.spawn(unwrap!(udp_task(stack)));
    spawner.spawn(unwrap!(video_task(enc)));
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

    // The Ethernet descriptors and the encoder's input ring, non-cacheable: the CPU draws
    // straight into the ring, with nothing to clean. Set up before the D-cache is on, so that
    // it holds none of their lines.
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
        w.set_axisram3en(true);
        w.set_axisram4en(true);
        w.set_axisram5en(true);
        w.set_axisram6en(true);
    });

    for b in 0..2 {
        unwrap!(FREE_OUT.try_send(b));
    }

    static THREAD: StaticCell<Executor> = StaticCell::new();
    THREAD
        .init(Executor::new())
        .run(|spawner| spawner.spawn(unwrap!(main_task(spawner, p, &mut packets.0))))
}
