#![no_std]
#![no_main]

//! Camera → ISP → H.264 encoder (VENC) → Ethernet, on the STM32N6570-DK with the MB1854
//! camera module (Sony IMX335).
//!
//! The sensor sends 2592x1944 raw Bayer at 30 fps over MIPI CSI-2. Pipe1 of the DCMIPP turns
//! it into 1920x1080 NV12 with its ISP: black level, white balance gains, demosaicing, crop to
//! 16:9, downsize, gamma and conversion to YUV. `isp.rs` steers the sensor's exposure and the
//! white balance from the statistics the ISP collects over each frame.
//!
//! A whole 1080p frame takes 3 MB in NV12, so no frame is ever whole in memory: Pipe1 writes
//! into a ring of 128 lines (`Pipe1::start_streaming`), which the encoder reads 16 lines at a
//! time as Pipe1 finishes them (`RowFrame::push_written`). The CPU touches no pixel.
//!
//! Every frame is an IDR frame, as the encoder keeps no reference frames, which would take
//! 6 MB. The QP keeps the frames near `TARGET`. The H.264 Annex B byte stream goes over the
//! Ethernet port as UDP datagrams, like `usb_host_uvc_udp.rs` (see there for the protocol),
//! from 192.168.137.2 to 192.168.137.1, port 5000. Watch it with:
//!
//! ```text
//! python3 uvc-udp-recv.py --mjpeg | ffplay -fflags nobuffer -flags low_delay -framedrop \
//!     -probesize 32 -analyzeduration 0 -framerate 60 -f h264 -i -
//! ```
//!
//! The capture and the encode run in an `InterruptExecutor`, ahead of the network and the
//! sensor control in thread mode.
//!
//! Build with `DEFMT_LOG=info`: the trace logging of the default `.cargo/config.toml` stalls
//! the CPU on the debug probe.

#[path = "../imx335.rs"]
mod imx335;
#[path = "../isp.rs"]
mod isp;

use cortex_m::peripheral::MPU;
use cortex_m_rt::entry;
use defmt::*;
use defmt_rtt as _;
use embassy_executor::{Executor, InterruptExecutor, Spawner};
use embassy_net::udp::UdpSocket;
use embassy_net::wire::{IpCidr, Ipv4Addr, Ipv4Cidr, ListenSocketAddr, SocketAddr};
use embassy_net::{Stack, StackStorage, StaticPool};
use embassy_stm32::csi::{self, Csi, LaneCount};
use embassy_stm32::dcmipp::{
    self, BayerPattern, CropConfig, Dcmipp, DemosaicFilters, DownsizeConfig, InputSource, Pipe1, Pipe1Config,
    PixelFormat, RgbGains,
};
use embassy_stm32::eth::{Ethernet, GenericPhy, PacketQueue, Sma};
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::i2c::I2c;
use embassy_stm32::interrupt::{InterruptExt, Priority};
use embassy_stm32::peripherals::{DCMIPP, ETH_SMA, ETH1};
use embassy_stm32::rcc::mux::Dcmippsel;
use embassy_stm32::rcc::{CpuClk, IcConfig, Icint, Icsel, Pll, Plldivm, Pllpdiv, Pllsel, SupplyConfig, SysClk};
use embassy_stm32::rif::{RifMaster, RifMasterAttributes, RifPeripheral, RifPeripheralAttributes};
use embassy_stm32::time::Hertz;
use embassy_stm32::venc::{Entropy, FrameType, H264Config, H264Mode, Nv12Ring, Venc};
use embassy_stm32::{Config, Peripherals, bind_interrupts, eth, interrupt, pac, peripherals, venc};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer};
use panic_probe as _;
use static_cell::{ConstStaticCell, StaticCell};

use crate::imx335::Imx335;
use crate::isp::{Exposure, Isp, Limits, Tuning};

bind_interrupts!(struct Irqs {
    ETH1 => eth::InterruptHandler<ETH1>;
    VENC => venc::InterruptHandler<peripherals::VENC>;
    CSI => csi::InterruptHandler<peripherals::CSI>;
    DCMIPP => dcmipp::InterruptHandler<DCMIPP>;
});

type Device = Ethernet<'static, ETH1, GenericPhy<Sma<'static, ETH_SMA>>>;
type Encoder = Venc<'static, peripherals::VENC, H264Mode<'static>>;

const LOCAL_IP: Ipv4Addr = Ipv4Addr::new(192, 168, 137, 2);
const PEER_IP: Ipv4Addr = Ipv4Addr::new(192, 168, 137, 1);
const UDP_PORT: u16 = 5000;
/// Payload bytes per datagram, after the 12-byte header: one Ethernet frame each.
const CHUNK: usize = 1460;

const SENSOR_W: u16 = 2592;
const SENSOR_H: u16 = 1944;
/// The 16:9 band of the sensor, which Pipe1 downsizes to the output.
const CROP_H: u16 = SENSOR_W / 16 * 9;
const WIDTH: u16 = 1920;
const HEIGHT: u16 = 1080;
const FPS: u32 = 30;
/// MIPI CSI-2 data rate per lane: the IMX335 2-lane RAW10 mode with a 24 MHz INCK.
const CSI_RATE_MBPS: u32 = 1600;
/// Macroblock rows of a frame.
const ROWS: u32 = HEIGHT.div_ceil(16) as u32;

const ENTROPY: Entropy = Entropy::Cabac;
const QP: u8 = 30;
const QP_MIN: u8 = 20;
const QP_MAX: u8 = 45;
/// Bytes per frame the QP aims for: about 24 Mbit/s.
const TARGET: usize = 100 * 1024;

// Memory, all in AXISRAM3..6 behind RISAF6, which the DCMIPP and the VENC reach.
const MB_INFO: usize = 0x3420_0000;
const MB_INFO_LEN: usize = H264Mode::intra_buffer_len(WIDTH, HEIGHT, ENTROPY);
/// The encoder's input ring: 8 macroblock rows, 128 lines, NV12, which Pipe1 writes.
const DEPTH: u16 = 4;
const RING_LINES: u16 = 32 * DEPTH;
const VRING: usize = (MB_INFO + MB_INFO_LEN).next_multiple_of(4096);
const VRING_Y_LEN: usize = Nv12Ring::y_len(WIDTH, DEPTH);
const VRING_UV_LEN: usize = Nv12Ring::uv_len(WIDTH, DEPTH);
const OUT_BUFS: [usize; 2] = [OUT_BASE, OUT_BASE + OUT_LEN];
const OUT_BASE: usize = VRING + VRING_Y_LEN + VRING_UV_LEN;
const OUT_LEN: usize = 256 * 1024;
const _: () = core::assert!(OUT_BUFS[1] + OUT_LEN <= 0x343C_0000);
const _: () = core::assert!(RING_LINES.is_power_of_two() && RING_LINES <= 128);

/// The IMX335's black level, in 8 bits: 50 in 10 bits, its default, which `isp_task` checks.
const BLACK_LEVEL: u8 = 12;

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
/// Pipe1 and the encoder, set up, from `isp_task` to `video_task`.
static VIDEO: Signal<CriticalSectionRawMutex, (Pipe1<'static, DCMIPP>, Encoder)> = Signal::new();
/// Pipe1 streams: the sensor may start.
static STREAMING: Signal<CriticalSectionRawMutex, ()> = Signal::new();
/// The statistics of the last frame, and its bad pixel count, for `isp_task`.
static STATS: Signal<CriticalSectionRawMutex, ([u32; 3], u16)> = Signal::new();
/// White balance gains from `isp_task`, for Pipe1.
static GAINS: Signal<CriticalSectionRawMutex, RgbGains> = Signal::new();

/// `len` bytes at `addr`, in one of the buffers above.
///
/// Safety: the buffer must be owned by the caller: taken from `FREE_OUT` or received in a
/// `Frame`, and not handed on yet, or used by nothing else.
unsafe fn buf(addr: usize, len: usize) -> &'static mut [u8] {
    unsafe { core::slice::from_raw_parts_mut(addr as *mut u8, len) }
}

// ===== Capture and encode =====

/// Encode the frames that Pipe1 streams, forever.
#[embassy_executor::task]
async fn video_task() -> ! {
    let (mut pipe1, mut enc) = VIDEO.wait().await;
    info!("encoder ready, H.264 level {}", enc.level());
    // Safety: the ring is outside every section in memory.x and used by nothing else. Only
    // Pipe1 writes it, and only the encoder reads it.
    let (y, uv) = unsafe { (buf(VRING, VRING_Y_LEN), buf(VRING + VRING_Y_LEN, VRING_UV_LEN)) };
    let planes = [y.as_mut_ptr(), uv.as_mut_ptr()];
    let mut vring = Nv12Ring::new(y, uv, DEPTH);
    // Safety: the ring lives forever, and nothing else uses it.
    unsafe { pipe1.start_streaming(planes, RING_LINES, 16) };
    STREAMING.signal(());

    let mut rc = RateControl { qp: QP };
    let mut stats = Stats::default();
    let mut next = 1u32;
    loop {
        let out = FREE_OUT.receive().await;
        // The start of the next frame, or of the one going on.
        let start = pipe1.wait_position(next, 0).await;
        let number = start.frame;
        next = number + 1;
        if start.events + 1 >= 2 * DEPTH as u32 {
            // Too late for this one: the encoder would start a ring behind.
            stats.late += 1;
            unwrap!(FREE_OUT.try_send(out));
            continue;
        }
        let t0 = Instant::now();
        unwrap!(enc.set_qp(rc.qp));
        // Safety: taken from `FREE_OUT`.
        let dst = unsafe { buf(OUT_BUFS[out], OUT_LEN) };
        let result = encode(&mut pipe1, &mut enc, &mut vring, dst, number).await;
        let t1 = Instant::now();
        let pos = pipe1.position();
        if pos.frame == number && pos.done {
            let bad_pixels = pipe1.bad_pixel_count();
            STATS.signal((pipe1.statistics(), bad_pixels));
        }
        if let Some(g) = GAINS.try_take() {
            pipe1.set_exposure(Some(g));
        }
        stats.frame(&result, rc.qp, (t1 - t0).as_micros() as u32);
        rc.done(&result);
        match result {
            Ok(len) => unwrap!(TO_SEND.try_send(Frame { buf: out, len, number })),
            Err(e) => {
                if stats.errors < 5 {
                    warn!("frame {}: {:?}", number, e);
                }
                unwrap!(FREE_OUT.try_send(out));
            }
        }
        stats.log();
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

/// Encode frame `number` from the ring as Pipe1 writes it.
async fn encode(
    pipe1: &mut Pipe1<'static, DCMIPP>,
    enc: &mut Encoder,
    vring: &mut Nv12Ring<'_>,
    dst: &mut [u8],
    number: u32,
) -> Result<usize, Failed> {
    let mut frame = enc.begin_rows(vring, FrameType::Idr, dst).map_err(Failed::Encoder)?;
    let mut overrun = false;
    for row in 0..ROWS {
        let pos = pipe1.wait_position(number, row + 1).await;
        if pos.frame != number {
            return Err(Failed::Lost);
        }
        // The encoder ends the frame on what Pipe1 wrote: stopping it in the middle of a
        // frame could hang the bus.
        overrun |= pos.overrun;
        frame.push_written().map_err(Failed::Encoder)?;
    }
    let len = frame.finish().await.map_err(Failed::Encoder)?;
    if overrun { Err(Failed::Overrun) } else { Ok(len) }
}

/// Keeps the frames near `TARGET` bytes: one QP step is about 12 % of the size.
struct RateControl {
    qp: u8,
}

impl RateControl {
    fn done(&mut self, result: &Result<usize, Failed>) {
        let step: i8 = match result {
            Ok(len) if *len > TARGET * 2 => 3,
            Ok(len) if *len > TARGET * 5 / 4 => 1,
            Ok(len) if *len < TARGET / 2 => -2,
            Ok(len) if *len < TARGET * 4 / 5 => -1,
            Ok(_) => 0,
            Err(Failed::Encoder(venc::Error::OutputFull)) => 4,
            Err(_) => 0,
        };
        self.qp = self.qp.saturating_add_signed(step).clamp(QP_MIN, QP_MAX);
    }
}

/// Frame counts of the last second.
#[derive(Default)]
struct Stats {
    since: Option<Instant>,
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

// ===== Network =====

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

/// Bring up the network, and hand the sensor and the encoder to `isp_task`.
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

    // Ethernet: the RTL8211 PHY over RGMII.
    let mac_addr = [0x00, 0x00, 0xDE, 0xCA, 0xFF, 0xEE];
    let device = unwrap!(Ethernet::new_rgmii(
        packets, p.ETH1, p.PF0,  // RGMII_GTX_CLK
        p.PF11, // RGMII_TX_CTL
        p.PF12, // RGMII_TXD0
        p.PF13, // RGMII_TXD1
        p.PG3,  // RGMII_TXD2
        p.PG4,  // RGMII_TXD3
        p.PF7,  // RGMII_RX_CLK
        p.PF10, // RGMII_RX_CTL
        p.PF14, // RGMII_RXD0
        p.PF15, // RGMII_RXD1
        p.PF8,  // RGMII_RXD2
        p.PF9,  // RGMII_RXD3
        p.PF2,  // RGMII_CLK125
        mac_addr, p.ETH_SMA, p.PD12, // MDIO
        p.PD1,  // MDC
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
    loop {
        Timer::after_secs(3600).await;
    }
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
        // The DK supplies VCORE from an external SMPS (UM3300 Table 6).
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

    for b in 0..2 {
        unwrap!(FREE_OUT.try_send(b));
    }

    // The capture and the encode preempt the network and the sensor control.
    interrupt::SPI5.set_priority(Priority::P6);
    let spawner = EXECUTOR.start(interrupt::SPI5);
    spawner.spawn(unwrap!(video_task()));

    static THREAD: StaticCell<Executor> = StaticCell::new();
    THREAD
        .init(Executor::new())
        .run(|spawner| spawner.spawn(unwrap!(main_task(spawner, p, &mut packets.0))))
}
