#![no_std]
#![no_main]

//! USB host to Ethernet: stream MJPEG frames from a UVC webcam on USB1_OTG_HS (NUCLEO-N657X0-Q,
//! USB Type-C connector CN8) and send them as UDP datagrams over the on-board Ethernet port.
//!
//! The board takes 192.168.137.2/24 and sends to 192.168.137.1:5000. Connect it directly to a
//! PC with that address and run `python3 uvc-udp-recv.py` to see the frame rate. To watch the
//! stream with little delay, give ffplay a frame rate above the camera's and no buffering:
//! `python3 uvc-udp-recv.py --mjpeg | ffplay -fflags nobuffer -flags low_delay -probesize 32
//! -analyzeduration 0 -framerate 60 -f mjpeg -i -`
//!
//! Every datagram starts with a 12-byte header, little-endian: the frame number, the offset of
//! the payload in the frame and the frame's length, all `u32`. Then come up to 1460 bytes of
//! the frame, so that a datagram fits a 1500-byte Ethernet frame.
//!
//! The camera side is `usb_host_uvc.rs`, see there. There are two frame buffers: HPDMA1
//! gathers a frame into a free one while `udp_task` sends the other. A frame that finds both
//! busy is dropped. At 1920x1080, the camera's 30 fps of MJPEG need more than the 100 Mbit/s
//! link, so only some of the frames go out.
//!
//! The Ethernet DMA isn't coherent with the D-cache: the descriptors (`PacketQueue`) are in a
//! non-cacheable MPU region, and the driver does the cache maintenance for the packet buffers,
//! which come from a pool aligned to the 32-byte cache line.

use cortex_m::peripheral::MPU;
use defmt::*;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_net::udp::UdpSocket;
use embassy_net::wire::{IpCidr, Ipv4Addr, Ipv4Cidr, ListenSocketAddr, SocketAddr};
use embassy_net::{Stack, StackStorage, StaticPool};
use embassy_stm32::dma::linked_list::{ItemConfig, LinearItem, LinkedListItem, Table};
use embassy_stm32::dma::{TransferCompleteMode, TransferOptions};
use embassy_stm32::eth::{Ethernet, GenericPhy, PacketQueue, Sma};
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::i2c::I2c;
use embassy_stm32::peripherals::{ETH_SMA, ETH1};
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
use embassy_usb::class::uvc::host::{FrameInfo, HeldPiece, UvcHost};
use embassy_usb::driver::host::UsbHostAllocator;
use embassy_usb::host::handler::{EnumerationInfo, HandlerEvent};
use embassy_usb::host::{BusHandle, BusRoute, BusState};
use panic_probe as _;
use static_cell::{ConstStaticCell, StaticCell};

bind_interrupts!(struct Irqs {
    USB1_OTG_HS => HostInterruptHandler<peripherals::USB1_OTG_HS>;
    HPDMA1_CHANNEL12 => embassy_stm32::dma::InterruptHandler<peripherals::HPDMA1_CH12>;
    ETH1 => eth::InterruptHandler<ETH1>;
});

type Device = Ethernet<'static, ETH1, GenericPhy<Sma<'static, ETH_SMA>>>;

const LOCAL_IP: Ipv4Addr = Ipv4Addr::new(192, 168, 137, 2);
const PEER_IP: Ipv4Addr = Ipv4Addr::new(192, 168, 137, 1);
const UDP_PORT: u16 = 5000;
/// Bytes of a frame per datagram: 1500 - 20 (IPv4) - 8 (UDP) - 12 (header).
const CHUNK: usize = 1460;

/// The frame size to stream, MJPEG. If the camera doesn't offer it, the largest MJPEG one.
const WIDTH: u16 = 1920;
const HEIGHT: u16 = 1080;

/// AXISRAM3..6 (4 x 448 KB) and the cache AXI RAM (256 KB), the largest contiguous RAM: the
/// isochronous ring, then a frame buffer. A frame takes a ring slot (3 KB) per microframe
/// whatever its size, 266 at 30 fps, and the ring holds those that come in while the DMA
/// gathers it too.
const RING_BASE: usize = 0x3420_0000;
const RING_LEN: usize = 1280 * 1024;
/// The two frame buffers: the first 512 KB of AXISRAM2, which `memory.x` leaves free, and the
/// RAM after the ring. A 1920x1080 MJPEG frame takes 150-500 KB.
const FRAME_BUFS: [usize; 2] = [0x3410_0000, RING_BASE + RING_LEN];
/// Each of the two frame buffers.
const FRAME_BUF_LEN: usize = 512 * 1024;
/// Most payloads of a frame: one per microframe at 15 fps and more.
const MAX_PIECES: usize = 1024;

/// The gathering DMA's linked list. Aligned to its size so that it doesn't cross a 64 KB
/// boundary, as the channel takes the upper half of every item's address from `LBAR`.
#[repr(C, align(32768))]
struct Gather(Table<LinearItem, MAX_PIECES>);

/// USB device class of hubs (USB 2.0 §11.23.1).
const HUB_CLASS: u8 = 0x09;
/// Hub tiers to descend at most.
const MAX_HUB_DEPTH: usize = 4;
/// A hub has reported everything attached to it once it stays quiet this long.
const PORT_QUIET: Duration = Duration::from_millis(1500);

/// A frame for `udp_task` to send.
struct Frame {
    /// The frame buffer it is in, 0 or 1.
    buf: usize,
    len: usize,
    number: u32,
}

/// Frames for `udp_task`, one per frame buffer at most.
static TO_SEND: Channel<CriticalSectionRawMutex, Frame, 2> = Channel::new();
/// The frame buffers `udp_task` is done with.
static FREE: Channel<CriticalSectionRawMutex, usize, 2> = Channel::new();

/// Keep the stack running.
#[embassy_executor::task]
async fn net_task(mut runner: embassy_net::Runner<'static>) -> ! {
    runner.run().await
}

/// Send the frames the USB loop hands over, then give their buffers back.
#[embassy_executor::task]
async fn udp_task(stack: Stack<'static>) -> ! {
    let mut socket = unwrap!(UdpSocket::new(stack));
    unwrap!(socket.bind(UDP_PORT, ListenSocketAddr::UNSPECIFIED));
    let peer = SocketAddr::new(PEER_IP.into(), UDP_PORT);
    let mut datagram = [0u8; 12 + CHUNK];
    let (mut sent, mut bytes, mut t0) = (0u32, 0usize, Instant::now());
    loop {
        let frame = TO_SEND.receive().await;
        // Safety: the USB loop doesn't touch this buffer until it comes back through `FREE`.
        let data = unsafe { core::slice::from_raw_parts(frame_buf(frame.buf), frame.len) };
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
        unwrap!(FREE.try_send(frame.buf));
        sent += 1;
        bytes += frame.len;
        if t0.elapsed().as_millis() >= 1000 {
            info!("sent {} frames, {} kB", sent, bytes / 1024);
            (sent, bytes, t0) = (0, 0, Instant::now());
        }
    }
}

/// The start of frame buffer `buf`.
fn frame_buf(buf: usize) -> *mut u8 {
    FRAME_BUFS[buf] as *mut u8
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

    // The caches are off after the boot ROM. Without the D-cache, the CPU can't keep up with the
    // stream; the drivers keep it coherent with what the DMAs write.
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
        // CPU at 800 MHz, AXI at 400 MHz, AHB and APB at 200 MHz: PLL1 = HSI 64 MHz / 4 * 50.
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
    for buf in 0..2 {
        unwrap!(FREE.try_send(buf));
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

    let mut gather_dma = embassy_stm32::dma::Channel::new(p.HPDMA1_CH12, Irqs);
    // Secure, with the CPU's CID: else the RISAFs drop the channel's accesses to the SRAM.
    embassy_stm32::rcc::promote_hpdma1_channel(12);
    embassy_stm32::rcc::promote_hpdma1_channel_cid(12);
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
    // Safety: this region is outside every section in memory.x and used by nothing else.
    let iso_ring: &'static mut [u8] = unsafe { core::slice::from_raw_parts_mut(RING_BASE as *mut u8, RING_LEN) };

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

        // WIDTH x HEIGHT MJPEG if offered, else the largest MJPEG.
        let frame: FrameInfo = match cam.find_frame(PixelFormat::Mjpeg, WIDTH, HEIGHT).or_else(|| {
            cam.info()
                .frames()
                .filter(|f| f.pixel_format == PixelFormat::Mjpeg)
                .max_by_key(|f| f.width as u32 * f.height as u32)
                .copied()
        }) {
            Some(f) => f,
            None => {
                error!("the camera has no MJPEG format");
                continue;
            }
        };
        info!("streaming {:?} {}x{}", frame.pixel_format, frame.width, frame.height);

        let mut stream = match cam.start(&frame, None, &mut *iso_ring).await {
            Ok(s) => s,
            Err(e) => {
                error!("start failed: {:?}", e);
                continue;
            }
        };

        let mut pieces = [HeldPiece::EMPTY; MAX_PIECES];
        let (mut frames, mut bad, mut dropped, mut t0) = (0u32, 0u32, 0u32, Instant::now());
        loop {
            match stream.read_frame_held(&mut pieces).await {
                Ok(held) => {
                    let f = *held.frame();
                    if f.error || f.len == 0 || f.len > FRAME_BUF_LEN {
                        bad += 1;
                    } else if let Ok(buf) = FREE.try_receive() {
                        // Gather the frame with one DMA run.
                        let dst = frame_buf(buf);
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
                        // The DMA wrote the frame: drop what the D-cache holds of it, as the CPU
                        // reads it to send it. The CPU never writes the frame buffers, so they
                        // hold no dirty lines.
                        let lines = f.len.next_multiple_of(32);
                        unsafe { cp.SCB.invalidate_dcache_by_address(dst as usize, lines) };
                        let jpeg = unsafe { core::slice::from_raw_parts(dst, f.len) };
                        if jpeg.starts_with(&[0xFF, 0xD8]) && f.len > 2 {
                            frames += 1;
                            if TO_SEND
                                .try_send(Frame {
                                    buf,
                                    len: f.len,
                                    number,
                                })
                                .is_err()
                            {
                                defmt::unreachable!("a free buffer means room in TO_SEND");
                            }
                            number = number.wrapping_add(1);
                        } else {
                            bad += 1;
                            unwrap!(FREE.try_send(buf));
                        }
                    } else {
                        // Both frame buffers are still being sent.
                        dropped += 1;
                    }
                    if t0.elapsed().as_millis() >= 1000 {
                        info!(
                            "{} fps, {} bad, {} dropped, last frame {} B",
                            frames, bad, dropped, f.len
                        );
                        (frames, bad, dropped, t0) = (0, 0, 0, Instant::now());
                    }
                }
                Err(e) => {
                    warn!("stream ended: {:?}", e);
                    break;
                }
            }
        }
        drop(stream);
        let _ = cam.stop().await; // fails harmlessly if the camera is gone
        info!("camera removed");
    }
}

/// The item of the gather that copies `src` to `dst`: on the AXI port, in bursts of 32 bytes,
/// whole words where the addresses and the length allow it. Only the last item of the list
/// interrupts.
///
/// Channels 12-15 of HPDMA1 have a 64-byte FIFO, which allows bursts of up to half of it
/// (RM0486 §18.3.1); channels 0-11 have 16 bytes, which limits them to 8-byte bursts. With
/// those, a bright scene's ~450 KB frames gathered so slowly that the camera filled the
/// receive ring in the meantime, and half of the frames were lost.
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
    tr1.set_pam(Pam::Pack);
    let words = src.len() % 4 == 0;
    let src_word = words && src.as_ptr() as usize % 4 == 0;
    let dst_word = words && dst as usize % 4 == 0;
    if src_word {
        tr1.set_sdw(Dw::Word);
    }
    if dst_word {
        tr1.set_ddw(Dw::Word);
    }
    // 32 bytes: 8 words or 32 bytes.
    tr1.set_sbl_1(if src_word { 7 } else { 31 });
    tr1.set_dbl_1(if dst_word { 7 } else { 31 });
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
