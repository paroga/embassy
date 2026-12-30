#![no_std]
#![no_main]

//! USB Ethernet device with a TCP echo server, on USB1_OTG_HS (NUCLEO-N657X0-Q, USB Type-C
//! connector CN8).
//!
//! The board is a CDC-NCM network adapter for the PC it is plugged into: Linux (`cdc_ncm`),
//! macOS and Windows 10 and later have a driver for it. The board's own network stack sits at
//! the other end of the link and echoes what it receives on TCP port 1234.
//!
//! The board has two addresses:
//! - IPv4 `192.168.7.2/24`. It runs a DHCP server that leases the PC an address from
//!   `192.168.7.10` to `192.168.7.20`, so the PC's interface comes up on its own:
//!   `nc 192.168.7.2 1234`. The lease names no gateway and no DNS server: the PC keeps using
//!   its other connections for everything else.
//! - IPv6 link-local `fe80::ff:fe00:2`, from its MAC address:
//!   `nc fe80::ff:fe00:2%<interface> 1234`.
//!
//! It answers multicast DNS for `n6-board.local` with both, with `edge-mdns` on `embassy-net`
//! through `edge-nal-embassy`. So `nc n6-board.local 1234` works on a PC that resolves `.local`
//! names (Avahi with nss-mdns, systemd-resolved, macOS, iOS, Windows 10 and later). It also makes
//! the echo server known as the DNS-SD service `N6 echo._echo._tcp.local`:
//! `avahi-browse -r _echo._tcp`, or `dns-sd -B _echo._tcp` on macOS, finds it.
//!
//! The USB core moves the data by DMA, and NTBs of 16 KB carry several Ethernet frames per USB
//! transfer to the PC. Measured with a 10 s TCP transfer from a Linux PC, built with
//! `CARGO_PROFILE_RELEASE_OPT_LEVEL=3` (the release profile of these examples optimizes for
//! size): echo 123 Mbit/s each way, 172 Mbit/s from the PC to the board at 72% CPU load,
//! 322 Mbit/s from the board to the PC at 84%. See `out_max_datagrams` in the CDC-NCM config
//! for frames packed the other way.

use core::convert::Infallible;
use core::net::{Ipv4Addr as CoreIpv4Addr, Ipv6Addr};

use defmt::*;
use defmt_rtt as _;
use edge_mdns::buf::VecBufAccess;
use edge_mdns::domain::base::Ttl;
use edge_mdns::host::{Host, Service, ServiceAnswers};
use edge_mdns::{HostAnswersMdnsHandler, io as mdns_io};
use edge_nal::UdpSplit;
use embassy_executor::Spawner;
use embassy_net::iface::dhcpv4_server::DhcpServerConfig;
use embassy_net::tcp::{TcpListener, TcpSocket};
use embassy_net::wire::{IpCidr, Ipv4Addr, Ipv4Cidr};
use embassy_net::{Stack, StackStorage, StaticPool};
use embassy_stm32::rcc::mux::Otgphysel;
use embassy_stm32::rcc::{
    CpuClk, Hse, HseMode, Hsediv2sel, IcConfig, Icint, Icsel, Pll, Plldivm, Pllpdiv, Pllsel, SupplyConfig, SysClk,
};
use embassy_stm32::rng::{self, Rng};
use embassy_stm32::time::Hertz;
use embassy_stm32::usb::Driver;
use embassy_stm32::{Config, bind_interrupts, peripherals, usb};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::Duration;
use embassy_usb::class::cdc_ncm::device::embassy_net::{Device, Runner, State as NetState};
use embassy_usb::class::cdc_ncm::device::{CdcNcmClass, Config as CdcNcmConfig, State};
use embassy_usb::{Builder, UsbDevice};
use embedded_io_async::Write;
use panic_probe as _;
use static_cell::{ConstStaticCell, StaticCell};

bind_interrupts!(struct Irqs {
    USB1_OTG_HS => usb::InterruptHandler<peripherals::USB1_OTG_HS>;
    RNG => rng::InterruptHandler<peripherals::RNG>;
});

type UsbDriver = Driver<'static, peripherals::USB1_OTG_HS>;

const MTU: usize = 1514;
const LOCAL_IP: Ipv4Addr = Ipv4Addr::new(192, 168, 7, 2);
/// The addresses the DHCP server leases to the PC.
const POOL_START: Ipv4Addr = Ipv4Addr::new(192, 168, 7, 10);
const POOL_END: Ipv4Addr = Ipv4Addr::new(192, 168, 7, 20);
const ECHO_PORT: u16 = 1234;

/// The name the board answers to in multicast DNS: `n6-board.local`.
const MDNS_HOSTNAME: &str = "n6-board";
/// The board's IPv6 link-local address, which the stack derives from its MAC address.
const LINK_LOCAL_IP: Ipv6Addr = Ipv6Addr::new(0xfe80, 0, 0, 0, 0, 0xff, 0xfe00, 2);

/// A xorshift generator, seeded from the hardware RNG, for edge-mdns's answer delays.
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

#[embassy_executor::task]
async fn usb_task(mut device: UsbDevice<'static, UsbDriver>) -> ! {
    device.run().await
}

#[embassy_executor::task]
async fn usb_ncm_task(class: Runner<'static, UsbDriver>) -> ! {
    class.run().await
}

#[embassy_executor::task]
async fn net_task(mut runner: embassy_net::Runner<'static>) -> ! {
    runner.run().await
}

/// Answer multicast DNS queries for `n6-board.local` and the echo service, with edge-mdns.
#[embassy_executor::task]
async fn mdns_task(stack: Stack<'static>, seed: u64) -> ! {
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
        name: "N6 echo",
        priority: 0,
        weight: 0,
        service: "_echo",
        protocol: "_tcp",
        port: ECHO_PORT,
        service_subtypes: &[],
        txt_kvs: &[("board", "NUCLEO-N657X0-Q")],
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
        XorShift(seed | 1),
        &signal,
    );
    let e = mdns
        .run(HostAnswersMdnsHandler::new(ServiceAnswers::new(&host, &service)))
        .await;
    defmt::panic!("mdns: {:?}", defmt::Debug2Format(&e));
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    // the N6 bootloader boots the app with interrupts disabled
    unsafe { cortex_m::interrupt::enable() }

    let mut cp = unwrap!(cortex_m::Peripherals::take());
    // The caches are off after the boot ROM. The USB driver keeps its DMA buffers coherent.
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
        // CPU at 800 MHz, AXI at 400 MHz, AHB and APB at 200 MHz (the default AHB prescaler is 2):
        // PLL1 = HSI 64 MHz / 4 * 50.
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
    info!("Hello World!");

    // The OTG core's DMA moves the data, to and from these buffers: an NTB (2 KB) per bulk
    // endpoint, and a packet each for the others.
    #[repr(align(32))]
    struct DmaBuffer([u8; 6 * 1024]);
    static DMA_BUFFER: ConstStaticCell<DmaBuffer> = ConstStaticCell::new(DmaBuffer([0; 6 * 1024]));
    let mut usb_config = embassy_stm32::usb::Config::default();
    // The board is powered from the ST-LINK, not from this port: leave VBUS detection off.
    usb_config.vbus_detection = false;
    let driver =
        Driver::new_hs_dedicated_pins(p.USB1_OTG_HS, Irqs, &mut [], usb_config).with_dma(&mut DMA_BUFFER.take().0);

    let mut config = embassy_usb::Config::new(0xc0de, 0xcafe);
    config.manufacturer = Some("Embassy");
    config.product = Some("USB-Ethernet example");
    config.serial_number = Some("12345678");
    config.max_power = 100;
    config.max_packet_size_0 = 64;

    static CONFIG_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 128]> = StaticCell::new();
    let mut builder = Builder::new(
        driver,
        config,
        &mut CONFIG_DESC.init([0; 256])[..],
        &mut BOS_DESC.init([0; 256])[..],
        &mut [], // no msos descriptors
        &mut CONTROL_BUF.init([0; 128])[..],
    );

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

    let mut rng = Rng::new(p.RNG, Irqs);
    let mut seed = [0; 8];
    unwrap!(rng.fill_bytes(&mut seed).await);
    let seed = u64::from_le_bytes(seed);

    static STACK: StaticCell<StackStorage> = StaticCell::new();
    static POOL: ConstStaticCell<StaticPool> = ConstStaticCell::new(StaticPool::new());
    let (stack, runner) = embassy_net::Stack::new(STACK.init(StackStorage::new()), POOL.take(), seed);
    static DEVICE: StaticCell<Device<'static>> = StaticCell::new();
    // The stack gives the interface its IPv6 link-local address by itself.
    let iface = unwrap!(stack.add_iface_borrowed(DEVICE.init(device)));
    unwrap!(iface.add_ip_addr(IpCidr::V4(Ipv4Cidr::new(LOCAL_IP, 24))));
    unwrap!(iface.set_dhcpv4_server(Some(DhcpServerConfig::new(POOL_START, POOL_END))));
    spawner.spawn(unwrap!(net_task(runner)));
    spawner.spawn(unwrap!(mdns_task(stack, seed)));

    let mut rx_buffer = [0; 32768];
    let mut tx_buffer = [0; 32768];
    let mut buf = [0; 4096];
    let mut listener = unwrap!(TcpListener::new(stack));
    unwrap!(listener.listen(ECHO_PORT));
    loop {
        info!("Listening on TCP port {}", ECHO_PORT);
        let token = match listener.accept().await {
            Ok(token) => token,
            Err(e) => {
                warn!("accept error: {:?}", e);
                continue;
            }
        };
        let mut socket = unwrap!(TcpSocket::new(stack, &mut rx_buffer, &mut tx_buffer));
        socket.set_timeout(Some(Duration::from_secs(10)));
        if let Err(e) = socket.accept(token).await {
            warn!("accept error: {:?}", e);
            continue;
        }
        info!("Connection from {:?}", socket.remote_addr());

        loop {
            let n = match socket.read(&mut buf).await {
                Ok(0) => {
                    info!("connection closed");
                    break;
                }
                Ok(n) => n,
                Err(e) => {
                    warn!("read error: {:?}", e);
                    break;
                }
            };
            if let Err(e) = socket.write_all(&buf[..n]).await {
                warn!("write error: {:?}", e);
                break;
            }
        }
        // Send what is still buffered, and the FIN, before the socket is dropped (which aborts).
        socket.close();
        if let Err(e) = socket.flush().await {
            warn!("flush error: {:?}", e);
        }
    }
}
