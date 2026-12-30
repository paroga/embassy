#![no_std]
#![no_main]

//! USB Media Transfer Protocol (MTP) device on USB1_OTG_HS (NUCLEO-N657X0-Q, USB Type-C
//! connector CN8).
//!
//! The board shows up in the PC's file manager like a phone does, with 512 KB of storage in RAM.
//! Files and folders can be listed, copied both ways, renamed and deleted. They are gone after
//! a reset.
//!
//! Unlike with a USB stick (see the `usb_msc_*` examples for the RP2040), the PC doesn't get at
//! the blocks of the storage: it asks for files, and the firmware serves them from wherever it
//! wants to. It keeps its own file system, and can go on using it.
//!
//! `embassy_usb::class::mtp` moves the containers of the protocol. What this example adds is the
//! responder, which answers the operations, and a minimal file store: see `mtp.rs`.
//!
//! On Linux, file managers need `gvfs-mtp` (GNOME and others) or `kio-extras` (KDE). With the
//! tools of `libmtp`:
//!
//! ```text
//! mtp-detect
//! mtp-files
//! mtp-sendfile photo.jpg photo.jpg
//! mtp-getfile 1 readme.txt
//! ```

#[path = "../mtp.rs"]
#[allow(dead_code)]
mod mtp;

use defmt::*;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_stm32::rcc::mux::Otgphysel;
use embassy_stm32::rcc::{
    CpuClk, Hse, HseMode, Hsediv2sel, IcConfig, Icint, Icsel, Pll, Plldivm, Pllpdiv, Pllsel, SupplyConfig, SysClk,
};
use embassy_stm32::time::Hertz;
use embassy_stm32::usb::Driver;
use embassy_stm32::{Config, bind_interrupts, peripherals, usb};
use embassy_usb::Builder;
use embassy_usb::class::mtp::{Config as MtpConfig, MtpClass, State, format};
use panic_probe as _;
use static_cell::{ConstStaticCell, StaticCell};

use crate::mtp::{Responder, SharedStore, Store};

bind_interrupts!(struct Irqs {
    USB1_OTG_HS => usb::InterruptHandler<peripherals::USB1_OTG_HS>;
});

/// The files' contents: the lower half of AXISRAM2, which `memory.x` leaves free.
const STORE_BASE: usize = 0x3410_0000;
const STORE_LEN: usize = 512 * 1024;

/// The size of the USB transfers to the PC.
const TRANSFER_LEN: usize = 16 * 1024;

fn rcc_config() -> Config {
    let mut config = Config::default();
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
    config
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    // the N6 bootloader boots the app with interrupts disabled
    unsafe { cortex_m::interrupt::enable() }

    let mut cp = unwrap!(cortex_m::Peripherals::take());
    // The caches are off after the boot ROM. The USB driver keeps its DMA buffers coherent.
    cp.SCB.enable_icache();
    cp.SCB.enable_dcache(&mut cp.CPUID);

    let p = embassy_stm32::init(rcc_config());
    info!("Hello World!");

    // The OTG core's DMA moves the data, to and from these buffers.
    #[repr(align(32))]
    struct DmaBuffer([u8; 34 * 1024]);
    static DMA_BUFFER: ConstStaticCell<DmaBuffer> = ConstStaticCell::new(DmaBuffer([0; 34 * 1024]));
    let mut usb_config = embassy_stm32::usb::Config::default();
    // The board is powered from the ST-LINK, not from this port: leave VBUS detection off.
    usb_config.vbus_detection = false;
    let driver =
        Driver::new_hs_dedicated_pins(p.USB1_OTG_HS, Irqs, &mut [], usb_config).with_dma(&mut DMA_BUFFER.take().0);

    let mut config = embassy_usb::Config::new(0xc0de, 0xcafe);
    config.manufacturer = Some("Embassy");
    config.product = Some("USB-MTP example");
    config.serial_number = Some("12345678");
    config.max_power = 100;
    config.max_packet_size_0 = 64;

    static CONFIG_DESC: ConstStaticCell<[u8; 256]> = ConstStaticCell::new([0; 256]);
    static BOS_DESC: ConstStaticCell<[u8; 256]> = ConstStaticCell::new([0; 256]);
    static MSOS_DESC: ConstStaticCell<[u8; 256]> = ConstStaticCell::new([0; 256]);
    static CONTROL_BUF: ConstStaticCell<[u8; 128]> = ConstStaticCell::new([0; 128]);
    let mut builder = Builder::new(
        driver,
        config,
        CONFIG_DESC.take(),
        BOS_DESC.take(),
        MSOS_DESC.take(),
        CONTROL_BUF.take(),
    );

    static STATE: ConstStaticCell<State> = ConstStaticCell::new(State::new());
    // Windows picks its MTP driver by the MS OS descriptor.
    let mtp = MtpClass::new(&mut builder, STATE.take(), MtpConfig::new().with_msos(true));
    let mut usb = builder.build();

    // Safety: nothing else uses this memory (see `memory.x`), and any bytes are valid.
    let data = unsafe {
        core::ptr::write_bytes(STORE_BASE as *mut u8, 0, STORE_LEN);
        core::slice::from_raw_parts_mut(STORE_BASE as *mut u8, STORE_LEN)
    };
    let mut store = Store::new(data);
    let readme = b"This file is in the RAM of an STM32N6, served by embassy-usb over MTP.\n";
    unwrap!(store.add_file("readme.txt", format::TEXT, readme));

    static STORE: StaticCell<SharedStore> = StaticCell::new();
    static TRANSFER: ConstStaticCell<[u8; TRANSFER_LEN]> = ConstStaticCell::new([0; TRANSFER_LEN]);
    let store = STORE.init(SharedStore::new(store));
    let mut responder = Responder::new(mtp, store, "STM32N6 MTP example", TRANSFER.take());
    join(usb.run(), responder.run()).await;
}
