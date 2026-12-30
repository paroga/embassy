#![no_std]
#![no_main]

//! Encode → decode round-trip on the STM32N6 hardware JPEG codec.
//!
//! Generates a synthetic 60×44 grayscale gradient, converts it to MCU order,
//! encodes it to JPEG, decodes the bitstream, converts it back and checks the
//! pixel error.

use defmt::{info, unwrap};
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_stm32::jpeg::{
    ChromaSubsampling, ColorSpace, EncodeConfig, Jpeg, PlanarYCbCr, PlanarYCbCrMut, mcu_to_planar, planar_to_mcu,
};
use embassy_stm32::{Config, bind_interrupts, peripherals};
use panic_probe as _;

bind_interrupts!(struct Irqs {
    JPEG => embassy_stm32::jpeg::InterruptHandler<peripherals::JPEG>;
    GPDMA1_CHANNEL0 => embassy_stm32::dma::InterruptHandler<peripherals::GPDMA1_CH0>;
    GPDMA1_CHANNEL1 => embassy_stm32::dma::InterruptHandler<peripherals::GPDMA1_CH1>;
});

// Not a multiple of the 8×8 MCU: the codec pads to whole MCUs.
const W: u16 = 60;
const H: u16 = 44;
const PIXELS: usize = W as usize * H as usize;

#[repr(align(32))]
struct Aligned<const N: usize>([u8; N]);

#[embassy_executor::main]
async fn main(_spawner: Spawner) -> ! {
    // the N6 bootloader boots the app with interrupts disabled
    unsafe { cortex_m::interrupt::enable() }

    // DK uses external SMPS (UM3300 Tab.6); embassy default = internal SMPS hangs init() at VOSRDY.
    let mut config = Config::default();
    config.rcc.supply_config = embassy_stm32::rcc::SupplyConfig::External;
    let p = embassy_stm32::init(config);

    let mut codec = Jpeg::new(p.JPEG, p.GPDMA1_CH0, p.GPDMA1_CH1, Irqs);

    // A gray gradient.
    let mut image = [0u8; PIXELS];
    for y in 0..H as usize {
        for x in 0..W as usize {
            image[y * W as usize + x] = (x * 2 + y * 3) as u8;
        }
    }

    let cfg = EncodeConfig {
        width: W,
        height: H,
        color_space: ColorSpace::Grayscale,
        subsampling: ChromaSubsampling::S444,
        quality: 90,
    };
    let info = cfg.image();
    let mut mcu_buf = Aligned::<{ 8 * 8 * 64 }>([0u8; 8 * 8 * 64]);
    let mcu = &mut mcu_buf.0[..info.mcu_buffer_len()];
    let planes = PlanarYCbCr {
        y: &image,
        cb: &[],
        cr: &[],
    };
    unwrap!(planar_to_mcu(&info, planes, mcu));

    let mut jpeg_buf = Aligned::<8192>([0u8; 8192]);
    let n = unwrap!(codec.encode(mcu, &cfg, &mut jpeg_buf.0).await);
    info!("encoded {} bytes", n);

    mcu.fill(0);
    let decoded = unwrap!(codec.decode(&jpeg_buf.0[..n], mcu).await);
    info!(
        "decoded {}x{} {:?} ({:?})",
        decoded.width, decoded.height, decoded.color_space, decoded.subsampling
    );
    defmt::assert_eq!(decoded, info);

    let mut out = [0u8; PIXELS];
    let planes = PlanarYCbCrMut {
        y: &mut out,
        cb: &mut [],
        cr: &mut [],
    };
    unwrap!(mcu_to_planar(&decoded, mcu, planes));
    let max_err = image.iter().zip(&out).map(|(a, b)| a.abs_diff(*b)).max().unwrap_or(0);
    info!("max pixel error {}", max_err);
    defmt::assert!(max_err < 8);

    info!("done");
    loop {
        embassy_time::Timer::after_secs(1).await;
    }
}
