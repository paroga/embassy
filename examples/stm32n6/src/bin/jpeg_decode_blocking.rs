#![no_std]
#![no_main]

//! Same as `jpeg_decode` but uses [`Jpeg::new_blocking`] +
//! [`Jpeg::encode_blocking`] / [`Jpeg::decode_blocking`] — no DMA channels,
//! no JPEG IRQ.

use defmt::{info, unwrap};
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_stm32::Config;
use embassy_stm32::jpeg::{
    ChromaSubsampling, ColorSpace, EncodeConfig, Jpeg, PlanarYCbCr, PlanarYCbCrMut, mcu_to_planar, planar_to_mcu,
};
use panic_probe as _;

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

    let mut codec = Jpeg::new_blocking(p.JPEG);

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
    let n = unwrap!(codec.encode_blocking(mcu, &cfg, &mut jpeg_buf.0));
    info!("encoded {} bytes", n);

    mcu.fill(0);
    let decoded = unwrap!(codec.decode_blocking(&jpeg_buf.0[..n], mcu));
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
