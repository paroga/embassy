// required-features: jpeg,venc
#![no_std]
#![no_main]

#[path = "../common.rs"]
mod common;

use common::*;
use embassy_executor::Spawner;
use embassy_stm32::jpeg::{ChromaSubsampling, ColorSpace, ImageInfo, Jpeg, PlanarYCbCrMut, mcu_to_planar};
use embassy_stm32::venc::{JpegConfig, Picture, Venc};
use static_cell::ConstStaticCell;

// Not whole macroblocks: 10 x 8 of them.
const W: usize = 156;
const H: usize = 120;
const STRIDE: usize = 160;
const LINES: usize = 128;
const PIXELS: usize = STRIDE * LINES;

#[repr(align(32))]
struct Aligned<const N: usize>([u8; N]);

struct Buffers {
    /// Every format fits: 4:2:2 is the largest.
    picture: Aligned<{ PIXELS * 2 }>,
    file: Aligned<{ 16 * 1024 }>,
    mcus: Aligned<{ PIXELS * 3 / 2 }>,
    y: Aligned<{ W * H }>,
    cb: Aligned<{ W * H / 4 }>,
    cr: Aligned<{ W * H / 4 }>,
}

static BUFFERS: ConstStaticCell<Buffers> = ConstStaticCell::new(Buffers {
    picture: Aligned([0; PIXELS * 2]),
    file: Aligned([0; 16 * 1024]),
    mcus: Aligned([0; PIXELS * 3 / 2]),
    y: Aligned([0; W * H]),
    cb: Aligned([0; W * H / 4]),
    cr: Aligned([0; W * H / 4]),
});

// The picture: a slope of a different direction in each plane, so that swapped planes and moved
// rows or blocks show. The coordinates are of luma pixels.
fn luma(x: usize, y: usize) -> u8 {
    (20 + x / 2 + y) as u8
}
fn cb(x: usize, y: usize) -> u8 {
    (200 - x / 2 - y / 4) as u8
}
fn cr(x: usize, y: usize) -> u8 {
    (60 + y / 2 + x / 4) as u8
}

#[derive(Copy, Clone, defmt::Format)]
enum Format {
    Nv12,
    I420,
    Yuyv,
    Uyvy,
}

/// Draw the picture into `buf`.
fn draw(format: Format, buf: &mut [u8]) -> Picture<'_> {
    if let Format::Yuyv | Format::Uyvy = format {
        for (i, p) in buf.chunks_exact_mut(4).enumerate() {
            let (x, y) = (i % (STRIDE / 2) * 2, i / (STRIDE / 2));
            let (y0, y1, u, v) = (luma(x, y), luma(x + 1, y), cb(x, y), cr(x, y));
            p.copy_from_slice(&match format {
                Format::Yuyv => [y0, u, y1, v],
                _ => [u, y0, v, y1],
            });
        }
        return match format {
            Format::Yuyv => Picture::Yuyv(buf),
            _ => Picture::Uyvy(buf),
        };
    }

    let (y, uv) = buf[..PIXELS * 3 / 2].split_at_mut(PIXELS);
    for (i, p) in y.iter_mut().enumerate() {
        *p = luma(i % STRIDE, i / STRIDE);
    }
    if let Format::Nv12 = format {
        for (i, p) in uv.chunks_exact_mut(2).enumerate() {
            let (x, y) = (i % (STRIDE / 2) * 2, i / (STRIDE / 2) * 2);
            p.copy_from_slice(&[cb(x, y), cr(x, y)]);
        }
        return Picture::Nv12 { y, uv };
    }
    let (u, v) = uv.split_at_mut(PIXELS / 4);
    for (i, (u, v)) in u.iter_mut().zip(v.iter_mut()).enumerate() {
        let (x, y) = (i % (STRIDE / 2) * 2, i / (STRIDE / 2) * 2);
        (*u, *v) = (cb(x, y), cr(x, y));
    }
    Picture::I420 { y, u, v }
}

/// The largest difference of a `plane`, whose pixels are `step` luma pixels apart, to the picture.
fn worst(plane: &[u8], step: usize, picture: fn(usize, usize) -> u8) -> u8 {
    let w = W / step;
    let diff = |(i, p): (usize, &u8)| p.abs_diff(picture(i % w * step, i / w * step));
    plane.iter().enumerate().map(diff).max().unwrap_or(0)
}

/// What the VENC encodes as a JPEG, the JPEG codec decodes to the picture that went in.
#[embassy_executor::main(executor = "common::Executor", entry = "cortex_m_rt::entry")]
async fn main(_spawner: Spawner) {
    let p: embassy_stm32::Peripherals = init();
    let b = BUFFERS.take();

    // Secure, as the memory is.
    #[cfg(feature = "stm32n657x0")]
    for ch in [12, 13] {
        embassy_stm32::rcc::promote_hpdma1_channel(ch);
        embassy_stm32::rcc::promote_hpdma1_channel_cid(ch);
    }

    let in_dma = peri!(p, JPEG_IN_DMA);
    let out_dma = peri!(p, JPEG_OUT_DMA);
    let mut jpeg = Jpeg::new(p.JPEG, in_dma, out_dma, irqs!(JPEG));
    let mut venc = Venc::new_jpeg(p.VENC, irqs!(VENC));

    for format in [Format::Nv12, Format::I420, Format::Yuyv, Format::Uyvy] {
        // The worst difference of each plane that is fine.
        for (quality, limit) in [(50, 12), (90, 4)] {
            let picture = draw(format, &mut b.picture.0);
            let cfg = JpegConfig {
                width: W as u16,
                height: H as u16,
                quality,
            };
            let len = unwrap!(venc.encode(picture, &cfg, &mut b.file.0).await);
            let file = &b.file.0[..len];

            b.mcus.0.fill(0);
            let info = unwrap!(jpeg.decode(file, &mut b.mcus.0).await);
            defmt::assert_eq!(unwrap!(ImageInfo::parse(file)), info);
            defmt::assert_eq!((info.width, info.height), (W as u16, H as u16));
            defmt::assert_eq!(info.color_space, ColorSpace::YCbCr);
            defmt::assert_eq!(info.subsampling, ChromaSubsampling::S420);

            let dst = PlanarYCbCrMut {
                y: &mut b.y.0,
                cb: &mut b.cb.0,
                cr: &mut b.cr.0,
            };
            unwrap!(mcu_to_planar(&info, &b.mcus.0, dst));
            let off = [worst(&b.y.0, 1, luma), worst(&b.cb.0, 2, cb), worst(&b.cr.0, 2, cr)];
            info!(
                "{:?} at quality {}: {} bytes, off by at most {}",
                format, quality, len, off
            );
            defmt::assert!(off.iter().all(|&o| o <= limit));
        }
    }

    info!("Test OK");
    cortex_m::asm::bkpt();
}
