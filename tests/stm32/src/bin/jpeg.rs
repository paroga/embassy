// required-features: jpeg
#![no_std]
#![no_main]

#[path = "../common.rs"]
mod common;

use common::*;
use embassy_executor::Spawner;
use embassy_futures::yield_now;
use embassy_stm32::jpeg::{
    ChromaSubsampling, ColorSpace, EncodeConfig, Error, ImageInfo, Jpeg, PlanarYCbCr, PlanarYCbCrMut, mcu_to_planar,
    planar_to_mcu,
};
use embassy_stm32::mode::Async;
use embassy_stm32::peripherals::JPEG;
use embassy_time::{Duration, TimeoutError, with_timeout};
use static_cell::ConstStaticCell;

type Codec = Jpeg<'static, JPEG, Async>;

const WIDTH: usize = 64;
const HEIGHT: usize = 32;

#[repr(align(32))]
struct Aligned<const N: usize>([u8; N]);

/// A gradient with noise, more or less of it depending on `seed`. The more, the more data the codec
/// has left for the DMA at the end.
fn draw(picture: &mut [u8], seed: u32) {
    let mut noise = seed.wrapping_mul(0x9e37_79b9) | 1;
    for (i, pixel) in picture.iter_mut().enumerate() {
        noise ^= noise << 13;
        noise ^= noise >> 17;
        noise ^= noise << 5;
        let gradient = (i as u8 / 2).wrapping_add(seed as u8);
        *pixel = gradient ^ ((noise >> 11) as u8 & (0xff >> (seed % 8)));
    }
}

/// Encoding with DMA gives what encoding with the CPU does, up to the last byte: the end is what
/// the DMA leaves in the output FIFO. Many pictures, as losing some of it depends on the timing.
async fn encode_with_dma(jpeg: &mut Codec) {
    let config = EncodeConfig {
        width: WIDTH as u16,
        height: HEIGHT as u16,
        color_space: ColorSpace::Grayscale,
        subsampling: ChromaSubsampling::S444,
        quality: 75,
    };

    let mut picture = Aligned([0; WIDTH * HEIGHT]);
    let mut by_cpu = Aligned([0; 2048]);
    let mut by_dma = Aligned([0; 2048]);

    for seed in 0..500 {
        draw(&mut picture.0, seed);
        by_cpu.0.fill(0x55);
        by_dma.0.fill(0xaa);

        let cpu_len = defmt::unwrap!(jpeg.encode_blocking(&picture.0, &config, &mut by_cpu.0));
        let dma_len = defmt::unwrap!(jpeg.encode(&picture.0, &config, &mut by_dma.0).await);

        defmt::assert!(by_cpu.0[..2] == [0xff, 0xd8]);
        defmt::assert!(by_cpu.0[cpu_len - 2..cpu_len] == [0xff, 0xd9]);
        defmt::assert_eq!(dma_len, cpu_len, "picture {}", seed);
        defmt::assert!(by_dma.0[..dma_len] == by_cpu.0[..cpu_len], "picture {}", seed);
    }
}

// Not whole MCUs of any format.
const W: usize = 141;
const H: usize = 91;
/// The largest MCU-ordered image, of [`large_images`].
const MCU: usize = 320 * 240;
const FILE: usize = 32 * 1024;

struct Buffers {
    planes: [Aligned<{ W * H }>; 3],
    back: [Aligned<{ W * H }>; 3],
    image: Aligned<MCU>,
    decoded: Aligned<MCU>,
    again: Aligned<MCU>,
    file: Aligned<FILE>,
    other: Aligned<FILE>,
}

static BUFFERS: ConstStaticCell<Buffers> = ConstStaticCell::new(Buffers {
    planes: [const { Aligned([0; W * H]) }; 3],
    back: [const { Aligned([0; W * H]) }; 3],
    image: Aligned([0; MCU]),
    decoded: Aligned([0; MCU]),
    again: Aligned([0; MCU]),
    file: Aligned([0; FILE]),
    other: Aligned([0; FILE]),
});

/// Copy the JPEG `src` into `dst` without its Huffman tables. Returns its length.
fn without_dht(src: &[u8], dst: &mut [u8]) -> usize {
    let (mut from, mut to) = (2, 2);
    dst[..2].copy_from_slice(&src[..2]);
    loop {
        let len = 2 + u16::from_be_bytes([src[from + 2], src[from + 3]]) as usize;
        let len = if src[from + 1] == 0xda { src.len() - from } else { len };
        if src[from + 1] != 0xc4 {
            dst[to..to + len].copy_from_slice(&src[from..from + len]);
            to += len;
        }
        from += len;
        if from == src.len() {
            return to;
        }
    }
}

/// Encode an image and decode it again, in every way there is: they give the same, and that is
/// close to the image.
async fn round_trip(jpeg: &mut Codec, b: &mut Buffers, color_space: ColorSpace, subsampling: ChromaSubsampling) {
    let config = EncodeConfig {
        width: W as u16,
        height: H as u16,
        color_space,
        subsampling,
        quality: 90,
    };
    let info = config.image();
    let (cw, ch) = info.chroma_size();
    let sizes = [(W, H), (cw, ch), (cw, ch)];
    // Slopes of a different direction in each plane, so that swapped or moved blocks show.
    for (n, (plane, (w, h))) in b.planes.iter_mut().zip(sizes).enumerate() {
        for y in 0..h {
            for x in 0..w {
                plane.0[y * w + x] = match n {
                    0 => 20 + x + y,
                    1 => 230 - x - y / 2,
                    _ => 60 + y + x / 4,
                } as u8;
            }
        }
    }
    let len = info.mcu_buffer_len();
    let image = &mut b.image.0[..len];
    let src = PlanarYCbCr {
        y: &b.planes[0].0,
        cb: &b.planes[1].0,
        cr: &b.planes[2].0,
    };
    unwrap!(planar_to_mcu(&info, src, image));

    // Encode: whole, in parts, with the CPU.
    let n = unwrap!(jpeg.encode(image, &config, &mut b.file.0).await);
    let file = &b.file.0[..n];
    defmt::assert!(file.ends_with(&[0xff, 0xd9]));
    let mcu = info.mcu_len();
    let (first, rest) = image.split_at(2 * mcu);
    let (second, third) = rest.split_at(8 * mcu);
    let m = unwrap!(
        jpeg.encode_parts(&[first, second, third], &config, &mut b.other.0)
            .await
    );
    defmt::assert!(b.other.0[..m] == *file);
    let m = unwrap!(jpeg.encode_blocking(image, &config, &mut b.other.0));
    defmt::assert!(b.other.0[..m] == *file);

    // Decode, and compare with the image.
    defmt::assert_eq!(unwrap!(ImageInfo::parse(file)), info);
    let decoded = &mut b.decoded.0[..len];
    decoded.fill(0);
    defmt::assert_eq!(unwrap!(jpeg.decode(file, decoded).await), info);
    let [y, cb, cr] = &mut b.back;
    let dst = PlanarYCbCrMut {
        y: &mut y.0,
        cb: &mut cb.0,
        cr: &mut cr.0,
    };
    unwrap!(mcu_to_planar(&info, decoded, dst));
    let mut worst = [0; 3];
    for (n, (w, h)) in sizes.into_iter().enumerate() {
        let pairs = b.planes[n].0.iter().zip(&b.back[n].0).take(w * h);
        worst[n] = pairs.map(|(a, b)| a.abs_diff(*b)).max().unwrap_or(0);
    }
    info!("{:?}: {} bytes, off by at most {}", info, n, worst);
    defmt::assert!(worst.iter().all(|&e| e <= 12));

    // The other ways to decode it.
    let again = &mut b.again.0[..len];
    again.fill(0);
    unwrap!(jpeg.decode_blocking(file, again));
    defmt::assert!(again == decoded);

    // Into parts that end inside an MCU.
    again.fill(0);
    let (first, rest) = again.split_at_mut(32 * 3);
    let (second, third) = rest.split_at_mut(32 * 125);
    unwrap!(jpeg.decode_parts(file, &mut [first, second, third]).await);
    defmt::assert!(again == decoded);

    // To an address in the middle of a burst.
    let shifted = &mut b.again.0[4..4 + len];
    unwrap!(jpeg.decode(file, shifted).await);
    defmt::assert!(shifted == decoded);
    let again = &mut b.again.0[..len];

    // Without Huffman tables, and from every alignment.
    for offset in 0..4 {
        again.fill(0);
        let m = without_dht(file, &mut b.other.0[offset..]);
        defmt::assert!(m < n);
        unwrap!(jpeg.decode(&b.other.0[offset..offset + m], again).await);
        defmt::assert!(again == decoded, "at {}", offset);
    }

    // Row by row, through rings of two rows and more, with a consumer as fast as the codec or
    // slower.
    let row_len = info.mcu_row_len();
    for slots in 2..5 {
        for slow in [false, true] {
            let ring = &mut b.other.0[..(slots * row_len).min(FILE)];
            ring.fill(0);
            let mut rows = 0;
            let consume = async |row: usize, data: &[u8]| {
                defmt::assert_eq!(row, rows);
                defmt::assert!(*data == decoded[row * row_len..][..row_len], "row {} of {}", row, slots);
                rows += 1;
                if slow {
                    embassy_time::Timer::after_micros(200).await;
                    // Its slot is still its own.
                    defmt::assert!(*data == decoded[row * row_len..][..row_len]);
                } else {
                    yield_now().await;
                }
            };
            defmt::assert_eq!(unwrap!(jpeg.decode_rows(file, ring, consume).await), info);
            defmt::assert_eq!(rows, info.mcus_y());
        }
    }

    recover(jpeg, file, decoded, again).await;

    #[cfg(feature = "stm32n657x0")]
    if subsampling == ChromaSubsampling::S420 {
        nv12_with_dma(&info, decoded, &mut b.back[0].0, &mut b.other.0).await;
    }
}

/// Images that take more than one DMA transfer of at most 64 KB each way.
async fn large_images(jpeg: &mut Codec, b: &mut Buffers) {
    for (width, height, color_space, subsampling) in [
        (320, 240, ColorSpace::Grayscale, ChromaSubsampling::S444),
        (176, 136, ColorSpace::YCbCr, ChromaSubsampling::S444),
        (240, 152, ColorSpace::YCbCr, ChromaSubsampling::S422),
        (240, 208, ColorSpace::YCbCr, ChromaSubsampling::S420),
    ] {
        let config = EncodeConfig {
            width,
            height,
            color_space,
            subsampling,
            quality: 75,
        };
        let info = config.image();
        let image = &mut b.image.0[..info.mcu_buffer_len()];
        defmt::assert!(image.len() > 0x1_0000);
        for (i, p) in image.iter_mut().enumerate() {
            *p = (i / 64 * 7 + i % 64) as u8;
        }
        let limit = Duration::from_millis(100);
        let r = with_timeout(limit, jpeg.encode(image, &config, &mut b.file.0)).await;
        let n = unwrap!(defmt::unwrap!(r, "{:?} hangs", info));
        let m = unwrap!(jpeg.encode_blocking(image, &config, &mut b.other.0));
        info!("{:?}: {} bytes", info, n);
        defmt::assert!(b.other.0[..m] == b.file.0[..n]);

        let decoded = &mut b.decoded.0[..image.len()];
        let again = &mut b.again.0[..image.len()];
        unwrap!(unwrap!(with_timeout(limit, jpeg.decode(&b.file.0[..n], decoded)).await));
        unwrap!(jpeg.decode_blocking(&b.file.0[..n], again));
        defmt::assert!(decoded == again);
    }
}

/// The codec works again after everything that may stop it halfway.
async fn recover(jpeg: &mut Codec, file: &[u8], decoded: &[u8], again: &mut [u8]) {
    let long = Duration::from_millis(100);
    let len = again.len();

    let r = jpeg.decode(file, &mut again[..len - 32]).await;
    defmt::assert_eq!(r, Err(Error::OutputTooSmall));

    // Cut off, it ends early or never.
    for cut in [file.len() / 2, file.len() - 40] {
        match with_timeout(long, jpeg.decode(&file[..cut], again)).await {
            Ok(Ok(_)) => defmt::assert!(again != decoded),
            Ok(Err(e)) => defmt::assert_eq!(e, Error::InputTruncated),
            Err(TimeoutError) => {}
        }
        again.fill(0);
        unwrap!(unwrap!(with_timeout(long, jpeg.decode(file, again)).await));
        defmt::assert!(again == decoded);
    }

    // Dropped anywhere between its start and its end.
    for us in (0..600).step_by(30) {
        let _ = with_timeout(Duration::from_micros(us), jpeg.decode(file, again)).await;
        again.fill(0);
        unwrap!(unwrap!(with_timeout(long, jpeg.decode(file, again)).await));
        defmt::assert!(again == decoded, "after {} us", us);
    }
}

/// The luma by DMA and the chroma by the CPU, row by row, give the NV12 image that the CPU makes.
#[cfg(feature = "stm32n657x0")]
async fn nv12_with_dma(info: &ImageInfo, mcu: &[u8], reference: &mut [u8], out: &mut [u8]) {
    use embassy_stm32::jpeg::{McuLuma, Nv12Mut, mcu_to_nv12, mcu_to_nv12_chroma};
    let ch = unsafe { peris::JPEG_LUMA_DMA::steal() };
    let mut luma = McuLuma::new(embassy_stm32::dma::Channel::new(ch, irqs!(JPEG_LUMA)));
    let mut scb = unsafe { cortex_m::Peripherals::steal() }.SCB;

    let uv_w = W.next_multiple_of(2);
    let stride = 16 * info.mcus_x() + 16;
    let (out_y, out_uv) = out.split_at_mut(16 * stride);
    for (row, mcus) in mcu.chunks(info.mcu_row_len()).enumerate() {
        let lines = 16.min(H - 16 * row);
        let (y, uv) = reference.split_at_mut(lines * W);
        let uv = &mut uv[..lines.div_ceil(2) * uv_w];
        let dst = Nv12Mut {
            y,
            y_stride: W,
            uv,
            uv_stride: uv_w,
        };
        unwrap!(mcu_to_nv12(info, row, mcus, dst));

        out_y.fill(0x5a);
        // The DMA goes past the D-cache.
        scb.clean_dcache_by_address(mcus.as_ptr() as usize, mcus.len());
        scb.clean_invalidate_dcache_by_address(out_y.as_ptr() as usize, out_y.len());
        unwrap!(luma.start(info, mcus, out_y, stride)).await;
        scb.clean_invalidate_dcache_by_address(out_y.as_ptr() as usize, out_y.len());
        for (a, b) in y.chunks(W).zip(out_y.chunks(stride)) {
            defmt::assert!(a == &b[..W], "luma of row {}", row);
            defmt::assert!(b[stride - 16..].iter().all(|&b| b == 0x5a));
        }
        let only_uv = &mut out_uv[..uv.len()];
        unwrap!(mcu_to_nv12_chroma(info, row, mcus, only_uv, uv_w));
        defmt::assert!(only_uv == uv, "chroma of row {}", row);
    }
}

#[embassy_executor::main(executor = "common::Executor", entry = "cortex_m_rt::entry")]
async fn main(_spawner: Spawner) {
    let p: embassy_stm32::Peripherals = init();

    // Secure, as the memory is.
    #[cfg(feature = "stm32n657x0")]
    for ch in [12, 13, 14] {
        embassy_stm32::rcc::promote_hpdma1_channel(ch);
        embassy_stm32::rcc::promote_hpdma1_channel_cid(ch);
    }

    let in_dma = peri!(p, JPEG_IN_DMA);
    let out_dma = peri!(p, JPEG_OUT_DMA);
    let mut jpeg = Jpeg::new(p.JPEG, in_dma, out_dma, irqs!(JPEG));

    encode_with_dma(&mut jpeg).await;

    let buffers = BUFFERS.take();
    large_images(&mut jpeg, buffers).await;
    for (color_space, subsampling) in [
        (ColorSpace::Grayscale, ChromaSubsampling::S444),
        (ColorSpace::YCbCr, ChromaSubsampling::S444),
        (ColorSpace::YCbCr, ChromaSubsampling::S422),
        (ColorSpace::YCbCr, ChromaSubsampling::S420),
    ] {
        round_trip(&mut jpeg, buffers, color_space, subsampling).await;
    }

    info!("Test OK");
    cortex_m::asm::bkpt();
}
