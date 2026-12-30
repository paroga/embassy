// required-features: venc
#![no_std]
#![no_main]

#[path = "../common.rs"]
mod common;

use common::*;
use embassy_executor::Spawner;
use embassy_stm32::peripherals::VENC;
use embassy_stm32::venc::{
    Entropy, Error, FrameStats, FrameType, H264Config, H264Mode, H264Options, JpegConfig, JpegMode, MbArea, Nv12Ring,
    Picture, Venc,
};
use embassy_time::{Duration, Timer, with_timeout};
use static_cell::ConstStaticCell;

type Encoder = Venc<'static, VENC, JpegMode>;

// Not whole macroblocks: 10 x 8 of them.
const W: usize = 156;
const H: usize = 120;
const STRIDE: usize = 160;
const ROWS: usize = 8;
/// Bytes of the luma of a macroblock row.
const ROW: usize = STRIDE * 16;
const Y: usize = STRIDE * ROWS * 16;
const OUT: usize = 32 * 1024;
const REFS: usize = H264Mode::buffer_len(W as u16, H as u16, Entropy::Cabac);
const MAX_DEPTH: u16 = 2;

#[repr(align(32))]
struct Aligned<const N: usize>([u8; N]);

struct Buffers {
    refs: Aligned<REFS>,
    y: Aligned<Y>,
    uv: Aligned<{ Y / 2 }>,
    ring_y: Aligned<{ Nv12Ring::y_len(W as u16, MAX_DEPTH) }>,
    ring_uv: Aligned<{ Nv12Ring::uv_len(W as u16, MAX_DEPTH) }>,
    out: Aligned<OUT>,
    other: Aligned<OUT>,
}

static BUFFERS: ConstStaticCell<Buffers> = ConstStaticCell::new(Buffers {
    refs: Aligned([0; REFS]),
    y: Aligned([0; Y]),
    uv: Aligned([0; Y / 2]),
    ring_y: Aligned([0; Nv12Ring::y_len(W as u16, MAX_DEPTH)]),
    ring_uv: Aligned([0; Nv12Ring::uv_len(W as u16, MAX_DEPTH)]),
    out: Aligned([0; OUT]),
    other: Aligned([0; OUT]),
});

const CONFIG: H264Config = H264Config {
    width: W as u16,
    height: H as u16,
    fps_num: 30,
    fps_den: 1,
    qp: 28,
    intra_qp_delta: 0,
    entropy: Entropy::Cavlc,
};

/// A gradient that moves with `n`, with some noise.
fn draw(b: &mut Buffers, n: usize) {
    let mut noise = n as u32 + 1;
    for (i, p) in b.y.0.iter_mut().enumerate() {
        noise = noise.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        *p = (40 + (i % STRIDE + 3 * n) / 2 + i / STRIDE / 2) as u8 + (noise >> 28) as u8;
    }
    for (i, p) in b.uv.0.iter_mut().enumerate() {
        *p = (if i % 2 == 0 {
            90 + i % STRIDE / 4
        } else {
            160 - i / STRIDE
        }) as u8;
    }
}

/// How the frames get into the encoder.
#[derive(Copy, Clone, defmt::Format)]
enum Input {
    Whole,
    /// Through a ring of this depth, as fast as it takes the rows, or slower than the encoder.
    Rows {
        depth: u16,
        slow: bool,
    },
}

/// The sizes of the NAL units in the byte stream `s`, and their types, into `nals`. Returns how
/// many there are.
fn nals(s: &[u8], nals: &mut [(u8, usize)]) -> usize {
    let mut n = 0;
    let mut start = 0;
    defmt::assert!(s.starts_with(&[0, 0, 0, 1]));
    for at in 1..=s.len() {
        if at == s.len() || s[at..].starts_with(&[0, 0, 0, 1]) {
            nals[n] = (s[start + 4] & 0x1f, at - start);
            n += 1;
            start = at;
        }
    }
    n
}

/// Check that `frame` holds what a frame of `kind` in `slices` slices does.
fn check_frame(frame: &[u8], kind: FrameType, slices: usize) {
    let mut found = [(0, 0); 16];
    let n = nals(frame, &mut found);
    let found = &found[..n];
    let slices_at = match kind {
        FrameType::Idr => {
            defmt::assert!(found[0].0 == 7 && found[1].0 == 8, "{:?}", found);
            2
        }
        FrameType::P => 0,
    };
    let slice = if kind == FrameType::Idr { 5 } else { 1 };
    defmt::assert_eq!(found.len() - slices_at, slices, "{:?}", found);
    defmt::assert!(found[slices_at..].iter().all(|f| f.0 == slice), "{:?}", found);
}

/// Encode an IDR frame and three P frames of moving pictures into `out`, from a reset encoder.
/// Returns their length.
async fn stream(enc: Encoder, b: &mut Buffers, cfg: H264Config, slice_rows: u8, input: Input) -> (Encoder, usize) {
    // What the buffer held before doesn't matter.
    b.refs.0.fill(match input {
        Input::Whole => 0xff,
        Input::Rows { .. } => 0x55,
    });
    let mut at = 0;
    let slices = if slice_rows == 0 {
        1
    } else {
        ROWS.div_ceil(slice_rows as usize)
    };
    let mut frames = [0; 4];
    // `draw` takes all of `b`, the encoder its reference frames.
    let refs = unsafe { core::slice::from_raw_parts_mut(b.refs.0.as_mut_ptr(), REFS) };
    let mut enc = unwrap!(enc.into_h264(cfg, refs).map_err(|(_, e)| e));
    unwrap!(enc.set_slice_rows(slice_rows));
    for (i, len) in frames.iter_mut().enumerate() {
        draw(b, i);
        let kind = if i == 0 { FrameType::Idr } else { FrameType::P };
        let dst = &mut b.out.0[at..];
        *len = match input {
            Input::Whole => {
                let picture = Picture::Nv12 { y: &b.y.0, uv: &b.uv.0 };
                unwrap!(enc.encode(picture, kind, dst).await)
            }
            Input::Rows { depth, slow } => {
                let mut ring = Nv12Ring::new(&mut b.ring_y.0, &mut b.ring_uv.0, depth);
                let fill = async |row: u16, y: &mut [u8], uv: &mut [u8]| {
                    if slow {
                        Timer::after_micros(100).await;
                    }
                    let row = row as usize;
                    y.copy_from_slice(&b.y.0[row * ROW..][..ROW]);
                    uv.copy_from_slice(&b.uv.0[row * ROW / 2..][..ROW / 2]);
                };
                unwrap!(enc.encode_rows(&mut ring, kind, dst, fill).await)
            }
        };
        check_frame(&dst[..*len], kind, slices);
        // The next one at a cache line.
        at += len.next_multiple_of(32);
        b.out.0[at - 32 + if *len % 32 == 0 { 32 } else { *len % 32 }..at].fill(0);
    }
    info!("{:?}, slices of {}, {:?}: {}", cfg.entropy, slice_rows, input, frames);
    // The pictures move by a pixel and a half: P frames are smaller.
    defmt::assert!(frames[1..].iter().all(|&len| len < frames[0]));
    (enc.into_jpeg(), at)
}

/// The input through a ring gives what the whole picture does, to the byte.
async fn rows_and_whole(mut enc: Encoder, b: &mut Buffers) -> Encoder {
    for entropy in [Entropy::Cavlc, Entropy::Cabac] {
        for slice_rows in [0, 3] {
            let cfg = H264Config { entropy, ..CONFIG };
            let whole;
            (enc, whole) = stream(enc, b, cfg, slice_rows, Input::Whole).await;
            b.other.0[..whole].copy_from_slice(&b.out.0[..whole]);
            for depth in 1..=MAX_DEPTH {
                for slow in [false, true] {
                    let rows;
                    let input = Input::Rows { depth, slow };
                    (enc, rows) = stream(enc, b, cfg, slice_rows, input).await;
                    defmt::assert!(b.out.0[..rows] == b.other.0[..whole], "{:?}", input);
                }
            }
        }
    }
    enc
}

/// Peak signal to noise ratio, by what the encoder says of the squared error.
fn psnr(s: FrameStats) -> f32 {
    10.0 * libm::log10f(255.0 * 255.0 * 169.0 * s.mbs as f32 / s.squared_error.max(1) as f32)
}

/// A higher QP gives smaller and worse frames, and the options do what they should.
async fn quality(enc: Encoder, b: &mut Buffers) -> Encoder {
    draw(b, 0);
    let picture = Picture::Nv12 { y: &b.y.0, uv: &b.uv.0 };
    let out = &mut b.out.0;
    let mut enc = unwrap!(enc.into_h264(CONFIG, &mut b.refs.0).map_err(|(_, e)| e));
    let mut last = (usize::MAX, f32::MAX);
    for qp in [10, 20, 30, 40, 50] {
        unwrap!(enc.set_qp(qp));
        let len = unwrap!(enc.encode(picture, FrameType::Idr, out).await);
        let stats = enc.frame_stats();
        let psnr = psnr(stats);
        info!("QP {}: {} bytes, {} dB", qp, len, psnr);
        defmt::assert_eq!(stats.mbs, 80);
        defmt::assert_eq!(stats.qp_sum, 80 * qp as u32);
        defmt::assert!(len < last.0 && psnr < last.1);
        // The quantizer step doubles every 6 QPs: 6 dB.
        defmt::assert!(psnr > 60.0 - qp as f32);
        last = (len, psnr);
    }
    unwrap!(enc.set_qp(40));
    let plain = unwrap!(enc.encode(picture, FrameType::Idr, out).await);

    // A region of interest takes more bits.
    let area = MbArea {
        left: 2,
        top: 1,
        right: 6,
        bottom: 4,
    };
    let default = H264Options::default();
    unwrap!(enc.set_options(H264Options {
        roi: [Some((area, 10)), None],
        ..default
    }));
    let roi = unwrap!(enc.encode(picture, FrameType::Idr, out).await);
    defmt::assert!(roi > plain);
    defmt::assert_eq!(enc.frame_stats().qp_sum, 80 * 40 - 12 * 10);

    // The same picture again takes next to nothing, but for the macroblocks that are intra.
    unwrap!(enc.set_options(default));
    unwrap!(enc.encode(picture, FrameType::Idr, out).await);
    let still = unwrap!(enc.encode(picture, FrameType::P, out).await);
    let intra = H264Options {
        intra_area: Some(area),
        ..default
    };
    let refresh = H264Options {
        cir_interval: 5,
        ..default
    };
    for opts in [intra, refresh] {
        unwrap!(enc.set_options(opts));
        let len = unwrap!(enc.encode(picture, FrameType::P, out).await);
        info!("still: {} bytes, with intra macroblocks {}", still, len);
        defmt::assert!(len > still + 12);
        check_frame(&out[..len], FrameType::P, 1);
    }

    // A change of the parameter sets starts anew.
    unwrap!(enc.set_options(H264Options {
        transform_8x8: true,
        ..default
    }));
    let len = unwrap!(enc.encode(picture, FrameType::P, out).await);
    check_frame(&out[..len], FrameType::Idr, 1);
    enc.into_jpeg()
}

/// Slices are handed out while the rest of the frame is still on its way in.
async fn slices(enc: Encoder, b: &mut Buffers) -> Encoder {
    draw(b, 0);
    let mut enc = unwrap!(enc.into_h264(CONFIG, &mut b.refs.0).map_err(|(_, e)| e));
    unwrap!(enc.set_slice_rows(2));
    let mut ring = Nv12Ring::new(&mut b.ring_y.0, &mut b.ring_uv.0, 1);
    let (y, uv) = (&b.y.0, &b.uv.0);
    let mut frame = unwrap!(enc.begin_rows(&mut ring, FrameType::Idr, &mut b.out.0));
    let headers = frame.ready();
    let mut seen = [headers; ROWS + 1];
    for row in 0..ROWS {
        let push = frame.push(async |a, c| {
            a.copy_from_slice(&y[row * ROW..][..ROW]);
            c.copy_from_slice(&uv[row * ROW / 2..][..ROW / 2]);
        });
        unwrap!(push.await);
        // More than it takes for a row.
        Timer::after_millis(1).await;
        seen[row + 1] = frame.ready();
        defmt::assert!(!frame.is_done() || row + 1 == ROWS);
    }
    let len = unwrap!(frame.finish().await);
    info!("ready after each row: {}, all: {}", seen, len);
    defmt::assert!(seen.is_sorted() && seen[ROWS - 1] > headers && seen[ROWS - 1] < len);
    check_frame(&b.out.0[..len], FrameType::Idr, ROWS / 2);
    // It stops at the end of a slice each time.
    let mut found = [(0, 0); 16];
    let n = nals(&b.out.0[..len], &mut found);
    for ready in seen {
        let mut end = 0;
        let ends = found[..n].iter().any(|(_, size)| {
            end += size;
            end == ready
        });
        defmt::assert!(ends, "{}", ready);
    }
    enc.into_jpeg()
}

/// After everything that ends a frame early, the next is an IDR frame, as good as the first.
async fn recover(enc: Encoder, b: &mut Buffers) -> Encoder {
    draw(b, 0);
    let picture = Picture::Nv12 { y: &b.y.0, uv: &b.uv.0 };
    let out = &mut b.out.0;
    let mut enc = unwrap!(enc.into_h264(CONFIG, &mut b.refs.0).map_err(|(_, e)| e));
    unwrap!(enc.encode(picture, FrameType::Idr, out).await);
    let good = enc.frame_stats();

    for what in 0..36u64 {
        match what {
            0 => {
                let r = enc.encode(picture, FrameType::Idr, &mut out[..512]).await;
                defmt::assert_eq!(r, Err(Error::OutputFull));
            }
            1 => {
                // The producer is ahead of the encoder by more than the ring.
                let mut ring = Nv12Ring::new(&mut b.ring_y.0, &mut b.ring_uv.0, 1);
                let mut frame = unwrap!(enc.begin_rows(&mut ring, FrameType::Idr, out));
                for _ in 0..ROWS {
                    unwrap!(frame.push_written());
                }
                defmt::assert_eq!(frame.finish().await, Err(Error::InputOverrun));
            }
            // Dropped after some rows: before the encoder starts, and while it waits for more.
            2..10 => {
                let mut ring = Nv12Ring::new(&mut b.ring_y.0, &mut b.ring_uv.0, 1);
                let mut frame = unwrap!(enc.begin_rows(&mut ring, FrameType::Idr, out));
                for _ in 2..what {
                    unwrap!(frame.push(async |_, _| {}).await);
                }
            }
            // Dropped anywhere in a whole frame. It may also end in time, then a P frame follows:
            // ask for the IDR frame.
            _ => {
                let limit = Duration::from_micros((what - 10) * 10);
                let _ = with_timeout(limit, enc.encode(picture, FrameType::Idr, out)).await;
            }
        }
        let kind = if what < 10 { FrameType::P } else { FrameType::Idr };
        let len = unwrap!(with_timeout(Duration::from_millis(100), enc.encode(picture, kind, out)).await);
        check_frame(&out[..unwrap!(len)], FrameType::Idr, 1);
        defmt::assert_eq!(enc.frame_stats(), good, "after {}", what);
    }
    enc.into_jpeg()
}

/// JPEG pictures, between the H.264 streams: the same each time.
async fn jpeg(mut enc: Encoder, b: &mut Buffers) -> Encoder {
    draw(b, 0);
    let mut last = 0;
    for quality in [10, 50, 90] {
        let cfg = JpegConfig {
            width: W as u16,
            height: H as u16,
            quality,
        };
        let picture = Picture::Nv12 { y: &b.y.0, uv: &b.uv.0 };
        let len = unwrap!(enc.encode(picture, &cfg, &mut b.out.0).await);
        info!("JPEG at quality {}: {} bytes", quality, len);
        defmt::assert!(b.out.0[..2] == [0xff, 0xd8] && b.out.0[len - 2..len] == [0xff, 0xd9]);
        defmt::assert!(len > last);
        last = len;

        let mut h264 = unwrap!(enc.into_h264_intra(CONFIG, &mut b.refs.0).map_err(|(_, e)| e));
        let len264 = unwrap!(h264.encode(picture, FrameType::P, &mut b.other.0).await);
        check_frame(&b.other.0[..len264], FrameType::Idr, 1);
        enc = h264.into_jpeg();
        let again = unwrap!(enc.encode(picture, &cfg, &mut b.other.0).await);
        defmt::assert!(b.other.0[..again] == b.out.0[..len], "quality {}", quality);
    }
    enc
}

#[embassy_executor::main(executor = "common::Executor", entry = "cortex_m_rt::entry")]
async fn main(_spawner: Spawner) {
    let p: embassy_stm32::Peripherals = init();
    let b = BUFFERS.take();

    let enc = Venc::new_jpeg(p.VENC, irqs!(VENC));
    info!("{:?}", enc.hardware_config());
    let enc = jpeg(enc, b).await;
    let enc = rows_and_whole(enc, b).await;
    let enc = quality(enc, b).await;
    let enc = slices(enc, b).await;
    let enc = recover(enc, b).await;
    jpeg(enc, b).await;

    info!("Test OK");
    cortex_m::asm::bkpt();
}
