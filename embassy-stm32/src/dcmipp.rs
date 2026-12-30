//! DCMIPP (Digital Camera Interface Pixel Pipeline).
//!
//! Sits downstream of the CSI-2 Host (or the legacy parallel DVP input) and
//! writes pixel data into SRAM through its own AXI master. The peripheral
//! exposes three independent pixel pipes:
//!
//! - **Pipe0** — raw dump. No ISP, no colour conversion: bytes from the CSI
//!   packet payload land in memory in 32-bit words. Good for DMA-ing Bayer
//!   straight to CV/NN workloads, or for dumping ancillary data (embedded
//!   lines, CSI headers).
//! - **Pipe1** — the main pipe. An ISP, crop, downsize, and a pixel packer
//!   with full format support including multi-planar YUV.
//! - **Pipe2** — ancillary pipe, sharing Pipe1's ISP front end. Supports
//!   crop + downsize and coplanar output formats only (single memory plane);
//!   typical use is a low-resolution preview running alongside a Pipe1 full
//!   frame.
//!
//! The ISP and the blocks after it, in the order the pixels go through them. All are off unless
//! set up:
//!
//! | Block | Set up with | Pipe2 |
//! |---|---|---|
//! | Removal of lines | [`Pipe1Config::line_removal`] | shared |
//! | Bad pixel removal | [`Pipe1::set_bad_pixel_removal`] | shared |
//! | Input decimation | [`Pipe1Config::input_decimation`] | shared |
//! | Black level | [`Pipe1::set_black_level`] | shared |
//! | Exposure and white balance | [`Pipe1::set_exposure`] | shared |
//! | Demosaicing | [`Pipe1Config::demosaic`], [`Pipe1::set_demosaic_filters`] | shared |
//! | Colour matrix | [`Pipe1::set_color_matrix`] | shared |
//! | Contrast | [`Pipe1::set_contrast`] | shared |
//! | Crop, decimation, downsize | [`Pipe1Config`] | [`Pipe2Config`] |
//! | Regions of interest | [`Pipe1::set_regions`] | [`Pipe2::set_regions`] |
//! | Gamma | [`Pipe1::set_gamma_enable`] | [`Pipe2::set_gamma_enable`] |
//! | RGB to YUV | [`Pipe1::set_yuv_conversion`] | none |
//!
//! [`Pipe1::set_statistics`] measures the frame before the black level or after the demosaicing.
//! The setters can be called while streaming: they apply from the next frame, unless they say
//! otherwise.
//!
//! The three pipes run concurrently. [`Dcmipp::new`] enables the peripheral
//! clock and NVIC line once; [`Dcmipp::split`] hands out the three pipe
//! handles, which are independent `Send`able objects with their own async
//! wakers. The single interrupt line is shared: on fire, the handler reads
//! the common status register and wakes whichever pipe's frame/overrun
//! flags are asserted.

use core::future::poll_fn;
use core::marker::PhantomData;
use core::mem::DropGuard;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use core::task::Poll;

use embassy_hal_internal::PeripheralType;
use embassy_sync::waitqueue::AtomicWaker;

use crate::interrupt::typelevel::Interrupt;
use crate::{Peri, dcache, interrupt, rcc};

/// Interrupt handler.
pub struct InterruptHandler<T: Instance> {
    _marker: PhantomData<T>,
}

impl<T: Instance> interrupt::typelevel::Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        let r = T::regs();
        let sr = r.cmsr2().read();

        if sr.framef(0) || sr.ovrf(0) {
            r.p0ier().modify(|w| {
                w.set_frameie(false);
                w.set_ovrie(false);
            });
            PIPE0_STATE.waker.wake();
        }
        if P1_STREAM.on.load(Ordering::Relaxed) {
            let sr = r.p1sr().read();
            let flags = sr.0 & 0x87;
            if flags != 0 {
                r.p1fcr().write_value(crate::pac::dcmipp::regs::Fcr(flags));
                P1_STREAM.note(sr);
                PIPE1_STATE.waker.wake();
            }
        } else if sr.framef(1) || sr.ovrf(1) {
            r.p1ier().modify(|w| {
                w.set_frameie(false);
                w.set_ovrie(false);
            });
            PIPE1_STATE.waker.wake();
        }
        if sr.framef(2) || sr.ovrf(2) {
            r.p2ier().modify(|w| {
                w.set_frameie(false);
                w.set_ovrie(false);
            });
            PIPE2_STATE.waker.wake();
        }
    }
}

struct State {
    waker: AtomicWaker,
}

impl State {
    const fn new() -> State {
        State {
            waker: AtomicWaker::new(),
        }
    }
}

static PIPE0_STATE: State = State::new();
static PIPE1_STATE: State = State::new();
static PIPE2_STATE: State = State::new();
static P1_STREAM: Stream = Stream::new();

/// The events of a stream of [`Pipe1::start_streaming`], noted by the interrupt handler.
struct Stream {
    on: AtomicBool,
    frame: AtomicU32,
    /// Line events of the frame, then the `DONE` and `OVERRUN` flags.
    events: AtomicU32,
}

const DONE: u32 = 1 << 30;
const OVERRUN: u32 = 1 << 31;

impl Stream {
    const fn new() -> Self {
        Self {
            on: AtomicBool::new(false),
            frame: AtomicU32::new(0),
            events: AtomicU32::new(0),
        }
    }

    /// Note the flags of `sr`. With more than one, they happened in the order of the frame:
    /// its start, line events, the end with a line event, and the overrun anywhere.
    fn note(&self, sr: crate::pac::dcmipp::regs::Sr) {
        // With the start of a frame, an end is that of the frame before, with its last line event:
        // the interrupt was late by the sensor's vertical blanking. That frame is past now.
        let end = sr.framef() && !sr.vsyncf();
        if sr.vsyncf() {
            self.events.store(0, Ordering::Relaxed);
            self.frame.fetch_add(1, Ordering::Release);
        }
        // Only this handler writes: the count stays far below the flags.
        if sr.linef() && (end || !sr.framef()) {
            self.events.fetch_add(1, Ordering::Release);
        }
        let flags = if end { DONE } else { 0 } | if sr.ovrf() { OVERRUN } else { 0 };
        if flags != 0 {
            self.events.fetch_or(flags, Ordering::Release);
        }
    }

    fn position(&self) -> StreamPosition {
        critical_section::with(|_| {
            let e = self.events.load(Ordering::Acquire);
            StreamPosition {
                frame: self.frame.load(Ordering::Acquire),
                events: e & !(DONE | OVERRUN),
                done: e & DONE != 0,
                overrun: e & OVERRUN != 0,
            }
        })
    }
}

/// DCMIPP error.
#[derive(Debug, Eq, PartialEq, Copy, Clone)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error {
    /// Output FIFO overrun while streaming to memory.
    Overrun,
    /// The frame doesn't fit the buffer given to `capture`: Pipe0 wrote as much of it as fits,
    /// Pipe1 and Pipe2 didn't start.
    BufferTooSmall,
}

/// Pixel format on the output side of Pipe1 / Pipe2.
///
/// Value encoding matches the `PnPPCR.FORMAT` field in RM0486 §39.14.85. See
/// [`PixelFormat::is_coplanar`] for the subset accepted by Pipe2.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum PixelFormat {
    /// RGB888 (24 bpp, packed 4-byte aligned).
    Rgb888 = 0x0,
    /// RGB565 (16 bpp).
    Rgb565 = 0x1,
    /// ARGB8888 (alpha = 0xFF).
    Argb8888 = 0x2,
    /// RGBA8888 (alpha = 0xFF).
    Rgba8888 = 0x3,
    /// Monochrome 8-bit luminance.
    Y8 = 0x4,
    /// YUV444 interleaved (32 bpp, AYUV).
    Yuv444 = 0x5,
    /// YUV422 interleaved, YUYV byte order.
    Yuv422Yuyv = 0x6,
    /// YUV422 semi-planar (2-buffer).
    Yuv422SemiPlanar = 0x7,
    /// YUV420 semi-planar (2-buffer, NV21; set `swap_rb` for NV12).
    Yuv420SemiPlanar = 0x8,
    /// YUV420 planar (3-buffer, YV12).
    Yuv420Planar = 0x9,
    /// YUV422 interleaved, UYVY byte order.
    Yuv422Uyvy = 0xA,
}

impl PixelFormat {
    /// Whether this format fits in a single memory plane. Pipe2 requires it.
    pub const fn is_coplanar(self) -> bool {
        !matches!(
            self,
            PixelFormat::Yuv422SemiPlanar | PixelFormat::Yuv420SemiPlanar | PixelFormat::Yuv420Planar
        )
    }
}

/// Which interface feeds the pipeline with pixels.
///
/// This is a DCMIPP-wide setting (one mux for all three pipes). Whichever
/// pipe is configured last wins; in practice all three pipes share a single
/// physical sensor so their configs all name the same source.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum InputSource {
    /// Legacy parallel DVP bus.
    Parallel,
    /// CSI-2 Host (MIPI).
    Csi,
}

/// Raw Bayer pattern of the sensor. Encoding matches `P1DMCR.TYPE`
/// (RM0486 §39.14.56).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum BayerPattern {
    /// Red‑Green‑Green‑Blue top-left 2×2 pattern.
    Rggb = 0x0,
    /// Green‑Red‑Blue‑Green top-left 2×2 pattern.
    Grbg = 0x1,
    /// Green‑Blue‑Red‑Green top-left 2×2 pattern.
    Gbrg = 0x2,
    /// Blue‑Green‑Green‑Red top-left 2×2 pattern.
    Bggr = 0x3,
}

/// Crop window. Coordinates and sizes are in pixels for Pipe1/Pipe2. On
/// Pipe0 (raw word-aligned dump) the same struct is reused but values are
/// interpreted as 32-bit words horizontally.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct CropConfig {
    /// Top-left origin `(x, y)`.
    pub origin: (u16, u16),
    /// Window `(width, height)`.
    pub size: (u16, u16),
}

/// Downsize configuration for Pipe1 / Pipe2.
///
/// The resizer runs after crop. RM0486 §39.7.4 gives the math used here:
/// fixed-point downsize ratio + inverse-ratio divisor + final output
/// dimensions. Ratios are clamped to the hardware's 1×..8× range.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DownsizeConfig {
    /// Pixel dimensions entering the resizer (typically the sensor's active
    /// frame size, or the crop window size if crop is enabled).
    pub input: (u16, u16),
    /// Pixel dimensions written to memory.
    pub output: (u16, u16),
}

/// How many of the pixels or lines a decimation keeps.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Decimate {
    /// All.
    All = 0,
    /// One in 2.
    By2 = 1,
    /// One in 4.
    By4 = 2,
    /// One in 8.
    By8 = 3,
}

/// Decimation: drops pixels and lines, where the downsize averages them. Use it for what the
/// downsize can't do alone: more than 8 times smaller, or an input wider than the 2688 pixels
/// that the demosaicing takes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DecimationConfig {
    /// The pixels of a line to keep.
    pub horizontal: Decimate,
    /// The lines to keep.
    pub vertical: Decimate,
}

/// Lines to remove from the frame before any processing: statistics that a sensor puts above
/// and below the picture, which would disturb the demosaicing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct LineRemoval {
    /// Lines to remove at the top, 0 to 7.
    pub first: u8,
    /// Lines to keep after those, 1 to 4094, or `None` for all the others.
    pub keep: Option<u16>,
}

/// The line width of the rectangles of [`Pipe1::set_regions`] and [`Pipe2::set_regions`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum LineWidth {
    /// 1 pixel.
    Px1 = 0,
    /// 2 pixels.
    Px2 = 1,
    /// 4 pixels.
    Px4 = 2,
    /// 8 pixels.
    Px8 = 3,
}

/// A region of interest, see [`Pipe1::set_regions`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Region {
    /// The top left pixel of the outline, `(x, y)`. What's within the lines starts a line width
    /// further.
    pub origin: (u16, u16),
    /// The size of what's within the lines, `(width, height)`.
    pub size: (u16, u16),
    /// The colour of the lines, `[R, G, B]`. The hardware has the 2 most significant bits of each:
    /// 0, 85, 170 or 255.
    pub color: [u8; 3],
}

/// Set up the ROIs of a pipe, whose registers are `ri` and `common`.
fn set_regions(
    ri: impl Fn(usize) -> crate::pac::dcmipp::Roi,
    common: crate::pac::common::Reg<crate::pac::dcmipp::regs::Cmricr, crate::pac::common::RW>,
    regions: &[Region],
    width: LineWidth,
) {
    assert!(regions.len() <= 8);
    for (n, region) in regions.iter().enumerate() {
        ri(n).cr1().write(|w| {
            w.set_hstart(region.origin.0 & 0x0FFF);
            w.set_vstart(region.origin.1 & 0x0FFF);
            w.set_clr(region.color[0] >> 6);
            w.set_clg(region.color[1] >> 6);
            w.set_clb(region.color[2] >> 6);
        });
        ri(n).cr2().write(|w| {
            w.set_hsize(region.size.0 & 0x0FFF);
            w.set_vsize(region.size.1 & 0x0FFF);
        });
    }
    common.write(|w| {
        w.set_roilsz(crate::pac::dcmipp::vals::Roilsz::from_bits(width as u8));
        for n in 0..regions.len() {
            w.set_roien(n, true);
        }
    });
}

/// The register of a decimation.
fn decimation_reg(d: Option<DecimationConfig>) -> crate::pac::dcmipp::regs::Dccr {
    let mut w = crate::pac::dcmipp::regs::Dccr::default();
    if let Some(d) = d {
        w.set_enable(true);
        w.set_hdec(crate::pac::dcmipp::vals::Dec::from_bits(d.horizontal as u8));
        w.set_vdec(crate::pac::dcmipp::vals::Dec::from_bits(d.vertical as u8));
    }
    w
}

/// The lines that a pipe writes, if the crop or the downsize sets their number: the decimation is
/// between the two.
fn frame_lines(
    crop: crate::pac::dcmipp::regs::Crszr,
    decimation: crate::pac::dcmipp::regs::Dccr,
    downsize: crate::pac::dcmipp::regs::Dscr,
    size: crate::pac::dcmipp::regs::Dsszr,
) -> Option<u16> {
    if downsize.enable() {
        return Some(size.vsize());
    }
    let by = if decimation.enable() {
        1 << decimation.vdec().to_bits()
    } else {
        1
    };
    crop.enable().then(|| crop.vsize().div_ceil(by))
}

/// Per-channel multiplicative gain applied through the Pipe1 colour-
/// conversion matrix as a diagonal. `1.0` is pass-through. The hardware
/// encodes each coefficient as 11-bit signed two's complement with a
/// scale of `256 = 1.0` (matches the ST ISP middleware's `To_CConv_Reg`).
/// The effective positive range is therefore ~`0.0..3.99`; values
/// outside saturate.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ChannelGains {
    /// Red gain.
    pub r: f32,
    /// Green gain.
    pub g: f32,
    /// Blue gain.
    pub b: f32,
}

impl ChannelGains {
    /// Identity (1.0, 1.0, 1.0).
    pub const IDENTITY: Self = Self { r: 1.0, g: 1.0, b: 1.0 };
}

/// 3×3 colour-conversion matrix with per-row offsets, for [`Pipe1::set_color_matrix`] and
/// [`Pipe1::set_yuv_conversion`].
///
/// Hardware applies `out = M · in + offset`, clamped to [`clamp`](Self::clamp). Coefficients are
/// encoded as 11-bit signed Q2.8 (effective range `-4.0 ..= +3.996`, identity coefficient `1.0`);
/// offsets are 10-bit signed integers (range `-512 ..= 511`) added to the matrix product.
///
/// The rows are the outputs and the columns the inputs, both in the order R, G, B. YUV is in that
/// of the hardware: V (Cr), Y, U (Cb).
///
/// Typical use: write a colour-correction matrix derived from sensor characterisation against a
/// Macbeth chart, plus zero offsets. For pass-through use [`ColorMatrix::IDENTITY`].
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ColorMatrix {
    /// Row-major 3×3 coefficients. Element `[i][j]` multiplies input
    /// channel `j` to contribute to output channel `i`, with rows in
    /// R/G/B order.
    pub coeffs: [[f32; 3]; 3],
    /// Per-row offsets in 8-bit-output units, i.e. an offset of `+16.0`
    /// shifts the corresponding output channel up by 16/255.
    pub offsets: [f32; 3],
    /// The range to clamp the output to.
    pub clamp: Clamp,
}

/// The output range of a [`ColorMatrix`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Clamp {
    /// `[0, 255]`.
    Full,
    /// `[16, 235]`: limited range RGB.
    Rgb,
    /// `[16, 235]` for Y, the second row, and `[16, 240]` for V and U, the others: limited range
    /// YUV.
    Yuv,
}

impl ColorMatrix {
    /// Identity matrix with zero offsets, clamped to `[0, 255]`. Passing
    /// this to [`Pipe1::set_color_matrix`] should produce a frame
    /// pixel-identical to "no CCM applied" — a useful sanity check
    /// that the encoding into the hardware Q-format is correct.
    pub const IDENTITY: Self = Self {
        coeffs: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        offsets: [0.0, 0.0, 0.0],
        clamp: Clamp::Full,
    };

    /// RGB to BT.601 YUV, Y in `[16, 235]` and U, V in `[16, 240]`: the default of most video
    /// decoders.
    pub const RGB_TO_YUV601: Self = Self::rgb_to_yuv(BT601, LIMITED);

    /// RGB to BT.601 YUV in `[0, 255]`: what JPEG files hold.
    pub const RGB_TO_YUV601_FULL: Self = Self::rgb_to_yuv(BT601, FULL);

    /// RGB to BT.709 YUV, Y in `[16, 235]` and U, V in `[16, 240]`.
    pub const RGB_TO_YUV709: Self = Self::rgb_to_yuv(BT709, LIMITED);

    /// RGB to BT.709 YUV in `[0, 255]`.
    pub const RGB_TO_YUV709_FULL: Self = Self::rgb_to_yuv(BT709, FULL);

    /// The inverse of [`RGB_TO_YUV601`](Self::RGB_TO_YUV601): [`Pipe1::set_color_matrix`] makes
    /// RGB of what a YUV sensor sends with it, which the blocks after it work on.
    pub const YUV601_TO_RGB: Self = Self::yuv_to_rgb(BT601, LIMITED);

    /// The inverse of [`RGB_TO_YUV601_FULL`](Self::RGB_TO_YUV601_FULL).
    pub const YUV601_FULL_TO_RGB: Self = Self::yuv_to_rgb(BT601, FULL);

    /// The inverse of [`RGB_TO_YUV709`](Self::RGB_TO_YUV709).
    pub const YUV709_TO_RGB: Self = Self::yuv_to_rgb(BT709, LIMITED);

    /// The inverse of [`RGB_TO_YUV709_FULL`](Self::RGB_TO_YUV709_FULL).
    pub const YUV709_FULL_TO_RGB: Self = Self::yuv_to_rgb(BT709, FULL);

    /// RGB to YUV with the luma weights `k` of R, G and B.
    const fn rgb_to_yuv(k: [f32; 3], range: YuvRange) -> Self {
        let [kr, kg, kb] = k;
        let y = range.y;
        let (v, u) = (range.c / (2.0 * (1.0 - kr)), range.c / (2.0 * (1.0 - kb)));
        Self {
            coeffs: [
                [v * (1.0 - kr), -v * kg, -v * kb],
                [y * kr, y * kg, y * kb],
                [-u * kr, -u * kg, u * (1.0 - kb)],
            ],
            offsets: [128.0, range.y0, 128.0],
            clamp: range.clamp,
        }
    }

    /// YUV to RGB with the luma weights `k` of R, G and B.
    const fn yuv_to_rgb(k: [f32; 3], range: YuvRange) -> Self {
        let [kr, kg, kb] = k;
        let y = 1.0 / range.y;
        let (v, u) = (2.0 * (1.0 - kr) / range.c, 2.0 * (1.0 - kb) / range.c);
        let (gv, gu) = (-v * kr / kg, -u * kb / kg);
        let y0 = -y * range.y0;
        Self {
            coeffs: [[v, y, 0.0], [gv, y, gu], [0.0, y, u]],
            offsets: [y0 - 128.0 * v, y0 - 128.0 * (gv + gu), y0 - 128.0 * u],
            clamp: Clamp::Full,
        }
    }
}

/// The luma weights of R, G and B in ITU-R BT.601.
const BT601: [f32; 3] = [0.299, 0.587, 0.114];
/// The luma weights of R, G and B in ITU-R BT.709.
const BT709: [f32; 3] = [0.2126, 0.7152, 0.0722];

/// The range of YUV.
struct YuvRange {
    /// The span of Y, relative to that of RGB.
    y: f32,
    /// The span of U and V.
    c: f32,
    /// Black.
    y0: f32,
    clamp: Clamp,
}

const FULL: YuvRange = YuvRange {
    y: 1.0,
    c: 1.0,
    y0: 0.0,
    clamp: Clamp::Full,
};
const LIMITED: YuvRange = YuvRange {
    y: 219.0 / 255.0,
    c: 224.0 / 255.0,
    y0: 16.0,
    clamp: Clamp::Yuv,
};

/// A gain of R, G and B for [`Pipe1::set_exposure`]: 1.0 keeps a component as it is.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RgbGains {
    /// Red gain.
    pub r: f32,
    /// Green gain.
    pub g: f32,
    /// Blue gain.
    pub b: f32,
}

impl RgbGains {
    /// All gains 1.0.
    pub const UNITY: Self = Self { r: 1.0, g: 1.0, b: 1.0 };
}

/// A black level for [`Pipe1::set_black_level`]: subtracted from R, G and B, in units of the
/// 8 most significant bits of the sensor's components (a level of 64 out of 1023 in a 10-bit
/// raw Bayer is 16).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BlackLevel {
    /// Red.
    pub r: u8,
    /// Green.
    pub g: u8,
    /// Blue.
    pub b: u8,
}

/// Strengths of the demosaicing filters for [`Pipe1::set_demosaic_filters`], each 0 (off, a
/// plain linear interpolation) to 7 (the strongest). The filters sharpen edges and lines but
/// can bleed colour. RM0486 suggests 6, 4, 4, 2 as a compromise.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DemosaicFilters {
    /// Edge detection.
    pub edge: u8,
    /// Horizontal line detection.
    pub line_h: u8,
    /// Vertical line detection.
    pub line_v: u8,
    /// Lone pixel (peak) detection.
    pub peak: u8,
}

/// What a statistics accumulator of Pipe1 samples, see [`Pipe1::set_statistics`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum StatSource {
    /// Red, before the black level, the exposure and the demosaicing. In raw Bayer the red
    /// components only.
    PreRed,
    /// Green, before processing.
    PreGreen,
    /// Blue, before processing.
    PreBlue,
    /// Luma, `R / 4 + G / 2 + B / 4`, before processing. In raw Bayer every component.
    PreLuma,
    /// Red, after the demosaicing.
    PostRed,
    /// Green, after the demosaicing.
    PostGreen,
    /// Blue, after the demosaicing.
    PostBlue,
    /// Luma, `R / 4 + G / 2 + B / 4`, after the demosaicing.
    PostLuma,
}

/// Components that an average leaves out, see [`StatMode::Average`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum StatRange {
    /// None.
    All,
    /// Those below 16 or from 240.
    Within16,
    /// Those below 32 or from 224.
    Within32,
    /// Those below 64 or from 192.
    Within64,
}

/// A group of three thresholds, see [`StatMode::Bins`]. Accumulator 0 counts the components
/// past the first threshold, 1 past the second and 2 past the third.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum StatBins {
    /// Below 4, 8 and 16.
    Low,
    /// Below 32, 64 and 128.
    LowMid,
    /// From 128, 192 and 224.
    HighMid,
    /// From 240, 248 and 252.
    High,
}

/// What a statistics accumulator of Pipe1 sums over a frame, see [`Pipe1::set_statistics`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum StatMode {
    /// The 8-bit components, in the range: the result is their sum / 256.
    Average(StatRange),
    /// The number of components past the threshold of the accumulator in the group: the result
    /// is that number.
    Bins(StatBins),
}

/// Where a frame streamed by [`Pipe1::start_streaming`] is: frames start at their first
/// line, and line events come every so many lines, and at the end of the frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct StreamPosition {
    /// Frames started since the stream started: the first is 1.
    pub frame: u32,
    /// Line events of that frame.
    pub events: u32,
    /// The frame is complete.
    pub done: bool,
    /// The frame overran: the pipe dropped pixels.
    pub overrun: bool,
}

/// Round half away from zero. `f32::round` isn't in `core` and a libm
/// dependency for this single use isn't worth it.
fn round_half_away_from_zero(v: f32) -> i32 {
    if v >= 0.0 { (v + 0.5) as i32 } else { (v - 0.5) as i32 }
}

/// Encode a Q2.8-format coefficient (range `-4.0 ..= +3.996`) as an
/// 11-bit signed two's-complement field for the CCM coefficient registers.
fn q28_to_reg11(v: f32) -> u16 {
    let scaled = round_half_away_from_zero((v * 256.0).clamp(-1024.0, 1023.0));
    (scaled as u16) & 0x07FF
}

/// Encode a CCM offset (range `-512.0 ..= +511.0`, units of 8-bit output
/// channel) as a 10-bit signed two's-complement field.
fn offset_to_reg10(v: f32) -> u16 {
    let scaled = round_half_away_from_zero(v.clamp(-512.0, 511.0));
    (scaled as u16) & 0x03FF
}

/// Pipe0 (raw dump) configuration.
///
/// Pipe0 bypasses the ISP and writes CSI packet payload bytes to memory in
/// 32-bit words. Use this for Bayer dumping, embedded-line capture, or any
/// pass-through scenario where the ISP is not wanted.
#[non_exhaustive]
pub struct Pipe0Config {
    /// Upstream source (shared across pipes, see [`InputSource`]).
    pub source: InputSource,
    /// CSI-2 virtual channel (0..=3) to latch pixels from.
    pub virtual_channel: u8,
    /// Line pitch in bytes. Must be a multiple of 16.
    pub pitch_bytes: u16,
    /// Optional crop window (expressed in 32-bit words horizontally, pixels
    /// vertically — Pipe0 uses the word-granular stat/crop register).
    pub crop: Option<CropConfig>,
}

impl Pipe0Config {
    /// Create a Pipe0 configuration with VC0 and no crop.
    pub const fn new(source: InputSource, pitch_bytes: u16) -> Self {
        Self {
            source,
            virtual_channel: 0,
            pitch_bytes,
            crop: None,
        }
    }
}

/// Pipe1 (main) configuration.
#[non_exhaustive]
pub struct Pipe1Config {
    /// Upstream source.
    pub source: InputSource,
    /// CSI-2 virtual channel (0..=3) to latch pixels from.
    pub virtual_channel: u8,
    /// CSI-2 data type ID to filter the incoming stream (e.g. `0x2B` for
    /// RAW10, `0x24` for RGB888). Ignored when `source` is
    /// [`InputSource::Parallel`]. Defaults to `0x2B` (RAW10) — the most
    /// common Bayer-sensor format.
    pub csi_data_type: u8,
    /// Output pixel format as written to memory.
    pub output: PixelFormat,
    /// Line pitch in bytes. Must be a multiple of 16 per RM0486 §39.14.88.
    pub pitch_bytes: u16,
    /// Swap R/B components (or U/V for YUV). Useful e.g. to flip NV21 ↔ NV12.
    pub swap_rb: bool,
    /// Lines to remove from the frame, before any processing.
    pub line_removal: Option<LineRemoval>,
    /// Decimation of the input, before the demosaicing, which takes at most 2688 pixels per line.
    /// Of raw Bayer it keeps pairs of pixels and of lines, so the pattern stays.
    pub input_decimation: Option<DecimationConfig>,
    /// Demosaic configuration. `None` bypasses the demosaic block (input must
    /// already be RGB/YUV). `Some(pattern)` enables it for the given Bayer
    /// layout — required when the sensor feeds 8/10/12/14-bit raw Bayer.
    pub demosaic: Option<BayerPattern>,
    /// Crop window (in pixels). Applied before downsize.
    pub crop: Option<CropConfig>,
    /// Decimation after the crop and before the downsize.
    pub decimation: Option<DecimationConfig>,
    /// Downsize configuration. Ratios outside 1×..8× are clamped.
    pub downsize: Option<DownsizeConfig>,
}

impl Pipe1Config {
    /// Create a Pipe1 configuration with default R/B order, virtual channel 0,
    /// RAW10 CSI data type, no demosaic, no crop, and no downsize.
    /// `pitch_bytes` must be a multiple of 16 (DCMIPP output alignment).
    pub const fn new(source: InputSource, output: PixelFormat, pitch_bytes: u16) -> Self {
        Self {
            source,
            virtual_channel: 0,
            csi_data_type: 0x2B,
            output,
            pitch_bytes,
            swap_rb: false,
            line_removal: None,
            input_decimation: None,
            demosaic: None,
            crop: None,
            decimation: None,
            downsize: None,
        }
    }
}

/// Pipe2 (ancillary) configuration.
///
/// Pipe2 shares Pipe1's ISP front end and only supports coplanar output
/// formats. Passing a multi-planar [`PixelFormat`] to [`Pipe2::configure`]
/// panics.
#[non_exhaustive]
pub struct Pipe2Config {
    /// Upstream source.
    pub source: InputSource,
    /// CSI-2 virtual channel (0..=3) to latch pixels from.
    pub virtual_channel: u8,
    /// Output pixel format. Must satisfy [`PixelFormat::is_coplanar`].
    pub output: PixelFormat,
    /// Line pitch in bytes. Must be a multiple of 16.
    pub pitch_bytes: u16,
    /// Swap R/B components (or U/V for YUV).
    pub swap_rb: bool,
    /// Crop window. Applied before downsize.
    pub crop: Option<CropConfig>,
    /// Decimation after the crop and before the downsize.
    pub decimation: Option<DecimationConfig>,
    /// Downsize configuration.
    pub downsize: Option<DownsizeConfig>,
}

impl Pipe2Config {
    /// Create a Pipe2 configuration with VC0, no crop, no downsize.
    pub const fn new(source: InputSource, output: PixelFormat, pitch_bytes: u16) -> Self {
        Self {
            source,
            virtual_channel: 0,
            output,
            pitch_bytes,
            swap_rb: false,
            crop: None,
            decimation: None,
            downsize: None,
        }
    }
}

/// Given an input and output dimension, compute the fixed-point
/// `(ratio, div)` values required by the DCMIPP resizer for one axis.
/// Per RM0486 §39.7.4:
///   ratio = floor(8192 * input / output), clamped to \[8192, 65535\]
///   div   = floor((1024 * 8192 - 1) / ratio), clamped to \[128, 1023\]
fn downsize_coeffs(input: u16, output: u16) -> (u16, u16) {
    let ratio_num = (input as u32) * 8192;
    let ratio_den = output.max(1) as u32;
    let ratio = (ratio_num / ratio_den).clamp(8192, 65535) as u16;
    let div = ((1024 * 8192 - 1) / ratio as u32).clamp(128, 1023) as u16;
    (ratio, div)
}

/// DCMIPP driver — hands out three independent pipe handles via [`split`].
///
/// [`split`]: Self::split
pub struct Dcmipp<'d, T: Instance> {
    peri: Peri<'d, T>,
}

impl<'d, T: Instance> Dcmipp<'d, T> {
    /// Create a new DCMIPP driver. Enables the peripheral clock, performs a
    /// reset, and unmasks the NVIC line. Pipes start disabled; configure
    /// each one after [`split`].
    ///
    /// [`split`]: Self::split
    pub fn new(
        peri: Peri<'d, T>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
    ) -> Self {
        rcc::enable_and_reset::<T>();
        unsafe { T::Interrupt::enable() };
        Self { peri }
    }

    /// Split into three independent pipe handles. Each can be configured,
    /// started, awaited, and stopped independently; they share only the
    /// peripheral clock, the NVIC line, and the `CMCR.insel` input mux.
    pub fn split(self) -> (Pipe0<'d, T>, Pipe1<'d, T>, Pipe2<'d, T>) {
        (
            Pipe0 {
                _peri: self.peri,
                frame_count: 0,
                dbm_enabled: false,
            },
            Pipe1 {
                _marker: PhantomData,
                frame_count: 0,
                dbm_enabled: false,
            },
            Pipe2 {
                _marker: PhantomData,
                frame_count: 0,
                dbm_enabled: false,
            },
        )
    }
}

fn apply_input_source(source: InputSource, _swap_rb: bool) {
    // CMCR.swaprb is the *common* R/B swap that runs before each pipe.
    // The per-pipe `Pipe1Config::swap_rb` flag drives the output packer's
    // own swap (P1PPCR.swaprb). Setting both swaps cancels them out, so
    // the common one is left cleared and only the packer-side swap is
    // user-controlled.
    crate::pac::DCMIPP.cmcr().modify(|w| {
        w.set_insel(matches!(source, InputSource::Csi));
        w.set_swaprb(false);
    });
}

// ----------------------------------------------------------------------------
// Pipe0
// ----------------------------------------------------------------------------

/// Handle to DCMIPP Pipe0 (raw dump). Obtained from [`Dcmipp::split`].
pub struct Pipe0<'d, T: Instance> {
    _peri: Peri<'d, T>,
    frame_count: u32,
    dbm_enabled: bool,
}

impl<'d, T: Instance> Pipe0<'d, T> {
    /// Configure Pipe0: source, VC, pitch, optional crop. Leaves the pipe
    /// disabled.
    pub fn configure(&mut self, cfg: &Pipe0Config) {
        let r = T::regs();

        apply_input_source(cfg.source, false);

        r.p0fscr().modify(|w| {
            w.set_vc(cfg.virtual_channel & 0x3);
            w.set_pipen(false);
        });

        match cfg.crop {
            Some(c) => {
                r.p0scstr().write(|w| {
                    w.set_hstart(c.origin.0 & 0x0FFF);
                    w.set_vstart(c.origin.1 & 0x0FFF);
                });
                r.p0scszr().write(|w| {
                    w.set_hsize(c.size.0 & 0x0FFF);
                    w.set_vsize(c.size.1 & 0x0FFF);
                    w.set_enable(true);
                });
            }
            None => r.p0scszr().modify(|w| w.set_enable(false)),
        }

        // No DBM yet. Pitch is programmed here but the pitch register is on
        // the common pixel-packer block for Pipe0; see pac::DCMIPP.p0stm0ar
        // usage with pitch-like semantics? Actually RM0486 uses scszr for
        // size and the DMA handles pitch implicitly for Pipe0 word writes.
        // Drop double-buffer mode until a start_continuous call sets it.
        r.p0ppcr().modify(|w| w.set_dbm(false));

        self.dbm_enabled = false;
        let _ = cfg.pitch_bytes; // reserved for future packer changes
    }

    /// Capture one frame into `buffer`, which must be 16-byte aligned. The dump stops at the end
    /// of `buffer`: a frame that doesn't fit gives [`Error::BufferTooSmall`]. With the `dcache`
    /// feature, its D-cache lines are maintained: it should start and end at a 32-byte line.
    pub async fn capture(&mut self, buffer: &mut [u8]) -> Result<(), Error> {
        let r = T::regs();
        assert!(
            buffer.as_ptr() as usize % 16 == 0,
            "DCMIPP buffers must be 16-byte aligned"
        );
        // The dump stops after `buffer`'s whole 32-bit words.
        r.p0dclmtr().write(|w| {
            w.set_limit((buffer.len() / 4).min(0xFF_FFFF) as u32);
            w.set_enable(true);
        });
        let _dma_write = dcache::DmaWrite::new(&mut *buffer);

        r.p0ppcr().modify(|w| w.set_dbm(false));
        r.p0ppm0ar1().write(|w| w.set_m0a(buffer.as_mut_ptr() as u32));

        r.p0fctcr().modify(|w| {
            w.set_cptmode(true);
            w.set_cptreq(true);
        });

        r.p0fcr().write(|w| {
            w.set_cframef(true);
            w.set_covrf(true);
            w.set_climitf(true);
        });
        r.p0ier().modify(|w| {
            w.set_frameie(true);
            w.set_ovrie(true);
        });
        r.p0fscr().modify(|w| w.set_pipen(true));
        // Stops the pipe once the capture is done or dropped, before `_dma_write` drops the frame
        // from the D-cache and `buffer` is released.
        let _stop = DropGuard::new((), |()| {
            r.p0fscr().modify(|w| w.set_pipen(false));
            r.p0fctcr().modify(|w| w.set_cptreq(false));
        });

        poll_fn(|cx| {
            PIPE0_STATE.waker.register(cx.waker());
            let sr = T::regs().p0sr().read();
            if sr.ovrf() {
                T::regs().p0fcr().write(|w| w.set_covrf(true));
                return Poll::Ready(Err(Error::Overrun));
            }
            if sr.framef() {
                T::regs().p0fcr().write(|w| w.set_cframef(true));
                if sr.limitf() {
                    T::regs().p0fcr().write(|w| w.set_climitf(true));
                    return Poll::Ready(Err(Error::BufferTooSmall));
                }
                return Poll::Ready(Ok(()));
            }
            Poll::Pending
        })
        .await
    }

    /// Start continuous double-buffered capture.
    ///
    /// # Safety
    ///
    /// Both buffers must remain valid and uniquely-owned until [`stop`] is
    /// called. The D-cache maintenance of the buffers is the caller's: none of their lines may
    /// be dirty when the DCMIPP writes them, and the CPU must invalidate a frame before reading it.
    ///
    /// [`stop`]: Self::stop
    pub unsafe fn start_continuous(&mut self, buf_a: *mut u8, buf_b: *mut u8) {
        let r = T::regs();
        r.p0ppm0ar1().write(|w| w.set_m0a(buf_a as u32));
        r.p0ppm0ar2().write(|w| w.set_m0a(buf_b as u32));
        // No dump limit, which a `capture` may have left set: the buffers have no length here.
        r.p0dclmtr().write(|w| w.set_enable(false));
        r.p0ppcr().modify(|w| w.set_dbm(true));
        r.p0fctcr().modify(|w| {
            w.set_cptmode(false);
            w.set_cptreq(true);
        });
        r.p0fcr().write(|w| {
            w.set_cframef(true);
            w.set_covrf(true);
        });
        r.p0ier().modify(|w| {
            w.set_frameie(true);
            w.set_ovrie(true);
        });
        r.p0fscr().modify(|w| w.set_pipen(true));
        self.frame_count = 0;
        self.dbm_enabled = true;
    }

    /// Wait for the next frame. Returns the buffer index (0 or 1) that was
    /// just filled.
    pub async fn wait_frame(&mut self) -> Result<u8, Error> {
        let r = T::regs();
        r.p0fcr().write(|w| {
            w.set_cframef(true);
            w.set_covrf(true);
        });
        r.p0ier().modify(|w| {
            w.set_frameie(true);
            w.set_ovrie(true);
        });

        poll_fn(|cx| {
            PIPE0_STATE.waker.register(cx.waker());
            let sr = T::regs().p0sr().read();
            if sr.ovrf() {
                T::regs().p0fcr().write(|w| w.set_covrf(true));
                return Poll::Ready(Err(Error::Overrun));
            }
            if sr.framef() {
                T::regs().p0fcr().write(|w| w.set_cframef(true));
                let idx = if self.dbm_enabled {
                    (self.frame_count & 1) as u8
                } else {
                    0
                };
                self.frame_count = self.frame_count.wrapping_add(1);
                return Poll::Ready(Ok(idx));
            }
            Poll::Pending
        })
        .await
    }

    /// Stop whatever capture is running on Pipe0.
    pub fn stop(&mut self) {
        let r = T::regs();
        r.p0fctcr().modify(|w| w.set_cptreq(false));
        r.p0fscr().modify(|w| w.set_pipen(false));
        r.p0ier().modify(|w| {
            w.set_frameie(false);
            w.set_ovrie(false);
        });
        self.dbm_enabled = false;
    }
}

impl<'d, T: Instance> Drop for Pipe0<'d, T> {
    fn drop(&mut self) {
        self.stop();
    }
}

// ----------------------------------------------------------------------------
// Pipe1
// ----------------------------------------------------------------------------

/// Handle to DCMIPP Pipe1 (main ISP + format conversion). Obtained from
/// [`Dcmipp::split`].
pub struct Pipe1<'d, T: Instance> {
    _marker: PhantomData<&'d mut T>,
    frame_count: u32,
    dbm_enabled: bool,
}

impl<'d, T: Instance> Pipe1<'d, T> {
    /// Configure Pipe1: input, VC, output format, pitch, optional demosaic,
    /// optional crop, optional downsize. Leaves the pipe disabled.
    pub fn configure(&mut self, cfg: &Pipe1Config) {
        self.end_streaming();
        let r = T::regs();

        apply_input_source(cfg.source, cfg.swap_rb);

        // P1FSCR drives the CSI ingress filter for this pipe: pick the VC
        // and the data type to latch. DTMODE=0 = "match DTIDA only" (BSP
        // `DCMIPP_DTMODE_DTIDA`).
        r.p1fscr().modify(|w| {
            w.set_vc(cfg.virtual_channel & 0x3);
            w.set_dtmode(crate::pac::dcmipp::vals::Dtmode::from_bits(0));
            w.set_dtida(cfg.csi_data_type & 0x3F);
            w.set_pipen(false);
        });

        r.p1srcr().write(|w| {
            if let Some(l) = cfg.line_removal {
                w.set_cropen(true);
                w.set_firstlinedel(l.first.min(7));
                w.set_lastline(l.keep.unwrap_or(0) & 0x0FFF);
            }
        });
        r.p1decr().write_value(decimation_reg(cfg.input_decimation));

        match cfg.demosaic {
            Some(pattern) => r.p1dmcr().modify(|w| {
                w.set_type_(crate::pac::dcmipp::vals::Bayertype::from_bits(pattern as u8));
                w.set_enable(true);
            }),
            None => r.p1dmcr().modify(|w| w.set_enable(false)),
        }

        match cfg.crop {
            Some(c) => {
                r.p1crstr().write(|w| {
                    w.set_hstart(c.origin.0 & 0x0FFF);
                    w.set_vstart(c.origin.1 & 0x0FFF);
                });
                r.p1crszr().write(|w| {
                    w.set_hsize(c.size.0 & 0x0FFF);
                    w.set_vsize(c.size.1 & 0x0FFF);
                    w.set_enable(true);
                });
            }
            None => r.p1crszr().modify(|w| w.set_enable(false)),
        }

        r.p1dccr().write_value(decimation_reg(cfg.decimation));

        match cfg.downsize {
            Some(ds) => {
                let (hratio, hdiv) = downsize_coeffs(ds.input.0, ds.output.0);
                let (vratio, vdiv) = downsize_coeffs(ds.input.1, ds.output.1);
                r.p1dsrtior().modify(|w| {
                    w.set_hratio(hratio);
                    w.set_vratio(vratio);
                });
                r.p1dscr().modify(|w| {
                    w.set_hdiv(hdiv);
                    w.set_vdiv(vdiv);
                    w.set_enable(true);
                });
                r.p1dsszr().modify(|w| {
                    w.set_hsize(ds.output.0);
                    w.set_vsize(ds.output.1);
                });
            }
            None => r.p1dscr().modify(|w| w.set_enable(false)),
        }

        r.p1ppcr().modify(|w| {
            w.set_format(crate::pac::dcmipp::vals::Ppformat::from_bits(cfg.output as u8));
            w.set_swaprb(cfg.swap_rb);
            w.set_dbm(false);
            w.set_lmawe(false);
        });
        r.p1ppm0pr().modify(|w| w.set_pitch(cfg.pitch_bytes));
        // The chroma of the semi-planar formats has the pitch of the luma, and U and V of
        // the planar format half of it.
        let pitch1 = match cfg.output {
            PixelFormat::Yuv420Planar => cfg.pitch_bytes / 2,
            _ => cfg.pitch_bytes,
        };
        r.p1ppm1pr().modify(|w| w.set_pitch(pitch1));

        self.dbm_enabled = false;
    }

    /// Capture one frame into `buffer`, which must be 16-byte aligned and hold the configured
    /// frame. With crop or downsize, which set the frame's height, a buffer shorter than the
    /// pitch times the lines gives [`Error::BufferTooSmall`]; without, the pipe writes the
    /// sensor's lines. With the `dcache` feature, its D-cache lines are maintained: it should start
    /// and end at a 32-byte line.
    pub async fn capture(&mut self, buffer: &mut [u8]) -> Result<(), Error> {
        let r = T::regs();
        assert!(
            buffer.as_ptr() as usize % 16 == 0,
            "DCMIPP buffers must be 16-byte aligned"
        );
        if Self::frame_len().is_some_and(|len| buffer.len() < len) {
            return Err(Error::BufferTooSmall);
        }
        self.end_streaming();
        let _dma_write = dcache::DmaWrite::new(&mut *buffer);

        r.p1ppcr().modify(|w| w.set_dbm(false));
        r.p1ppm0ar1().write(|w| w.set_m0a(buffer.as_mut_ptr() as u32));
        r.p1fctcr().modify(|w| {
            w.set_cptmode(true);
            w.set_cptreq(true);
        });
        r.p1fcr().write(|w| {
            w.set_cframef(true);
            w.set_covrf(true);
        });
        r.p1ier().modify(|w| {
            w.set_frameie(true);
            w.set_ovrie(true);
        });
        r.p1fscr().modify(|w| w.set_pipen(true));
        // Stops the pipe once the capture is done or dropped, before `_dma_write` drops the frame
        // from the D-cache and `buffer` is released.
        let _stop = DropGuard::new((), |()| {
            r.p1fscr().modify(|w| w.set_pipen(false));
            r.p1fctcr().modify(|w| w.set_cptreq(false));
        });

        poll_fn(|cx| {
            PIPE1_STATE.waker.register(cx.waker());
            let sr = T::regs().p1sr().read();
            if sr.ovrf() {
                T::regs().p1fcr().write(|w| w.set_covrf(true));
                return Poll::Ready(Err(Error::Overrun));
            }
            if sr.framef() {
                T::regs().p1fcr().write(|w| w.set_cframef(true));
                return Poll::Ready(Ok(()));
            }
            Poll::Pending
        })
        .await
    }

    /// The bytes of the frame the pipe writes, the pitch times the lines, if crop or downsize
    /// sets its height.
    fn frame_len() -> Option<usize> {
        let r = T::regs();
        let lines = frame_lines(
            r.p1crszr().read(),
            r.p1dccr().read(),
            r.p1dscr().read(),
            r.p1dsszr().read(),
        )?;
        Some(usize::from(r.p1ppm0pr().read().pitch()) * usize::from(lines))
    }

    /// Start continuous double-buffered capture.
    ///
    /// # Safety
    ///
    /// Both buffers must remain valid and uniquely-owned until [`stop`] is
    /// called. The D-cache maintenance of the buffers is the caller's: none of their lines may
    /// be dirty when the DCMIPP writes them, and the CPU must invalidate a frame before reading it.
    ///
    /// [`stop`]: Self::stop
    pub unsafe fn start_continuous(&mut self, buf_a: *mut u8, buf_b: *mut u8) {
        self.end_streaming();
        let r = T::regs();
        r.p1ppm0ar1().write(|w| w.set_m0a(buf_a as u32));
        r.p1ppm0ar2().write(|w| w.set_m0a(buf_b as u32));
        r.p1ppcr().modify(|w| w.set_dbm(true));
        r.p1fctcr().modify(|w| {
            w.set_cptmode(false);
            w.set_cptreq(true);
        });
        r.p1fcr().write(|w| {
            w.set_cframef(true);
            w.set_covrf(true);
        });
        r.p1ier().modify(|w| {
            w.set_frameie(true);
            w.set_ovrie(true);
        });
        r.p1fscr().modify(|w| w.set_pipen(true));
        self.frame_count = 0;
        self.dbm_enabled = true;
    }

    /// Wait for the next frame. Returns the buffer index (0 or 1).
    pub async fn wait_frame(&mut self) -> Result<u8, Error> {
        let r = T::regs();
        r.p1fcr().write(|w| {
            w.set_cframef(true);
            w.set_covrf(true);
        });
        r.p1ier().modify(|w| {
            w.set_frameie(true);
            w.set_ovrie(true);
        });

        poll_fn(|cx| {
            PIPE1_STATE.waker.register(cx.waker());
            let sr = T::regs().p1sr().read();
            if sr.ovrf() {
                T::regs().p1fcr().write(|w| w.set_covrf(true));
                return Poll::Ready(Err(Error::Overrun));
            }
            if sr.framef() {
                T::regs().p1fcr().write(|w| w.set_cframef(true));
                let idx = if self.dbm_enabled {
                    (self.frame_count & 1) as u8
                } else {
                    0
                };
                self.frame_count = self.frame_count.wrapping_add(1);
                return Poll::Ready(Ok(idx));
            }
            Poll::Pending
        })
        .await
    }

    /// Stop whatever capture is running on Pipe1.
    pub fn stop(&mut self) {
        P1_STREAM.on.store(false, Ordering::Relaxed);
        let r = T::regs();
        r.p1fctcr().modify(|w| w.set_cptreq(false));
        r.p1fscr().modify(|w| w.set_pipen(false));
        r.p1ier().write(|_| {});
        r.p1ppcr().modify(|w| w.set_lmawe(false));
        self.dbm_enabled = false;
    }

    /// Program the colour-conversion matrix as a diagonal gain matrix and
    /// enable it. Off-diagonal coefficients and the offset column are
    /// zeroed. Re-callable while streaming — the new matrix latches at
    /// the next frame boundary.
    ///
    /// This shares hardware with [`set_color_matrix`]; calling either
    /// after the other replaces the previous CCM. Use [`set_color_matrix`]
    /// for full 3×3 colour correction (and to keep WB+CCM separate by
    /// applying WB at the sensor / via the demosaic stage instead).
    ///
    /// [`set_color_matrix`]: Self::set_color_matrix
    pub fn set_color_gains(&mut self, gains: ChannelGains) {
        let r = T::regs();
        // White-balance gains are non-negative; saturate before reusing the
        // signed CCM encoder. Diagonal-only: rr→P1CCRR1, gg→P1CCGR1,
        // bb→P1CCBR2; the other registers are zeroed via `write`.
        let rr = q28_to_reg11(gains.r.max(0.0));
        let gg = q28_to_reg11(gains.g.max(0.0));
        let bb = q28_to_reg11(gains.b.max(0.0));
        r.p1ccrr1().write(|w| w.set_rr(rr));
        r.p1ccrr2().write(|_| {});
        r.p1ccgr1().write(|w| w.set_gg(gg));
        r.p1ccgr2().write(|_| {});
        r.p1ccbr1().write(|_| {});
        r.p1ccbr2().write(|w| w.set_bb(bb));
        r.p1cccr().write(|w| w.set_enable(true));
    }

    /// Program the full 3×3 colour-conversion matrix and enable it.
    ///
    /// Hardware applies `out = M · in + offset`, clamped to
    /// [`ColorMatrix::clamp`]. Coefficients are encoded in 11-bit signed Q2.8
    /// (range `-4.0 ..= +3.996`); offsets are 10-bit signed integers
    /// (range `-512 ..= 511`) added to the matrix product.
    ///
    /// Re-callable while streaming — the new matrix latches at the next
    /// frame boundary. Shares hardware with [`set_color_gains`]; the
    /// last call wins.
    ///
    /// [`set_color_gains`]: Self::set_color_gains
    pub fn set_color_matrix(&mut self, m: ColorMatrix) {
        let r = T::regs();
        let c = m.coeffs.map(|row| row.map(q28_to_reg11));
        let o = m.offsets.map(offset_to_reg10);
        r.p1ccrr1().write(|w| {
            w.set_rr(c[0][0]);
            w.set_rg(c[0][1]);
        });
        r.p1ccrr2().write(|w| {
            w.set_rb(c[0][2]);
            w.set_ra(o[0]);
        });
        r.p1ccgr1().write(|w| {
            w.set_gr(c[1][0]);
            w.set_gg(c[1][1]);
        });
        r.p1ccgr2().write(|w| {
            w.set_gb(c[1][2]);
            w.set_ga(o[1]);
        });
        r.p1ccbr1().write(|w| {
            w.set_br(c[2][0]);
            w.set_bg(c[2][1]);
        });
        r.p1ccbr2().write(|w| {
            w.set_bb(c[2][2]);
            w.set_ba(o[2]);
        });
        r.p1cccr().write(|w| {
            w.set_enable(true);
            w.set_clamp(m.clamp != Clamp::Full);
            w.set_type_(m.clamp == Clamp::Rgb);
        });
    }

    /// Disable the colour-conversion matrix entirely (skip the stage in
    /// the ISP pipeline). After this call, neither [`set_color_gains`]
    /// nor [`set_color_matrix`] state is applied until called again.
    ///
    /// [`set_color_gains`]: Self::set_color_gains
    /// [`set_color_matrix`]: Self::set_color_matrix
    pub fn disable_color_matrix(&mut self) {
        T::regs().p1cccr().write(|_| {});
    }

    /// Enable / disable the pipe's gamma stage (a fixed sRGB-2.2 curve in
    /// hardware — there is no programmable LUT). Applies at once, not from
    /// the next frame.
    pub fn set_gamma_enable(&mut self, enable: bool) {
        T::regs().p1gmcr().write(|w| w.set_enable(enable));
    }

    /// Configure the three statistics extractors to compute the per-frame
    /// mean of the post-demosaic R, G, B channels over the full Pipe1
    /// output rectangle. Call once before streaming starts; the hardware
    /// then refreshes the result registers at every end-of-frame.
    pub fn enable_rgb_stats(&mut self, width: u16, height: u16) {
        self.set_statistics_window(Some(CropConfig {
            origin: (0, 0),
            size: (width, height),
        }));
        for (n, source) in [StatSource::PostRed, StatSource::PostGreen, StatSource::PostBlue]
            .into_iter()
            .enumerate()
        {
            self.set_statistics(n, Some((source, StatMode::Average(StatRange::All))));
        }
    }

    /// Read the most recently latched per-channel means (`P1ST{1,2,3}SR.accu`).
    /// Returns `(mean_r, mean_g, mean_b)`. Each value is the channel sum
    /// over the configured stats window divided by 256, per the metapac
    /// register description. Call only after `enable_rgb_stats` and at
    /// least one captured frame.
    pub fn read_rgb_means(&self) -> (u32, u32, u32) {
        self.statistics().into()
    }

    /// Remove bad pixels, found by comparing each component of a raw Bayer frame with its
    /// neighbours on the line: `Some(strength)` from 0 (the most tolerant) to 7, or `None` for
    /// none. Only for raw Bayer: it corrupts RGB and YUV frames. See
    /// [`bad_pixel_count`](Self::bad_pixel_count).
    pub fn set_bad_pixel_removal(&mut self, strength: Option<u8>) {
        T::regs().p1bprcr().write(|w| {
            w.set_enable(strength.is_some());
            w.set_strength(strength.unwrap_or(0).min(7));
        });
    }

    /// The number of components that bad pixel removal replaced in the last frame, up to 4095.
    /// RM0486 suggests keeping it in a range by adjusting the strength.
    pub fn bad_pixel_count(&self) -> u16 {
        T::regs().p1bprsr().read().badcnt()
    }

    /// Subtract `level` from the components, or nothing with `None`.
    pub fn set_black_level(&mut self, level: Option<BlackLevel>) {
        T::regs().p1blccr().write(|w| {
            if let Some(l) = level {
                w.set_enable(true);
                w.set_blcr(l.r);
                w.set_blcg(l.g);
                w.set_blcb(l.b);
            }
        });
    }

    /// Multiply the components by `gains`, after the black level and before the
    /// demosaicing: for the exposure and the white balance. Each gain is from 0.0 to 255.0, in
    /// steps of 1/128 up to 2.0 and 8 significant bits above; or `None` for 1.0.
    pub fn set_exposure(&mut self, gains: Option<RgbGains>) {
        let r = T::regs();
        match gains {
            Some(g) => {
                let (mr, sr) = exposure_gain(g.r);
                let (mg, sg) = exposure_gain(g.g);
                let (mb, sb) = exposure_gain(g.b);
                r.p1excr2().write(|w| {
                    w.set_multg(mg);
                    w.set_shfg(sg);
                    w.set_multb(mb);
                    w.set_shfb(sb);
                });
                r.p1excr1().write(|w| {
                    w.set_multr(mr);
                    w.set_shfr(sr);
                    w.set_enable(true);
                });
            }
            None => r.p1excr1().write(|_| {}),
        }
    }

    /// Set the strengths of the demosaicing filters. They apply when
    /// [`Pipe1Config::demosaic`] is set. At once, not from the next frame.
    pub fn set_demosaic_filters(&mut self, f: DemosaicFilters) {
        T::regs().p1dmcr().modify(|w| {
            w.set_edge(f.edge.min(7));
            w.set_lineh(f.line_h.min(7));
            w.set_linev(f.line_v.min(7));
            w.set_peak(f.peak.min(7));
        });
    }

    /// Scale the R, G and B of each pixel by a factor of its luma, `R / 4 + G / 2 + B / 4`: the
    /// entries of `lut` are the factors at a luma of 0, 16, 32, 48, 64, 96, 128, 192 and 256,
    /// linear in between, in 16ths from 0 to 63 (16 keeps the pixel as it is). `None` for none.
    /// Brightens the shadows and compresses the highlights, after a lower exposure that keeps the
    /// highlights from clipping.
    ///
    /// RM0486 (rev 3) has the entries at multiples of 32 instead, but the STM32N657 doesn't.
    pub fn set_contrast(&mut self, lut: Option<[u8; 9]>) {
        let r = T::regs();
        match lut {
            Some(l) => {
                let l = l.map(|v| v.min(63));
                r.p1ctcr2().write(|w| {
                    w.set_lum1(l[1]);
                    w.set_lum2(l[2]);
                    w.set_lum3(l[3]);
                    w.set_lum4(l[4]);
                });
                r.p1ctcr3().write(|w| {
                    w.set_lum5(l[5]);
                    w.set_lum6(l[6]);
                    w.set_lum7(l[7]);
                    w.set_lum8(l[8]);
                });
                r.p1ctcr1().write(|w| {
                    w.set_lum0(l[0]);
                    w.set_enable(true);
                });
            }
            None => r.p1ctcr1().write(|_| {}),
        }
    }

    /// Set statistics accumulator `n`, 0 to 2, to sum `source` over each frame with `mode`, or
    /// turn it off with `None`. The sums are read with [`statistics`](Self::statistics).
    pub fn set_statistics(&mut self, n: usize, stat: Option<(StatSource, StatMode)>) {
        assert!(n < 3);
        T::regs().p1stcr(n).write(|w| {
            if let Some((source, mode)) = stat {
                w.set_enable(true);
                w.set_src(crate::pac::dcmipp::vals::Statsrc::from_bits(source as u8));
                match mode {
                    StatMode::Average(range) => w.set_bins(range as u8),
                    StatMode::Bins(bins) => {
                        w.set_mode(true);
                        w.set_bins(bins as u8);
                    }
                }
            }
        });
    }

    /// Limit the statistics to `window`, in pixels of the frame after
    /// [`Pipe1Config::line_removal`] and [`Pipe1Config::input_decimation`], before the crop, or let
    /// them take the whole frame with `None`.
    pub fn set_statistics_window(&mut self, window: Option<CropConfig>) {
        let r = T::regs();
        match window {
            Some(w) => {
                r.p1ststr().write(|s| {
                    s.set_hstart(w.origin.0 & 0x0FFF);
                    s.set_vstart(w.origin.1 & 0x0FFF);
                });
                r.p1stszr().write(|s| {
                    s.set_hsize(w.size.0 & 0x0FFF);
                    s.set_vsize(w.size.1 & 0x0FFF);
                    s.set_cropen(true);
                });
            }
            None => r.p1stszr().write(|_| {}),
        }
    }

    /// The results of the three statistics accumulators over the last frame, see
    /// [`StatMode`].
    pub fn statistics(&self) -> [u32; 3] {
        let r = T::regs();
        [0, 1, 2].map(|n| r.p1stsr(n).read().accu())
    }

    /// Draw the outlines of up to 8 `regions` onto the picture, all with lines of `width`, or none
    /// with an empty slice. In pixels of the output, after the crop and the downsize. The gamma and
    /// the YUV conversion come after it: they change the colour of the lines.
    pub fn set_regions(&mut self, regions: &[Region], width: LineWidth) {
        let r = T::regs();
        set_regions(|n| r.p1ri(n), r.p1cmricr(), regions, width);
    }

    /// Convert RGB to YUV with `m` after the gamma, for the YUV output formats, or not with
    /// `None`. See [`ColorMatrix::RGB_TO_YUV601`] and the others.
    ///
    /// Turning it on or off applies from the next frame, but another matrix while it's on at once.
    pub fn set_yuv_conversion(&mut self, m: Option<ColorMatrix>) {
        let r = T::regs();
        let Some(m) = m else {
            r.p1yuvcr().write(|_| {});
            return;
        };
        let c = m.coeffs.map(|row| row.map(q28_to_reg11));
        let o = m.offsets.map(offset_to_reg10);
        r.p1yuvrr1().write(|w| {
            w.set_rr(c[0][0]);
            w.set_rg(c[0][1]);
        });
        r.p1yuvrr2().write(|w| {
            w.set_rb(c[0][2]);
            w.set_ra(o[0]);
        });
        r.p1yuvgr1().write(|w| {
            w.set_gr(c[1][0]);
            w.set_gg(c[1][1]);
        });
        r.p1yuvgr2().write(|w| {
            w.set_gb(c[1][2]);
            w.set_ga(o[1]);
        });
        r.p1yuvbr1().write(|w| {
            w.set_br(c[2][0]);
            w.set_bg(c[2][1]);
        });
        r.p1yuvbr2().write(|w| {
            w.set_bb(c[2][2]);
            w.set_ba(o[2]);
        });
        r.p1yuvcr().write(|w| {
            w.set_enable(true);
            w.set_clamp(m.clamp != Clamp::Full);
            w.set_type_(m.clamp == Clamp::Rgb);
        });
    }

    /// Stop a stream of [`start_streaming`](Self::start_streaming), if there is one, so that
    /// another kind of capture can start.
    fn end_streaming(&mut self) {
        if P1_STREAM.on.load(Ordering::Relaxed) {
            self.stop();
        }
    }

    /// Start capturing continuously into rings of `wrap_lines` lines at `planes`: the first
    /// plane, and the second of the semi-planar formats; not for the planar one. Each frame starts at the
    /// start of the rings. A line event comes every `event_lines` lines, and at the end of the
    /// frame: see [`wait_position`](Self::wait_position). Both counts are powers of two up to
    /// 128.
    ///
    /// The planes take `wrap_lines` lines of the pitch, the chroma plane of YUV 4:2:0 half as
    /// many. They must be 16-byte aligned.
    ///
    /// # Safety
    ///
    /// The rings must stay valid, and be left to the DCMIPP and its readers, until
    /// [`stop`](Self::stop) is called. The D-cache maintenance of the rings is the caller's: none of
    /// their lines may be dirty when the DCMIPP writes them, and the CPU must invalidate what it
    /// reads.
    pub unsafe fn start_streaming(&mut self, planes: [*mut u8; 2], wrap_lines: u16, event_lines: u16) {
        let lines = |n: u16| {
            assert!(n.is_power_of_two() && n <= 128);
            crate::pac::dcmipp::vals::Lines::from_bits(n.trailing_zeros() as u8)
        };
        assert!(
            planes.iter().all(|p| *p as usize % 16 == 0),
            "DCMIPP buffers must be 16-byte aligned"
        );
        let r = T::regs();
        assert!(
            r.p1ppcr().read().format().to_bits() != PixelFormat::Yuv420Planar as u8,
            "no streaming of the planar format, which has a third plane"
        );
        self.end_streaming();
        r.p1ppm0ar1().write(|w| w.set_m0a(planes[0] as u32));
        r.p1ppm1ar1().write(|w| w.set_m1a(planes[1] as u32));
        r.p1ppcr().modify(|w| {
            w.set_dbm(false);
            w.set_lmawe(true);
            w.set_lmawm(lines(wrap_lines));
            w.set_linemult(lines(event_lines));
        });
        P1_STREAM.frame.store(0, Ordering::Relaxed);
        P1_STREAM.events.store(0, Ordering::Relaxed);
        r.p1fcr().write(|w| {
            w.set_clinef(true);
            w.set_cframef(true);
            w.set_cvsyncf(true);
            w.set_covrf(true);
        });
        // After the flags of the capture before are cleared.
        P1_STREAM.on.store(true, Ordering::Release);
        r.p1ier().write(|w| {
            w.set_lineie(true);
            w.set_frameie(true);
            w.set_vsyncie(true);
            w.set_ovrie(true);
        });
        r.p1fctcr().modify(|w| {
            w.set_cptmode(false);
            w.set_cptreq(true);
        });
        r.p1fscr().modify(|w| w.set_pipen(true));
        self.dbm_enabled = false;
    }

    /// Where the stream of [`start_streaming`](Self::start_streaming) is.
    pub fn position(&self) -> StreamPosition {
        P1_STREAM.position()
    }

    /// Wait until the stream of [`start_streaming`](Self::start_streaming) has `events` line
    /// events of `frame`, or the end of it, or is past it. Returns where it is.
    pub async fn wait_position(&mut self, frame: u32, events: u32) -> StreamPosition {
        poll_fn(|cx| {
            PIPE1_STATE.waker.register(cx.waker());
            let p = P1_STREAM.position();
            let ahead = p.frame.wrapping_sub(frame) as i32;
            if ahead > 0 || (ahead == 0 && (p.events >= events || p.done)) {
                Poll::Ready(p)
            } else {
                Poll::Pending
            }
        })
        .await
    }
}

/// The multiplier and the shift of an exposure gain: `gain = mult / 128 * 2^shift`, with the
/// largest multiplier, so the most precision.
fn exposure_gain(gain: f32) -> (u8, u8) {
    let gain = gain.clamp(0.0, 255.0);
    let mut shift = 0;
    while shift < 7 && gain * 128.0 / (1u32 << shift) as f32 > 255.0 {
        shift += 1;
    }
    let mult = round_half_away_from_zero(gain * 128.0 / (1u32 << shift) as f32).clamp(0, 255);
    (mult as u8, shift)
}

impl<'d, T: Instance> Drop for Pipe1<'d, T> {
    fn drop(&mut self) {
        self.stop();
    }
}

// ----------------------------------------------------------------------------
// Pipe2
// ----------------------------------------------------------------------------

/// Handle to DCMIPP Pipe2 (ancillary, coplanar-only). Obtained from
/// [`Dcmipp::split`].
pub struct Pipe2<'d, T: Instance> {
    _marker: PhantomData<&'d mut T>,
    frame_count: u32,
    dbm_enabled: bool,
}

impl<'d, T: Instance> Pipe2<'d, T> {
    /// Configure Pipe2. Panics if `cfg.output` is multi-planar — Pipe2 only
    /// supports single-plane pixel formats.
    pub fn configure(&mut self, cfg: &Pipe2Config) {
        assert!(cfg.output.is_coplanar(), "Pipe2 supports only coplanar pixel formats");

        let r = T::regs();

        apply_input_source(cfg.source, cfg.swap_rb);

        r.p2fscr().modify(|w| {
            w.set_vc(cfg.virtual_channel & 0x3);
            w.set_pipen(false);
        });

        match cfg.crop {
            Some(c) => {
                r.p2crstr().write(|w| {
                    w.set_hstart(c.origin.0 & 0x0FFF);
                    w.set_vstart(c.origin.1 & 0x0FFF);
                });
                r.p2crszr().write(|w| {
                    w.set_hsize(c.size.0 & 0x0FFF);
                    w.set_vsize(c.size.1 & 0x0FFF);
                    w.set_enable(true);
                });
            }
            None => r.p2crszr().modify(|w| w.set_enable(false)),
        }

        r.p2dccr().write_value(decimation_reg(cfg.decimation));

        match cfg.downsize {
            Some(ds) => {
                let (hratio, hdiv) = downsize_coeffs(ds.input.0, ds.output.0);
                let (vratio, vdiv) = downsize_coeffs(ds.input.1, ds.output.1);
                r.p2dsrtior().modify(|w| {
                    w.set_hratio(hratio);
                    w.set_vratio(vratio);
                });
                r.p2dscr().modify(|w| {
                    w.set_hdiv(hdiv);
                    w.set_vdiv(vdiv);
                    w.set_enable(true);
                });
                r.p2dsszr().modify(|w| {
                    w.set_hsize(ds.output.0);
                    w.set_vsize(ds.output.1);
                });
            }
            None => r.p2dscr().modify(|w| w.set_enable(false)),
        }

        r.p2ppcr().modify(|w| {
            w.set_format(crate::pac::dcmipp::vals::Ppformat::from_bits(cfg.output as u8));
            w.set_swaprb(cfg.swap_rb);
            w.set_dbm(false);
        });
        r.p2ppm0pr().modify(|w| w.set_pitch(cfg.pitch_bytes));

        self.dbm_enabled = false;
    }

    /// Capture one frame into `buffer`, which must be 16-byte aligned and hold the configured
    /// frame. With crop or downsize, which set the frame's height, a buffer shorter than the
    /// pitch times the lines gives [`Error::BufferTooSmall`]; without, the pipe writes the
    /// sensor's lines. With the `dcache` feature, its D-cache lines are maintained: it should start
    /// and end at a 32-byte line.
    pub async fn capture(&mut self, buffer: &mut [u8]) -> Result<(), Error> {
        let r = T::regs();
        assert!(
            buffer.as_ptr() as usize % 16 == 0,
            "DCMIPP buffers must be 16-byte aligned"
        );
        if Self::frame_len().is_some_and(|len| buffer.len() < len) {
            return Err(Error::BufferTooSmall);
        }
        let _dma_write = dcache::DmaWrite::new(&mut *buffer);

        r.p2ppcr().modify(|w| w.set_dbm(false));
        r.p2ppm0ar1().write(|w| w.set_m0a(buffer.as_mut_ptr() as u32));
        r.p2fctcr().modify(|w| {
            w.set_cptmode(true);
            w.set_cptreq(true);
        });
        r.p2fcr().write(|w| {
            w.set_cframef(true);
            w.set_covrf(true);
        });
        r.p2ier().modify(|w| {
            w.set_frameie(true);
            w.set_ovrie(true);
        });
        r.p2fscr().modify(|w| w.set_pipen(true));
        // Stops the pipe once the capture is done or dropped, before `_dma_write` drops the frame
        // from the D-cache and `buffer` is released.
        let _stop = DropGuard::new((), |()| {
            r.p2fscr().modify(|w| w.set_pipen(false));
            r.p2fctcr().modify(|w| w.set_cptreq(false));
        });

        poll_fn(|cx| {
            PIPE2_STATE.waker.register(cx.waker());
            let sr = T::regs().p2sr().read();
            if sr.ovrf() {
                T::regs().p2fcr().write(|w| w.set_covrf(true));
                return Poll::Ready(Err(Error::Overrun));
            }
            if sr.framef() {
                T::regs().p2fcr().write(|w| w.set_cframef(true));
                return Poll::Ready(Ok(()));
            }
            Poll::Pending
        })
        .await
    }

    /// The bytes of the frame the pipe writes, the pitch times the lines, if crop or downsize
    /// sets its height.
    fn frame_len() -> Option<usize> {
        let r = T::regs();
        let lines = frame_lines(
            r.p2crszr().read(),
            r.p2dccr().read(),
            r.p2dscr().read(),
            r.p2dsszr().read(),
        )?;
        Some(usize::from(r.p2ppm0pr().read().pitch()) * usize::from(lines))
    }

    /// Start continuous double-buffered capture.
    ///
    /// # Safety
    ///
    /// Both buffers must remain valid and uniquely-owned until [`stop`] is
    /// called. The D-cache maintenance of the buffers is the caller's: none of their lines may
    /// be dirty when the DCMIPP writes them, and the CPU must invalidate a frame before reading it.
    ///
    /// [`stop`]: Self::stop
    pub unsafe fn start_continuous(&mut self, buf_a: *mut u8, buf_b: *mut u8) {
        let r = T::regs();
        r.p2ppm0ar1().write(|w| w.set_m0a(buf_a as u32));
        r.p2ppm0ar2().write(|w| w.set_m0a(buf_b as u32));
        r.p2ppcr().modify(|w| w.set_dbm(true));
        r.p2fctcr().modify(|w| {
            w.set_cptmode(false);
            w.set_cptreq(true);
        });
        r.p2fcr().write(|w| {
            w.set_cframef(true);
            w.set_covrf(true);
        });
        r.p2ier().modify(|w| {
            w.set_frameie(true);
            w.set_ovrie(true);
        });
        r.p2fscr().modify(|w| w.set_pipen(true));
        self.frame_count = 0;
        self.dbm_enabled = true;
    }

    /// Wait for the next frame. Returns the buffer index (0 or 1).
    pub async fn wait_frame(&mut self) -> Result<u8, Error> {
        let r = T::regs();
        r.p2fcr().write(|w| {
            w.set_cframef(true);
            w.set_covrf(true);
        });
        r.p2ier().modify(|w| {
            w.set_frameie(true);
            w.set_ovrie(true);
        });

        poll_fn(|cx| {
            PIPE2_STATE.waker.register(cx.waker());
            let sr = T::regs().p2sr().read();
            if sr.ovrf() {
                T::regs().p2fcr().write(|w| w.set_covrf(true));
                return Poll::Ready(Err(Error::Overrun));
            }
            if sr.framef() {
                T::regs().p2fcr().write(|w| w.set_cframef(true));
                let idx = if self.dbm_enabled {
                    (self.frame_count & 1) as u8
                } else {
                    0
                };
                self.frame_count = self.frame_count.wrapping_add(1);
                return Poll::Ready(Ok(idx));
            }
            Poll::Pending
        })
        .await
    }

    /// Stop whatever capture is running on Pipe2.
    pub fn stop(&mut self) {
        let r = T::regs();
        r.p2fctcr().modify(|w| w.set_cptreq(false));
        r.p2fscr().modify(|w| w.set_pipen(false));
        r.p2ier().modify(|w| {
            w.set_frameie(false);
            w.set_ovrie(false);
        });
        self.dbm_enabled = false;
    }

    /// Enable / disable the pipe's gamma stage (a fixed sRGB-2.2 curve in
    /// hardware — there is no programmable LUT). Applies at once, not from
    /// the next frame.
    pub fn set_gamma_enable(&mut self, enable: bool) {
        T::regs().p2gmcr().write(|w| w.set_enable(enable));
    }

    /// Draw the outlines of up to 8 `regions` onto the picture, all with lines of `width`, or none
    /// with an empty slice. In pixels of the output, after the crop and the downsize. The gamma comes
    /// after it: it changes the colour of the lines.
    pub fn set_regions(&mut self, regions: &[Region], width: LineWidth) {
        let r = T::regs();
        set_regions(|n| r.p2ri(n), r.p2cmricr(), regions, width);
    }
}

impl<'d, T: Instance> Drop for Pipe2<'d, T> {
    fn drop(&mut self) {
        self.stop();
    }
}

// ----------------------------------------------------------------------------
// Instance trait
// ----------------------------------------------------------------------------

trait SealedInstance: crate::rcc::RccPeripheral {
    fn regs() -> crate::pac::dcmipp::Dcmipp;
}

/// DCMIPP instance.
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static + Send {
    /// Interrupt for this instance.
    type Interrupt: interrupt::typelevel::Interrupt;
}

foreach_interrupt! {
    ($inst:ident, dcmipp, DCMIPP, GLOBAL, $irq:ident) => {
        impl SealedInstance for crate::peripherals::$inst {
            fn regs() -> crate::pac::dcmipp::Dcmipp {
                crate::pac::$inst
            }
        }
        impl Instance for crate::peripherals::$inst {
            type Interrupt = crate::interrupt::typelevel::$irq;
        }
    };
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The matrices, in 256ths, are the examples of RM0486, table 349.
    #[test]
    fn matrices() {
        let regs = |m: ColorMatrix| {
            let c = m.coeffs.map(|row| row.map(|v| round_half_away_from_zero(v * 256.0)));
            let o = m.offsets.map(round_half_away_from_zero);
            [0, 1, 2].map(|n| [c[n][0], c[n][1], c[n][2], o[n]])
        };
        for (m, expected) in [
            (
                ColorMatrix::RGB_TO_YUV601,
                [[112, -94, -18, 128], [66, 129, 25, 16], [-38, -74, 112, 128]],
            ),
            (
                ColorMatrix::RGB_TO_YUV709,
                [[112, -102, -10, 128], [47, 157, 16, 16], [-26, -87, 112, 128]],
            ),
            (
                ColorMatrix::YUV601_TO_RGB,
                [[409, 298, 0, -223], [-208, 298, -100, 135], [0, 298, 517, -277]],
            ),
            (
                ColorMatrix::YUV709_TO_RGB,
                [[459, 298, 0, -248], [-137, 298, -55, 77], [0, 298, 541, -289]],
            ),
        ] {
            for (row, expected) in regs(m).iter().zip(expected) {
                for (v, e) in row.iter().zip(expected) {
                    assert!(v.abs_diff(e) <= 1, "{row:?} for {expected:?}");
                }
            }
        }
    }

    /// RGB to YUV and back is where it started.
    #[test]
    fn inverse_matrices() {
        for (to, from) in [
            (ColorMatrix::RGB_TO_YUV601, ColorMatrix::YUV601_TO_RGB),
            (ColorMatrix::RGB_TO_YUV601_FULL, ColorMatrix::YUV601_FULL_TO_RGB),
            (ColorMatrix::RGB_TO_YUV709, ColorMatrix::YUV709_TO_RGB),
            (ColorMatrix::RGB_TO_YUV709_FULL, ColorMatrix::YUV709_FULL_TO_RGB),
        ] {
            let apply = |m: ColorMatrix, p: [f32; 3]| {
                [0, 1, 2].map(|n| (0..3).map(|i| m.coeffs[n][i] * p[i]).sum::<f32>() + m.offsets[n])
            };
            for p in [[0.0, 0.0, 0.0], [255.0, 255.0, 255.0], [200.0, 30.0, 90.0]] {
                let back = apply(from, apply(to, p));
                assert!(
                    back.iter().zip(p).all(|(a, b)| (a - b).abs() < 0.01),
                    "{back:?} for {p:?}"
                );
            }
        }
    }

    #[test]
    fn exposure_gains() {
        for (gain, expected) in [
            (0.0, (0, 0)),
            (1.0, (128, 0)),
            (1.99, (255, 0)),
            (2.0, (128, 1)),
            // The examples of RM0486.
            (2.5, (160, 1)),
            (6.4, (205, 2)),
            (255.0, (255, 7)),
            (1000.0, (255, 7)),
            (-1.0, (0, 0)),
        ] {
            assert_eq!(exposure_gain(gain), expected, "{gain}");
        }
    }
}
