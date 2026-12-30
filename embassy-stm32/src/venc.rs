//! H.264 and JPEG video encoder (VENC).
//!
//! The VENC of the STM32N6 encodes H.264 frames and JPEG pictures in hardware.
//!
//! [`Venc`] owns the peripheral, in a mode: [`H264Mode`] or [`JpegMode`]. [`Venc::new_h264`],
//! [`Venc::new_h264_intra`] and [`Venc::new_jpeg`] create it in one, and [`Venc::into_h264`],
//! [`Venc::into_h264_intra`] and [`Venc::into_jpeg`] switch to another.
//!
//! In H.264 mode, [`H264Mode`], the encoder reads the input picture and the reference frame, and
//! writes the slice NAL unit, start code included, and the reconstructed frame. It produces a
//! stream of one reference frame, one slice per frame, IDR and P frames at a QP per frame, see
//! [`Venc::set_qp`]: constrained baseline with CAVLC, or main with CABAC, see [`Entropy`], or high
//! with the 8x8 transform, see [`H264Options::transform_8x8`]. It writes the SPS and PPS itself,
//! in front of every IDR frame, so a decoder can start at any of them.
//!
//! [`Venc::set_options`] changes the options of the next frames, [`H264Options`]: the deblocking
//! filter, the 8x8 transform of high profile, cyclic intra refresh, an intra area and regions of
//! interest, QPs per macroblock, and more. [`Venc::frame_stats`] tells what the encoder found in
//! the last frame, such as its mean QP and its squared error.
//!
//! [`Venc::set_slice_rows`] splits each frame into slices of a few macroblock rows, which
//! [`RowFrame::ready`] hands out as the encoder finishes them, to send a frame while the rest of
//! it is still being encoded.
//!
//! [`Venc::new_h264_intra`] makes an encoder of IDR frames only, which needs no reference frames,
//! and [`Venc::encode_rows`] takes the input a few macroblock rows at a time through a ring,
//! [`Nv12Ring`]: together they encode 1080p in about 0.5 MB of RAM besides the output.
//!
//! In JPEG mode, [`JpegMode`], it encodes baseline JPEG pictures, 4:2:0, with the standard Huffman
//! tables. It writes the JFIF header, and the encoder the scan and the EOI marker after it.
//!
//! The encoder's DMA must reach the input, output and reference buffers: on the N6 it does not
//! reach FLEXRAM or the NPU cache RAM, and the RISAFs in front of the other RAMs must let it
//! through, its writes non-secure.
//!
//! With the `dcache` feature, the driver keeps the D-cache coherent with what the encoder reads
//! and writes; without it, they have to be in memory the D-cache doesn't cache. The buffers it
//! writes, the output and those of [`H264Mode`], start at a multiple of 32 bytes, a cache line, so
//! that no line holds both what it writes and something else; the output is used up to a multiple
//! of 32 bytes. A frame that is leaked, with [`core::mem::forget`], leaves the encoder running,
//! reading and writing buffers that are no longer borrowed.

use core::future::poll_fn;
use core::marker::PhantomData;
use core::mem::ManuallyDrop;
use core::sync::atomic::{AtomicU32, Ordering};
use core::task::Poll;

use embassy_hal_internal::{Peri, PeripheralType};
use embassy_sync::waitqueue::AtomicWaker;

use crate::interrupt::typelevel::Interrupt;
use crate::pac::venc::Venc as Regs;
use crate::rif::{RifMaster, RifMasterAttributes};
use crate::{dcache, interrupt, jpeg, pac, peripherals, rcc};

/// Bytes of a D-cache line, at a multiple of which the buffers that the encoder writes start.
const CACHE_LINE: usize = 32;

/// The status bits of SWREG1 that clear when written with 1.
const EVENTS: u32 = 0xF7D;

static WAKER: AtomicWaker = AtomicWaker::new();
/// The status bits of the interrupts since the task last took them, 0 if none.
static STATUS: AtomicU32 = AtomicU32::new(0);

/// VENC interrupt handler.
pub struct InterruptHandler<T: Instance> {
    _marker: PhantomData<T>,
}

impl<T: Instance> interrupt::typelevel::Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        let regs = T::regs();
        let mut status = regs.swreg1().read();
        let mut seen = 0;
        while status.irq() || (seen != 0 && status.0 & EVENTS != 0) {
            // The status bits clear when written with 1. The write also clears the interrupt of
            // an event that came after the read: look again.
            regs.swreg1().write_value(status);
            seen |= status.0 | 1;
            status = regs.swreg1().read();
        }
        if seen != 0 {
            STATUS.fetch_or(seen, Ordering::Release);
            WAKER.wake();
        }
    }
}

/// Encoder error.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The size is out of range, or the QP or quality.
    InvalidConfig,
    /// The buffer of an [`H264Mode`] encoder is too small or misaligned, see
    /// [`H264Mode::buffer_len`] and [`H264Mode::intra_buffer_len`].
    InvalidBuffer,
    /// The input picture is too small or misaligned for the configured size.
    InvalidInput,
    /// The output buffer is misaligned, or too small for the headers.
    InvalidOutput,
    /// The frame did not fit into the output buffer.
    OutputFull,
    /// The encoder's DMA failed.
    BusError,
    /// The encoder timed out.
    Timeout,
    /// The input ring overran: see [`RowFrame::push_written`].
    InputOverrun,
}

/// The input picture. Rows are `stride` pixels apart: the width rounded up to 16. All planes
/// must start at a multiple of 8 bytes.
#[derive(Copy, Clone)]
pub enum Picture<'a> {
    /// 4:2:2 packed `Y0 U Y1 V`, 2 bytes per pixel.
    Yuyv(&'a [u8]),
    /// 4:2:2 packed `U Y0 V Y1`, 2 bytes per pixel.
    Uyvy(&'a [u8]),
    /// 4:2:0 semi-planar: the Y plane, then interleaved `U V` at half resolution.
    Nv12 {
        /// Luma.
        y: &'a [u8],
        /// Interleaved chroma.
        uv: &'a [u8],
    },
    /// 4:2:0 planar: Y, U and V planes, U and V at half resolution.
    I420 {
        /// Luma.
        y: &'a [u8],
        /// Cb.
        u: &'a [u8],
        /// Cr.
        v: &'a [u8],
    },
}

/// An NV12 input ring for [`Venc::encode_rows`]: `2 * depth` macroblock rows, 16 luma
/// and 8 chroma rows each, `stride` bytes apart, the width rounded up to 16. The encoder reads
/// one half while the other is filled.
pub struct Nv12Ring<'a> {
    y: &'a mut [u8],
    uv: &'a mut [u8],
    depth: u16,
}

impl<'a> Nv12Ring<'a> {
    /// Bytes of the luma ring.
    pub const fn y_len(width: u16, depth: u16) -> usize {
        (width as usize).next_multiple_of(16) * 32 * depth as usize
    }

    /// Bytes of the chroma ring.
    pub const fn uv_len(width: u16, depth: u16) -> usize {
        (width as usize).next_multiple_of(16) * 16 * depth as usize
    }

    /// A ring of `2 * depth` macroblock rows in `y` and `uv`, each at a multiple of 8 bytes and
    /// at least [`y_len`](Self::y_len) and [`uv_len`](Self::uv_len) long for the width of the
    /// encoder that will use it.
    pub fn new(y: &'a mut [u8], uv: &'a mut [u8], depth: u16) -> Self {
        Self { y, uv, depth }
    }
}

/// Kind of frame to encode.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum FrameType {
    /// An IDR frame, with the SPS and PPS before it: a decoder can start here.
    Idr,
    /// A P frame, predicted from the previous frame.
    P,
}

/// Entropy coding of an H.264 stream.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Entropy {
    /// CAVLC: a constrained baseline stream, which every decoder takes.
    Cavlc,
    /// CABAC: a main profile stream, about a sixth smaller at the same QP. The encoder takes a
    /// little longer, more so the more bits it writes, and its buffer holds the CABAC context
    /// tables, [`CABAC_TABLE_LEN`] bytes.
    Cabac,
}

/// Bytes of the CABAC context tables in the buffer of an [`H264Mode`] encoder with
/// [`Entropy::Cabac`]: a byte per context, 464 of them (460 used), for I and P slices, at
/// every QP.
pub const CABAC_TABLE_LEN: usize = 52 * 2 * 464;

/// The deblocking filter of an H.264 stream.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Deblocking {
    /// On, across slice edges too.
    On,
    /// Off: sharper, blockier pictures, and a little faster to decode.
    Off,
    /// On, but not across slice edges, so that each slice decodes alone.
    OffAtSliceEdges,
}

/// A rectangle of macroblocks: columns `left..right` and rows `top..bottom`.
#[derive(Copy, Clone, Eq, PartialEq, Debug, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct MbArea {
    /// First column.
    pub left: u8,
    /// First row.
    pub top: u8,
    /// Column after the last.
    pub right: u8,
    /// Row after the last.
    pub bottom: u8,
}

impl MbArea {
    /// Whether it holds no macroblock.
    pub fn is_empty(&self) -> bool {
        self.left >= self.right || self.top >= self.bottom
    }
}

/// Options of an H.264 encoder that may change from one frame to the next, see
/// [`Venc::set_options`]. Those in the SPS or PPS, `chroma_qp_offset`, `constrained_intra` and
/// `transform_8x8`, make the next frame an IDR frame when they change. The defaults are what an
/// encoder starts with.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct H264Options {
    /// The deblocking filter.
    pub deblocking: Deblocking,
    /// Its `slice_alpha_c0_offset_div2`, -6..=6: higher filters more edges.
    pub deblock_alpha: i8,
    /// Its `slice_beta_offset_div2`, -6..=6: higher filters more edges.
    pub deblock_beta: i8,
    /// The QP of the chroma relative to the luma's, `chroma_qp_index_offset`, -12..=12: higher
    /// spends fewer bits on colour.
    pub chroma_qp_offset: i8,
    /// Constrained intra prediction: intra macroblocks don't predict from inter ones, so that
    /// an error in one frame spreads less into the next.
    pub constrained_intra: bool,
    /// The 8x8 transform besides the 4x4 one, a high profile stream: some percent smaller at the
    /// same QP, for decoders that take high profile.
    pub transform_8x8: bool,
    /// Motion vectors in quarter pixels; else whole pixels only, faster but larger.
    pub quarter_pel: bool,
    /// Cyclic intra refresh: in each P frame, macroblocks `cir_start`, `cir_start +
    /// cir_interval`, … are intra, so that the picture refreshes without large IDR frames, and
    /// errors fade. Off with an interval of 0.
    pub cir_interval: u16,
    /// First macroblock of the cyclic intra refresh.
    pub cir_start: u16,
    /// Macroblocks that are intra in every frame, if any.
    pub intra_area: Option<MbArea>,
    /// Regions of interest, each with a QP lower by 0..=15 than the frame's: better quality
    /// there.
    pub roi: [Option<(MbArea, u8)>; 2],
    /// Rate control per macroblock: the encoder moves each macroblock's QP by up to this from the
    /// frame's, more bits where the picture is complex and fewer where it is flat. Off with 0,
    /// at most 15.
    pub mb_qp_range: u8,
    /// QP change, -8..=7, of the macroblocks with little detail, whose mean absolute deviation
    /// is below `mad_threshold`: positive saves bits on flat ones. Off with 0.
    pub mad_qp_delta: i8,
    /// The threshold of `mad_qp_delta`, 0..=63.
    pub mad_threshold: u8,
}

impl Default for H264Options {
    fn default() -> Self {
        Self {
            deblocking: Deblocking::On,
            deblock_alpha: -2,
            deblock_beta: 3,
            chroma_qp_offset: 2,
            constrained_intra: false,
            transform_8x8: false,
            quarter_pel: true,
            cir_interval: 0,
            cir_start: 0,
            intra_area: None,
            roi: [None; 2],
            mb_qp_range: 0,
            mad_qp_delta: 0,
            mad_threshold: 16,
        }
    }
}

impl H264Options {
    fn is_valid(&self) -> bool {
        (-6..=6).contains(&self.deblock_alpha)
            && (-6..=6).contains(&self.deblock_beta)
            && (-12..=12).contains(&self.chroma_qp_offset)
            && self.roi.iter().flatten().all(|&(_, d)| d <= 15)
            && self.mb_qp_range <= 15
            && (-8..=7).contains(&self.mad_qp_delta)
            && self.mad_threshold <= 63
    }

    /// Whether `other` has the same SPS and PPS.
    fn same_headers(&self, other: &Self) -> bool {
        self.chroma_qp_offset == other.chroma_qp_offset
            && self.constrained_intra == other.constrained_intra
            && self.transform_8x8 == other.transform_8x8
    }
}

/// What the encoder found in the last frame, see [`Venc::frame_stats`].
#[derive(Copy, Clone, Eq, PartialEq, Debug, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct FrameStats {
    /// Macroblocks.
    pub mbs: u32,
    /// The sum of their QPs: their mean QP times `mbs`.
    pub qp_sum: u32,
    /// The sum of the squared luma errors of 13x13 pixels of each macroblock, for the PSNR:
    /// `10 log10(255² 169 mbs / squared_error)`.
    pub squared_error: u32,
    /// Macroblocks with less detail than the threshold of [`H264Options::mad_qp_delta`].
    pub low_mad_mbs: u32,
}

/// What the encoder is built with: the configuration registers, see
/// [`Venc::hardware_config`].
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct HardwareConfig {
    /// SWREG0: product ID, major and minor version, build.
    pub id: u32,
    /// SWREG63: maximum width, bus, and support of stabilization (bit 24), JPEG (25), H.264
    /// (27), RGB input (28), downscaling (30).
    pub config1: u32,
    /// SWREG296: support of temporal layers (bit 25), reference frame compression (28..=29),
    /// and more.
    pub config2: u32,
}

/// Encoder configuration.
#[derive(Copy, Clone, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct H264Config {
    /// Width in pixels, 132..=1920, even.
    pub width: u16,
    /// Height in pixels, 96..=8176, even. At most what H.264 level 5.1 allows: 36864
    /// macroblocks, 1920x4912.
    pub height: u16,
    /// Frame rate numerator.
    pub fps_num: u32,
    /// Frame rate denominator.
    pub fps_den: u32,
    /// QP of the P frames, 0..=51. Lower is better quality and more bits. The first frames', see
    /// [`Venc::set_qp`].
    pub qp: u8,
    /// QP of the IDR frames relative to `qp`.
    pub intra_qp_delta: i8,
    /// Entropy coding, and with it the profile.
    pub entropy: Entropy,
}

impl Default for H264Config {
    fn default() -> Self {
        Self {
            width: 640,
            height: 480,
            fps_num: 30,
            fps_den: 1,
            qp: 26,
            intra_qp_delta: -3,
            entropy: Entropy::Cavlc,
        }
    }
}

/// [`Venc`] mode: H.264 frames. It holds the state of the stream, and the reference buffers,
/// borrowed for `'b`.
pub struct H264Mode<'b> {
    cfg: H264Config,
    /// QP of the next P frames: `cfg.qp` unless [`set_qp`](Venc::set_qp) changed it.
    qp: u8,
    level: u8,
    mb_w: u32,
    mb_h: u32,
    /// Luma and chroma of the two reconstructed frames.
    rec: [(u32, u32); 2],
    /// Index into `rec` of the reference frame, the last reconstructed one.
    reference: usize,
    /// The macroblock info of the last frame.
    mb_info: u32,
    /// The CABAC context tables, with [`Entropy::Cabac`]; else memory the encoder may read.
    cabac_ctx: u32,
    frame_num: u16,
    idr_pic_id: u8,
    /// No frame has been encoded since the last error: the next one must be an IDR frame.
    need_idr: bool,
    /// IDR frames only, without reconstructed frames.
    intra: bool,
    /// Macroblock rows per slice, 0 for one slice per frame.
    slice_rows: u8,
    opts: H264Options,
    stats: FrameStats,
    _buffers: PhantomData<&'b mut [u8]>,
}

/// The video encoder, in mode `M`: [`H264Mode`] or [`JpegMode`]. It owns the peripheral; the
/// `into_*` methods switch it to another mode, which starts from a reset encoder.
pub struct Venc<'d, T: Instance, M: Mode> {
    peri: Peri<'d, T>,
    mode: M,
}

trait SealedMode {
    /// Set up the registers of the mode, after a reset.
    fn init(&self, regs: Regs);
}

/// A mode of [`Venc`]: [`H264Mode`] or [`JpegMode`].
#[allow(private_bounds)]
pub trait Mode: SealedMode {}

impl SealedMode for H264Mode<'_> {
    fn init(&self, regs: Regs) {
        init_registers(regs);
    }
}
impl Mode for H264Mode<'_> {}

/// [`Venc`] mode: JPEG pictures.
pub struct JpegMode {
    _private: (),
}

impl SealedMode for JpegMode {
    fn init(&self, regs: Regs) {
        common_registers(regs);
    }
}
impl Mode for JpegMode {}

/// `cfg` for an encoder of IDR frames only.
fn intra_config(cfg: H264Config) -> H264Config {
    H264Config {
        intra_qp_delta: 0,
        ..cfg
    }
}

impl<'d, T: Instance, M: Mode> Venc<'d, T, M> {
    /// Turn the encoder on in `mode`.
    fn start_mode(peri: Peri<'d, T>, mode: M) -> Self {
        enable::<T>();
        mode.init(T::regs());
        Self { peri, mode }
    }

    /// Switch to `mode`: the encoder is reset, so nothing of this mode carries over.
    fn switch<N: Mode>(self, mode: N) -> Venc<'d, T, N> {
        let this = ManuallyDrop::new(self);
        // SAFETY: `this` is not dropped, nor used after; its mode has nothing to drop.
        let peri = unsafe { core::ptr::read(&this.peri) };
        disable::<T>();
        Venc::start_mode(peri, mode)
    }

    /// What the encoder is built with.
    pub fn hardware_config(&self) -> HardwareConfig {
        let regs = T::regs();
        HardwareConfig {
            id: regs.swreg0().read().0,
            config1: regs.swreg63().read().0,
            config2: regs.swreg296().read().0,
        }
    }

    /// Switch to JPEG pictures. An H.264 mode's buffers are free again.
    pub fn into_jpeg(self) -> Venc<'d, T, JpegMode> {
        self.switch(JpegMode { _private: () })
    }

    /// Switch to H.264 frames, as [`new_h264`](Venc::new_h264) would. On error, `self` comes
    /// back unchanged.
    pub fn into_h264<'b>(
        self,
        cfg: H264Config,
        buffers: &'b mut [u8],
    ) -> Result<Venc<'d, T, H264Mode<'b>>, (Self, Error)> {
        match H264Mode::new(cfg, buffers, false) {
            Ok(mode) => Ok(self.switch(mode)),
            Err(e) => Err((self, e)),
        }
    }

    /// Switch to H.264 IDR frames only, as [`new_h264_intra`](Venc::new_h264_intra) would. On
    /// error, `self` comes back unchanged.
    pub fn into_h264_intra<'b>(
        self,
        cfg: H264Config,
        buffers: &'b mut [u8],
    ) -> Result<Venc<'d, T, H264Mode<'b>>, (Self, Error)> {
        match H264Mode::new(intra_config(cfg), buffers, true) {
            Ok(mode) => Ok(self.switch(mode)),
            Err(e) => Err((self, e)),
        }
    }
}

impl<'d, T: Instance, M: Mode> Drop for Venc<'d, T, M> {
    fn drop(&mut self) {
        disable::<T>();
    }
}

impl<'b> H264Mode<'b> {
    /// Bytes of the reference buffer for a `width` x `height` stream: two reconstructed
    /// frames in the encoder's own 4:2:0 layout, and the macroblock info of a frame, rounded up
    /// to a cache line, then with [`Entropy::Cabac`] the CABAC context tables.
    pub const fn buffer_len(width: u16, height: u16, entropy: Entropy) -> usize {
        let mbs = (width as usize).div_ceil(16) * (height as usize).div_ceil(16);
        (mbs * (2 * 384 + MB_INFO_LEN)).next_multiple_of(CACHE_LINE) + cabac_len(entropy)
    }

    /// Bytes of the buffer of an encoder of IDR frames only, see
    /// [`new_h264_intra`](Venc::new_h264_intra): the macroblock info of a frame, rounded up to a
    /// cache line, then with [`Entropy::Cabac`] the CABAC context tables.
    pub const fn intra_buffer_len(width: u16, height: u16, entropy: Entropy) -> usize {
        let mbs = (width as usize).div_ceil(16) * (height as usize).div_ceil(16);
        (mbs * MB_INFO_LEN).next_multiple_of(CACHE_LINE) + cabac_len(entropy)
    }

    /// Check `cfg`, and set up `buffers` for it, before the encoder is set up.
    fn new(cfg: H264Config, buffers: &'b mut [u8], intra: bool) -> Result<Self, Error> {
        let mb_w = (cfg.width as u32).div_ceil(16);
        let mb_h = (cfg.height as u32).div_ceil(16);
        // The VENC encodes 144x96 macroblock-aligned pictures and larger, the width with up to 12
        // pixels of fill, and up to 1920 pixels wide.
        if !(132..=1920).contains(&cfg.width)
            || cfg.height < 96
            || cfg.width % 2 != 0
            || cfg.height % 2 != 0
            || mb_h > 511
            || cfg.fps_num == 0
            // The SPS carries twice it.
            || cfg.fps_num > u32::MAX / 2
            || cfg.fps_den == 0
            || cfg.qp > 51
            || !(0..=51).contains(&(cfg.qp as i16 + cfg.intra_qp_delta as i16))
        {
            return Err(Error::InvalidConfig);
        }
        let level = level(mb_w, mb_h, cfg.fps_num.div_ceil(cfg.fps_den)).ok_or(Error::InvalidConfig)?;
        let need = match intra {
            false => Self::buffer_len(cfg.width, cfg.height, cfg.entropy),
            true => Self::intra_buffer_len(cfg.width, cfg.height, cfg.entropy),
        };
        let base = buffers.as_ptr() as u32;
        if buffers.len() < need || base as usize % CACHE_LINE != 0 {
            return Err(Error::InvalidBuffer);
        }
        let mbs = mb_w * mb_h;
        let (rec, mb_info) = match intra {
            false => {
                let chroma = base + 2 * mbs * 256;
                let rec = [(base, chroma), (base + mbs * 256, chroma + mbs * 128)];
                (rec, chroma + 2 * mbs * 128)
            }
            // Not written, nor read: the registers point at memory the encoder may read.
            true => ([(base, base); 2], base),
        };
        // The encoder reads the macroblock info of the last frame, before it wrote any: start
        // from zeros, so that the stream doesn't depend on what the buffer held.
        buffers[(mb_info - base) as usize..need].fill(0);
        let tables = need - cabac_len(cfg.entropy);
        let cabac_ctx = match cfg.entropy {
            Entropy::Cavlc => rec[0].0,
            Entropy::Cabac => {
                cabac_tables(&mut buffers[tables..need]);
                base + tables as u32
            }
        };
        // The encoder writes these behind the cache's back: drop what the cache holds of them.
        dcache::clean_invalidate(&buffers[..need]);

        Ok(Self {
            qp: cfg.qp,
            cfg,
            level,
            mb_w,
            mb_h,
            rec,
            mb_info,
            cabac_ctx,
            reference: 1,
            frame_num: 0,
            idr_pic_id: 0,
            need_idr: true,
            intra,
            slice_rows: 0,
            opts: H264Options::default(),
            stats: FrameStats::default(),
            _buffers: PhantomData,
        })
    }

    fn headers(&self, dst: &mut [u8]) -> Result<usize, Error> {
        let mut w = Writer { dst, at: 0 };
        self.write_sps(&mut w)?;
        self.write_pps(&mut w)?;
        Ok(w.at)
    }

    /// Set up a frame of `kind`, which may turn into an IDR frame, with its output into `dst`.
    /// Returns the frame type, the length of the header the CPU wrote, the SPS and PPS of an IDR
    /// frame, which the encoder carries on from the 8-byte word holding its end, and with slices,
    /// where in `dst` the encoder writes the size of each.
    fn begin<T: Instance>(
        &mut self,
        kind: FrameType,
        dst: &mut [u8],
    ) -> Result<(FrameType, usize, Option<usize>), Error> {
        let kind = if self.need_idr || self.intra {
            FrameType::Idr
        } else {
            kind
        };
        if dst.as_ptr() as usize % CACHE_LINE != 0 {
            return Err(Error::InvalidOutput);
        }
        let header = match kind {
            FrameType::Idr => self.headers(dst).map_err(|_| Error::InvalidOutput)?,
            FrameType::P => 0,
        };
        let qp = match kind {
            FrameType::Idr => (self.qp as i16 + self.cfg.intra_qp_delta as i16) as u8,
            FrameType::P => self.qp,
        };
        let rec = self.rec[1 - self.reference];
        let reference = self.rec[self.reference];

        let regs = T::regs();
        self.frame_registers(regs, kind, qp);
        // With slices, the encoder writes the size of each into a table, in the last whole cache
        // lines of `dst`: a 32-bit word per slice, at most one per macroblock row, and some to
        // spare.
        let table = match self.slice_rows {
            0 => None,
            _ => {
                let usable = dst.len() & !(CACHE_LINE - 1);
                let len = ((self.mb_h as usize + 4) * 4).next_multiple_of(CACHE_LINE);
                let at = usable.checked_sub(len).ok_or(Error::InvalidOutput)?;
                // Zero, so that a size the encoder counted but which is not in the RAM yet reads
                // as zero, not as what the buffer held before: a slice is never empty. Then
                // nothing of the CPU's in the cache, which would overwrite what the encoder wrote.
                dst[at..usable].fill(0);
                dcache::clean(&dst[at..usable]);
                regs.base_control().write_value(dst.as_ptr() as u32 + at as u32);
                Some(at)
            }
        };
        stream_registers(regs, &dst[..table.unwrap_or(dst.len())], header)?;
        regs.base_ref_lum().write_value(reference.0);
        regs.base_ref_chr().write_value(reference.1);
        regs.h264_base_ref_lum2().write_value(reference.0);
        regs.h264_base_ref_chr2().write_value(reference.1);
        regs.base_rec_lum().write_value(rec.0);
        regs.base_rec_chr().write_value(rec.1);
        regs.base_cabac_ctx().write_value(self.cabac_ctx);
        // The segment map is unused, but the encoder may fetch it: point it at memory it can
        // read. Its base is SWREG71, JPEG's 8th luma quantization register.
        regs.jpeg_quant_luma(7).write_value(rec.0);
        // The encoder writes the info of every macroblock there, MV_WRITE or not, and reads
        // that of the last frame back: the stream depends on it.
        regs.base_mv_write().write_value(self.mb_info);
        // The whole input in memory, unless `encode_rows` says otherwise.
        regs.swreg497().write(|_| {});
        Ok((kind, header, table))
    }

    /// Finish a frame of `kind` that ended with `result`: its length in `dst`.
    fn end<T: Instance>(
        &mut self,
        kind: FrameType,
        result: Result<(), Error>,
        dst: &[u8],
        aligned: usize,
    ) -> Result<usize, Error> {
        if let Err(e) = result {
            self.need_idr = true;
            return Err(e);
        }
        let regs = T::regs();
        let len = stream_len(regs, dst, aligned);
        self.stats = FrameStats {
            mbs: self.mb_w * self.mb_h,
            qp_sum: regs.swreg25().read().qp_sum() * 2,
            squared_error: regs.squared_error().read(),
            // Each threshold counts those that are not below the next.
            low_mad_mbs: regs.swreg38().read().mad_count() as u32
                + regs.swreg237().read().mad_count2() as u32
                + regs.swreg238().read().mad_count3() as u32,
        };
        if !self.intra {
            self.reference = 1 - self.reference;
        }
        self.frame_num = match kind {
            FrameType::Idr => {
                self.idr_pic_id = (self.idr_pic_id + 1) % 16;
                1
            }
            FrameType::P => self.frame_num.wrapping_add(1),
        };
        self.need_idr = false;
        Ok(len)
    }

    fn swreg14(&self, kind: FrameType) -> pac::venc::regs::Swreg14 {
        let mut w = pac::venc::regs::Swreg14(0);
        w.set_int_timeout(true);
        w.set_mv_write(true);
        w.set_width(self.mb_w as u16);
        w.set_height(self.mb_h as u16);
        w.set_rec_write_buffer(true);
        w.set_rec_write_disable(self.intra);
        if self.slice_rows > 0 {
            // An interrupt, and the size of the slice in the table, after each slice.
            w.set_int_slice_ready(true);
            w.set_nal_size_write(true);
        }
        w.set_picture_type(match kind {
            FrameType::Idr => 1,
            FrameType::P => 0,
        });
        // H.264.
        w.set_encoding_mode(3);
        w
    }

    /// The registers that depend on the frame, or that the encoder also uses for its results.
    fn frame_registers(&self, regs: Regs, kind: FrameType, qp: u8) {
        let p = Penalties::new(qp);
        let frame_num = match kind {
            FrameType::Idr => 0,
            FrameType::P => self.frame_num,
        };
        let o = &self.opts;
        regs.swreg16().write(|w| {
            w.set_pic_init_qp(self.cfg.qp);
            w.set_slice_alpha((o.deblock_alpha as u8) & 0xF);
            w.set_slice_beta((o.deblock_beta as u8) & 0xF);
            w.set_chroma_qp((o.chroma_qp_offset as u8) & 0x1F);
            w.set_constr_ip(o.constrained_intra);
            w.set_idr_pic_id(self.idr_pic_id);
        });
        regs.swreg17().write(|w| {
            w.set_frame_num(frame_num);
            w.set_ip_prev_mode_favor(p.prev_mode_favor);
        });
        regs.swreg18().write(|w| {
            w.set_ip_intra16_favor(p.intra16_favor);
            w.set_inter4_restrict(self.level >= 31);
            // The tables of cabac_init_idc 0, which the encoder writes into the slice headers.
            w.set_cabac_init_idc(0);
            w.set_slice_size(self.slice_rows);
            w.set_transform8x8(o.transform_8x8);
            w.set_disable_qpmv(!o.quarter_pel);
            w.set_deblocking(match o.deblocking {
                Deblocking::On => 0,
                Deblocking::Off => 1,
                Deblocking::OffAtSliceEdges => 2,
            });
            if self.cfg.entropy == Entropy::Cabac {
                // entropy_coding_mode, not in the PAC.
                w.0 |= 1 << 18;
            }
        });
        regs.swreg19().write(|w| {
            w.set_split_mv(true);
            w.set_dmv_penalty_qp(p.dmv_qp);
            w.set_dmv_penalty4p(p.dmv_4p);
            w.set_dmv_penalty1p(p.dmv_1p);
        });
        regs.swreg21().write(|w| {
            w.set_inter_favor(p.inter_favor);
            w.set_skip_penalty(p.skip_penalty);
        });
        // Within 0..=51 together with the frame's QP.
        let mad_qp_delta = o.mad_qp_delta.clamp(-(qp as i8), 51 - qp as i8);
        regs.swreg25().write(|w| {
            w.set_mad_threshold(o.mad_threshold);
            w.set_mad_qp_delta((mad_qp_delta as u8) & 0xF);
        });
        // The second and third threshold, for flatter macroblocks yet: the same change.
        regs.swreg237().write(|w| {
            w.set_mad_threshold2(o.mad_threshold / 2);
            w.set_mad_qp_delta2(mad_qp_delta as u8);
        });
        regs.swreg238().write(|w| {
            w.set_mad_threshold3(o.mad_threshold / 4);
            w.set_mad_qp_delta3(mad_qp_delta as u8);
        });
        // The QPs the macroblocks may take: the frame's, unless an option moves them.
        let roi_max = o.roi.iter().flatten().map(|&(_, d)| d).max().unwrap_or(0);
        let below = o.mb_qp_range.max(roi_max).max((-o.mad_qp_delta).max(0) as u8);
        let above = o.mb_qp_range.max(o.mad_qp_delta.max(0) as u8);
        regs.swreg27().write(|w| {
            w.set_qp(qp);
            w.set_min_qp(qp.saturating_sub(below));
            w.set_max_qp((qp + above).min(51));
        });
        // The last column and row, not those after. Areas outside the picture, all ones, are off.
        let area = |a: Option<MbArea>| match a {
            Some(a) if !a.is_empty() => {
                (a.left as u32) << 24 | (a.right as u32 - 1) << 16 | (a.top as u32) << 8 | (a.bottom as u32 - 1)
            }
            _ => 0xFFFF_FFFF,
        };
        regs.swreg56().write_value(pac::venc::regs::Swreg56(area(o.intra_area)));
        regs.swreg57().write(|w| {
            w.set_cir_start(if o.cir_interval == 0 { 0 } else { o.cir_start });
            w.set_cir_interval(o.cir_interval);
        });
        for (i, roi) in o.roi.iter().enumerate() {
            regs.roi(i).write_value(pac::venc::regs::Roi(area(roi.map(|(a, _)| a))));
        }
        regs.swreg36().write(|w| w.set_h264_long_term_penalty(p.long_term));
        regs.swreg62().write(|w| {
            w.set_roi1_delta_qp(o.roi[0].map_or(0, |(_, d)| d.min(qp)));
            w.set_roi2_delta_qp(o.roi[1].map_or(0, |(_, d)| d.min(qp)));
            w.set_zero_mv_favor(10);
            w.set_mvc_view_id(1);
            w.set_mvc_anchor_pic_flag(frame_num == 1);
        });
        // The same penalties for the three MB segments, which are unused.
        for seg in 0..3 {
            let seg = regs.seg(seg);
            seg.intra_penalty4()
                .write(|w| w.set_i4_prev_mode_favor(p.prev_mode_favor));
            seg.cost().write(|w| w.set_i16_favor(p.intra16_favor));
            seg.favor().write(|w| {
                w.set_inter_favor(p.inter_favor);
                w.set_skip_penalty(p.skip_penalty);
                w.set_golden_penalty(p.long_term);
            });
            seg.split_penalty1().write(|w| w.set_dmv_penalty_qp(p.dmv_qp));
        }
        regs.swreg297().write(|w| {
            w.set_mbrc_qp_delta_range(if o.mb_qp_range > 0 { o.mb_qp_range } else { 10 });
            w.set_mb_rc_slice_qp_offset((slice_qp_offset(qp) as u8) & 0x3F);
        });
        regs.swreg410().write(|w| {
            w.set_mbrc_enable((o.mb_qp_range > 0) as u8);
            w.set_mb_complexity_offset(match kind {
                FrameType::Idr => 17,
                FrameType::P => 15,
            })
        });
        // Results of the previous frame, cleared.
        regs.swreg38().write(|_| {});
        regs.squared_error().write_value(0);
        regs.mb_complexity_average().write_value(0);
    }

    fn write_sps(&self, w: &mut Writer) -> Result<(), Error> {
        let mut b = Bits::new();
        let high = self.opts.transform_8x8;
        match (high, self.cfg.entropy) {
            (true, _) => {
                b.put(100, 8); // profile_idc: high
                b.put(0, 8); // constraint_set flags
            }
            (false, Entropy::Cavlc) => {
                b.put(66, 8); // profile_idc: baseline
                b.put(0b1110_0000, 8); // constraint_set0..2: constrained baseline
            }
            (false, Entropy::Cabac) => {
                b.put(77, 8); // profile_idc: main
                b.put(0b0100_0000, 8); // constraint_set1
            }
        }
        b.put(self.level as u32, 8);
        b.ue(0); // seq_parameter_set_id
        if high {
            b.ue(1); // chroma_format_idc: 4:2:0
            b.ue(0); // bit_depth_luma_minus8
            b.ue(0); // bit_depth_chroma_minus8
            b.put(0, 1); // qpprime_y_zero_transform_bypass_flag
            b.put(0, 1); // seq_scaling_matrix_present_flag
        }
        b.ue(12); // log2_max_frame_num_minus4: the encoder writes frame_num with 16 bits
        b.ue(2); // pic_order_cnt_type: output order is decoding order
        b.ue(1); // max_num_ref_frames
        b.put(0, 1); // gaps_in_frame_num_value_allowed_flag
        b.ue(self.mb_w - 1);
        b.ue(self.mb_h - 1);
        b.put(1, 1); // frame_mbs_only_flag
        b.put(1, 1); // direct_8x8_inference_flag
        let (crop_r, crop_b) = (
            (self.mb_w * 16 - self.cfg.width as u32) / 2,
            (self.mb_h * 16 - self.cfg.height as u32) / 2,
        );
        if crop_r != 0 || crop_b != 0 {
            b.put(1, 1);
            b.ue(0);
            b.ue(crop_r);
            b.ue(0);
            b.ue(crop_b);
        } else {
            b.put(0, 1);
        }
        b.put(1, 1); // vui_parameters_present_flag
        b.put(0, 4); // aspect ratio, overscan, video signal type, chroma location
        b.put(1, 1); // timing_info_present_flag
        b.put(self.cfg.fps_den, 32); // num_units_in_tick
        b.put(2 * self.cfg.fps_num, 32); // time_scale: two fields per frame
        b.put(1, 1); // fixed_frame_rate_flag
        b.put(0, 3); // NAL and VCL HRD, pic_struct_present_flag
        b.put(1, 1); // bitstream_restriction_flag
        b.put(1, 1); // motion_vectors_over_pic_boundaries_flag
        b.ue(0); // max_bytes_per_pic_denom
        b.ue(0); // max_bits_per_mb_denom
        b.ue(9); // log2_max_mv_length_horizontal
        b.ue(7); // log2_max_mv_length_vertical
        b.ue(0); // max_num_reorder_frames
        b.ue(1); // max_dec_frame_buffering
        b.trailing();
        w.nal(0x27, b.bytes())
    }

    fn write_pps(&self, w: &mut Writer) -> Result<(), Error> {
        let mut b = Bits::new();
        b.ue(0); // pic_parameter_set_id
        b.ue(0); // seq_parameter_set_id
        b.put((self.cfg.entropy == Entropy::Cabac) as u32, 1); // entropy_coding_mode_flag
        b.put(0, 1); // bottom_field_pic_order_in_frame_present_flag
        b.ue(0); // num_slice_groups_minus1
        b.ue(0); // num_ref_idx_l0_default_active_minus1
        b.ue(0); // num_ref_idx_l1_default_active_minus1
        b.put(0, 1); // weighted_pred_flag
        b.put(0, 2); // weighted_bipred_idc
        b.se(self.cfg.qp as i32 - 26); // pic_init_qp_minus26
        b.se(0); // pic_init_qs_minus26
        b.se(self.opts.chroma_qp_offset as i32);
        b.put(1, 1); // deblocking_filter_control_present_flag
        b.put(self.opts.constrained_intra as u32, 1); // constrained_intra_pred_flag
        b.put(0, 1); // redundant_pic_cnt_present_flag
        if self.opts.transform_8x8 {
            b.put(1, 1); // transform_8x8_mode_flag
            b.put(0, 1); // pic_scaling_matrix_present_flag
            b.se(self.opts.chroma_qp_offset as i32); // second_chroma_qp_index_offset
        }
        b.trailing();
        w.nal(0x28, b.bytes())
    }
}

impl<'d, 'b, T: Instance> Venc<'d, T, H264Mode<'b>> {
    /// Create an H.264 encoder. `buffers` holds the reference frames,
    /// [`H264Mode::buffer_len`] bytes at a multiple of 32; the encoder owns it while it lives.
    pub fn new_h264(
        peri: Peri<'d, T>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        cfg: H264Config,
        buffers: &'b mut [u8],
    ) -> Result<Self, Error> {
        let mode = H264Mode::new(cfg, buffers, false)?;
        Ok(Venc::start_mode(peri, mode))
    }

    /// Create an H.264 encoder of IDR frames only: every frame is one, whatever
    /// [`encode`](Self::encode) is asked for, and no frame is kept as a reference. `buffers`
    /// holds the macroblock info, [`H264Mode::intra_buffer_len`] bytes at a multiple of 32, a
    /// sixteenth of what [`new_h264`](Self::new_h264) needs. The frames are larger than P
    /// frames, and `qp` is their QP.
    pub fn new_h264_intra(
        peri: Peri<'d, T>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        cfg: H264Config,
        buffers: &'b mut [u8],
    ) -> Result<Self, Error> {
        let mode = H264Mode::new(intra_config(cfg), buffers, true)?;
        Ok(Venc::start_mode(peri, mode))
    }

    /// The H.264 level of the stream, times 10.
    pub fn level(&self) -> u8 {
        self.mode.level
    }

    /// The QP of the next P frames, and of IDR frames relative to it: that of every frame in
    /// an encoder of IDR frames only.
    pub fn qp(&self) -> u8 {
        self.mode.qp
    }

    /// Change the QP of the next frames, as `qp` in the [`H264Config`] would: P frames take
    /// `qp`, IDR frames `qp` plus `intra_qp_delta`. The stream's headers keep the configured
    /// QP, each slice carries the difference.
    pub fn set_qp(&mut self, qp: u8) -> Result<(), Error> {
        if qp > 51 || !(0..=51).contains(&(qp as i16 + self.mode.cfg.intra_qp_delta as i16)) {
            return Err(Error::InvalidConfig);
        }
        self.mode.qp = qp;
        Ok(())
    }

    /// Encode the next frames as slices of `rows` macroblock rows each, 1 to 127, or as one slice
    /// with 0, the default. Each slice is a NAL unit of its own, which a decoder can decode
    /// alone: [`RowFrame::ready`] hands them out as the encoder finishes them. Slices cost some
    /// bytes, their headers, and some compression, as the prediction does not cross them. With
    /// slices, the encoder writes their sizes into the last `(rows of macroblocks + 4) * 4`
    /// bytes of the output, rounded up to 32, which the frame can't use.
    pub fn set_slice_rows(&mut self, rows: u8) -> Result<(), Error> {
        if rows > 127 {
            return Err(Error::InvalidConfig);
        }
        self.mode.slice_rows = rows;
        Ok(())
    }

    /// The options of the next frames.
    pub fn options(&self) -> &H264Options {
        &self.mode.opts
    }

    /// Change the options of the next frames. A change of the SPS or PPS makes the next frame an
    /// IDR frame. The areas are in macroblocks, and may reach outside the picture.
    pub fn set_options(&mut self, opts: H264Options) -> Result<(), Error> {
        if !opts.is_valid() {
            return Err(Error::InvalidConfig);
        }
        if !opts.same_headers(&self.mode.opts) {
            self.mode.need_idr = true;
        }
        self.mode.opts = opts;
        Ok(())
    }

    /// What the encoder found in the last frame it finished.
    pub fn frame_stats(&self) -> FrameStats {
        self.mode.stats
    }

    /// Write the SPS and PPS, with their start codes, into `dst`. [`encode`](Self::encode)
    /// writes them before every IDR frame anyway.
    pub fn headers(&self, dst: &mut [u8]) -> Result<usize, Error> {
        self.mode.headers(dst)
    }

    /// Encode `picture` into `dst`, which must start at a multiple of 32 bytes. Returns the
    /// bytes written: an Annex B byte stream. The first frame, and the first after an error,
    /// is an IDR frame whatever `kind` says.
    pub async fn encode(&mut self, picture: Picture<'_>, kind: FrameType, dst: &mut [u8]) -> Result<usize, Error> {
        let input = input_regs(self.mode.cfg.width, self.mode.cfg.height, picture)?;
        let (kind, header, _) = self.mode.begin::<T>(kind, dst)?;
        let aligned = header & !7;
        input.write(T::regs());
        let result = run::<T>(self.mode.swreg14(kind)).await;
        self.mode.end::<T>(kind, result, dst, aligned)
    }

    /// Encode a frame like [`encode`](Self::encode), with the input through `ring`: `fill` is
    /// called for each macroblock row in turn, with its number and its 16 luma and 8 chroma rows
    /// in the ring, and must write the rows of the image there, which the bottom one may have
    /// fewer of. The encoder starts once the ring is full, and reads each row as soon as it is
    /// filled; `fill` waits for it to be done with a row before overwriting it. See
    /// [`begin_rows`](Self::begin_rows) to push the rows instead.
    pub async fn encode_rows(
        &mut self,
        ring: &mut Nv12Ring<'_>,
        kind: FrameType,
        dst: &mut [u8],
        mut fill: impl AsyncFnMut(u16, &mut [u8], &mut [u8]),
    ) -> Result<usize, Error> {
        let rows = self.mode.mb_h as u16;
        let mut frame = self.begin_rows(ring, kind, dst)?;
        for row in 0..rows {
            frame.push(async |y, uv| fill(row, y, uv).await).await?;
        }
        frame.finish().await
    }

    /// Start a frame like [`encode_rows`](Self::encode_rows), whose rows are pushed with
    /// [`RowFrame::push`]: the frame ends with [`RowFrame::finish`], and is abandoned if dropped
    /// before.
    pub fn begin_rows<'e>(
        &'e mut self,
        ring: &'e mut Nv12Ring<'_>,
        kind: FrameType,
        dst: &'e mut [u8],
    ) -> Result<RowFrame<'e, 'b, T>, Error> {
        let stride = (self.mode.cfg.width as usize).next_multiple_of(16);
        let depth = ring.depth as usize;
        if depth == 0
            || 2 * depth > 511
            || ring.y.len() < 2 * depth * stride * 16
            || ring.uv.len() < 2 * depth * stride * 8
            || ring.y.as_ptr() as usize % 8 != 0
            || ring.uv.as_ptr() as usize % 8 != 0
        {
            return Err(Error::InvalidInput);
        }
        let (kind, header, table) = self.mode.begin::<T>(kind, dst)?;
        let aligned = header & !7;
        let regs = T::regs();
        let mut swreg15 = pac::venc::regs::Swreg15(0);
        swreg15.set_input_format(1);
        swreg15.set_row_length(stride as u16);
        let (wr, hr) = (self.mode.cfg.width as u32 % 16, self.mode.cfg.height as u32 % 16);
        swreg15.set_x_fill(if wr != 0 { ((16 - wr) / 4) as u8 } else { 0 });
        swreg15.set_y_fill(if hr != 0 { (16 - hr) as u8 } else { 0 });
        Input {
            bases: [ring.y.as_ptr() as u32, ring.uv.as_ptr() as u32, 0],
            swreg15,
        }
        .write(regs);
        Ok(RowFrame {
            rows: self.mode.mb_h as usize,
            enc: &mut self.mode,
            y: ring.y.as_mut_ptr(),
            uv: ring.uv.as_mut_ptr(),
            stride,
            depth,
            kind,
            dst,
            aligned,
            table,
            slices: 0,
            // What the CPU wrote, the SPS and PPS of an IDR frame: the sizes of the slices count
            // from its end.
            ready: header,
            returned: 0,
            written: 0,
            running: None,
            result: None,
            overrun: false,
            finished: false,
        })
    }
}

/// A frame of [`Venc::begin_rows`], its input pushed a macroblock row at a time.
pub struct RowFrame<'e, 'b, T: Instance> {
    enc: &'e mut H264Mode<'b>,
    y: *mut u8,
    uv: *mut u8,
    stride: usize,
    depth: usize,
    rows: usize,
    kind: FrameType,
    dst: &'e mut [u8],
    aligned: usize,
    /// Where in `dst` the encoder writes the sizes of the slices, with slices.
    table: Option<usize>,
    /// The slices counted in `ready`.
    slices: usize,
    /// The bytes at the start of `dst` that are done: see [`ready`](Self::ready).
    ready: usize,
    /// The `ready` that [`ready`](Self::ready) last returned.
    returned: usize,
    /// Rows written into the ring.
    written: usize,
    /// Stops the encoder if the frame is dropped, once started.
    running: Option<StopOnDrop<T>>,
    /// How the frame ended, once it has.
    result: Option<Result<(), Error>>,
    /// The producer of [`push_written`](Self::push_written) overwrote rows before the encoder
    /// read them.
    overrun: bool,
    /// [`finish`](Self::finish) took the result: nothing for `drop` to undo.
    finished: bool,
}

// SAFETY: `y` and `uv` point into the ring, borrowed for `'e` by `begin_rows` as `&mut`.
unsafe impl<'e, 'b, T: Instance> Send for RowFrame<'e, 'b, T> {}

impl<'e, 'b, T: Instance> RowFrame<'e, 'b, T> {
    /// Write the next macroblock row: `fill` gets its 16 luma and 8 chroma rows in the ring,
    /// `stride` bytes apart, once the encoder is done with what they held. The encoder starts
    /// after the rows that fill the ring, and reads each row after that as soon as it is pushed.
    pub async fn push(&mut self, fill: impl AsyncFnOnce(&mut [u8], &mut [u8])) -> Result<(), Error> {
        self.push_inner(fill, true).await
    }

    /// [`push`](Self::push) for rows that a DMA writes, at least in part: without the D-cache
    /// clean of the slot after `fill`. The D-cache must hold no line of the ring that the DMA
    /// writes, and the CPU must clean what it writes itself.
    pub async fn push_uncached(&mut self, fill: impl AsyncFnOnce(&mut [u8], &mut [u8])) -> Result<(), Error> {
        self.push_inner(fill, false).await
    }

    /// Take the next macroblock row as written into its slot of the ring, by a producer that
    /// does not wait for the encoder, like a camera interface streaming into the ring, with the
    /// D-cache holding no line of the ring. The encoder starts after the first half of the
    /// ring, so it has the other half to catch up. If it is too far behind, as it has not read
    /// the rows that the producer writes next, into the slot after this one, it goes on with
    /// what is in the ring, and [`finish`](Self::finish) fails with [`Error::InputOverrun`].
    pub fn push_written(&mut self) -> Result<(), Error> {
        if self.written >= self.rows {
            return Err(Error::InvalidInput);
        }
        let regs = T::regs();
        if self.running.is_some() {
            // Only once started: `start` clears what an abandoned frame left.
            let status = STATUS.swap(0, Ordering::Acquire);
            if status != 0 {
                self.status(pac::venc::regs::Swreg1(status));
            }
            if let Some(r) = self.result {
                return r.and(Err(Error::Timeout));
            }
            let read = regs.swreg497().read().mb_rd_ptr() as usize;
            if self.written + 1 >= read + 2 * self.depth {
                self.overrun = true;
            }
        }
        self.written += 1;
        if self.running.is_some() {
            regs.swreg497().modify(|w| w.set_mb_wr_ptr(self.written as u16));
        } else if self.written >= self.depth.min(self.rows) {
            self.start();
        }
        Ok(())
    }

    /// Start the encoder in low-latency mode, on the rows written so far.
    fn start(&mut self) {
        // The encoder reads the rows below the write pointer, from a ring of twice the sync rows,
        // and interrupts after each sync rows.
        T::regs().swreg497().write(|w| {
            w.set_mb_wr_ptr(self.written as u16);
            w.set_low_latency_hw_sync_mb_rows(self.depth as u16);
            w.set_low_latency_en(true);
            w.set_input_buffer_loop_back_en(true);
            w.set_low_latency_irq_en(true);
        });
        let mut swreg14 = self.enc.swreg14(self.kind);
        // It would time out while waiting for rows.
        swreg14.set_int_timeout(false);
        self.running = Some(start::<T>(swreg14));
    }

    async fn push_inner(&mut self, fill: impl AsyncFnOnce(&mut [u8], &mut [u8]), clean: bool) -> Result<(), Error> {
        if self.written >= self.rows {
            return Err(Error::InvalidInput);
        }
        let ring_rows = 2 * self.depth;
        if self.running.is_some() {
            // Until the encoder has read the row this one replaces.
            loop {
                if let Some(r) = self.result {
                    // It ended before reading all of its input: an error.
                    return r.and(Err(Error::Timeout));
                }
                let read = T::regs().swreg497().read().mb_rd_ptr() as usize;
                if self.written < read + ring_rows {
                    break;
                }
                self.status(wait::<T>().await);
            }
        }
        let slot = self.written % ring_rows;
        let (y_len, uv_len) = (self.stride * 16, self.stride * 8);
        // The slot is the encoder's no more, nor anybody else's.
        let y = unsafe { core::slice::from_raw_parts_mut(self.y.add(slot * y_len), y_len) };
        let uv = unsafe { core::slice::from_raw_parts_mut(self.uv.add(slot * uv_len), uv_len) };
        fill(&mut *y, &mut *uv).await;
        if clean {
            dcache::clean(y);
            dcache::clean(uv);
        }
        self.written += 1;
        let regs = T::regs();
        if self.running.is_some() {
            regs.swreg497().modify(|w| w.set_mb_wr_ptr(self.written as u16));
        } else if self.written >= ring_rows.min(self.rows) {
            self.start();
        }
        Ok(())
    }

    /// Wait for the end of the frame, after all of its rows are pushed. Returns its length in
    /// the output. Fails with [`Error::InvalidInput`] if rows are missing: the frame is
    /// abandoned, as when dropped.
    pub async fn finish(mut self) -> Result<usize, Error> {
        if self.written < self.rows {
            // `drop` ends the encoder's frame.
            return Err(Error::InvalidInput);
        }
        let result = loop {
            if let Some(r) = self.result {
                break r;
            }
            self.status(wait::<T>().await);
        };
        if let Some(stop) = self.running.take() {
            core::mem::forget(stop);
        }
        T::regs().swreg497().write(|_| {});
        let (kind, aligned) = (self.kind, self.aligned);
        let len = self.enc.end::<T>(kind, result, self.dst, aligned);
        self.finished = true;
        if self.overrun {
            // The frame holds rows of the next: so does the reference frame.
            self.enc.need_idr = true;
            return Err(Error::InputOverrun);
        }
        len
    }

    /// Note the interrupt status bits: the end of the frame, more rows read, or more slices
    /// done.
    fn status(&mut self, status: pac::venc::regs::Swreg1) {
        if let Some(table) = self.table {
            self.take_slices(table);
        }
        if status.irq_frame_ready() || status.0 & ERROR_IRQS != 0 {
            let result = finish::<T>(status);
            if result.is_ok() {
                // The whole frame, its last slice too.
                let end = stream_len(T::regs(), self.dst, self.aligned);
                self.ready = self.ready.max(end);
            }
            self.result = Some(result);
        }
    }

    /// Count the slices the encoder finished since the last call into `ready`, from the sizes
    /// it wrote into the table at `table`.
    fn take_slices(&mut self, table: usize) {
        let done = T::regs().swreg21().read().num_slices_ready() as usize;
        if done <= self.slices || table + 4 * done > self.dst.len() {
            return;
        }
        let sizes = &self.dst[table..table + 4 * done];
        dcache::written(sizes);
        let start = self.ready;
        for i in self.slices..done {
            let size = u32::from_le_bytes(sizes[4 * i..4 * i + 4].try_into().unwrap());
            if size == 0 {
                // Not in the RAM yet: the next call takes it.
                break;
            }
            self.ready += size as usize;
            self.slices = i + 1;
        }
        self.ready = self.ready.min(table);
        // The CPU has not written `dst` since `begin` cleaned it: no line of it is dirty.
        dcache::written(&self.dst[start..self.ready]);
    }

    /// The bytes at the start of the output that are done, a whole number of slices, after the
    /// SPS and PPS of an IDR frame: none of the frame without [`Venc::set_slice_rows`] until it
    /// ends, then all of it. Stays the same if the frame fails.
    pub fn ready(&mut self) -> usize {
        if self.running.is_some() && self.result.is_none() {
            let status = STATUS.swap(0, Ordering::Acquire);
            self.status(pac::venc::regs::Swreg1(status));
        }
        self.returned = self.ready;
        self.ready
    }

    /// Whether the frame ended, done or failed: [`finish`](Self::finish) returns at once.
    pub fn is_done(&self) -> bool {
        self.result.is_some()
    }

    /// [`ready`](Self::ready), and the output up to there.
    pub fn output(&mut self) -> &[u8] {
        let ready = self.ready();
        &self.dst[..ready]
    }

    /// Wait for more of the frame to be done than [`ready`](Self::ready) last returned, a slice
    /// or the end, once all of its rows are pushed, and return it. Returns at once once the frame ended, with
    /// the error it failed with if it failed, and before all rows are pushed, as the encoder
    /// may be waiting for them.
    pub async fn wait_ready(&mut self) -> Result<usize, Error> {
        let before = self.returned;
        self.ready();
        while self.result.is_none() && self.ready == before && self.running.is_some() && self.written >= self.rows {
            self.status(wait::<T>().await);
        }
        match self.result {
            Some(Err(e)) => Err(e),
            _ => Ok(self.ready()),
        }
    }
}

impl<'e, 'b, T: Instance> Drop for RowFrame<'e, 'b, T> {
    fn drop(&mut self) {
        if self.finished {
            return;
        }
        if let Some(stop) = self.running.take() {
            if self.result.is_some() {
                // It ended: nothing to stop.
                core::mem::forget(stop);
            } else {
                // The encoder may be waiting for rows: give it all, from whatever the ring holds.
                T::regs().swreg497().modify(|w| w.set_mb_wr_ptr(self.rows as u16));
                drop(stop);
            }
        }
        // Abandoned: the next frame an IDR frame.
        T::regs().swreg497().write(|_| {});
        self.enc.need_idr = true;
    }
}

/// JPEG encoder configuration.
#[derive(Copy, Clone, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct JpegConfig {
    /// Width in pixels, 96..=1920, a multiple of 4.
    pub width: u16,
    /// Height in pixels, 32..=8176, even.
    pub height: u16,
    /// Quality, 1..=100, as in libjpeg: the Annex K tables scaled. Higher is better quality and
    /// more bytes.
    pub quality: u8,
}

impl Default for JpegConfig {
    fn default() -> Self {
        Self {
            width: 640,
            height: 480,
            quality: 75,
        }
    }
}

impl<'d, T: Instance> Venc<'d, T, JpegMode> {
    /// Create a JPEG encoder. It needs no buffers besides the input and output of each picture.
    pub fn new_jpeg(
        peri: Peri<'d, T>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
    ) -> Self {
        Venc::start_mode(peri, JpegMode { _private: () })
    }

    /// Encode `picture` into `dst`, which must start at a multiple of 32 bytes. Returns the
    /// bytes written: a JFIF file, from SOI to EOI.
    pub async fn encode(&mut self, picture: Picture<'_>, cfg: &JpegConfig, dst: &mut [u8]) -> Result<usize, Error> {
        if !(96..=1920).contains(&cfg.width)
            || cfg.width % 4 != 0
            || !(32..=8176).contains(&cfg.height)
            || cfg.height % 2 != 0
            || !(1..=100).contains(&cfg.quality)
        {
            return Err(Error::InvalidConfig);
        }
        if dst.as_ptr() as usize % CACHE_LINE != 0 {
            return Err(Error::InvalidOutput);
        }
        // The encoder takes coarser quantizers above 32: the header must carry the same.
        let lum = jpeg::lum_quant_scaled(cfg.quality).map(round_quant);
        let chroma = jpeg::chrom_quant_scaled(cfg.quality).map(round_quant);
        let header_cfg = jpeg::EncodeConfig {
            width: cfg.width,
            height: cfg.height,
            color_space: jpeg::ColorSpace::YCbCr,
            subsampling: jpeg::ChromaSubsampling::S420,
            quality: cfg.quality,
        };
        let header = jpeg::emit_jfif_header_with(&header_cfg, &lum, &chroma, dst).map_err(|_| Error::InvalidOutput)?;
        let input = input_regs(cfg.width, cfg.height, picture)?;

        let mut swreg14 = pac::venc::regs::Swreg14(0);
        swreg14.set_int_timeout(true);
        swreg14.set_width(cfg.width.div_ceil(16));
        swreg14.set_height(cfg.height.div_ceil(16));
        swreg14.set_rec_write_buffer(true);
        swreg14.set_picture_type(1);
        // JPEG.
        swreg14.set_encoding_mode(2);

        let regs = T::regs();
        stream_registers(regs, dst, header)?;
        input.write(regs);
        // 4:2:0, the whole picture, no restart markers.
        regs.swreg20().write(|_| {});
        // The quantization tables only take while the encoder is in JPEG mode: after a reset,
        // they would be lost.
        regs.swreg14().write_value(swreg14);
        write_quant_tables(regs, &quant_words(&lum), &quant_words(&chroma));
        regs.swreg497().write(|w| w.set_low_latency_irq_en(true));
        run::<T>(swreg14).await?;
        Ok(stream_len(regs, dst, header & !7))
    }
}

/// Turn the encoder on, reset, and let its DMA reach the RAM.
fn enable<T: Instance>() {
    // The APB5 bus is off after reset, and the RCC driver leaves the bus clocks alone.
    pac::RCC.busensr().write(|w| w.set_apb5ens(true));
    rcc::enable_and_reset::<T>();
    // The encoder's RAM, which it uses internally.
    pac::RCC.memensr().write(|w| w.set_vencramens(true));
    // Its DMA goes through the RISAFs with the CPU's compartment, secure and privileged.
    RifMaster::Venc.set_attributes(&RifMasterAttributes::new(1, true, true));
    T::Interrupt::unpend();
    unsafe { T::Interrupt::enable() };
}

fn disable<T: Instance>() {
    T::Interrupt::disable();
    T::regs().swreg14().write(|_| {});
    rcc::disable::<T>();
}

/// The input base addresses, and SWREG15.
struct Input {
    bases: [u32; 3],
    swreg15: pac::venc::regs::Swreg15,
}

impl Input {
    fn write(&self, regs: Regs) {
        regs.base_in_lum().write_value(self.bases[0]);
        regs.base_in_cb().write_value(self.bases[1]);
        regs.base_in_cr().write_value(self.bases[2]);
        regs.swreg15().write_value(self.swreg15);
        regs.swreg19().modify(|w| w.set_chroma_swap(false));
    }
}

/// Check `picture` for a `width` x `height` input, and clean it from the D-cache.
fn input_regs(width: u16, height: u16, picture: Picture<'_>) -> Result<Input, Error> {
    let stride = (width as usize).next_multiple_of(16);
    let h = height as usize;
    let check = |p: &[u8], len: usize| {
        if p.len() < len || (p.as_ptr() as usize) % 8 != 0 {
            return Err(Error::InvalidInput);
        }
        dcache::clean(&p[..len]);
        Ok(p.as_ptr() as u32)
    };
    let (bases, format) = match picture {
        Picture::Yuyv(p) => ([check(p, stride * h * 2)?, 0, 0], 2),
        Picture::Uyvy(p) => ([check(p, stride * h * 2)?, 0, 0], 3),
        Picture::Nv12 { y, uv } => ([check(y, stride * h)?, check(uv, stride * h / 2)?, 0], 1),
        Picture::I420 { y, u, v } => (
            [
                check(y, stride * h)?,
                check(u, stride * h / 4)?,
                check(v, stride * h / 4)?,
            ],
            0,
        ),
    };
    let mut w = pac::venc::regs::Swreg15(0);
    w.set_input_format(format);
    w.set_row_length(stride as u16);
    let (wr, hr) = (width as u32 % 16, height as u32 % 16);
    w.set_x_fill(if wr != 0 { ((16 - wr) / 4) as u8 } else { 0 });
    w.set_y_fill(if hr != 0 { (16 - hr) as u8 } else { 0 });
    Ok(Input { bases, swreg15: w })
}

/// Point the encoder at `dst`, after the `header` bytes already in it. It starts writing at the
/// 8-byte word that holds the end of the header, whose header bytes it writes again, from
/// STRM_HDR_REM, and writes no further than the last whole cache line of `dst`, which starts at
/// one.
fn stream_registers(regs: Regs, dst: &[u8], header: usize) -> Result<(), Error> {
    let aligned = header & !7;
    let usable = dst.len() & !(CACHE_LINE - 1);
    let words = usable.saturating_sub(header) / 8;
    if words < 16 {
        return Err(Error::InvalidOutput);
    }
    let mut rem = [0u8; 8];
    rem[..header - aligned].copy_from_slice(&dst[aligned..header]);
    // All of `dst`, not only the header: a dirty line of it, evicted during the encode, would
    // overwrite what the encoder wrote there.
    dcache::clean(dst);
    regs.base_stream().write_value(dst.as_ptr() as u32 + aligned as u32);
    regs.strm_hdr_rem1()
        .write_value(u32::from_be_bytes([rem[0], rem[1], rem[2], rem[3]]));
    regs.strm_hdr_rem2()
        .write_value(u32::from_be_bytes([rem[4], rem[5], rem[6], 0]));
    regs.strm_buf_limit().write_value((words as u32 & !7) - 8);
    regs.swreg37()
        .write(|w| w.set_start_offset(((header - aligned) * 8) as u8));
    Ok(())
}

/// The bytes in `dst` after a frame that started at `aligned`, with the encoder's writes
/// dropped from the D-cache.
fn stream_len(regs: Regs, dst: &[u8], aligned: usize) -> usize {
    // The encoder's count is in bits, from the start of the word it began in.
    let len = aligned + regs.strm_buf_limit().read() as usize / 8;
    // `dst` was cleaned before the encode and is borrowed since: no line of it is dirty.
    dcache::written(&dst[aligned..len]);
    len
}

/// Start the encoder with `swreg14`, and wait for it.
async fn run<T: Instance>(swreg14: pac::venc::regs::Swreg14) -> Result<(), Error> {
    let stop = start::<T>(swreg14);
    loop {
        let status = wait::<T>().await;
        // With slices, each ends with an interrupt of its own: the frame goes on.
        if status.irq_slice_ready() && status.0 & !((1 << 0) | (1 << 8)) == 0 {
            continue;
        }
        core::mem::forget(stop);
        return finish::<T>(status);
    }
}

/// Start the encoder with `swreg14`. The guard stops it if dropped.
fn start<T: Instance>(swreg14: pac::venc::regs::Swreg14) -> StopOnDrop<T> {
    let regs = T::regs();
    // Clear the status, then start: the encoder's first, so that an interrupt of an abandoned
    // frame can't leave bits for this one.
    regs.swreg1().write_value(pac::venc::regs::Swreg1(EVENTS));
    STATUS.store(0, Ordering::Relaxed);
    regs.swreg14().write_value(swreg14);
    let stop = StopOnDrop::<T>(PhantomData);
    regs.swreg14().write_value({
        let mut w = swreg14;
        w.set_enable(true);
        w
    });
    stop
}

/// Wait for interrupts, and take their status bits.
async fn wait<T: Instance>() -> pac::venc::regs::Swreg1 {
    poll_fn(|cx| {
        WAKER.register(cx.waker());
        match STATUS.swap(0, Ordering::Acquire) {
            0 => Poll::Pending,
            s => Poll::Ready(pac::venc::regs::Swreg1(s)),
        }
    })
    .await
}

/// The result of a frame that ended with `status`.
fn finish<T: Instance>(status: pac::venc::regs::Swreg1) -> Result<(), Error> {
    let result = if status.irq_bus_error() {
        Err(Error::BusError)
    } else if status.irq_timeout() {
        Err(Error::Timeout)
    } else if status.irq_buffer() {
        Err(Error::OutputFull)
    } else if status.irq_frame_ready() {
        Ok(())
    } else {
        Err(Error::Timeout)
    };
    if result.is_err() {
        T::regs().swreg14().write(|_| {});
    }
    result
}

/// The quantization tables, in the order of [`quant_words`].
fn write_quant_tables(regs: Regs, luma: &[u32; 16], chroma: &[u32; 16]) {
    for (i, &v) in luma.iter().enumerate() {
        regs.jpeg_quant_luma(i).write_value(v);
    }
    for (i, &v) in chroma.iter().enumerate() {
        regs.jpeg_quant_chroma(i).write_value(v);
    }
}

/// `q` rounded up to a quantizer the encoder takes: a multiple of 2 above 32, of 4 above 64
/// and of 8 above 128.
fn round_quant(q: u8) -> u8 {
    let m = match q {
        0..=32 => 1,
        33..=64 => 2,
        65..=128 => 4,
        _ => 8,
    };
    (q as u32).next_multiple_of(m).min(248) as u8
}

/// A raster-order quantization table in the order of the encoder's registers: the columns in
/// pairs, and of each pair rows 0..4 of both columns, then rows 4..8. Four per register, the
/// first in the high byte.
fn quant_words(table: &[u8; 64]) -> [u32; 16] {
    let mut words = [0u32; 16];
    for i in 0..64 {
        let row = 4 * ((i % 16) / 8) + i % 4;
        let col = 2 * (i / 16) + (i % 8) / 4;
        words[i / 4] |= (table[row * 8 + col] as u32) << (24 - 8 * (i % 4));
    }
    words
}

/// Bytes of macroblock info that the encoder writes per macroblock.
const MB_INFO_LEN: usize = 48;

/// Bytes of the CABAC context tables in the buffer with `entropy`.
const fn cabac_len(entropy: Entropy) -> usize {
    match entropy {
        Entropy::Cavlc => 0,
        Entropy::Cabac => CABAC_TABLE_LEN,
    }
}

/// The CABAC context tables into `dst`, [`CABAC_TABLE_LEN`] bytes: for each QP, those of I
/// slices then those of P slices, 464 bytes each, a context's pStateIdx << 1 | valMPS
/// (H.264 9.3.1.1). The encoder reads them as 64-bit big-endian words.
fn cabac_tables(dst: &mut [u8]) {
    for qp in 0..52 {
        for (j, init) in [&CABAC_I, &CABAC_P].into_iter().enumerate() {
            for (i, &[m, n]) in init.iter().enumerate() {
                let state = (((m as i32 * qp) >> 4) + n as i32).clamp(1, 126);
                let ctx = match state {
                    ..=63 => (63 - state) << 1,
                    _ => (state - 64) << 1 | 1,
                };
                let at = qp as usize * 2 * 464 + j * 464 + i;
                dst[at ^ 7] = ctx as u8;
            }
        }
    }
}

/// CABAC context init `[m, n]` of I slices, ctxIdx 0..460 (H.264 tables 9-12 to 9-24); ctxIdx
/// 11..=59, and 276, are not used in them.
#[rustfmt::skip]
const CABAC_I: [[i8; 2]; 460] = [
    [20, -15], [2, 54], [3, 74], [20, -15], [2, 54], [3, 74], [-28, 127], [-23, 104], // 0
    [-6, 53], [-1, 54], [7, 51], [0, 0], [0, 0], [0, 0], [0, 0], [0, 0], // 8
    [0, 0], [0, 0], [0, 0], [0, 0], [0, 0], [0, 0], [0, 0], [0, 0], // 16
    [0, 0], [0, 0], [0, 0], [0, 0], [0, 0], [0, 0], [0, 0], [0, 0], // 24
    [0, 0], [0, 0], [0, 0], [0, 0], [0, 0], [0, 0], [0, 0], [0, 0], // 32
    [0, 0], [0, 0], [0, 0], [0, 0], [0, 0], [0, 0], [0, 0], [0, 0], // 40
    [0, 0], [0, 0], [0, 0], [0, 0], [0, 0], [0, 0], [0, 0], [0, 0], // 48
    [0, 0], [0, 0], [0, 0], [0, 0], [0, 41], [0, 63], [0, 63], [0, 63], // 56
    [-9, 83], [4, 86], [0, 97], [-7, 72], [13, 41], [3, 62], [0, 11], [1, 55], // 64
    [0, 69], [-17, 127], [-13, 102], [0, 82], [-7, 74], [-21, 107], [-27, 127], [-31, 127], // 72
    [-24, 127], [-18, 95], [-27, 127], [-21, 114], [-30, 127], [-17, 123], [-12, 115], [-16, 122], // 80
    [-11, 115], [-12, 63], [-2, 68], [-15, 84], [-13, 104], [-3, 70], [-8, 93], [-10, 90], // 88
    [-30, 127], [-1, 74], [-6, 97], [-7, 91], [-20, 127], [-4, 56], [-5, 82], [-7, 76], // 96
    [-22, 125], [-7, 93], [-11, 87], [-3, 77], [-5, 71], [-4, 63], [-4, 68], [-12, 84], // 104
    [-7, 62], [-7, 65], [8, 61], [5, 56], [-2, 66], [1, 64], [0, 61], [-2, 78], // 112
    [1, 50], [7, 52], [10, 35], [0, 44], [11, 38], [1, 45], [0, 46], [5, 44], // 120
    [31, 17], [1, 51], [7, 50], [28, 19], [16, 33], [14, 62], [-13, 108], [-15, 100], // 128
    [-13, 101], [-13, 91], [-12, 94], [-10, 88], [-16, 84], [-10, 86], [-7, 83], [-13, 87], // 136
    [-19, 94], [1, 70], [0, 72], [-5, 74], [18, 59], [-8, 102], [-15, 100], [0, 95], // 144
    [-4, 75], [2, 72], [-11, 75], [-3, 71], [15, 46], [-13, 69], [0, 62], [0, 65], // 152
    [21, 37], [-15, 72], [9, 57], [16, 54], [0, 62], [12, 72], [24, 0], [15, 9], // 160
    [8, 25], [13, 18], [15, 9], [13, 19], [10, 37], [12, 18], [6, 29], [20, 33], // 168
    [15, 30], [4, 45], [1, 58], [0, 62], [7, 61], [12, 38], [11, 45], [15, 39], // 176
    [11, 42], [13, 44], [16, 45], [12, 41], [10, 49], [30, 34], [18, 42], [10, 55], // 184
    [17, 51], [17, 46], [0, 89], [26, -19], [22, -17], [26, -17], [30, -25], [28, -20], // 192
    [33, -23], [37, -27], [33, -23], [40, -28], [38, -17], [33, -11], [40, -15], [41, -6], // 200
    [38, 1], [41, 17], [30, -6], [27, 3], [26, 22], [37, -16], [35, -4], [38, -8], // 208
    [38, -3], [37, 3], [38, 5], [42, 0], [35, 16], [39, 22], [14, 48], [27, 37], // 216
    [21, 60], [12, 68], [2, 97], [-3, 71], [-6, 42], [-5, 50], [-3, 54], [-2, 62], // 224
    [0, 58], [1, 63], [-2, 72], [-1, 74], [-9, 91], [-5, 67], [-5, 27], [-3, 39], // 232
    [-2, 44], [0, 46], [-16, 64], [-8, 68], [-10, 78], [-6, 77], [-10, 86], [-12, 92], // 240
    [-15, 55], [-10, 60], [-6, 62], [-4, 65], [-12, 73], [-8, 76], [-7, 80], [-9, 88], // 248
    [-17, 110], [-11, 97], [-20, 84], [-11, 79], [-6, 73], [-4, 74], [-13, 86], [-13, 96], // 256
    [-11, 97], [-19, 117], [-8, 78], [-5, 33], [-4, 48], [-2, 53], [-3, 62], [-13, 71], // 264
    [-10, 79], [-12, 86], [-13, 90], [-14, 97], [0, 0], [-6, 93], [-6, 84], [-8, 79], // 272
    [0, 66], [-1, 71], [0, 62], [-2, 60], [-2, 59], [-5, 75], [-3, 62], [-4, 58], // 280
    [-9, 66], [-1, 79], [0, 71], [3, 68], [10, 44], [-7, 62], [15, 36], [14, 40], // 288
    [16, 27], [12, 29], [1, 44], [20, 36], [18, 32], [5, 42], [1, 48], [10, 62], // 296
    [17, 46], [9, 64], [-12, 104], [-11, 97], [-16, 96], [-7, 88], [-8, 85], [-7, 85], // 304
    [-9, 85], [-13, 88], [4, 66], [-3, 77], [-3, 76], [-6, 76], [10, 58], [-1, 76], // 312
    [-1, 83], [-7, 99], [-14, 95], [2, 95], [0, 76], [-5, 74], [0, 70], [-11, 75], // 320
    [1, 68], [0, 65], [-14, 73], [3, 62], [4, 62], [-1, 68], [-13, 75], [11, 55], // 328
    [5, 64], [12, 70], [15, 6], [6, 19], [7, 16], [12, 14], [18, 13], [13, 11], // 336
    [13, 15], [15, 16], [12, 23], [13, 23], [15, 20], [14, 26], [14, 44], [17, 40], // 344
    [17, 47], [24, 17], [21, 21], [25, 22], [31, 27], [22, 29], [19, 35], [14, 50], // 352
    [10, 57], [7, 63], [-2, 77], [-4, 82], [-3, 94], [9, 69], [-12, 109], [36, -35], // 360
    [36, -34], [32, -26], [37, -30], [44, -32], [34, -18], [34, -15], [40, -15], [33, -7], // 368
    [35, -5], [33, 0], [38, 2], [33, 13], [23, 35], [13, 58], [29, -3], [26, 0], // 376
    [22, 30], [31, -7], [35, -15], [34, -3], [34, 3], [36, -1], [34, 5], [32, 11], // 384
    [35, 5], [34, 12], [39, 11], [30, 29], [34, 26], [29, 39], [19, 66], [31, 21], // 392
    [31, 31], [25, 50], [-17, 120], [-20, 112], [-18, 114], [-11, 85], [-15, 92], [-14, 89], // 400
    [-26, 71], [-15, 81], [-14, 80], [0, 68], [-14, 70], [-24, 56], [-23, 68], [-24, 50], // 408
    [-11, 74], [23, -13], [26, -13], [40, -15], [49, -14], [44, 3], [45, 6], [44, 34], // 416
    [33, 54], [19, 82], [-3, 75], [-1, 23], [1, 34], [1, 43], [0, 54], [-2, 55], // 424
    [0, 61], [1, 64], [0, 68], [-9, 92], [-14, 106], [-13, 97], [-15, 90], [-12, 90], // 432
    [-18, 88], [-10, 73], [-9, 79], [-14, 86], [-10, 73], [-10, 70], [-10, 69], [-5, 66], // 440
    [-9, 64], [-5, 58], [2, 59], [21, -10], [24, -11], [28, -8], [28, -1], [29, 3], // 448
    [29, 9], [35, 20], [29, 36], [14, 67], // 456
];

/// CABAC context init `[m, n]` of P slices with cabac_init_idc 0, ctxIdx 0..460 (H.264
/// tables 9-12 to 9-24); ctxIdx 276 has none.
#[rustfmt::skip]
const CABAC_P: [[i8; 2]; 460] = [
    [20, -15], [2, 54], [3, 74], [20, -15], [2, 54], [3, 74], [-28, 127], [-23, 104], // 0
    [-6, 53], [-1, 54], [7, 51], [23, 33], [23, 2], [21, 0], [1, 9], [0, 49], // 8
    [-37, 118], [5, 57], [-13, 78], [-11, 65], [1, 62], [12, 49], [-4, 73], [17, 50], // 16
    [18, 64], [9, 43], [29, 0], [26, 67], [16, 90], [9, 104], [-46, 127], [-20, 104], // 24
    [1, 67], [-13, 78], [-11, 65], [1, 62], [-6, 86], [-17, 95], [-6, 61], [9, 45], // 32
    [-3, 69], [-6, 81], [-11, 96], [6, 55], [7, 67], [-5, 86], [2, 88], [0, 58], // 40
    [-3, 76], [-10, 94], [5, 54], [4, 69], [-3, 81], [0, 88], [-7, 67], [-5, 74], // 48
    [-4, 74], [-5, 80], [-7, 72], [1, 58], [0, 41], [0, 63], [0, 63], [0, 63], // 56
    [-9, 83], [4, 86], [0, 97], [-7, 72], [13, 41], [3, 62], [0, 45], [-4, 78], // 64
    [-3, 96], [-27, 126], [-28, 98], [-25, 101], [-23, 67], [-28, 82], [-20, 94], [-16, 83], // 72
    [-22, 110], [-21, 91], [-18, 102], [-13, 93], [-29, 127], [-7, 92], [-5, 89], [-7, 96], // 80
    [-13, 108], [-3, 46], [-1, 65], [-1, 57], [-9, 93], [-3, 74], [-9, 92], [-8, 87], // 88
    [-23, 126], [5, 54], [6, 60], [6, 59], [6, 69], [-1, 48], [0, 68], [-4, 69], // 96
    [-8, 88], [-2, 85], [-6, 78], [-1, 75], [-7, 77], [2, 54], [5, 50], [-3, 68], // 104
    [1, 50], [6, 42], [-4, 81], [1, 63], [-4, 70], [0, 67], [2, 57], [-2, 76], // 112
    [11, 35], [4, 64], [1, 61], [11, 35], [18, 25], [12, 24], [13, 29], [13, 36], // 120
    [-10, 93], [-7, 73], [-2, 73], [13, 46], [9, 49], [-7, 100], [9, 53], [2, 53], // 128
    [5, 53], [-2, 61], [0, 56], [0, 56], [-13, 63], [-5, 60], [-1, 62], [4, 57], // 136
    [-6, 69], [4, 57], [14, 39], [4, 51], [13, 68], [3, 64], [1, 61], [9, 63], // 144
    [7, 50], [16, 39], [5, 44], [4, 52], [11, 48], [-5, 60], [-1, 59], [0, 59], // 152
    [22, 33], [5, 44], [14, 43], [-1, 78], [0, 60], [9, 69], [11, 28], [2, 40], // 160
    [3, 44], [0, 49], [0, 46], [2, 44], [2, 51], [0, 47], [4, 39], [2, 62], // 168
    [6, 46], [0, 54], [3, 54], [2, 58], [4, 63], [6, 51], [6, 57], [7, 53], // 176
    [6, 52], [6, 55], [11, 45], [14, 36], [8, 53], [-1, 82], [7, 55], [-3, 78], // 184
    [15, 46], [22, 31], [-1, 84], [25, 7], [30, -7], [28, 3], [28, 4], [32, 0], // 192
    [34, -1], [30, 6], [30, 6], [32, 9], [31, 19], [26, 27], [26, 30], [37, 20], // 200
    [28, 34], [17, 70], [1, 67], [5, 59], [9, 67], [16, 30], [18, 32], [18, 35], // 208
    [22, 29], [24, 31], [23, 38], [18, 43], [20, 41], [11, 63], [9, 59], [9, 64], // 216
    [-1, 94], [-2, 89], [-9, 108], [-6, 76], [-2, 44], [0, 45], [0, 52], [-3, 64], // 224
    [-2, 59], [-4, 70], [-4, 75], [-8, 82], [-17, 102], [-9, 77], [3, 24], [0, 42], // 232
    [0, 48], [0, 55], [-6, 59], [-7, 71], [-12, 83], [-11, 87], [-30, 119], [1, 58], // 240
    [-3, 29], [-1, 36], [1, 38], [2, 43], [-6, 55], [0, 58], [0, 64], [-3, 74], // 248
    [-10, 90], [0, 70], [-4, 29], [5, 31], [7, 42], [1, 59], [-2, 58], [-3, 72], // 256
    [-3, 81], [-11, 97], [0, 58], [8, 5], [10, 14], [14, 18], [13, 27], [2, 40], // 264
    [0, 58], [-3, 70], [-6, 79], [-8, 85], [0, 0], [-13, 106], [-16, 106], [-10, 87], // 272
    [-21, 114], [-18, 110], [-14, 98], [-22, 110], [-21, 106], [-18, 103], [-21, 107], [-23, 108], // 280
    [-26, 112], [-10, 96], [-12, 95], [-5, 91], [-9, 93], [-22, 94], [-5, 86], [9, 67], // 288
    [-4, 80], [-10, 85], [-1, 70], [7, 60], [9, 58], [5, 61], [12, 50], [15, 50], // 296
    [18, 49], [17, 54], [10, 41], [7, 46], [-1, 51], [7, 49], [8, 52], [9, 41], // 304
    [6, 47], [2, 55], [13, 41], [10, 44], [6, 50], [5, 53], [13, 49], [4, 63], // 312
    [6, 64], [-2, 69], [-2, 59], [6, 70], [10, 44], [9, 31], [12, 43], [3, 53], // 320
    [14, 34], [10, 38], [-3, 52], [13, 40], [17, 32], [7, 44], [7, 38], [13, 50], // 328
    [10, 57], [26, 43], [14, 11], [11, 14], [9, 11], [18, 11], [21, 9], [23, -2], // 336
    [32, -15], [32, -15], [34, -21], [39, -23], [42, -33], [41, -31], [46, -28], [38, -12], // 344
    [21, 29], [45, -24], [53, -45], [48, -26], [65, -43], [43, -19], [39, -10], [30, 9], // 352
    [18, 26], [20, 27], [0, 57], [-14, 82], [-5, 75], [-19, 97], [-35, 125], [27, 0], // 360
    [28, 0], [31, -4], [27, 6], [34, 8], [30, 10], [24, 22], [33, 19], [22, 32], // 368
    [26, 31], [21, 41], [26, 44], [23, 47], [16, 65], [14, 71], [8, 60], [6, 63], // 376
    [17, 65], [21, 24], [23, 20], [26, 23], [27, 32], [28, 23], [28, 24], [23, 40], // 384
    [24, 32], [28, 29], [23, 42], [19, 57], [22, 53], [22, 61], [11, 86], [12, 40], // 392
    [11, 51], [14, 59], [-4, 79], [-7, 71], [-5, 69], [-9, 70], [-8, 66], [-10, 68], // 400
    [-19, 73], [-12, 69], [-16, 70], [-15, 67], [-20, 62], [-19, 70], [-16, 66], [-22, 65], // 408
    [-20, 63], [9, -2], [26, -9], [33, -9], [39, -7], [41, -2], [45, 3], [49, 9], // 416
    [45, 27], [36, 59], [-6, 66], [-7, 35], [-7, 42], [-8, 45], [-5, 48], [-12, 56], // 424
    [-6, 60], [-5, 62], [-8, 66], [-8, 76], [-5, 85], [-6, 81], [-10, 77], [-7, 81], // 432
    [-17, 80], [-18, 73], [-4, 74], [-10, 83], [-9, 71], [-9, 67], [-1, 61], [-8, 66], // 440
    [-14, 66], [0, 59], [2, 59], [21, -13], [33, -14], [39, -7], [46, -2], [51, 2], // 448
    [60, 6], [61, 17], [55, 34], [42, 62], // 456
];

/// The status bits that end a frame with an error.
const ERROR_IRQS: u32 = (1 << 3) | (1 << 4) | (1 << 5) | (1 << 6) | (1 << 9);

/// Stops the encoder if the frame's future is dropped. It waits for the end of the frame, a
/// frame's time but bounded: stopping the encoder in the middle of one can hang the bus.
struct StopOnDrop<T: Instance>(PhantomData<T>);

impl<T: Instance> Drop for StopOnDrop<T> {
    fn drop(&mut self) {
        let regs = T::regs();
        const DONE: u32 = (1 << 2) | ERROR_IRQS;
        // Some 10 million register reads: far more than a frame takes.
        for _ in 0..10_000_000 {
            // The interrupt handler takes the bits, unless it can't run.
            if (STATUS.load(Ordering::Acquire) | regs.swreg1().read().0) & DONE != 0 {
                regs.swreg1().write_value(pac::venc::regs::Swreg1(EVENTS));
                STATUS.store(0, Ordering::Relaxed);
                break;
            }
        }
        regs.swreg14().write(|_| {});
    }
}

/// The smallest level that allows frames of `mb_w` x `mb_h` macroblocks at `fps`.
fn level(mb_w: u32, mb_h: u32, fps: u32) -> Option<u8> {
    let mbs = mb_w * mb_h;
    let side = mb_w.max(mb_h);
    // (level_idc, MaxMBPS, MaxFS), H.264 table A-1.
    const LEVELS: [(u8, u32, u32); 15] = [
        (10, 1485, 99),
        (11, 3000, 396),
        (12, 6000, 396),
        (13, 11880, 396),
        (20, 11880, 396),
        (21, 19800, 792),
        (22, 20250, 1620),
        (30, 40500, 1620),
        (31, 108000, 3600),
        (32, 216000, 5120),
        (40, 245760, 8192),
        (41, 245760, 8192),
        (42, 522240, 8704),
        (50, 589824, 22080),
        (51, 983040, 36864),
    ];
    LEVELS
        .iter()
        // Neither side may be more than sqrt(8 MaxFS) macroblocks (A.3.1).
        .find(|&&(_, mbps, fs)| mbs <= fs && side * side <= 8 * fs && mbs.saturating_mul(fps) <= mbps)
        .map(|&(l, _, _)| l)
}

/// The registers that both modes set once.
fn common_registers(regs: Regs) {
    regs.swreg2().write(|w| {
        // Bursts of 16, byte order of the input and output as in memory.
        w.set_burst_length(16);
        w.set_input_swap8(true);
        w.set_input_swap16(true);
        w.set_input_swap32(true);
        w.set_output_swap8(true);
        w.set_output_swap16(true);
        w.set_output_swap32(true);
    });
    regs.swreg3().write(|w| {
        w.set_axi_dual_ch(true);
        w.set_mv_output_swap8(true);
        w.set_mv_output_swap16(true);
        w.set_mv_output_swap32(true);
        w.set_scale_output_swap8(true);
        w.set_scale_output_swap16(true);
        w.set_scale_output_swap32(true);
    });
    // BT.601 RGB to YUV, unused for YUV input.
    regs.swreg53().write(|w| {
        w.set_rgb_coeff_a(19589);
        w.set_rgb_coeff_b(38443);
    });
    regs.swreg54().write(|w| {
        w.set_rgb_coeff_c(7504);
        w.set_rgb_coeff_e(37008);
    });
    regs.swreg55().write(|w| w.set_rgb_coeff_f(46740));
}

/// The H.264 registers that stay the same for every frame.
fn init_registers(regs: Regs) {
    common_registers(regs);
    regs.swreg422().write(|w| {
        w.set_axi_read_id_in_c0(1);
        w.set_axi_read_id_in_c1(2);
        w.set_axi_read_id_in_c2(3);
        w.set_axi_read_id_enable(true);
    });
    regs.swreg294().write(|w| w.set_boost_qp(52));
    regs.swreg295().write(|w| {
        w.set_var_limit(8);
        w.set_var_inter_favor(1);
        w.set_var_multiplier(24);
        w.set_var_add(1);
        w.set_pskip_mode(true);
    });
    regs.swreg411().write(|w| w.set_mb_qp_delta_gain(0x199));
    // Motion vector cost tables: of the vector difference, for full and quarter pixel steps.
    for (i, &v) in DMV_PENALTY.iter().enumerate() {
        regs.dmv_penalty(i).write_value(v);
    }
    for (i, &v) in DMV_QPEL_PENALTY.iter().enumerate() {
        regs.dmv_qpel_penalty(i).write_value(v);
    }
}

/// DMV_PENALTY: cost of a motion vector difference of 4i..4i+3 full pixels, `(4 sqrt(24 n) + 1) / 2`.
const DMV_PENALTY: [u32; 32] = [
    0x000A0E11, 0x1416181A, 0x1C1D1F20, 0x22232526, 0x27282A2B, 0x2C2D2E2F, 0x30313233, 0x34353637, 0x3738393A,
    0x3B3C3C3D, 0x3E3F3F40, 0x41424243, 0x44454546, 0x47474849, 0x494A4B4B, 0x4C4D4D4E, 0x4E4F5050, 0x51515253,
    0x53545455, 0x55565757, 0x58585959, 0x5A5A5B5B, 0x5C5C5D5D, 0x5E5E5F5F, 0x60606161, 0x62626363, 0x64646565,
    0x66666767, 0x68686969, 0x6A6A6A6B, 0x6B6C6C6D, 0x6D6E6E6E,
];

/// DMV_QPEL_PENALTY: cost of a quarter pixel motion vector difference: the bits of its signed
/// Exp-Golomb code.
const DMV_QPEL_PENALTY: [u32; 32] = [
    0x01030505, 0x07070707, 0x09090909, 0x09090909, 0x0B0B0B0B, 0x0B0B0B0B, 0x0B0B0B0B, 0x0B0B0B0B, 0x0D0D0D0D,
    0x0D0D0D0D, 0x0D0D0D0D, 0x0D0D0D0D, 0x0D0D0D0D, 0x0D0D0D0D, 0x0D0D0D0D, 0x0D0D0D0D, 0x0F0F0F0F, 0x0F0F0F0F,
    0x0F0F0F0F, 0x0F0F0F0F, 0x0F0F0F0F, 0x0F0F0F0F, 0x0F0F0F0F, 0x0F0F0F0F, 0x0F0F0F0F, 0x0F0F0F0F, 0x0F0F0F0F,
    0x0F0F0F0F, 0x0F0F0F0F, 0x0F0F0F0F, 0x0F0F0F0F, 0x0F0F0F0F,
];

/// Offset that moves `qp` into 15..=36 for the encoder's MB rate control tables.
fn slice_qp_offset(qp: u8) -> i8 {
    let qp = qp as i8;
    if qp > 36 {
        36 - qp
    } else if qp < 15 {
        15 - qp
    } else {
        0
    }
}

/// The mode decision costs for a QP.
struct Penalties {
    intra16_favor: u16,
    prev_mode_favor: u8,
    inter_favor: u16,
    skip_penalty: u8,
    dmv_qp: u16,
    dmv_4p: u16,
    dmv_1p: u16,
    long_term: u8,
}

impl Penalties {
    fn new(qp: u8) -> Self {
        let q = qp as usize;
        let dmv_qp = DMV_QP[q];
        Self {
            intra16_favor: INTRA16_FAVOR[q],
            prev_mode_favor: PREV_MODE_FAVOR[q],
            inter_favor: INTER_FAVOR[q],
            skip_penalty: SKIP_PENALTY[q],
            dmv_qp,
            dmv_4p: DMV_4P[q] as u16,
            dmv_1p: DMV_1P[q] as u16,
            long_term: (dmv_qp / 2).min(255) as u8,
        }
    }
}

/// Per QP 0..=51: bias for 16x16 intra prediction.
const INTRA16_FAVOR: [u16; 52] = [
    24, 24, 24, 26, 27, 30, 32, 35, 39, 43, 48, 53, 58, 64, 71, 78, 85, 93, 102, 111, 121, 131, 142, 154, 167, 180,
    195, 211, 229, 248, 271, 296, 326, 361, 404, 457, 523, 607, 714, 852, 1034, 1272, 1588, 2008, 2568, 3318, 4323,
    5672, 7486, 9928, 13216, 17648,
];
/// Per QP: bias for the most probable 4x4 intra mode.
const PREV_MODE_FAVOR: [u8; 52] = [
    7, 7, 8, 8, 9, 9, 10, 10, 11, 12, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 24, 25, 27, 29, 30, 32, 34, 36, 38,
    41, 43, 46, 49, 51, 55, 58, 61, 65, 69, 73, 78, 82, 87, 93, 98, 104, 110, 117, 124, 132, 140,
];
/// Per QP: bias for inter prediction.
const INTER_FAVOR: [u16; 52] = [
    4, 4, 5, 6, 6, 7, 8, 9, 10, 12, 13, 15, 17, 19, 21, 24, 26, 30, 34, 38, 42, 48, 53, 60, 68, 76, 85, 96, 107, 121,
    136, 152, 171, 192, 215, 242, 272, 305, 342, 384, 431, 484, 544, 610, 685, 769, 863, 969, 1088, 1221, 1370, 1538,
];
/// Per QP: cost of a skipped macroblock.
const SKIP_PENALTY: [u8; 52] = [
    255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 240, 224, 208, 192, 176, 160, 144, 128, 112, 96, 80, 64, 60,
    56, 52, 48, 44, 40, 36, 32, 28, 24, 20, 18, 16, 16, 15, 15, 14, 14, 13, 13, 12, 12, 11, 11, 10, 10, 9, 9, 8,
];
/// Per QP: cost of a motion vector difference.
const DMV_QP: [u16; 52] = [
    2, 2, 3, 3, 3, 4, 4, 4, 5, 6, 6, 7, 8, 9, 10, 11, 13, 14, 16, 18, 20, 23, 26, 29, 32, 36, 40, 45, 51, 57, 64, 72,
    81, 91, 102, 114, 128, 144, 161, 181, 203, 228, 256, 287, 323, 362, 406, 456, 512, 575, 645, 724,
];
/// Per QP: cost of a 4-pixel motion vector step.
const DMV_4P: [u8; 52] = [
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2,
    2, 2, 2, 3, 3, 3, 4, 4, 5, 6, 6, 7, 8, 9,
];
/// Per QP: cost of a 1-pixel motion vector step.
const DMV_1P: [u8; 52] = [
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 4, 4, 5, 5, 6, 6, 7, 8, 9, 10, 11, 13,
    14, 16, 18, 20, 23, 26, 29, 32, 36, 41, 46, 51, 58, 65, 72,
];

/// RBSP bits, MSB first.
struct Bits {
    buf: [u8; 64],
    bits: usize,
}

impl Bits {
    fn new() -> Self {
        Self { buf: [0; 64], bits: 0 }
    }

    fn put(&mut self, val: u32, n: usize) {
        for i in (0..n).rev() {
            if val >> i & 1 != 0 {
                self.buf[self.bits / 8] |= 0x80 >> (self.bits % 8);
            }
            self.bits += 1;
        }
    }

    /// Unsigned Exp-Golomb.
    fn ue(&mut self, val: u32) {
        let v = val + 1;
        let n = 32 - v.leading_zeros() as usize;
        self.put(0, n - 1);
        self.put(v, n);
    }

    /// Signed Exp-Golomb.
    fn se(&mut self, val: i32) {
        self.ue(if val > 0 {
            2 * val as u32 - 1
        } else {
            2 * val.unsigned_abs()
        });
    }

    /// rbsp_trailing_bits.
    fn trailing(&mut self) {
        self.put(1, 1);
        self.bits = self.bits.next_multiple_of(8);
    }

    fn bytes(&self) -> &[u8] {
        &self.buf[..self.bits / 8]
    }
}

/// Writes NAL units into a byte buffer.
struct Writer<'a> {
    dst: &'a mut [u8],
    at: usize,
}

impl Writer<'_> {
    fn byte(&mut self, b: u8) -> Result<(), Error> {
        *self.dst.get_mut(self.at).ok_or(Error::InvalidOutput)? = b;
        self.at += 1;
        Ok(())
    }

    /// A NAL unit: start code, `header` and the RBSP with emulation prevention bytes.
    fn nal(&mut self, header: u8, rbsp: &[u8]) -> Result<(), Error> {
        for b in [0, 0, 0, 1, header] {
            self.byte(b)?;
        }
        let mut zeros = 0;
        for &b in rbsp {
            if zeros == 2 && b <= 3 {
                self.byte(3)?;
                zeros = 0;
            }
            self.byte(b)?;
            zeros = if b == 0 { zeros + 1 } else { 0 };
        }
        Ok(())
    }
}

trait SealedInstance {
    fn regs() -> Regs;
}

/// VENC instance trait.
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + crate::rcc::RccPeripheral + 'static + Send {
    /// Interrupt for this VENC instance.
    type Interrupt: interrupt::typelevel::Interrupt;
}

foreach_interrupt!(
    ($inst:ident, venc, VENC, GLOBAL, $irq:ident) => {
        impl Instance for peripherals::$inst {
            type Interrupt = crate::interrupt::typelevel::$irq;
        }

        impl SealedInstance for peripherals::$inst {
            fn regs() -> Regs {
                crate::pac::$inst
            }
        }
    };
);
