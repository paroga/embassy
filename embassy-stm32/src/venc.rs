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

#[cfg(test)]
mod tests {
    use core::future::Future;
    use core::pin::{Pin, pin};
    use core::task::{Context, Waker};
    use std::sync::{Mutex, MutexGuard, PoisonError};
    use std::vec::Vec;

    use super::*;

    /// A VENC whose registers are plain RAM, others for each test. Nothing happens in them by
    /// itself: the tests write what the encoder would, and [`irq`] instead of its interrupt.
    #[derive(Copy, Clone)]
    struct Fake;

    std::thread_local! {
        static REGS: *mut u32 = std::vec![0u32; 1024].leak().as_mut_ptr();
    }

    impl PeripheralType for Fake {}
    impl SealedInstance for Fake {
        fn regs() -> Regs {
            unsafe { Regs::from_ptr(REGS.with(|r| *r) as *mut ()) }
        }
    }
    impl Instance for Fake {
        type Interrupt = <peripherals::VENC as Instance>::Interrupt;
    }
    impl rcc::SealedRccPeripheral for Fake {
        fn frequency() -> crate::time::Hertz {
            unreachable!()
        }
        fn bus_frequency() -> crate::time::Hertz {
            unreachable!()
        }
        const RCC_INFO: rcc::RccInfo = <peripherals::VENC as rcc::SealedRccPeripheral>::RCC_INFO;
    }
    impl rcc::RccPeripheral for Fake {}

    const FRAME_READY: u32 = 1 << 2;
    const BUS_ERROR: u32 = 1 << 3;
    const BUFFER_FULL: u32 = 1 << 5;
    const TIMEOUT: u32 = 1 << 6;
    const SLICE_READY: u32 = 1 << 8;
    const LOW_LATENCY: u32 = 1 << 10;

    /// An encoder in `mode`, without the reset and clocks. Not dropped, which would turn them off.
    fn venc<M: Mode>(mode: M) -> ManuallyDrop<Venc<'static, Fake, M>> {
        let peri = unsafe { Peri::new_unchecked(Fake) };
        ManuallyDrop::new(Venc { peri, mode })
    }

    /// For the tests that encode: they share the status of the interrupt handler.
    fn encoder() -> MutexGuard<'static, ()> {
        static LOCK: Mutex<()> = Mutex::new(());
        let guard = LOCK.lock().unwrap_or_else(PoisonError::into_inner);
        STATUS.store(0, Ordering::Relaxed);
        guard
    }

    fn irq(status: u32) {
        STATUS.fetch_or(status | 1, Ordering::Release);
    }

    fn poll<F: Future>(f: Pin<&mut F>) -> Poll<F::Output> {
        f.poll(&mut Context::from_waker(Waker::noop()))
    }

    /// The output of a future that has nothing to wait for.
    fn now<F: Future>(f: F) -> F::Output {
        match poll(pin!(f)) {
            Poll::Ready(r) => r,
            Poll::Pending => panic!("it waits"),
        }
    }

    /// `len` bytes at a multiple of 32.
    fn buffer(len: usize) -> &'static mut [u8] {
        #[repr(align(32))]
        #[derive(Clone)]
        struct Line(#[allow(dead_code)] [u8; 32]);
        let lines = std::vec![Line([0xA5; 32]); len.div_ceil(32)].leak();
        unsafe { core::slice::from_raw_parts_mut(lines.as_mut_ptr().cast(), len) }
    }

    fn addr(buf: &[u8]) -> u32 {
        buf.as_ptr() as u32
    }

    /// 9 x 6 macroblocks.
    const SMALL: H264Config = H264Config {
        width: 144,
        height: 96,
        fps_num: 30,
        fps_den: 1,
        qp: 26,
        intra_qp_delta: -3,
        entropy: Entropy::Cavlc,
    };

    fn mode(cfg: H264Config) -> H264Mode<'static> {
        let len = H264Mode::buffer_len(cfg.width, cfg.height, cfg.entropy);
        H264Mode::new(cfg, buffer(len), false).unwrap()
    }

    fn nv12() -> Picture<'static> {
        Picture::Nv12 {
            y: buffer(144 * 96),
            uv: buffer(144 * 48),
        }
    }

    /// Encode a frame which the encoder ends with `status`, after `bytes` of output from the
    /// word it started in.
    fn encode(
        venc: &mut Venc<'static, Fake, H264Mode<'static>>,
        kind: FrameType,
        dst: &mut [u8],
        bytes: u32,
        status: u32,
    ) -> Result<usize, Error> {
        let mut f = pin!(venc.encode(nv12(), kind, dst));
        assert!(poll(f.as_mut()).is_pending());
        let regs = Fake::regs();
        assert!(regs.swreg14().read().enable());
        regs.strm_buf_limit().write_value(bytes * 8);
        irq(status);
        match poll(f) {
            Poll::Ready(r) => r,
            Poll::Pending => panic!("the frame goes on"),
        }
    }

    /// The NAL units of a byte stream: header byte and RBSP, without emulation prevention.
    fn nals(stream: &[u8]) -> Vec<(u8, Vec<u8>)> {
        let mut out: Vec<(u8, Vec<u8>)> = Vec::new();
        let mut i = 0;
        while i < stream.len() {
            if stream[i..].starts_with(&[0, 0, 0, 1]) {
                out.push((stream[i + 4], Vec::new()));
                i += 5;
            } else if stream[..i].ends_with(&[0, 0]) && stream[i] == 3 {
                i += 1;
            } else {
                out.last_mut().unwrap().1.push(stream[i]);
                i += 1;
            }
        }
        out
    }

    struct Reader<'a>(&'a [u8], usize);

    impl Reader<'_> {
        fn u(&mut self, n: usize) -> u32 {
            (0..n).fold(0, |v, _| {
                let bit = self.0[self.1 / 8] >> (7 - self.1 % 8) & 1;
                self.1 += 1;
                v << 1 | bit as u32
            })
        }

        fn ue(&mut self) -> u32 {
            let mut zeros = 0;
            while self.u(1) == 0 {
                zeros += 1;
            }
            (1 << zeros | self.u(zeros)) - 1
        }

        fn se(&mut self) -> i32 {
            let v = self.ue() as i32;
            if v % 2 == 0 { -(v / 2) } else { v / 2 + 1 }
        }

        /// Whether only the trailing bits are left.
        fn ends(&mut self) -> bool {
            let stop = self.u(1) == 1;
            let zeros = self.0.len() * 8 - self.1;
            stop && zeros < 8 && self.u(zeros) == 0
        }
    }

    #[derive(PartialEq, Debug)]
    struct Sps {
        profile: u32,
        constraints: u32,
        level: u32,
        width: u32,
        height: u32,
        tick: u32,
        time_scale: u32,
    }

    /// Read an SPS as a decoder does (H.264 7.3.2.1.1 and E.1.1).
    fn read_sps(rbsp: &[u8]) -> Sps {
        let r = &mut Reader(rbsp, 0);
        let (profile, constraints, level) = (r.u(8), r.u(8), r.u(8));
        assert_eq!(r.ue(), 0);
        if profile == 100 {
            // 4:2:0 with 8 bits, no bypass and scaling matrices.
            assert_eq!([r.ue(), r.ue(), r.ue(), r.u(1), r.u(1)], [1, 0, 0, 0, 0]);
        }
        assert_eq!(r.ue() + 4, 16); // bits of frame_num
        assert_eq!(r.ue(), 2); // pic_order_cnt_type
        assert_eq!([r.ue(), r.u(1)], [1, 0]); // one reference frame, no gaps
        let (mb_w, mb_h) = (r.ue() + 1, r.ue() + 1);
        assert_eq!([r.u(1), r.u(1)], [1, 1]); // frames only, direct_8x8_inference
        let crop = match r.u(1) {
            0 => [0; 4],
            _ => [r.ue(), r.ue(), r.ue(), r.ue()],
        };
        assert_eq!([crop[0], crop[2]], [0, 0]); // left and top
        assert_eq!([r.u(1), r.u(4), r.u(1)], [1, 0, 1]); // VUI, of which the timing
        let (tick, time_scale) = (r.u(32), r.u(32));
        assert_eq!([r.u(1), r.u(3), r.u(1), r.u(1)], [1, 0, 1, 1]);
        assert_eq!([r.ue(), r.ue(), r.ue(), r.ue(), r.ue(), r.ue()], [0, 0, 9, 7, 0, 1]);
        assert!(r.ends());
        Sps {
            profile,
            constraints,
            level,
            width: mb_w * 16 - 2 * crop[1],
            height: mb_h * 16 - 2 * crop[3],
            tick,
            time_scale,
        }
    }

    #[derive(PartialEq, Debug)]
    struct Pps {
        cabac: u32,
        qp: i32,
        chroma_qp_offset: i32,
        constrained_intra: u32,
        transform_8x8: Option<u32>,
    }

    /// Read a PPS (H.264 7.3.2.2), whose optional part follows with `high`.
    fn read_pps(rbsp: &[u8], high: bool) -> Pps {
        let r = &mut Reader(rbsp, 0);
        assert_eq!([r.ue(), r.ue()], [0, 0]);
        let cabac = r.u(1);
        assert_eq!([r.u(1), r.ue(), r.ue(), r.ue(), r.u(1), r.u(2)], [0; 6]);
        let qp = 26 + r.se();
        assert_eq!(r.se(), 0);
        let chroma_qp_offset = r.se();
        assert_eq!(r.u(1), 1); // the slices carry the deblocking parameters
        let constrained_intra = r.u(1);
        assert_eq!(r.u(1), 0);
        let transform_8x8 = high.then(|| {
            let on = r.u(1);
            assert_eq!(r.u(1), 0);
            assert_eq!(r.se(), chroma_qp_offset);
            on
        });
        assert!(r.ends());
        Pps {
            cabac,
            qp,
            chroma_qp_offset,
            constrained_intra,
            transform_8x8,
        }
    }

    #[test]
    fn exp_golomb_codes() {
        // H.264 tables 9-2 and 9-3.
        for (ue, se, code, len) in [
            (0, 0, 0b1, 1),
            (1, 1, 0b010, 3),
            (2, -1, 0b011, 3),
            (3, 2, 0b00100, 5),
            (4, -2, 0b00101, 5),
            (7, 4, 0b0001000, 7),
        ] {
            let (mut a, mut b, mut c) = (Bits::new(), Bits::new(), Bits::new());
            a.ue(ue);
            b.se(se);
            c.put(code, len);
            assert_eq!((a.buf, a.bits), (c.buf, len));
            assert_eq!((b.buf, b.bits), (c.buf, len));
        }
        let mut b = Bits::new();
        b.put(0b101, 3);
        b.trailing();
        assert_eq!(b.bytes(), [0b1011_0000]);
        // On a byte boundary, a whole byte.
        b.trailing();
        assert_eq!(b.bytes(), [0b1011_0000, 0x80]);
    }

    #[test]
    fn nal_units_hold_no_start_codes() {
        let mut dst = [0xFF; 32];
        let mut w = Writer { dst: &mut dst, at: 0 };
        w.nal(0x27, &[0, 0, 0, 0, 0, 1, 0, 0, 4, 0, 0, 3]).unwrap();
        let len = w.at;
        assert_eq!(
            dst[..len],
            [0, 0, 0, 1, 0x27, 0, 0, 3, 0, 0, 3, 0, 1, 0, 0, 4, 0, 0, 3, 3]
        );
        for short in 0..len {
            let mut w = Writer {
                dst: &mut dst[..short],
                at: 0,
            };
            let r = w.nal(0x27, &[0, 0, 0, 0, 0, 1, 0, 0, 4, 0, 0, 3]);
            assert_eq!(r, Err(Error::InvalidOutput));
        }
    }

    #[test]
    fn sps_describes_the_stream() {
        for (width, height, fps_num, fps_den, level) in [
            (144, 96, 30, 1, 11),
            (640, 480, 30, 1, 30),
            (1280, 720, 30000, 1001, 31),
            (1920, 1080, 25, 1, 40),
            (134, 98, 1, 3, 10),
            // The numbers of the timing are full of zeros, which need emulation prevention.
            (1920, 1088, 0x100, 0x100, 40),
        ] {
            for (entropy, transform_8x8, profile, constraints) in [
                (Entropy::Cavlc, false, 66, 0xE0),
                (Entropy::Cabac, false, 77, 0x40),
                (Entropy::Cavlc, true, 100, 0),
                (Entropy::Cabac, true, 100, 0),
            ] {
                let mut m = mode(H264Config {
                    width,
                    height,
                    fps_num,
                    fps_den,
                    entropy,
                    ..SMALL
                });
                m.opts.transform_8x8 = transform_8x8;
                let mut dst = [0; 128];
                let len = m.headers(&mut dst).unwrap();
                let nals = nals(&dst[..len]);
                assert_eq!([nals[0].0, nals[1].0], [0x27, 0x28]);
                assert_eq!(nals.len(), 2);
                assert_eq!(
                    read_sps(&nals[0].1),
                    Sps {
                        profile,
                        constraints,
                        level,
                        width: width as u32,
                        height: height as u32,
                        tick: fps_den,
                        time_scale: 2 * fps_num,
                    }
                );
                assert_eq!(m.headers(&mut dst[..len - 1]), Err(Error::InvalidOutput));
            }
        }
    }

    #[test]
    fn pps_describes_the_options() {
        for qp in [3, 26, 51] {
            for chroma_qp_offset in [-12, 0, 2, 12] {
                for (entropy, constrained_intra, transform_8x8) in [
                    (Entropy::Cavlc, false, false),
                    (Entropy::Cabac, true, false),
                    (Entropy::Cabac, false, true),
                ] {
                    let mut m = mode(H264Config { qp, entropy, ..SMALL });
                    m.opts.chroma_qp_offset = chroma_qp_offset;
                    m.opts.constrained_intra = constrained_intra;
                    m.opts.transform_8x8 = transform_8x8;
                    let mut dst = [0; 128];
                    let len = m.headers(&mut dst).unwrap();
                    assert_eq!(
                        read_pps(&nals(&dst[..len])[1].1, transform_8x8),
                        Pps {
                            cabac: (entropy == Entropy::Cabac) as u32,
                            qp: qp as i32,
                            chroma_qp_offset: chroma_qp_offset as i32,
                            constrained_intra: constrained_intra as u32,
                            transform_8x8: transform_8x8.then_some(1),
                        }
                    );
                }
            }
        }
    }

    #[test]
    fn level_allows_the_stream() {
        for (w, h, fps, expected) in [
            (11, 9, 15, Some(10)),
            (11, 9, 16, Some(11)),
            (40, 30, 30, Some(30)),
            (80, 45, 30, Some(31)),
            (80, 45, 60, Some(32)),
            (120, 68, 30, Some(40)),
            (120, 68, 60, Some(42)),
            (120, 307, 26, Some(51)),
            (120, 308, 1, None),
            (120, 68, u32::MAX, None),
            // 1800 macroblocks fit level 3.1, but not in a column of 200.
            (9, 200, 1, Some(32)),
        ] {
            assert_eq!(level(w, h, fps), expected, "{w}x{h} at {fps}");
        }
    }

    #[test]
    fn config_is_checked() {
        let try_new = |cfg: H264Config| H264Mode::new(cfg, buffer(8 << 20), false).map(|m| (m.mb_w, m.mb_h));
        assert_eq!(try_new(SMALL), Ok((9, 6)));
        assert_eq!(
            try_new(H264Config {
                width: 132,
                height: 98,
                ..SMALL
            }),
            Ok((9, 7))
        );
        for cfg in [
            H264Config { width: 130, ..SMALL },
            H264Config { width: 145, ..SMALL },
            H264Config { width: 1922, ..SMALL },
            H264Config { height: 94, ..SMALL },
            H264Config { height: 97, ..SMALL },
            H264Config { height: 8178, ..SMALL },
            // Too large for any level.
            H264Config {
                width: 1920,
                height: 4928,
                fps_num: 1,
                ..SMALL
            },
            H264Config { fps_num: 0, ..SMALL },
            H264Config {
                fps_num: 1 << 31,
                fps_den: 1 << 31,
                ..SMALL
            },
            H264Config { fps_den: 0, ..SMALL },
            H264Config { qp: 52, ..SMALL },
            H264Config { qp: 2, ..SMALL },
            H264Config {
                qp: 50,
                intra_qp_delta: 2,
                ..SMALL
            },
        ] {
            assert_eq!(try_new(cfg), Err(Error::InvalidConfig), "{cfg:?}");
        }
        // The IDR frames' QP is `qp` in an encoder of them only.
        let cfg = intra_config(H264Config { qp: 2, ..SMALL });
        assert_eq!((cfg.qp, cfg.intra_qp_delta), (2, 0));
    }

    #[test]
    fn buffers_are_split_without_overlap() {
        for entropy in [Entropy::Cavlc, Entropy::Cabac] {
            for intra in [false, true] {
                let cfg = H264Config { entropy, ..SMALL };
                let tables = if entropy == Entropy::Cabac { CABAC_TABLE_LEN } else { 0 };
                let mbs = 9 * 6;
                let info = (mbs * 48usize).next_multiple_of(32);
                let (rec, len) = match intra {
                    false => (mbs * 768, H264Mode::buffer_len(144, 96, entropy)),
                    true => (0, H264Mode::intra_buffer_len(144, 96, entropy)),
                };
                assert_eq!(len, rec + info + tables);

                let buf = buffer(len + 32);
                let base = addr(buf);
                let (short, unaligned) = (len - 1, 8..len + 8);
                assert_eq!(
                    H264Mode::new(cfg, &mut buf[..short], intra).err(),
                    Some(Error::InvalidBuffer)
                );
                assert_eq!(
                    H264Mode::new(cfg, &mut buf[unaligned], intra).err(),
                    Some(Error::InvalidBuffer)
                );
                let m = H264Mode::new(cfg, buf, intra).unwrap();
                if !intra {
                    // Both lumas, then both chromas, half as large.
                    let at = |n: usize| base + (mbs * n) as u32;
                    assert_eq!(m.rec, [(at(0), at(512)), (at(256), at(640))]);
                }
                assert_eq!(m.mb_info, base + rec as u32);
                if entropy == Entropy::Cabac {
                    assert_eq!(m.cabac_ctx, base + (rec + info) as u32);
                }
                assert!(buf[..rec].iter().all(|&b| b == 0xA5));
                assert!(buf[rec..rec + info].iter().all(|&b| b == 0));
                assert!(buf[len..].iter().all(|&b| b == 0xA5));
            }
        }
    }

    #[test]
    fn cabac_contexts_of_every_qp() {
        let mut dst = std::vec![0xFF; CABAC_TABLE_LEN];
        cabac_tables(&mut dst);
        // In 64-bit big-endian words.
        let ctx = |qp: usize, p: usize, i: usize| dst[((qp * 2 + p) * 464 + i) ^ 7];
        // By hand: context 0 with (m, n) = (20, -15), and 60, mb_qp_delta, with (0, 41).
        assert_eq!(ctx(0, 0, 0), (63 - 1) << 1);
        assert_eq!(ctx(26, 0, 0), (63 - 17) << 1);
        assert_eq!(ctx(51, 0, 0), (63 - 48) << 1);
        assert_eq!(ctx(26, 0, 60), (63 - 41) << 1);
        // Context 7, (-23, 104): a valMPS of 1 at low QPs.
        assert_eq!(ctx(0, 0, 7), (104 - 64) << 1 | 1);
        assert_eq!(ctx(51, 0, 7), (63 - 30) << 1);
        // The shifts round down: (-28 * 1) >> 4 is -2.
        assert_eq!(ctx(1, 0, 6), (125 - 64) << 1 | 1);
        for qp in 0..52 {
            for i in 0..460 {
                assert!(ctx(qp, 0, i) >> 1 <= 62 && ctx(qp, 1, i) >> 1 <= 62);
                // The SI and I contexts are the same in both kinds of slices.
                assert!(i >= 11 || ctx(qp, 0, i) == ctx(qp, 1, i));
            }
        }
        assert!((0..104).all(|t| (460..464).all(|i| dst[(t * 464 + i) ^ 7] == 0xFF)));
    }

    #[test]
    fn motion_vector_costs() {
        let bytes = |t: &[u32; 32]| t.iter().flat_map(|v| v.to_be_bytes()).collect::<Vec<_>>();
        for (n, cost) in bytes(&DMV_PENALTY).into_iter().enumerate() {
            let exact = (4.0 * (24.0 * n as f64).sqrt() + 1.0) / 2.0;
            assert_eq!(cost, exact as u8, "{n}");
        }
        for (n, cost) in bytes(&DMV_QPEL_PENALTY).into_iter().enumerate() {
            let mut b = Bits::new();
            b.se(n as i32);
            assert_eq!(cost as usize, b.bits, "{n}");
        }
        for qp in 0..52 {
            let slice_qp = qp as i8 + slice_qp_offset(qp);
            assert_eq!(slice_qp, (qp as i8).clamp(15, 36));
        }
    }

    #[test]
    fn input_picture() {
        let (w, h) = (148, 98);
        let px = 160 * 98;
        let (y, u, v) = (buffer(px * 2), buffer(px / 2), buffer(px / 4));
        let input = |p| input_regs(w, h, p).map(|i| (i.bases, i.swreg15.input_format()));
        assert_eq!(input(Picture::Yuyv(y)), Ok(([addr(y), 0, 0], 2)));
        assert_eq!(input(Picture::Uyvy(y)), Ok(([addr(y), 0, 0], 3)));
        assert_eq!(input(Picture::Nv12 { y, uv: u }), Ok(([addr(y), addr(u), 0], 1)));
        assert_eq!(input(Picture::I420 { y, u, v }), Ok(([addr(y), addr(u), addr(v)], 0)));

        let short = |p: &'static [u8]| &p[..p.len() - 1];
        let (y, u, v): (&'static [u8], &'static [u8], &'static [u8]) = (y, u, v);
        for p in [
            Picture::Yuyv(short(y)),
            Picture::Uyvy(&y[4..]),
            Picture::Nv12 { y: &y[..px - 1], uv: u },
            Picture::Nv12 { y, uv: short(u) },
            Picture::I420 { y, u, v: short(v) },
            Picture::I420 { y, u: &u[4..], v },
        ] {
            assert_eq!(input(p), Err(Error::InvalidInput));
        }

        // Fill up to whole macroblocks: 12 columns, in fours, and 14 rows.
        let i = input_regs(w, h, Picture::Yuyv(y)).unwrap().swreg15;
        assert_eq!((i.row_length(), i.x_fill(), i.y_fill()), (160, 3, 14));
        let i = input_regs(144, 96, Picture::Yuyv(y)).unwrap().swreg15;
        assert_eq!((i.row_length(), i.x_fill(), i.y_fill()), (144, 0, 0));
    }

    #[test]
    fn stream_starts_in_the_word_that_holds_the_end_of_the_header() {
        let regs = Fake::regs();
        let dst = buffer(1024 + 8);
        for (i, b) in dst.iter_mut().enumerate() {
            *b = i as u8;
        }
        stream_registers(regs, dst, 43).unwrap();
        assert_eq!(regs.base_stream().read(), addr(dst) + 40);
        assert_eq!(regs.strm_hdr_rem1().read(), 0x28292A00);
        assert_eq!(regs.strm_hdr_rem2().read(), 0);
        assert_eq!(regs.swreg37().read().start_offset(), 24);
        stream_registers(regs, dst, 47).unwrap();
        assert_eq!(regs.strm_hdr_rem1().read(), 0x28292A2B);
        assert_eq!(regs.strm_hdr_rem2().read(), 0x2C2D2E00);
        assert_eq!(regs.swreg37().read().start_offset(), 56);

        // It never writes past the last whole cache line, and needs some room.
        for len in 0..dst.len() {
            for header in [0, 43, 48] {
                match stream_registers(regs, &dst[..len], header.min(len)) {
                    Ok(()) => {
                        let end = header / 8 * 8 + regs.strm_buf_limit().read() as usize * 8;
                        assert!(end <= len / 32 * 32, "{len} {header}");
                    }
                    Err(e) => {
                        assert_eq!(e, Error::InvalidOutput);
                        assert!(len < header + 128 + 32);
                    }
                }
            }
        }

        regs.strm_buf_limit().write_value(100 * 8);
        assert_eq!(stream_len(regs, dst, 40), 140);
    }

    #[test]
    fn jpeg_quantizers() {
        for q in 1..=255 {
            let r = round_quant(q);
            assert!(r >= q || r == 248);
            let step = match r {
                0..=32 => 1,
                33..=64 => 2,
                65..=128 => 4,
                _ => 8,
            };
            assert_eq!(r % step, 0);
            assert!(r - q.min(r) < step);
        }
        // In pairs of columns, the upper four rows of each, then the lower four.
        let table: [u8; 64] = core::array::from_fn(|i| i as u8);
        let words = quant_words(&table);
        assert_eq!(words[0], u32::from_be_bytes([0, 8, 16, 24]));
        assert_eq!(words[1], u32::from_be_bytes([1, 9, 17, 25]));
        assert_eq!(words[2], u32::from_be_bytes([32, 40, 48, 56]));
        assert_eq!(words[3], u32::from_be_bytes([33, 41, 49, 57]));
        assert_eq!(words[4], u32::from_be_bytes([2, 10, 18, 26]));
        assert_eq!(words[15], u32::from_be_bytes([39, 47, 55, 63]));
    }

    #[test]
    fn jpeg_picture() {
        let _guard = encoder();
        let mut venc = venc(JpegMode { _private: () });
        let regs = Fake::regs();
        let cfg = JpegConfig {
            width: 100,
            height: 34,
            quality: 10,
        };
        let pic = Picture::Yuyv(buffer(112 * 34 * 2));
        let dst = buffer(4096);
        let dst_at = addr(dst);
        let len = {
            let mut f = pin!(venc.encode(pic, &cfg, dst));
            assert!(poll(f.as_mut()).is_pending());
            let w = regs.swreg14().read();
            assert_eq!(
                (w.enable(), w.encoding_mode(), w.picture_type(), w.width(), w.height()),
                (true, 2, 1, 7, 3)
            );
            regs.strm_buf_limit().write_value(200 * 8);
            irq(FRAME_READY);
            now(f).unwrap()
        };
        let start = (regs.base_stream().read() - dst_at) as usize;
        assert_eq!(len, start + 200);
        // The tables of the header are those in the registers.
        let mut dqt = dst.windows(4).enumerate().filter(|(_, w)| *w == [0xFF, 0xDB, 0, 0x43]);
        // The zigzag order starts (0, 0), (0, 1), (1, 0), and ends (7, 7).
        for reg in [
            |i| Fake::regs().jpeg_quant_luma(i),
            |i| Fake::regs().jpeg_quant_chroma(i),
        ] {
            let at = dqt.next().unwrap().0 + 5;
            let word = |i: usize| reg(i).read().to_be_bytes();
            assert_eq!(
                [dst[at], dst[at + 1], dst[at + 2], dst[at + 63]],
                [word(0)[0], word(1)[0], word(0)[1], word(15)[3]]
            );
            assert!((0..64).all(|i| round_quant(dst[at + i]) == dst[at + i]));
        }
        let sof = dst.windows(2).position(|w| w == [0xFF, 0xC0]).unwrap();
        assert_eq!(dst[sof + 5..sof + 9], [0, 34, 0, 100]);

        for bad in [
            JpegConfig { width: 92, ..cfg },
            JpegConfig { width: 102, ..cfg },
            JpegConfig { width: 1924, ..cfg },
            JpegConfig { height: 30, ..cfg },
            JpegConfig { height: 35, ..cfg },
            JpegConfig { height: 8178, ..cfg },
            JpegConfig { quality: 0, ..cfg },
            JpegConfig { quality: 101, ..cfg },
        ] {
            assert_eq!(now(venc.encode(pic, &bad, dst)), Err(Error::InvalidConfig));
        }
        assert_eq!(now(venc.encode(pic, &cfg, &mut dst[8..])), Err(Error::InvalidOutput));
        assert_eq!(now(venc.encode(pic, &cfg, &mut dst[..608])), Err(Error::InvalidOutput));
    }

    #[test]
    fn frames_follow_each_other() {
        let _guard = encoder();
        let mut venc = venc(mode(SMALL));
        let regs = Fake::regs();
        let dst = buffer(4096);
        let [a, b] = venc.mode.rec;
        let mut headers = [0; 128];
        let header = venc.headers(&mut headers).unwrap();

        // (asked for, encoded, frame_num, idr_pic_id, reference, reconstructed)
        use FrameType::{Idr, P};
        for (i, (asked, kind, frame_num, idr_pic_id, reference, rec)) in [
            (P, Idr, 0, 0, b, a),
            (P, P, 1, 1, a, b),
            (P, P, 2, 1, b, a),
            (Idr, Idr, 0, 1, a, b),
            (P, P, 1, 2, b, a),
        ]
        .into_iter()
        .enumerate()
        {
            let len = encode(&mut venc, asked, dst, 100, FRAME_READY).unwrap();
            let start = match kind {
                Idr => {
                    assert_eq!(dst[..header], headers[..header]);
                    header & !7
                }
                P => 0,
            };
            assert_eq!(len, start + 100);
            assert_eq!(regs.swreg14().read().picture_type(), (kind == Idr) as u8, "{i}");
            assert_eq!(regs.swreg17().read().frame_num(), frame_num);
            assert_eq!(regs.swreg16().read().idr_pic_id(), idr_pic_id);
            assert_eq!(regs.swreg27().read().qp(), if kind == Idr { 23 } else { 26 });
            assert_eq!((regs.base_ref_lum().read(), regs.base_ref_chr().read()), reference);
            assert_eq!((regs.base_rec_lum().read(), regs.base_rec_chr().read()), rec);
            assert_eq!(regs.base_mv_write().read(), venc.mode.mb_info);
        }

        // Numbers wrap: frame_num at 16 bits, idr_pic_id at 4.
        venc.mode.frame_num = 0xFFFF;
        venc.mode.idr_pic_id = 15;
        encode(&mut venc, P, dst, 100, FRAME_READY).unwrap();
        assert_eq!(regs.swreg17().read().frame_num(), 0xFFFF);
        assert_eq!(venc.mode.frame_num, 0);
        encode(&mut venc, Idr, dst, 100, FRAME_READY).unwrap();
        assert_eq!(venc.mode.idr_pic_id, 0);
    }

    #[test]
    fn idr_frames_only() {
        let _guard = encoder();
        let len = H264Mode::intra_buffer_len(144, 96, Entropy::Cavlc);
        let mode = H264Mode::new(intra_config(SMALL), buffer(len), true).unwrap();
        let mut venc = venc(mode);
        for id in 0..3 {
            encode(&mut venc, FrameType::P, buffer(4096), 100, FRAME_READY).unwrap();
            let w = Fake::regs().swreg14().read();
            assert_eq!((w.picture_type(), w.rec_write_disable()), (1, true));
            assert_eq!(Fake::regs().swreg16().read().idr_pic_id(), id);
            assert_eq!(Fake::regs().swreg27().read().qp(), 26);
        }
    }

    #[test]
    fn a_failed_frame_makes_the_next_an_idr_frame() {
        let _guard = encoder();
        let mut venc = venc(mode(SMALL));
        let dst = buffer(4096);
        for (status, error) in [
            (BUS_ERROR, Error::BusError),
            (TIMEOUT, Error::Timeout),
            (BUFFER_FULL, Error::OutputFull),
            // An error with the end of the frame is one.
            (BUFFER_FULL | FRAME_READY, Error::OutputFull),
        ] {
            encode(&mut venc, FrameType::P, dst, 100, FRAME_READY).unwrap();
            assert!(!venc.mode.need_idr);
            let r = encode(&mut venc, FrameType::P, dst, 100, status);
            assert_eq!(r, Err(error));
            // It is stopped.
            assert!(!Fake::regs().swreg14().read().enable());
            encode(&mut venc, FrameType::P, dst, 100, FRAME_READY).unwrap();
            assert_eq!(Fake::regs().swreg14().read().picture_type(), 1);
        }
        assert_eq!(
            now(venc.encode(nv12(), FrameType::P, &mut dst[8..])),
            Err(Error::InvalidOutput)
        );
        // The frame is dropped before it ends.
        {
            let mut f = pin!(venc.encode(nv12(), FrameType::P, dst));
            assert!(poll(f.as_mut()).is_pending());
        }
        assert!(!Fake::regs().swreg14().read().enable());
    }

    #[test]
    fn qp_between_frames() {
        let _guard = encoder();
        let mut venc = venc(mode(SMALL));
        let dst = buffer(4096);
        encode(&mut venc, FrameType::Idr, dst, 100, FRAME_READY).unwrap();
        for qp in [2, 52] {
            assert_eq!(venc.set_qp(qp), Err(Error::InvalidConfig));
        }
        venc.set_qp(40).unwrap();
        assert_eq!(venc.qp(), 40);
        encode(&mut venc, FrameType::P, dst, 100, FRAME_READY).unwrap();
        assert_eq!(Fake::regs().swreg27().read().qp(), 40);
        // The PPS keeps the first one.
        assert_eq!(Fake::regs().swreg16().read().pic_init_qp(), 26);
        encode(&mut venc, FrameType::Idr, dst, 100, FRAME_READY).unwrap();
        assert_eq!(Fake::regs().swreg27().read().qp(), 37);
        assert_eq!(read_pps(&nals(&dst[..headers_len()])[1].1, false).qp, 26);
    }

    #[test]
    fn statistics_of_the_last_frame() {
        let _guard = encoder();
        let mut venc = venc(mode(SMALL));
        let dst = buffer(4096);
        {
            let mut f = pin!(venc.encode(nv12(), FrameType::Idr, dst));
            assert!(poll(f.as_mut()).is_pending());
            let regs = Fake::regs();
            regs.swreg25().modify(|w| w.set_qp_sum(54 * 23 / 2));
            regs.squared_error().write_value(1234);
            regs.swreg38().write(|w| w.set_mad_count(5));
            regs.swreg237().modify(|w| w.set_mad_count2(6));
            regs.swreg238().modify(|w| w.set_mad_count3(7));
            irq(FRAME_READY);
            now(f).unwrap();
        }
        assert_eq!(
            venc.frame_stats(),
            FrameStats {
                mbs: 54,
                qp_sum: 54 * 23,
                squared_error: 1234,
                low_mad_mbs: 18,
            }
        );
    }

    #[test]
    fn options_are_checked() {
        let ok = H264Options::default();
        assert!(ok.is_valid());
        for bad in [
            H264Options { deblock_alpha: 7, ..ok },
            H264Options { deblock_beta: -7, ..ok },
            H264Options {
                chroma_qp_offset: 13,
                ..ok
            },
            H264Options {
                roi: [None, Some((MbArea::default(), 16))],
                ..ok
            },
            H264Options { mb_qp_range: 16, ..ok },
            H264Options { mad_qp_delta: 8, ..ok },
            H264Options { mad_qp_delta: -9, ..ok },
            H264Options {
                mad_threshold: 64,
                ..ok
            },
        ] {
            let mut venc = venc(mode(SMALL));
            assert_eq!(venc.set_options(bad), Err(Error::InvalidConfig));
            assert_eq!(*venc.options(), ok);
        }
        // Only what the SPS and PPS hold needs an IDR frame.
        for (opts, idr) in [
            (ok, false),
            (
                H264Options {
                    deblocking: Deblocking::Off,
                    deblock_alpha: 0,
                    ..ok
                },
                false,
            ),
            (
                H264Options {
                    quarter_pel: false,
                    cir_interval: 7,
                    mb_qp_range: 3,
                    ..ok
                },
                false,
            ),
            (
                H264Options {
                    chroma_qp_offset: 0,
                    ..ok
                },
                true,
            ),
            (
                H264Options {
                    constrained_intra: true,
                    ..ok
                },
                true,
            ),
            (
                H264Options {
                    transform_8x8: true,
                    ..ok
                },
                true,
            ),
        ] {
            let mut venc = venc(mode(SMALL));
            venc.mode.need_idr = false;
            venc.set_options(opts).unwrap();
            assert_eq!(venc.mode.need_idr, idr, "{opts:?}");
        }
        let mut venc = venc(mode(SMALL));
        assert_eq!(venc.set_slice_rows(128), Err(Error::InvalidConfig));
        venc.set_slice_rows(127).unwrap();
    }

    /// The registers of a P frame with `opts`, at QP `qp`.
    fn registers(opts: H264Options, entropy: Entropy, qp: u8) -> Regs {
        let mut m = mode(H264Config { entropy, ..SMALL });
        m.opts = opts;
        m.frame_registers(Fake::regs(), FrameType::P, qp);
        Fake::regs()
    }

    #[test]
    fn options_in_the_registers() {
        let ok = H264Options::default();
        let regs = registers(ok, Entropy::Cavlc, 26);
        let w = regs.swreg16().read();
        assert_eq!((w.slice_alpha(), w.slice_beta(), w.chroma_qp()), (0xE, 3, 2));
        let w = regs.swreg18().read();
        assert_eq!((w.deblocking(), w.transform8x8(), w.disable_qpmv()), (0, false, false));
        assert_eq!(w.0 >> 18 & 1, 0);
        let w = regs.swreg27().read();
        assert_eq!((w.min_qp(), w.qp(), w.max_qp()), (26, 26, 26));
        assert_eq!(regs.swreg57().read().0, 0);
        assert_eq!(regs.swreg410().read().mbrc_enable(), 0);
        // Areas that are off lie outside of the picture.
        for area in [regs.swreg56().read().0, regs.roi(0).read().0, regs.roi(1).read().0] {
            assert_eq!(area, 0xFFFF_FFFF);
        }

        let area = MbArea {
            left: 1,
            top: 2,
            right: 5,
            bottom: 9,
        };
        let opts = H264Options {
            deblocking: Deblocking::OffAtSliceEdges,
            chroma_qp_offset: -1,
            constrained_intra: true,
            transform_8x8: true,
            quarter_pel: false,
            cir_interval: 11,
            cir_start: 4,
            intra_area: Some(area),
            roi: [Some((area, 6)), Some((MbArea { right: 1, ..area }, 15))],
            ..ok
        };
        let regs = registers(opts, Entropy::Cabac, 10);
        let w = regs.swreg16().read();
        assert_eq!((w.constr_ip(), w.chroma_qp()), (true, 0x1F));
        let w = regs.swreg18().read();
        assert_eq!((w.deblocking(), w.transform8x8(), w.disable_qpmv()), (2, true, true));
        assert_eq!(w.0 >> 18 & 1, 1);
        let w = regs.swreg57().read();
        assert_eq!((w.cir_interval(), w.cir_start()), (11, 4));
        // The last column and row, not those after.
        assert_eq!(regs.swreg56().read().0, 0x01_04_02_08);
        assert_eq!(regs.roi(0).read().0, 0x01_04_02_08);
        // An empty area is off.
        assert_eq!(regs.roi(1).read().0, 0xFFFF_FFFF);
        // No QP below 0, which would wrap.
        let w = regs.swreg62().read();
        assert_eq!((w.roi1_delta_qp(), w.roi2_delta_qp()), (6, 10));
        assert_eq!(regs.swreg27().read().min_qp(), 0);
    }

    #[test]
    fn macroblock_qps_stay_in_range() {
        let ok = H264Options {
            mad_threshold: 40,
            ..Default::default()
        };
        // (QP, range of the rate control, change of flat macroblocks) -> (min, max, change)
        for (qp, mb_qp_range, mad_qp_delta, min, max, delta) in [
            (26, 4, 0, 22, 30, 0),
            (26, 0, 5, 26, 31, 5),
            (26, 0, -5, 21, 26, -5),
            (26, 3, -5, 21, 29, -5),
            (2, 6, -8, 0, 8, -2),
            (49, 6, 7, 43, 51, 2),
        ] {
            let opts = H264Options {
                mb_qp_range,
                mad_qp_delta,
                ..ok
            };
            let regs = registers(opts, Entropy::Cavlc, qp);
            let w = regs.swreg27().read();
            assert_eq!((w.min_qp(), w.max_qp()), (min, max), "{opts:?} at {qp}");
            // The same change at each threshold, four bits signed.
            let delta = (delta as u8) & 0xF;
            let (a, b, c) = (regs.swreg25().read(), regs.swreg237().read(), regs.swreg238().read());
            assert_eq!((a.mad_threshold(), a.mad_qp_delta()), (40, delta));
            assert_eq!((b.mad_threshold2(), b.mad_qp_delta2() & 0xF), (20, delta));
            assert_eq!((c.mad_threshold3(), c.mad_qp_delta3() & 0xF), (10, delta));
            assert_eq!(regs.swreg410().read().mbrc_enable(), (mb_qp_range > 0) as u8);
        }
    }

    fn ring(depth: u16) -> Nv12Ring<'static> {
        let (y, uv) = (Nv12Ring::y_len(144, depth), Nv12Ring::uv_len(144, depth));
        assert_eq!((y, uv), (144 * 32 * depth as usize, 144 * 16 * depth as usize));
        Nv12Ring::new(buffer(y), buffer(uv), depth)
    }

    /// The encoder has read `rows` of the input.
    fn read_rows(rows: u16) {
        Fake::regs().swreg497().modify(|w| w.set_mb_rd_ptr(rows));
        irq(LOW_LATENCY);
    }

    fn written_rows() -> (bool, u16) {
        let w = Fake::regs().swreg497().read();
        (w.low_latency_en(), w.mb_wr_ptr())
    }

    #[test]
    fn input_ring_is_checked() {
        let _guard = encoder();
        let mut venc = venc(mode(SMALL));
        let dst = buffer(4096);
        let (yl, uvl) = (144 * 32, 144 * 16);
        for (y, uv, depth, ok) in [
            (0..yl, 0..uvl, 1, true),
            (0..yl, 0..uvl, 0, false),
            (0..yl, 0..uvl, 2, false),
            (0..yl - 1, 0..uvl, 1, false),
            (0..yl, 0..uvl - 1, 1, false),
            (4..yl + 4, 0..uvl, 1, false),
            (0..yl, 4..uvl + 4, 1, false),
        ] {
            let mut ring = Nv12Ring::new(&mut buffer(yl + 8)[y], &mut buffer(uvl + 8)[uv], depth);
            let r = venc.begin_rows(&mut ring, FrameType::Idr, dst).map(|_| ());
            assert_eq!(r, if ok { Ok(()) } else { Err(Error::InvalidInput) });
        }
    }

    #[test]
    fn rows_through_a_ring() {
        let _guard = encoder();
        let mut venc = venc(mode(SMALL));
        let mut ring = ring(2);
        let (y, uv) = (addr(ring.y), addr(ring.uv));
        let dst = buffer(4096);
        let mut frame = venc.begin_rows(&mut ring, FrameType::Idr, dst).unwrap();
        let regs = Fake::regs();
        assert_eq!((regs.base_in_lum().read(), regs.base_in_cb().read()), (y, uv));

        // Each row into the slot after the last, 16 luma and 8 chroma lines.
        let fill = async |row: u32, y_row: &mut [u8], uv_row: &mut [u8]| {
            assert_eq!((y_row.len(), uv_row.len()), (144 * 16, 144 * 8));
            assert_eq!(addr(y_row), y + row % 4 * 144 * 16);
            assert_eq!(addr(uv_row), uv + row % 4 * 144 * 8);
        };
        for row in 0..4 {
            // It starts with a full ring.
            assert!(!regs.swreg14().read().enable());
            now(frame.push(async |y, uv| fill(row, y, uv).await)).unwrap();
        }
        assert!(regs.swreg14().read().enable());
        // It would time out while it waits for rows.
        assert!(!regs.swreg14().read().int_timeout());
        assert_eq!(regs.swreg497().read().low_latency_hw_sync_mb_rows(), 2);
        assert_eq!(written_rows(), (true, 4));

        {
            // The ring is full until the encoder has read a row.
            let mut push = pin!(frame.push_uncached(async |y, uv| fill(4, y, uv).await));
            assert!(poll(push.as_mut()).is_pending());
            irq(LOW_LATENCY);
            assert!(poll(push.as_mut()).is_pending());
            read_rows(1);
            now(push).unwrap();
        }
        assert_eq!(written_rows(), (true, 5));
        read_rows(2);
        now(frame.push(async |y, uv| fill(5, y, uv).await)).unwrap();
        // The picture has 6.
        assert_eq!(now(frame.push(async |_, _| panic!())), Err(Error::InvalidInput));

        let start = frame.aligned;
        assert_eq!(frame.ready(), headers_len());
        assert!(!frame.is_done());
        regs.strm_buf_limit().write_value(300 * 8);
        irq(FRAME_READY);
        assert_eq!(now(frame.wait_ready()), Ok(start + 300));
        assert!(frame.is_done());
        assert_eq!(frame.output().len(), start + 300);
        assert_eq!(now(frame.finish()), Ok(start + 300));
        // The next frame's input is whole again.
        assert_eq!(regs.swreg497().read().0, 0);
        assert!(!venc.mode.need_idr);

        // `encode_rows` does all of it.
        let mut rows = Vec::new();
        let f = venc.encode_rows(&mut ring, FrameType::P, dst, async |row, _, _| rows.push(row));
        {
            let mut f = pin!(f);
            assert!(poll(f.as_mut()).is_pending());
            read_rows(6);
            assert!(poll(f.as_mut()).is_pending());
            regs.strm_buf_limit().write_value(64 * 8);
            irq(FRAME_READY);
            assert_eq!(now(f), Ok(64));
        }
        assert_eq!(rows, [0, 1, 2, 3, 4, 5]);
    }

    /// The length of the SPS and PPS for [`SMALL`].
    fn headers_len() -> usize {
        mode(SMALL).headers(&mut [0; 128]).unwrap()
    }

    #[test]
    fn a_picture_smaller_than_the_ring() {
        let _guard = encoder();
        let mut venc = venc(mode(SMALL));
        let mut ring = ring(4);
        let mut frame = venc.begin_rows(&mut ring, FrameType::Idr, buffer(4096)).unwrap();
        for row in 0..6 {
            assert!(frame.running.is_none(), "{row}");
            now(frame.push(async |_, _| {})).unwrap();
        }
        assert!(frame.running.is_some());
        irq(FRAME_READY);
        now(frame.finish()).unwrap();
    }

    #[test]
    fn an_abandoned_frame_makes_the_next_an_idr_frame() {
        let _guard = encoder();
        let mut venc = venc(mode(SMALL));
        let mut ring = ring(1);
        let dst = buffer(4096);
        encode(&mut venc, FrameType::Idr, dst, 100, FRAME_READY).unwrap();
        for pushed in [0, 1, 2] {
            Fake::regs().swreg14().write(|_| {});
            venc.mode.need_idr = false;
            let mut frame = venc.begin_rows(&mut ring, FrameType::P, dst).unwrap();
            for _ in 0..pushed {
                now(frame.push(async |_, _| {})).unwrap();
            }
            match pushed {
                0 => drop(frame),
                // With rows missing, it can't end.
                _ => assert_eq!(now(frame.finish()), Err(Error::InvalidInput)),
            }
            assert!(venc.mode.need_idr);
            assert!(!Fake::regs().swreg14().read().enable());
            assert_eq!(Fake::regs().swreg497().read().0, 0);
        }

        // It fails with rows to come: so does the next push.
        let mut frame = venc.begin_rows(&mut ring, FrameType::P, dst).unwrap();
        for _ in 0..2 {
            now(frame.push(async |_, _| {})).unwrap();
        }
        irq(BUFFER_FULL);
        assert_eq!(now(frame.push(async |_, _| panic!())), Err(Error::OutputFull));
        assert_eq!(now(frame.wait_ready()), Err(Error::OutputFull));
        drop(frame);
        assert!(venc.mode.need_idr);
    }

    #[test]
    fn rows_from_a_producer_that_does_not_wait() {
        let _guard = encoder();
        let mut venc = venc(mode(SMALL));
        let mut ring = ring(1);
        let dst = buffer(4096);
        for keeps_up in [true, false] {
            let mut frame = venc.begin_rows(&mut ring, FrameType::Idr, dst).unwrap();
            // It starts with half of the ring.
            frame.push_written().unwrap();
            assert!(Fake::regs().swreg14().read().enable());
            for row in 1..6 {
                // The producer writes `row + 1` next, over `row - 1`: that must be read by now.
                read_rows(if keeps_up || row != 3 { row } else { row - 1 });
                frame.push_written().unwrap();
                assert_eq!(written_rows(), (true, row + 1));
            }
            assert_eq!(frame.push_written(), Err(Error::InvalidInput));
            irq(FRAME_READY);
            let r = now(frame.finish()).map(|_| ());
            assert_eq!(r, if keeps_up { Ok(()) } else { Err(Error::InputOverrun) });
            assert_eq!(venc.mode.need_idr, !keeps_up);
        }
    }

    #[test]
    fn slices_are_handed_out_as_they_finish() {
        let _guard = encoder();
        let mut venc = venc(mode(SMALL));
        venc.set_slice_rows(2).unwrap();
        let mut ring = ring(3);
        let dst = buffer(4096 + 8);
        let dst_at = addr(dst);
        let regs = Fake::regs();
        let mut frame = venc.begin_rows(&mut ring, FrameType::Idr, dst).unwrap();
        // A word for each of 6 + 4 rows, in the last whole cache lines.
        let table = 4096 - 64;
        assert_eq!(regs.base_control().read(), dst_at + table as u32);
        assert!(frame.dst[table..4096].iter().all(|&b| b == 0));
        let limit = frame.aligned + regs.strm_buf_limit().read() as usize * 8;
        assert!(limit <= table);
        assert_eq!(regs.swreg18().read().slice_size(), 2);
        for _ in 0..6 {
            now(frame.push(async |_, _| {})).unwrap();
        }
        let w = regs.swreg14().read();
        assert!(w.int_slice_ready() && w.nal_size_write());

        // The encoder ends `n` slices, the sizes of which it wrote so far being `sizes`.
        let slices = |frame: &mut RowFrame<'_, '_, Fake>, n: u8, sizes: &[u32]| {
            for (i, size) in sizes.iter().enumerate() {
                frame.dst[table + 4 * i..][..4].copy_from_slice(&size.to_le_bytes());
            }
            Fake::regs().swreg21().modify(|w| w.set_num_slices_ready(n));
            irq(SLICE_READY);
        };
        let header = headers_len();
        assert_eq!(frame.ready(), header);
        assert!(poll(pin!(frame.wait_ready())).is_pending());
        slices(&mut frame, 1, &[100]);
        assert_eq!(now(frame.wait_ready()), Ok(header + 100));
        assert!(poll(pin!(frame.wait_ready())).is_pending());
        // A size that is counted, but not in the RAM yet, comes with the next.
        slices(&mut frame, 2, &[100, 0]);
        assert_eq!(frame.output().len(), header + 100);
        slices(&mut frame, 3, &[100, 50, 25]);
        assert_eq!(now(frame.wait_ready()), Ok(header + 175));
        assert!(!frame.is_done());
        regs.strm_buf_limit().write_value((header as u32 % 8 + 175) * 8);
        irq(FRAME_READY);
        assert_eq!(now(frame.finish()), Ok(header + 175));

        // The end of a slice isn't that of the frame in `encode` either.
        let mut f = pin!(venc.encode(nv12(), FrameType::P, dst));
        assert!(poll(f.as_mut()).is_pending());
        irq(SLICE_READY);
        assert!(poll(f.as_mut()).is_pending());
        irq(SLICE_READY | FRAME_READY);
        now(f).unwrap();
    }
}
