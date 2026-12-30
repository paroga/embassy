//! H.264 and JPEG video encoder (VENC).
//!
//! The VENC of the STM32N6 encodes H.264 frames and JPEG pictures in hardware.
//!
//! [`Venc`] owns the peripheral, in a mode: [`H264Mode`] or [`JpegMode`]. [`Venc::new_h264`],
//! [`Venc::new_h264_intra`] and [`Venc::new_jpeg`] create it in one.
//!
//! In H.264 mode, [`H264Mode`], the encoder reads the input picture and the reference frame, and
//! writes the slice NAL unit, start code included, and the reconstructed frame. It produces a
//! constrained baseline stream of one reference frame, one slice per frame, IDR and P frames at a
//! fixed QP. It writes the SPS and PPS itself, in front of every IDR frame, so a decoder can start
//! at any of them.
//!
//! [`Venc::new_h264_intra`] makes an encoder of IDR frames only, which needs no reference frames.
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

/// Kind of frame to encode.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum FrameType {
    /// An IDR frame, with the SPS and PPS before it: a decoder can start here.
    Idr,
    /// A P frame, predicted from the previous frame.
    P,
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
    /// QP of the P frames, 0..=51. Lower is better quality and more bits.
    pub qp: u8,
    /// QP of the IDR frames relative to `qp`.
    pub intra_qp_delta: i8,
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
        }
    }
}

/// [`Venc`] mode: H.264 frames. It holds the state of the stream, and the reference buffers,
/// borrowed for `'b`.
pub struct H264Mode<'b> {
    cfg: H264Config,
    level: u8,
    mb_w: u32,
    mb_h: u32,
    /// Luma and chroma of the two reconstructed frames.
    rec: [(u32, u32); 2],
    /// Index into `rec` of the reference frame, the last reconstructed one.
    reference: usize,
    /// The macroblock info of the last frame.
    mb_info: u32,
    frame_num: u16,
    idr_pic_id: u8,
    /// No frame has been encoded since the last error: the next one must be an IDR frame.
    need_idr: bool,
    /// IDR frames only, without reconstructed frames.
    intra: bool,
    _buffers: PhantomData<&'b mut [u8]>,
}

/// The video encoder, in mode `M`: [`H264Mode`] or [`JpegMode`]. It owns the peripheral.
pub struct Venc<'d, T: Instance, M: Mode> {
    _peri: Peri<'d, T>,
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
        Self { _peri: peri, mode }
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
}

impl<'d, T: Instance, M: Mode> Drop for Venc<'d, T, M> {
    fn drop(&mut self) {
        disable::<T>();
    }
}

impl<'b> H264Mode<'b> {
    /// Bytes of the reference buffer for a `width` x `height` stream: two reconstructed
    /// frames in the encoder's own 4:2:0 layout, and the macroblock info of a frame, rounded up
    /// to a cache line.
    pub const fn buffer_len(width: u16, height: u16) -> usize {
        let mbs = (width as usize).div_ceil(16) * (height as usize).div_ceil(16);
        (mbs * (2 * 384 + MB_INFO_LEN)).next_multiple_of(CACHE_LINE)
    }

    /// Bytes of the buffer of an encoder of IDR frames only, see
    /// [`new_h264_intra`](Venc::new_h264_intra): the macroblock info of a frame, rounded up to a
    /// cache line.
    pub const fn intra_buffer_len(width: u16, height: u16) -> usize {
        let mbs = (width as usize).div_ceil(16) * (height as usize).div_ceil(16);
        (mbs * MB_INFO_LEN).next_multiple_of(CACHE_LINE)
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
            false => Self::buffer_len(cfg.width, cfg.height),
            true => Self::intra_buffer_len(cfg.width, cfg.height),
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
        // The encoder writes these behind the cache's back: drop what the cache holds of them.
        dcache::clean_invalidate(&buffers[..need]);

        Ok(Self {
            cfg,
            level,
            mb_w,
            mb_h,
            rec,
            mb_info,
            reference: 1,
            frame_num: 0,
            idr_pic_id: 0,
            need_idr: true,
            intra,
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
    /// frame, which the encoder carries on from the 8-byte word holding its end.
    fn begin<T: Instance>(&mut self, kind: FrameType, dst: &mut [u8]) -> Result<(FrameType, usize), Error> {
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
            FrameType::Idr => (self.cfg.qp as i16 + self.cfg.intra_qp_delta as i16) as u8,
            FrameType::P => self.cfg.qp,
        };
        let rec = self.rec[1 - self.reference];
        let reference = self.rec[self.reference];

        let regs = T::regs();
        self.frame_registers(regs, kind, qp);
        stream_registers(regs, dst, header)?;
        regs.base_ref_lum().write_value(reference.0);
        regs.base_ref_chr().write_value(reference.1);
        regs.h264_base_ref_lum2().write_value(reference.0);
        regs.h264_base_ref_chr2().write_value(reference.1);
        regs.base_rec_lum().write_value(rec.0);
        regs.base_rec_chr().write_value(rec.1);
        // CABAC contexts and the segment map are unused, but the encoder may fetch them: point
        // them at memory it can read. The segment map's base is SWREG71, JPEG's 8th luma
        // quantization register.
        regs.base_cabac_ctx().write_value(rec.0);
        regs.jpeg_quant_luma(7).write_value(rec.0);
        // The encoder writes the info of every macroblock there, MV_WRITE or not, and reads
        // that of the last frame back: the stream depends on it.
        regs.base_mv_write().write_value(self.mb_info);
        Ok((kind, header))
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
        regs.swreg16().write(|w| {
            w.set_pic_init_qp(self.cfg.qp);
            w.set_slice_alpha((SLICE_ALPHA_DIV2 as u8) & 0xF);
            w.set_slice_beta((SLICE_BETA_DIV2 as u8) & 0xF);
            w.set_chroma_qp((CHROMA_QP_OFFSET as u8) & 0x1F);
            w.set_idr_pic_id(self.idr_pic_id);
        });
        regs.swreg17().write(|w| {
            w.set_frame_num(frame_num);
            w.set_ip_prev_mode_favor(p.prev_mode_favor);
        });
        regs.swreg18().write(|w| {
            w.set_ip_intra16_favor(p.intra16_favor);
            w.set_inter4_restrict(self.level >= 31);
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
        regs.swreg25().write(|w| w.set_mad_threshold(16));
        regs.swreg237().write(|w| w.set_mad_threshold2(8));
        regs.swreg238().write(|w| w.set_mad_threshold3(4));
        regs.swreg27().write(|w| {
            w.set_qp(qp);
            w.set_min_qp(qp);
            w.set_max_qp(qp);
        });
        // Intra area and regions of interest outside the picture: disabled.
        regs.swreg56().write_value(pac::venc::regs::Swreg56(0xFFFF_FFFF));
        for i in 0..2 {
            regs.roi(i).write_value(pac::venc::regs::Roi(0xFFFF_FFFF));
        }
        regs.swreg36().write(|w| w.set_h264_long_term_penalty(p.long_term));
        regs.swreg62().write(|w| {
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
            w.set_mbrc_qp_delta_range(10);
            w.set_mb_rc_slice_qp_offset((slice_qp_offset(qp) as u8) & 0x3F);
        });
        regs.swreg410().write(|w| {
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
        b.put(66, 8); // profile_idc: baseline
        b.put(0b1110_0000, 8); // constraint_set0..2: constrained baseline
        b.put(self.level as u32, 8);
        b.ue(0); // seq_parameter_set_id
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
        b.put(0, 1); // entropy_coding_mode_flag: CAVLC
        b.put(0, 1); // bottom_field_pic_order_in_frame_present_flag
        b.ue(0); // num_slice_groups_minus1
        b.ue(0); // num_ref_idx_l0_default_active_minus1
        b.ue(0); // num_ref_idx_l1_default_active_minus1
        b.put(0, 1); // weighted_pred_flag
        b.put(0, 2); // weighted_bipred_idc
        b.se(self.cfg.qp as i32 - 26); // pic_init_qp_minus26
        b.se(0); // pic_init_qs_minus26
        b.se(CHROMA_QP_OFFSET);
        b.put(1, 1); // deblocking_filter_control_present_flag
        b.put(0, 1); // constrained_intra_pred_flag
        b.put(0, 1); // redundant_pic_cnt_present_flag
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
        let (kind, header) = self.mode.begin::<T>(kind, dst)?;
        let aligned = header & !7;
        input.write(T::regs());
        let result = run::<T>(self.mode.swreg14(kind)).await;
        self.mode.end::<T>(kind, result, dst, aligned)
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
    let status = wait::<T>().await;
    core::mem::forget(stop);
    finish::<T>(status)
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

/// `chroma_qp_index_offset` of the PPS.
const CHROMA_QP_OFFSET: i32 = 2;
/// Deblocking filter offsets of the slice headers, halved.
const SLICE_ALPHA_DIV2: i8 = -2;
const SLICE_BETA_DIV2: i8 = 3;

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
