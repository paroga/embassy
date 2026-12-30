//! Video encoder (VENC).
//!
//! The VENC of the STM32N6 encodes H.264 frames and JPEG pictures in hardware.
//!
//! [`Venc`] owns the peripheral, in a mode: [`JpegMode`], in which [`Venc::new_jpeg`] creates it.
//!
//! In JPEG mode, [`JpegMode`], it encodes baseline JPEG pictures, 4:2:0, with the standard Huffman
//! tables. It writes the JFIF header, and the encoder the scan and the EOI marker after it.
//!
//! The encoder's DMA must reach the input and output buffers: on the N6 it does not reach FLEXRAM
//! or the NPU cache RAM, and the RISAFs in front of the other RAMs must let it through, its writes
//! non-secure.
//!
//! With the `dcache` feature, the driver keeps the D-cache coherent with what the encoder reads
//! and writes; without it, they have to be in memory the D-cache doesn't cache. The output starts
//! at a multiple of 32 bytes, a cache line, so that no line holds both what it writes and
//! something else; the output is used up to a multiple of 32 bytes. A frame that is leaked, with
//! [`core::mem::forget`], leaves the encoder running, reading and writing buffers that are no
//! longer borrowed.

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
    /// The size or the quality is out of range.
    InvalidConfig,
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

/// The video encoder, in mode `M`: [`JpegMode`]. It owns the peripheral.
pub struct Venc<'d, T: Instance, M: Mode> {
    _peri: Peri<'d, T>,
    _mode: M,
}

trait SealedMode {
    /// Set up the registers of the mode, after a reset.
    fn init(&self, regs: Regs);
}

/// A mode of [`Venc`]: [`JpegMode`].
#[allow(private_bounds)]
pub trait Mode: SealedMode {}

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

impl<'d, T: Instance, M: Mode> Venc<'d, T, M> {
    /// Turn the encoder on in `mode`.
    fn start_mode(peri: Peri<'d, T>, mode: M) -> Self {
        enable::<T>();
        mode.init(T::regs());
        Self {
            _peri: peri,
            _mode: mode,
        }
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
