//! JPEG hardware codec.
//!
//! Encoder and decoder for the STM32 hardware JPEG peripheral (jpeg_v1).
//!
//! Both directions work on *MCU-ordered* pixel data, the layout the codec itself
//! consumes and produces: the image is split into MCUs (minimum coded units) in
//! raster order, and each MCU holds its 8×8 blocks back to back — the luma
//! blocks in raster order, then one Cb block, then one Cr block. [`ImageInfo`]
//! describes the geometry, and [`mcu_to_planar`] / [`planar_to_mcu`] convert to
//! and from planar Y/Cb/Cr with the CPU, [`mcu_to_nv12`] to NV12.
//!
//! Encode emits the JFIF/baseline JPEG header in software (using the standard
//! Annex K quantization and Huffman tables), then runs the codec for the
//! entropy-coded segment. Decode parses the header in software and in hardware
//! (`HDR=1`); a stream without Huffman tables, as many cameras send for Motion
//! JPEG, gets the standard Annex K tables inserted.
//!
//! Supported: baseline 8-bit `Grayscale` and `YCbCr` (4:4:4 / 4:2:2 / 4:2:0) of
//! any size, up to about 4 MB of DMA output (64 items of 65472 bytes). Sizes that aren't a multiple of the MCU size are padded to whole
//! MCUs: the decoder outputs whole MCUs, and the encoder takes whole MCUs and
//! writes the real size into the header. Progressive, 12-bit, RGB and CMYK
//! return [`Error::Unsupported`].
//!
//! [`Jpeg::new`] reads the output FIFO with DMA, writes the encode input with
//! DMA and the decode input from the JPEG interrupt, and awaits the codec's
//! end-of-conversion interrupt. Images larger than one DMA block work.
//!
//! With the `dcache` feature, the driver cleans and invalidates the D-cache lines
//! of the buffers it hands to the DMA. The buffers it writes (`dst` and `ring`)
//! should then start and end at a 32-byte line: what the CPU writes next to them
//! in a shared line during the transfer could overwrite the DMA's data.
//!
//! For setups where DMA channels are scarce, [`Jpeg::new_blocking`] constructs
//! the driver without DMA channels (and without the JPEG interrupt). Pair it
//! with [`Jpeg::encode_blocking`] / [`Jpeg::decode_blocking`], which busy-wait
//! on the codec FIFO flags.

use core::marker::PhantomData;
use core::sync::atomic::{AtomicPtr, AtomicU32, AtomicUsize, Ordering};

use critical_section::CriticalSection;
use embassy_futures::select::{Either, select};
use embassy_hal_internal::{Peri, PeripheralType};
use embassy_sync::waitqueue::AtomicWaker;

use crate::dma::{
    ChannelAndRequest, ItemConfig, LinearItem, LinkedListItem, LinkedListTransfer, Table, TransferOptions,
};
use crate::interrupt::typelevel::Interrupt;
use crate::mode::{Async, Blocking, Mode};
use crate::pac::jpeg::vals::Colorspace;
use crate::{dcache, interrupt, pac, peripherals, rcc};

const DC_HUFF_TABLE_SIZE: usize = 12;
const AC_HUFF_TABLE_SIZE: usize = 162;

/// Registers per quantization table in `QMEM`: 64 coefficients, 4 per register.
const QMEM_TABLE_REGS: usize = 16;
/// Registers per AC table in `HUFFENC_AC`: 162 codes and 14 internal entries, 2 per register.
const HUFFENC_AC_TABLE_REGS: usize = 88;
/// Registers per DC table in `HUFFENC_DC`: 12 codes and 4 fill entries, 2 per register.
const HUFFENC_DC_TABLE_REGS: usize = 8;

/// Words in each codec FIFO.
const FIFO_WORDS: usize = 8;

/// Words per DMA burst: a whole FIFO. See [`dma_options`].
const BURST_WORDS: usize = FIFO_WORDS;

/// Words per output linked-list item: the largest multiple of an 8×8 block
/// (64 bytes) that fits the 16-bit block size.
const CHUNK_WORDS: usize = 0xFFFF / 64 * 16;
/// Parts an image may be split into for [`Jpeg::decode_parts`] and [`Jpeg::encode_parts`].
pub const MAX_PARTS: usize = 4;

/// Words of the staged stream header, see [`Stage`].
const STAGE_WORDS: usize = 320;

/// Length of the four standard Huffman table segments in [`default_dht`].
const DEFAULT_DHT_LEN: usize = 2 * (5 + 16 + DC_HUFF_TABLE_SIZE) + 2 * (5 + 16 + AC_HUFF_TABLE_SIZE);

static JPEG_WAKER: AtomicWaker = AtomicWaker::new();

/// The words [`feed_input`] has left to write.
static FEED_PTR: AtomicPtr<u32> = AtomicPtr::new(core::ptr::null_mut());
static FEED_LEN: AtomicUsize = AtomicUsize::new(0);

/// MCUs - 1 of the image being decoded, see [`fix_nmcu`].
static DECODE_NMCU: AtomicU32 = AtomicU32::new(0);

/// JPEG codec interrupt handler.
pub struct InterruptHandler<T: Instance> {
    _marker: PhantomData<T>,
}

impl<T: Instance> interrupt::typelevel::Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        let regs = T::regs();
        let sr = regs.jpeg_sr().read();
        let cr = regs.jpeg_cr().read();
        // Disable the events that fired; the task re-enables them while it waits.
        // The flags stay set until the task clears or handles them.
        if cr.iftie() {
            critical_section::with(|cs| feed_isr::<T>(cs, sr));
        }
        if sr.hpdf() && cr.hpdie() {
            regs.jpeg_cr().modify(|w| w.set_hpdie(false));
            fix_nmcu::<T>();
        }
        let eoc = sr.eocf() && cr.eocie();
        let ofne = sr.ofnef() && cr.ofneie();
        if eoc || ofne {
            regs.jpeg_cr().modify(|w| {
                if eoc {
                    w.set_eocie(false);
                }
                if ofne {
                    w.set_ofneie(false);
                }
            });
            JPEG_WAKER.wake();
        }
    }
}

/// Color space.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ColorSpace {
    /// Single-component luminance.
    Grayscale,
    /// Three-component YCbCr (Y, Cb, Cr planes).
    YCbCr,
}

/// Chroma subsampling for YCbCr color space. Ignored for grayscale.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ChromaSubsampling {
    /// 4:4:4 — no subsampling, MCU is 8×8.
    S444,
    /// 4:2:2 — chroma horizontally subsampled by 2, MCU is 16×8.
    S422,
    /// 4:2:0 — chroma horizontally and vertically subsampled by 2, MCU is 16×16.
    S420,
}

/// Image size and format, and the geometry of its MCU-ordered pixel data.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ImageInfo {
    /// Image width in pixels.
    pub width: u16,
    /// Image height in pixels.
    pub height: u16,
    /// Color space.
    pub color_space: ColorSpace,
    /// Chroma subsampling. Ignored for `Grayscale`.
    pub subsampling: ChromaSubsampling,
}

impl ImageInfo {
    /// Read the image info from the header of a JPEG stream.
    pub fn parse(jpeg: &[u8]) -> Result<Self, Error> {
        Ok(parse_header(jpeg)?.info)
    }

    /// Luma blocks per MCU, horizontally and vertically.
    const fn luma_blocks(&self) -> (usize, usize) {
        match (self.color_space, self.subsampling) {
            (ColorSpace::Grayscale, _) | (ColorSpace::YCbCr, ChromaSubsampling::S444) => (1, 1),
            (ColorSpace::YCbCr, ChromaSubsampling::S422) => (2, 1),
            (ColorSpace::YCbCr, ChromaSubsampling::S420) => (2, 2),
        }
    }

    /// MCU width in pixels.
    pub const fn mcu_width(&self) -> usize {
        self.luma_blocks().0 * 8
    }

    /// MCU height in pixels.
    pub const fn mcu_height(&self) -> usize {
        self.luma_blocks().1 * 8
    }

    /// MCUs per row.
    pub const fn mcus_x(&self) -> usize {
        (self.width as usize).div_ceil(self.mcu_width())
    }

    /// MCU rows.
    pub const fn mcus_y(&self) -> usize {
        (self.height as usize).div_ceil(self.mcu_height())
    }

    /// Bytes of one MCU.
    pub const fn mcu_len(&self) -> usize {
        let (h, v) = self.luma_blocks();
        let chroma = match self.color_space {
            ColorSpace::Grayscale => 0,
            ColorSpace::YCbCr => 2,
        };
        (h * v + chroma) * 64
    }

    /// Bytes of one MCU row.
    pub const fn mcu_row_len(&self) -> usize {
        self.mcus_x() * self.mcu_len()
    }

    /// Bytes of the whole MCU-ordered image.
    pub const fn mcu_buffer_len(&self) -> usize {
        self.mcus_y() * self.mcu_row_len()
    }

    /// [`Error::Unsupported`] if [`mcu_buffer_len`](Self::mcu_buffer_len) overflows.
    fn check_len(&self) -> Result<(), Error> {
        let len = self.mcus_y() as u64 * self.mcu_row_len() as u64;
        if len > isize::MAX as u64 {
            return Err(Error::Unsupported);
        }
        Ok(())
    }

    /// Width and height of the Cb and Cr planes: the luma size divided by the
    /// subsampling, rounded up. `(0, 0)` for grayscale.
    pub const fn chroma_size(&self) -> (usize, usize) {
        let (h, v) = self.luma_blocks();
        match self.color_space {
            ColorSpace::Grayscale => (0, 0),
            ColorSpace::YCbCr => ((self.width as usize).div_ceil(h), (self.height as usize).div_ceil(v)),
        }
    }

    /// Offset of the luma sample of pixel `(x, y)` in MCU-ordered data, to
    /// draw on a decoded image before encoding it again. `x` and `y` must be
    /// below the size in whole MCUs.
    pub const fn luma_offset(&self, x: usize, y: usize) -> usize {
        let (h, _) = self.luma_blocks();
        let (mw, mh) = (self.mcu_width(), self.mcu_height());
        let mcu = (y / mh) * self.mcus_x() + x / mw;
        let block = (y % mh) / 8 * h + (x % mw) / 8;
        mcu * self.mcu_len() + block * 64 + (y % 8) * 8 + x % 8
    }

    /// Offset of the Cb sample covering pixel `(x, y)` in MCU-ordered data; the
    /// Cr sample follows 64 bytes later. Like [`luma_offset`](Self::luma_offset),
    /// for YCbCr only.
    pub const fn chroma_offset(&self, x: usize, y: usize) -> usize {
        let (h, v) = self.luma_blocks();
        let (mw, mh) = (self.mcu_width(), self.mcu_height());
        let mcu = (y / mh) * self.mcus_x() + x / mw;
        let (cx, cy) = ((x % mw) / h, (y % mh) / v);
        mcu * self.mcu_len() + h * v * 64 + cy * 8 + cx
    }
}

/// Encode parameters.
pub struct EncodeConfig {
    /// Image width in pixels.
    pub width: u16,
    /// Image height in pixels.
    pub height: u16,
    /// Color space.
    pub color_space: ColorSpace,
    /// Chroma subsampling. Ignored for `Grayscale`.
    pub subsampling: ChromaSubsampling,
    /// Quality 1..=100. 50 corresponds to the unmodified Annex K tables.
    pub quality: u8,
}

impl EncodeConfig {
    /// The image geometry.
    pub const fn image(&self) -> ImageInfo {
        ImageInfo {
            width: self.width,
            height: self.height,
            color_space: self.color_space,
            subsampling: self.subsampling,
        }
    }
}

/// Planar Y/Cb/Cr pixels, for [`planar_to_mcu`] and [`Jpeg::encode_planar`].
///
/// Rows are tightly packed: the luma stride is the image width, the chroma
/// stride the chroma width of [`ImageInfo::chroma_size`].
pub struct PlanarYCbCr<'a> {
    /// Luma plane, `width × height` bytes.
    pub y: &'a [u8],
    /// Cb plane, sized per [`ImageInfo::chroma_size`]. Unused for grayscale.
    pub cb: &'a [u8],
    /// Cr plane, sized per [`ImageInfo::chroma_size`]. Unused for grayscale.
    pub cr: &'a [u8],
}

/// Planar Y/Cb/Cr output of [`mcu_to_planar`]. Same layout as [`PlanarYCbCr`].
pub struct PlanarYCbCrMut<'a> {
    /// Luma plane, `width × height` bytes.
    pub y: &'a mut [u8],
    /// Cb plane, sized per [`ImageInfo::chroma_size`]. Unused for grayscale.
    pub cb: &'a mut [u8],
    /// Cr plane, sized per [`ImageInfo::chroma_size`]. Unused for grayscale.
    pub cr: &'a mut [u8],
}

/// JPEG driver errors.
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// Output buffer is smaller than the produced JPEG / decoded image.
    OutputTooSmall,
    /// Input ended before the codec consumed enough data to finish.
    InputTruncated,
    /// JPEG features that aren't supported (progressive, 12-bit, RGB/CMYK source, etc).
    Unsupported,
    /// The JPEG stream is malformed, or decodes to a different size than its header says.
    InvalidData,
    /// Parameters are invalid (zero dimensions, out-of-range quality, mismatched
    /// or misaligned buffers, etc).
    InvalidConfig,
}

/// JPEG codec driver.
pub struct Jpeg<'d, T: Instance, M: Mode> {
    _peripheral: Peri<'d, T>,
    indma: M::IfAsync<ChannelAndRequest<'d>>,
    outdma: M::IfAsync<ChannelAndRequest<'d>>,
    _marker: PhantomData<M>,
}

impl<'d, T: Instance> Jpeg<'d, T, Async> {
    /// Create a new JPEG driver with DMA-driven async encode/decode.
    ///
    /// On the N6, use HPDMA1 channels 12-15 when they are free: their 64-byte
    /// FIFO allows the 32-byte bursts the driver asks for. Channels 0-11 have a
    /// 16-byte FIFO, which splits them into 8-byte bursts: a 1280x720 encode then
    /// takes about 16 ms instead of 7.5 ms.
    pub fn new<DIn: DmaIn<T>, DOut: DmaOut<T>>(
        peri: Peri<'d, T>,
        indma: Peri<'d, DIn>,
        outdma: Peri<'d, DOut>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>>
        + interrupt::typelevel::Binding<DIn::Interrupt, crate::dma::InterruptHandler<DIn>>
        + interrupt::typelevel::Binding<DOut::Interrupt, crate::dma::InterruptHandler<DOut>>
        + 'd,
    ) -> Self {
        Self::init_peripheral();

        let indma = new_dma_nonopt!(indma, _irq);
        let outdma = new_dma_nonopt!(outdma, _irq);

        T::Interrupt::unpend();
        unsafe { T::Interrupt::enable() };

        Self {
            _peripheral: peri,
            indma,
            outdma,
            _marker: PhantomData,
        }
    }
}

impl<'d, T: Instance> Jpeg<'d, T, Blocking> {
    /// Create a new JPEG driver without DMA channels for blocking-only use.
    ///
    /// Pair with [`encode_blocking`](Self::encode_blocking) /
    /// [`decode_blocking`](Self::decode_blocking). Saves two DMA channels and
    /// the JPEG interrupt slot at the cost of busy-waiting on the FIFOs.
    pub fn new_blocking(peri: Peri<'d, T>) -> Self {
        Self::init_peripheral();
        Self {
            _peripheral: peri,
            indma: (),
            outdma: (),
            _marker: PhantomData,
        }
    }
}

impl<'d, T: Instance, M: Mode> Jpeg<'d, T, M> {
    fn init_peripheral() {
        rcc::enable_and_reset::<T>();

        // Per ST HAL: turn on JCEN, then stop the codec and reset its FIFOs,
        // interrupts and flags. The HUFFENC/QMEM RAMs are only writable while JCEN=1.
        // Right after the reset the codec may drop the write (seen on the N6,
        // depending on the code before it): write until it takes.
        let regs = T::regs();
        for _ in 0..100 {
            regs.jpeg_cr().write(|w| w.set_jcen(true));
            if regs.jpeg_cr().read().jcen() {
                break;
            }
        }
        stop_codec::<T>();

        // Load the standard Annex K Huffman encoding tables once. They are
        // constant across all encodes, so we don't reload per call.
        load_huffenc::<T>();
    }
}

impl<'d, T: Instance> Jpeg<'d, T, Async> {
    /// Encode a raw, MCU-ordered pixel buffer into a JPEG (with full JFIF header) in `dst`.
    ///
    /// `src` holds [`ImageInfo::mcu_buffer_len`] bytes of MCU-ordered pixels for
    /// `cfg.image()` and must be 4-byte aligned. Returns the number of bytes
    /// written to `dst`.
    pub async fn encode(&mut self, src: &[u8], cfg: &EncodeConfig, dst: &mut [u8]) -> Result<usize, Error> {
        self.encode_parts(&[src], cfg, dst).await
    }

    /// [`encode`](Jpeg::encode) an MCU-ordered image that is split over several
    /// buffers, for an image that no single RAM block holds.
    ///
    /// The parts follow each other in the image, and together hold
    /// [`ImageInfo::mcu_buffer_len`] bytes. Each must be 4-byte aligned and hold
    /// whole MCUs ([`ImageInfo::mcu_len`] bytes each), all but the last an even number of them
    /// for grayscale and 4:4:4. At most [`MAX_PARTS`].
    pub async fn encode_parts(&mut self, src: &[&[u8]], cfg: &EncodeConfig, dst: &mut [u8]) -> Result<usize, Error> {
        validate_encode(src, cfg)?;
        let header_len = emit_jfif_header(cfg, dst)?;
        let (payload_at, payload) = payload_words(dst, header_len, BURST_WORDS)?;

        configure_encode::<T>(cfg);
        let _stop = StopOnDrop::<T>::new();

        for part in src {
            dcache::clean_raw_parts(part.as_ptr(), part.len());
        }
        dcache::clean_invalidate_raw_parts(payload.as_ptr() as *const u8, payload.len() * 4);
        T::regs().jpeg_confr0().write(|w| w.set_start(true));

        let step = input_step(&cfg.image()) / 4;
        let indma = &mut self.indma;
        let input = async {
            for part in src {
                write_input::<T>(indma, words(part), step).await;
            }
            core::future::pending::<()>().await
        };
        let mut out = [payload];
        let output = read_output::<T>(&mut self.outdma, &mut out);
        let words = match select(output, input).await {
            Either::First(r) => r?,
            Either::Second(()) => unreachable!(),
        };
        Ok(finish_encode(dst, header_len, payload_at, words * 4))
    }

    /// Encode planar Y/Cb/Cr into a JPEG. The driver shuffles `planes` into MCU
    /// order in `scratch` (at least [`ImageInfo::mcu_buffer_len`] bytes, 4-byte
    /// aligned), then runs [`encode`](Jpeg::encode).
    pub async fn encode_planar(
        &mut self,
        planes: PlanarYCbCr<'_>,
        scratch: &mut [u8],
        cfg: &EncodeConfig,
        dst: &mut [u8],
    ) -> Result<usize, Error> {
        let len = cfg.image().mcu_buffer_len();
        let scratch = scratch.get_mut(..len).ok_or(Error::InvalidConfig)?;
        planar_to_mcu(&cfg.image(), planes, scratch)?;
        self.encode(scratch, cfg, dst).await
    }

    /// Decode a baseline JPEG into MCU-ordered pixels.
    ///
    /// `dst` must be 4-byte aligned and hold at least
    /// [`ImageInfo::mcu_buffer_len`] bytes for the image (see
    /// [`ImageInfo::parse`]). `src` may have any alignment and length; bytes
    /// after the end-of-image marker are ignored. Returns the image info.
    ///
    /// On damaged entropy-coded data the codec may never signal the end: use a
    /// timeout for input that isn't trusted. Dropping the future stops the codec.
    pub async fn decode(&mut self, src: &[u8], dst: &mut [u8]) -> Result<ImageInfo, Error> {
        self.decode_parts(src, &mut [dst]).await
    }

    /// [`decode`](Jpeg::decode) into an MCU-ordered image that is split over
    /// several buffers, for an image that no single RAM block holds.
    ///
    /// The image fills the parts in order. Each part must be 4-byte aligned, and all but the one
    /// that the image ends in a multiple of 32 bytes; together they must hold at least
    /// [`ImageInfo::mcu_buffer_len`] bytes. At most [`MAX_PARTS`]. To encode the
    /// image again with [`encode_parts`](Jpeg::encode_parts), size the parts as that needs.
    pub async fn decode_parts(&mut self, src: &[u8], dst: &mut [&mut [u8]]) -> Result<ImageInfo, Error> {
        let header = parse_header(src)?;
        let info = header.info;
        let mut out = decode_dst(dst, &info)?;

        let stage = stage_header(src, &header)?;
        let body = words(&src[stage.src_at..]);
        let tail: heapless::Vec<u32, 2> = tail_words(&src[stage.src_at + body.len() * 4..]).collect();
        for part in out.iter() {
            dcache::clean_invalidate_raw_parts(part.as_ptr() as *const u8, part.len() * 4);
        }

        start_decode::<T>(&info, true);
        let _stop = StopOnDrop::<T>::new();
        // The input goes through the interrupt handler: with DMA, the codec
        // stops requesting input after the first DMA transfer of a decode.
        let input = async {
            for part in [&stage.words[..stage.len], body, &tail] {
                feed_input::<T>(part).await;
            }
            core::future::pending::<()>().await;
        };
        let output = read_output::<T>(&mut self.outdma, &mut out);
        let words = match select(output, input).await {
            // More output than the header's size.
            Either::First(Err(Error::OutputTooSmall)) => return Err(Error::InvalidData),
            Either::First(r) => r?,
            Either::Second(()) => unreachable!(),
        };
        check_decoded(&info, words)
    }

    /// [`decode`](Jpeg::decode) through a ring of MCU rows, for an image that the RAM doesn't
    /// hold whole: `consume` gets each MCU row in turn, its number and its pixels, as soon as
    /// the codec has written it, and the codec waits while the ring is full.
    ///
    /// `ring` must be 4-byte aligned and hold at least two MCU rows of the image, see
    /// [`ImageInfo::mcu_row_len`]; with more, the codec runs further ahead of `consume`. An MCU
    /// row may be at most 65472 bytes: 2720 pixels wide in 4:2:0. Returns the image info, after
    /// the last row is consumed.
    pub async fn decode_rows(
        &mut self,
        src: &[u8],
        ring: &mut [u8],
        mut consume: impl AsyncFnMut(usize, &[u8]),
    ) -> Result<ImageInfo, Error> {
        use core::cell::Cell;

        use embassy_sync::blocking_mutex::raw::NoopRawMutex;
        use embassy_sync::signal::Signal;

        let header = parse_header(src)?;
        let info = header.info;
        let row_len = info.mcu_row_len();
        let slots = ring.len() / row_len;
        if slots < 2 || !(ring.as_ptr() as usize).is_multiple_of(4) {
            return Err(Error::InvalidConfig);
        }
        if row_len / 4 > CHUNK_WORDS {
            return Err(Error::Unsupported);
        }
        let stage = stage_header(src, &header)?;
        let body = words(&src[stage.src_at..]);
        let tail: heapless::Vec<u32, 2> = tail_words(&src[stage.src_at + body.len() * 4..]).collect();
        dcache::clean_invalidate_raw_parts(ring.as_ptr(), slots * row_len);

        start_decode::<T>(&info, true);
        let _stop = StopOnDrop::<T>::new();
        let input = async {
            for part in [&stage.words[..stage.len], body, &tail] {
                feed_input::<T>(part).await;
            }
            core::future::pending::<()>().await;
        };

        // The DMA reads one row at a time into a free slot, the codec waiting in between, while
        // `consume` takes the rows written. The slots don't overlap: each is borrowed apart.
        let rows = info.mcus_y();
        let base = ring.as_mut_ptr();
        let slot = |row: usize| unsafe { base.add(row % slots * row_len) };
        let (produced, consumed) = (Cell::new(0), Cell::new(0));
        let (row_ready, slot_free) = (Signal::<NoopRawMutex, ()>::new(), Signal::<NoopRawMutex, ()>::new());
        let dma = &mut self.outdma;
        let producer = async {
            for row in 0..rows {
                while row >= consumed.get() + slots {
                    slot_free.wait().await;
                }
                let dst = unsafe { core::slice::from_raw_parts_mut(slot(row).cast::<u32>(), row_len / 4) };
                let n = read_output_row::<T>(dma, dst, row + 1 == rows).await?;
                if n != row_len / 4 {
                    return Err(Error::InputTruncated);
                }
                produced.set(row + 1);
                row_ready.signal(());
            }
            Ok(())
        };
        let consumer = async {
            for row in 0..rows {
                while row >= produced.get() {
                    row_ready.wait().await;
                }
                consume(row, unsafe { core::slice::from_raw_parts(slot(row), row_len) }).await;
                consumed.set(row + 1);
                slot_free.signal(());
            }
        };
        let output = async {
            let mut producer = core::pin::pin!(producer);
            let mut consumer = core::pin::pin!(consumer);
            match select(&mut producer, &mut consumer).await {
                Either::First(Err(e)) => Err(e),
                Either::First(Ok(())) => {
                    consumer.await;
                    Ok(())
                }
                // The consumer ends after the last row, which the producer has read.
                Either::Second(()) => Ok(()),
            }
        };
        match select(output, input).await {
            Either::First(r) => r.map(|()| info),
            Either::Second(()) => unreachable!(),
        }
    }
}

impl<'d, T: Instance, M: Mode> Jpeg<'d, T, M> {
    /// Blocking variant of [`encode`](Jpeg::encode) — drives the codec FIFOs
    /// with the CPU. Available in both [`Async`] and [`Blocking`] modes.
    pub fn encode_blocking(&mut self, src: &[u8], cfg: &EncodeConfig, dst: &mut [u8]) -> Result<usize, Error> {
        validate_encode(&[src], cfg)?;
        let header_len = emit_jfif_header(cfg, dst)?;
        let (payload_at, payload) = payload_words(dst, header_len, 1)?;

        configure_encode::<T>(cfg);
        let _stop = StopOnDrop::<T>::new();
        T::regs().jpeg_confr0().write(|w| w.set_start(true));

        let mut input = words(src).iter().copied();
        let words = run_blocking::<T>(|| input.next(), payload)?;
        Ok(finish_encode(dst, header_len, payload_at, words * 4))
    }

    /// Blocking variant of [`decode`](Jpeg::decode). Available in both
    /// [`Async`] and [`Blocking`] modes.
    pub fn decode_blocking(&mut self, src: &[u8], dst: &mut [u8]) -> Result<ImageInfo, Error> {
        let header = parse_header(src)?;
        let info = header.info;
        let mut parts = [dst];
        let mut out = decode_dst(&mut parts, &info)?;
        let out = out.pop().ok_or(Error::InvalidConfig)?;

        let stage = stage_header(src, &header)?;
        let mut input = stage.words[..stage.len]
            .iter()
            .copied()
            .chain(tail_words(&src[stage.src_at..]));

        start_decode::<T>(&info, false);
        let _stop = StopOnDrop::<T>::new();
        let words = run_blocking::<T>(|| input.next(), out).map_err(|e| match e {
            Error::OutputTooSmall => Error::InvalidData,
            e => e,
        })?;
        check_decoded(&info, words)
    }
}

// ===== Codec orchestration =====

/// Stops the codec when dropped, also when an operation is cancelled.
struct StopOnDrop<T: Instance>(PhantomData<T>);

impl<T: Instance> StopOnDrop<T> {
    fn new() -> Self {
        Self(PhantomData)
    }
}

impl<T: Instance> Drop for StopOnDrop<T> {
    fn drop(&mut self) {
        stop_codec::<T>();
    }
}

/// Stop the codec, mask its interrupts and DMA requests, flush both FIFOs and
/// clear the flags, as ST HAL `JPEG_Init_Process` does.
fn stop_codec<T: Instance>() {
    let regs = T::regs();
    FEED_LEN.store(0, Ordering::Release);
    regs.jpeg_confr0().write(|w| w.set_start(false));
    regs.jpeg_cr().modify(|w| {
        w.set_iftie(false);
        w.set_ifnfie(false);
        w.set_oftie(false);
        w.set_ofneie(false);
        w.set_eocie(false);
        w.set_hpdie(false);
        w.set_idmaen(false);
        w.set_odmaen(false);
        w.set_iff(true);
        w.set_off(true);
    });
    regs.jpeg_cfr().write(|w| {
        w.set_ceocf(true);
        w.set_chpdf(true);
    });
}

/// Start decoding an image. With `irq`, the header-parsed interrupt calls
/// [`fix_nmcu`].
fn start_decode<T: Instance>(info: &ImageInfo, irq: bool) {
    stop_codec::<T>();
    DECODE_NMCU.store((info.mcus_x() * info.mcus_y() - 1) as u32, Ordering::Relaxed);
    let regs = T::regs();
    regs.jpeg_confr1().write(|w| {
        w.set_de(true);
        w.set_hdr(true);
    });
    regs.jpeg_cr().modify(|w| w.set_hpdie(irq));
    regs.jpeg_confr0().write(|w| w.set_start(true));
}

/// Correct the MCU count the header parser derived from the image size.
///
/// The parser sets NMCU to `width × height / MCU pixels - 1`, which is short
/// when the size isn't a multiple of the MCU size. The codec then stops
/// requesting input DMA after that many MCUs (CPU-fed input is unaffected).
fn fix_nmcu<T: Instance>() {
    let nmcu = DECODE_NMCU.load(Ordering::Relaxed);
    T::regs().jpeg_confr2().write(|w| w.set_nmcu(nmcu));
}

fn dir_ptr<T: Instance>() -> *mut u32 {
    T::regs().jpeg_dir().as_ptr() as *mut u32
}

fn dor_ptr<T: Instance>() -> *mut u32 {
    T::regs().jpeg_dor().as_ptr() as *mut u32
}

fn dma_options() -> TransferOptions {
    // RM0486 46.3.3 describes 16-byte bursts on the 32-byte FIFOs, but the
    // codec stalls after a few of them, in both directions; 32-byte bursts
    // work. On N6 the codec sits behind RISAF, so the DMA transactions need
    // SSEC=DSEC=1.
    TransferOptions {
        priority: crate::dma::Priority::High,
        #[cfg(stm32n6)]
        secure: true,
        burst_length: crate::dma::Burst::_8Beats,
        ..Default::default()
    }
}

/// View a word-aligned byte slice as words. Trailing bytes are ignored.
fn words(bytes: &[u8]) -> &[u32] {
    debug_assert!((bytes.as_ptr() as usize).is_multiple_of(4));
    unsafe { core::slice::from_raw_parts(bytes.as_ptr() as *const u32, bytes.len() / 4) }
}

fn words_mut(bytes: &mut [u8]) -> &mut [u32] {
    debug_assert!((bytes.as_ptr() as usize).is_multiple_of(4));
    unsafe { core::slice::from_raw_parts_mut(bytes.as_mut_ptr() as *mut u32, bytes.len() / 4) }
}

/// Packs a byte stream into the little-endian words the codec reads.
#[derive(Default)]
struct Packer {
    word: u32,
    len: u8,
}

impl Packer {
    fn push(&mut self, b: u8) -> Option<u32> {
        self.word |= (b as u32) << (8 * self.len);
        self.len += 1;
        if self.len == 4 { self.flush() } else { None }
    }

    /// Take the pending bytes, zero-padded to a word.
    fn flush(&mut self) -> Option<u32> {
        let word = (self.len > 0).then_some(self.word);
        *self = Self::default();
        word
    }
}

/// Write `words` to the input FIFO from the interrupt handler, which fills
/// the FIFO whenever it is empty (IFTF).
async fn feed_input<T: Instance>(words: &[u32]) {
    if words.is_empty() {
        return;
    }
    FEED_PTR.store(words.as_ptr() as *mut u32, Ordering::Relaxed);
    FEED_LEN.store(words.len(), Ordering::Release);
    T::regs().jpeg_cr().modify(|w| w.set_iftie(true));
    core::future::poll_fn(|cx| {
        JPEG_WAKER.register(cx.waker());
        if FEED_LEN.load(Ordering::Acquire) == 0 {
            core::task::Poll::Ready(())
        } else {
            core::task::Poll::Pending
        }
    })
    .await;
}

/// The interrupt side of [`feed_input`]. In a critical section, as a task of higher priority than
/// the interrupt could queue more input meanwhile, or stop the codec.
fn feed_isr<T: Instance>(_cs: CriticalSection<'_>, sr: pac::jpeg::regs::JpegSr) {
    let regs = T::regs();
    let mut ptr = FEED_PTR.load(Ordering::Relaxed);
    let mut len = FEED_LEN.load(Ordering::Acquire);
    // IFTF means that a whole FIFO (8 words) is free: write that much without
    // reading the status for each word, which costs a bus round trip. `sr` is
    // the status the interrupt handler read.
    if len > 0 && sr.iftf() {
        let n = len.min(FIFO_WORDS);
        for _ in 0..n {
            // SAFETY: `feed_input` keeps the words alive while `len` is nonzero
            // and IFTIE is set; cancelling it stops the codec, which clears both.
            regs.jpeg_dir().write(|w| w.set_datain(unsafe { ptr.read() }));
            ptr = ptr.wrapping_add(1);
        }
        len -= n;
    }
    FEED_PTR.store(ptr, Ordering::Relaxed);
    FEED_LEN.store(len, Ordering::Release);
    if len == 0 {
        regs.jpeg_cr().modify(|w| w.set_iftie(false));
        JPEG_WAKER.wake();
    }
}

/// Wait for the end of conversion, or for output nobody reads.
async fn wait_eoc_or_output<T: Instance>(output: bool) -> pac::jpeg::regs::JpegSr {
    let regs = T::regs();
    core::future::poll_fn(|cx| {
        JPEG_WAKER.register(cx.waker());
        let sr = regs.jpeg_sr().read();
        if sr.eocf() || (output && sr.ofnef()) {
            core::task::Poll::Ready(sr)
        } else {
            regs.jpeg_cr().modify(|w| {
                w.set_eocie(true);
                w.set_ofneie(output);
            });
            core::task::Poll::Pending
        }
    })
    .await
}

/// The bytes that the input DMA transfers must be a multiple of, but for the last: whole MCUs, and
/// whole 128 bytes, without which the codec doesn't request the next transfer (seen on the N6).
const fn input_step(info: &ImageInfo) -> usize {
    let mcu = info.mcu_len();
    if mcu.is_multiple_of(128) { mcu } else { 2 * mcu }
}

/// Write `src` to the input FIFO with DMA.
///
/// Each transfer but the last must be a multiple of `step` words, [`input_step`] in bytes, and the
/// next one must start with a fresh request (IDMAEN cleared and set again): the codec stops
/// requesting input otherwise, also when the channel moves on to the next linked-list item by
/// itself.
async fn write_input<T: Instance>(dma: &mut ChannelAndRequest<'_>, src: &[u32], step: usize) {
    let chunk = 0xFFFF / 4 / step * step;
    for c in src.chunks(chunk) {
        let xfer = unsafe { dma.write(c, dir_ptr::<T>(), dma_options()) };
        T::regs().jpeg_cr().modify(|w| w.set_idmaen(true));
        xfer.await;
        T::regs().jpeg_cr().modify(|w| w.set_idmaen(false));
    }
}

/// Move the codec output into `dst`, the parts one after the other, with DMA
/// until the end of conversion. Returns the number of words written, or
/// [`Error::OutputTooSmall`] if the codec has more.
///
/// One linked-list transfer covers all of `dst`: the codec doesn't raise its
/// request again for a transfer started after the previous one ended, unless
/// ODMAEN is cleared and set between them, as [`read_output_row`] does.
///
/// `dst` must be cleaned from the D-cache before; it is invalidated here.
async fn read_output<T: Instance>(dma: &mut ChannelAndRequest<'_>, dst: &mut [&mut [u32]]) -> Result<usize, Error> {
    let total: usize = dst.iter().map(|p| p.len()).sum();
    let mut chain = Chain::new();
    chain.read::<T>(dma.request, dst)?;
    // The DMA fetches the items from memory.
    dcache::clean_value(&chain);
    let dar = dma.channel.destination_register();
    let mut xfer = unsafe { dma.channel.linked_list(&mut chain.0, dma_options()) };
    T::regs().jpeg_cr().modify(|w| w.set_odmaen(true));
    let r = select(&mut xfer, wait_eoc_or_output::<T>(false)).await;
    T::regs().jpeg_cr().modify(|w| w.set_odmaen(false));
    match r {
        Either::First(()) => {
            drop(xfer);
            for part in dst.iter() {
                dcache::written_raw_parts(part.as_ptr() as *const u8, part.len() * 4);
            }
            // `dst` is full: fine if the codec ends without more output.
            let sr = wait_eoc_or_output::<T>(true).await;
            if sr.ofnef() {
                Err(Error::OutputTooSmall)
            } else {
                Ok(total)
            }
        }
        Either::Second(_) => {
            // The codec is done, and its FIFO may hold less than a burst: read
            // the rest with the CPU, once the DMA has stopped.
            let at = stop_output(&mut xfer, dar);
            drop(xfer);
            // The words before the destination address, over all parts.
            let mut done = 0;
            for part in dst.iter() {
                let start = part.as_ptr() as usize;
                if let Some(at) = at
                    && (start..=start + part.len() * 4).contains(&at)
                {
                    done += (at - start) / 4;
                    break;
                }
                done += part.len();
            }
            // Before the CPU writes the rest.
            let mut left = done;
            for part in dst.iter() {
                let n = left.min(part.len());
                dcache::written_raw_parts(part.as_ptr() as *const u8, n * 4);
                left -= n;
            }
            drain_output_parts::<T>(dst, done)
        }
    }
}

/// With the codec's DMA requests off, stop the DMA. Returns the address it got to, `None` if it was
/// done with the whole transfer.
///
/// A channel that is paused finishes its burst, but may keep what it has read in its FIFO, which
/// would be lost: it then goes on until that is written.
fn stop_output(xfer: &mut LinkedListTransfer<'_>, dar: *const u32) -> Option<usize> {
    loop {
        xfer.request_pause();
        while xfer.is_running() {}
        if !xfer.is_paused() {
            return None;
        }
        if xfer.fifo_empty() {
            return Some(unsafe { dar.read_volatile() } as usize);
        }
        xfer.resume_paused();
        while xfer.is_running() && !xfer.fifo_empty() {}
    }
}

/// Read the output FIFO into `dst`, one MCU row of [`Jpeg::decode_rows`], with the D-cache
/// lines of `dst` dropped. Returns the words read: fewer if the codec ended before. If `last`,
/// the codec must end after it.
async fn read_output_row<T: Instance>(
    dma: &mut ChannelAndRequest<'_>,
    dst: &mut [u32],
    last: bool,
) -> Result<usize, Error> {
    if dst.len() > CHUNK_WORDS {
        return Err(Error::Unsupported);
    }
    let mut chain = RowChain(Table::new([output_item::<T>(dma.request, dst)]));
    dcache::clean_value(&chain);
    let dar = dma.channel.destination_register();
    // The end of the item interrupts: the codec doesn't, as it waits for the next row.
    let options = TransferOptions {
        complete_transfer_ir: true,
        ..dma_options()
    };
    let mut xfer = unsafe { dma.channel.linked_list(&mut chain.0, options) };
    T::regs().jpeg_cr().modify(|w| w.set_odmaen(true));
    let r = select(&mut xfer, wait_eoc_or_output::<T>(false)).await;
    T::regs().jpeg_cr().modify(|w| w.set_odmaen(false));
    match r {
        Either::First(()) => {
            drop(xfer);
            dcache::written_raw_parts(dst.as_ptr() as *const u8, dst.len() * 4);
            if last && wait_eoc_or_output::<T>(true).await.ofnef() {
                return Err(Error::OutputTooSmall);
            }
            Ok(dst.len())
        }
        Either::Second(_) => {
            // As in `read_output`: the rest with the CPU.
            let at = stop_output(&mut xfer, dar);
            drop(xfer);
            let done = at.map_or(dst.len(), |at| (at - dst.as_ptr() as usize) / 4);
            dcache::written_raw_parts(dst.as_ptr() as *const u8, done * 4);
            drain_output::<T>(dst, done)
        }
    }
}

/// Linked-list items per transfer: up to 4 MB.
const MAX_ITEMS: usize = 64;

/// A DMA linked list reading the output FIFO, aligned so that it doesn't
/// cross a 64 KB boundary.
#[repr(C, align(2048))]
struct Chain(Table<LinearItem, MAX_ITEMS>);

impl Chain {
    fn new() -> Self {
        Self(Table::new([LinearItem::default(); MAX_ITEMS]))
    }

    /// Items reading the output FIFO into the parts of `dst`, one after the other.
    fn read<T: Instance>(&mut self, request: crate::dma::Request, dst: &mut [&mut [u32]]) -> Result<(), Error> {
        let mut n = 0;
        for c in dst.iter_mut().flat_map(|p| p.chunks_mut(CHUNK_WORDS)) {
            *self.0.items.get_mut(n).ok_or(Error::Unsupported)? = output_item::<T>(request, c);
            n += 1;
        }
        for i in 1..n {
            self.0.link_indices(i - 1, i);
        }
        Ok(())
    }
}

/// A DMA linked list of one item, reading the output FIFO into an MCU row: aligned so that it
/// doesn't cross a 64 KB boundary, and small, as it is set up and cleaned from the D-cache for
/// every row.
#[repr(C, align(32))]
struct RowChain(Table<LinearItem, 1>);

/// An item reading the output FIFO into `dst`, at most [`CHUNK_WORDS`].
fn output_item<T: Instance>(request: crate::dma::Request, dst: &mut [u32]) -> LinearItem {
    let burst: u8 = dma_options().burst_length.into();
    let mut item = unsafe { LinearItem::new_read(request, dor_ptr::<T>(), dst, ItemConfig::default()) };
    let tr1 = &mut item.item.tr1;
    tr1.set_sbl_1(burst);
    tr1.set_dbl_1(burst);
    #[cfg(stm32n6)]
    {
        tr1.set_ssec(true);
        tr1.set_dsec(true);
    }
    item
}

/// Read what is left in the output FIFO after the end of conversion.
fn drain_output<T: Instance>(dst: &mut [u32], mut done: usize) -> Result<usize, Error> {
    let regs = T::regs();
    while regs.jpeg_sr().read().ofnef() {
        let slot = dst.get_mut(done).ok_or(Error::OutputTooSmall)?;
        *slot = regs.jpeg_dor().read().dataout();
        done += 1;
    }
    Ok(done)
}

/// [`drain_output`] into the parts of `dst`, `done` words of which are written.
fn drain_output_parts<T: Instance>(dst: &mut [&mut [u32]], mut done: usize) -> Result<usize, Error> {
    let regs = T::regs();
    while regs.jpeg_sr().read().ofnef() {
        let mut at = done;
        let slot = dst
            .iter_mut()
            .find_map(|p| {
                if at < p.len() {
                    Some(&mut p[at])
                } else {
                    at -= p.len();
                    None
                }
            })
            .ok_or(Error::OutputTooSmall)?;
        *slot = regs.jpeg_dor().read().dataout();
        done += 1;
    }
    Ok(done)
}

/// Status reads after which the codec, with all of its input, isn't going to end: it takes less for
/// an MCU.
const MAX_IDLE_READS: u32 = 1_000_000;

/// Feed and drain the codec FIFOs with the CPU until the end of conversion.
/// [`Error::InputTruncated`] if it doesn't come.
fn run_blocking<T: Instance>(mut input: impl FnMut() -> Option<u32>, dst: &mut [u32]) -> Result<usize, Error> {
    let regs = T::regs();
    let mut pending = input();
    let mut done = 0;
    // Status reads without any progress after the whole input.
    let mut idle = 0;
    loop {
        let sr = regs.jpeg_sr().read();
        idle += 1;
        if let Some(word) = pending
            && sr.ifnff()
        {
            regs.jpeg_dir().write(|w| w.set_datain(word));
            pending = input();
            idle = 0;
        }
        if sr.ofnef() {
            let slot = dst.get_mut(done).ok_or(Error::OutputTooSmall)?;
            *slot = regs.jpeg_dor().read().dataout();
            done += 1;
            idle = 0;
        } else if sr.eocf() {
            return drain_output::<T>(dst, done);
        } else if pending.is_none() && idle > MAX_IDLE_READS {
            return Err(Error::InputTruncated);
        }
    }
}

fn validate_encode(src: &[&[u8]], cfg: &EncodeConfig) -> Result<(), Error> {
    if cfg.width == 0 || cfg.height == 0 || !(1..=100).contains(&cfg.quality) {
        return Err(Error::InvalidConfig);
    }
    cfg.image().check_len()?;
    let step = input_step(&cfg.image());
    let len: usize = src.iter().map(|p| p.len()).sum();
    if src.is_empty()
        || src.len() > MAX_PARTS
        || len != cfg.image().mcu_buffer_len()
        || src.iter().any(|p| !(p.as_ptr() as usize).is_multiple_of(4))
        // The last holds whole MCUs if the others do.
        || src[..src.len() - 1].iter().any(|p| !p.len().is_multiple_of(step))
    {
        return Err(Error::InvalidConfig);
    }
    Ok(())
}

/// The word-aligned room for the entropy-coded data after a `header_len` byte
/// header, leaving 2 bytes for EOI, in multiples of `multiple` words.
fn payload_words(dst: &mut [u8], header_len: usize, multiple: usize) -> Result<(usize, &mut [u32]), Error> {
    let at = header_len + (dst.as_ptr() as usize + header_len).wrapping_neg() % 4;
    let room = (dst.len().saturating_sub(at + 2) / 4 / multiple * multiple).min(MAX_ITEMS * CHUNK_WORDS);
    if room == 0 {
        return Err(Error::OutputTooSmall);
    }
    Ok((at, words_mut(&mut dst[at..at + room * 4])))
}

/// Move the payload behind the header and append EOI. Returns the JPEG length.
fn finish_encode(dst: &mut [u8], header_len: usize, payload_at: usize, payload_len: usize) -> usize {
    dst.copy_within(payload_at..payload_at + payload_len, header_len);
    let end = header_len + payload_len;
    dst[end..end + 2].copy_from_slice(&[0xFF, 0xD9]);
    end + 2
}

/// The words of `dst` the image of `info` takes: the parts in order, the last
/// one cut to size.
fn decode_dst<'a>(
    dst: &'a mut [&mut [u8]],
    info: &ImageInfo,
) -> Result<heapless::Vec<&'a mut [u32], MAX_PARTS>, Error> {
    let mut out = heapless::Vec::new();
    let mut left = info.mcu_buffer_len();
    if dst.iter().map(|p| p.len()).sum::<usize>() < left {
        return Err(Error::OutputTooSmall);
    }
    for part in dst.iter_mut() {
        if left == 0 {
            break;
        }
        let n = left.min(part.len());
        left -= n;
        // Whole bursts, but at the end: the codec stalls after a part of one.
        if !(part.as_ptr() as usize).is_multiple_of(4) || (left > 0 && !n.is_multiple_of(BURST_WORDS * 4)) {
            return Err(Error::InvalidConfig);
        }
        out.push(words_mut(&mut part[..n])).map_err(|_| Error::InvalidConfig)?;
    }
    Ok(out)
}

/// Check that the codec produced the whole image the header describes.
fn check_decoded(info: &ImageInfo, words: usize) -> Result<ImageInfo, Error> {
    if words * 4 != info.mcu_buffer_len() {
        return Err(Error::InputTruncated);
    }
    Ok(*info)
}

fn configure_encode<T: Instance>(cfg: &EncodeConfig) {
    stop_codec::<T>();
    let regs = T::regs();
    let info = cfg.image();
    let nmcu = (info.mcus_x() * info.mcus_y() - 1) as u32;

    let (nf, ns, colorspace) = match cfg.color_space {
        ColorSpace::Grayscale => (0u8, 0u8, Colorspace::Grayscale),
        ColorSpace::YCbCr => (2u8, 2u8, Colorspace::Yuv),
    };

    regs.jpeg_confr1().write(|w| {
        w.set_de(false);
        w.set_hdr(false);
        w.set_nf(nf);
        w.set_ns(ns);
        w.set_colorspace(colorspace);
        w.set_ysize(cfg.height);
    });
    regs.jpeg_confr2().write(|w| w.set_nmcu(nmcu));
    regs.jpeg_confr3().write(|w| w.set_xsize(cfg.width));

    // CONFR4 = component 0 (Y / Gray): HSF×VSF blocks, NB = blocks - 1.
    let (h, v) = info.luma_blocks();
    regs.jpeg_confrx(0).write(|w| {
        w.set_hsf(h as u8);
        w.set_vsf(v as u8);
        w.set_nb((h * v - 1) as u8);
        w.set_qt(0);
        w.set_ha(false);
        w.set_hd(false);
    });

    if matches!(cfg.color_space, ColorSpace::YCbCr) {
        // CONFR5/6 = chroma components, share quant table 1, Huffman tables 1.
        for n in 1..3 {
            regs.jpeg_confrx(n).write(|w| {
                w.set_hsf(1);
                w.set_vsf(1);
                w.set_nb(0);
                w.set_qt(1);
                w.set_ha(true);
                w.set_hd(true);
            });
        }
    }

    // Quantization tables.
    load_qmem::<T>(0, &lum_quant_scaled(cfg.quality));
    if matches!(cfg.color_space, ColorSpace::YCbCr) {
        load_qmem::<T>(1, &chrom_quant_scaled(cfg.quality));
    }
}

/// The start of the stream the codec reads, as words: the header segments the
/// codec uses, the standard Huffman tables if the stream has none, and a
/// comment segment as padding, so that the rest of the stream continues at a
/// word-aligned byte of `src`.
struct Stage {
    words: [u32; STAGE_WORDS],
    /// Words used.
    len: usize,
    /// Where the stream continues in `src`: word-aligned, or the end of `src`.
    src_at: usize,
}

impl Stage {
    fn push(&mut self, packer: &mut Packer, bytes: &[u8]) -> Result<(), Error> {
        for &b in bytes {
            if let Some(w) = packer.push(b) {
                self.push_word(w)?;
            }
        }
        Ok(())
    }

    fn push_word(&mut self, w: u32) -> Result<(), Error> {
        *self.words.get_mut(self.len).ok_or(Error::Unsupported)? = w;
        self.len += 1;
        Ok(())
    }
}

fn stage_header(src: &[u8], header: &Header) -> Result<Stage, Error> {
    let mut stage = Stage {
        words: [0; STAGE_WORDS],
        len: 0,
        src_at: 0,
    };
    let mut packer = Packer::default();
    stage.push(&mut packer, &[0xFF, 0xD8])?;

    // Keep the tables, the frame header and the restart interval, drop the
    // application and comment segments. `parse_header` checked the structure.
    let mut i = 2;
    while i < header.sos_at {
        let code = src[i + 1];
        match code {
            0xFF => i += 1,
            0x01 | 0xD0..=0xD7 => i += 2,
            _ => {
                let end = i + 2 + u16::from_be_bytes([src[i + 2], src[i + 3]]) as usize;
                if matches!(code, 0xC0 | 0xC1) && header.info.color_space == ColorSpace::Grayscale {
                    // The sampling factors mean nothing for one component, but the codec would
                    // take them for more blocks per MCU.
                    stage.push(&mut packer, &src[i..i + 11])?;
                    stage.push(&mut packer, &[0x11])?;
                    stage.push(&mut packer, &src[i + 12..end])?;
                } else if matches!(code, 0xC0 | 0xC1 | 0xC4 | 0xDB | 0xDD) {
                    stage.push(&mut packer, &src[i..end])?;
                }
                i = end;
            }
        }
    }
    if !header.has_dht {
        stage.push(&mut packer, &default_dht())?;
    }

    let addr = src.as_ptr() as usize;
    let src_at = (header.sos_at + (addr + header.sos_at).wrapping_neg() % 4).min(src.len());
    // Pad with a comment segment of 5 to 8 bytes: the codec hangs on 0xFF
    // fill bytes before SOS, and on an empty comment.
    let staged = stage.len * 4 + packer.len as usize + (src_at - header.sos_at);
    let pad = (staged + 5).wrapping_neg() % 4 + 5;
    stage.push(&mut packer, &[0xFF, 0xFE, 0, pad as u8 - 2])?;
    stage.push(&mut packer, &[0; 4][..pad - 4])?;
    stage.push(&mut packer, &src[header.sos_at..src_at])?;
    if let Some(w) = packer.flush() {
        // All of `src` is staged.
        stage.push_word(w)?;
    }
    stage.src_at = src_at;
    Ok(stage)
}

/// The last bytes of the stream, then an EOI marker: it ends a truncated
/// stream, and the codec ignores anything after the end of a complete one.
fn tail_words(tail: &[u8]) -> impl Iterator<Item = u32> + '_ {
    let mut bytes = tail.iter().copied().chain([0xFF, 0xD9]);
    core::iter::from_fn(move || {
        let mut packer = Packer::default();
        for b in bytes.by_ref() {
            if let Some(w) = packer.push(b) {
                return Some(w);
            }
        }
        packer.flush()
    })
}

// ===== Header parsing =====

struct Header {
    info: ImageInfo,
    /// Index of the `0xFF` that starts the SOS marker.
    sos_at: usize,
    /// Whether a DHT segment precedes SOS.
    has_dht: bool,
}

/// Walk the marker segments up to SOS.
fn parse_header(src: &[u8]) -> Result<Header, Error> {
    if src.len() < 2 {
        return Err(Error::InputTruncated);
    }
    if src[..2] != [0xFF, 0xD8] {
        return Err(Error::InvalidData);
    }
    let mut i = 2;
    let mut info = None;
    let mut has_dht = false;
    let mut has_dqt = false;
    let mut rgb = false;
    loop {
        // A marker: 0xFF, optional 0xFF fill bytes, then the code.
        match src.get(i) {
            None => return Err(Error::InputTruncated),
            Some(0xFF) => {}
            Some(_) => return Err(Error::InvalidData),
        }
        while src.get(i) == Some(&0xFF) {
            i += 1;
        }
        let at = i - 1;
        let code = *src.get(i).ok_or(Error::InputTruncated)?;
        i += 1;
        match code {
            0x01 | 0xD0..=0xD7 => continue,
            0x00 | 0xD8 | 0xD9 => return Err(Error::InvalidData),
            _ => {}
        }
        let len = match src.get(i..i + 2) {
            Some(b) => u16::from_be_bytes([b[0], b[1]]) as usize,
            None => return Err(Error::InputTruncated),
        };
        if len < 2 {
            return Err(Error::InvalidData);
        }
        let segment = src.get(i + 2..i + len).ok_or(Error::InputTruncated)?;
        match code {
            0xC0 | 0xC1 => info = Some(parse_sof(segment)?),
            0xC2 | 0xC3 | 0xC5..=0xC7 | 0xC9..=0xCB | 0xCD..=0xCF => return Err(Error::Unsupported),
            0xC4 => has_dht = true,
            0xDB => has_dqt = true,
            // An Adobe segment: without a color transform, three components are RGB.
            0xEE if segment.starts_with(b"Adobe") && segment.get(11) == Some(&0) => rgb = true,
            0xDA => {
                let info: ImageInfo = info.ok_or(Error::InvalidData)?;
                let components = match info.color_space {
                    ColorSpace::Grayscale => 1,
                    ColorSpace::YCbCr if rgb => return Err(Error::Unsupported),
                    ColorSpace::YCbCr => 3,
                };
                // One scan of all components and coefficients: the codec waits forever for
                // what others leave out.
                if segment.first() != Some(&components) {
                    return Err(Error::Unsupported);
                }
                let n = components as usize;
                if !has_dqt || segment.len() != 4 + 2 * n || segment[1 + 2 * n..3 + 2 * n] != [0, 63] {
                    return Err(Error::InvalidData);
                }
                return Ok(Header {
                    info,
                    sos_at: at,
                    has_dht,
                });
            }
            _ => {}
        }
        i += len;
    }
}

fn parse_sof(s: &[u8]) -> Result<ImageInfo, Error> {
    if s.len() < 6 {
        return Err(Error::InvalidData);
    }
    let precision = s[0];
    let height = u16::from_be_bytes([s[1], s[2]]);
    let width = u16::from_be_bytes([s[3], s[4]]);
    let components = s[5] as usize;
    let c = s.get(6..6 + 3 * components).ok_or(Error::InvalidData)?;
    if precision != 8 || height == 0 || width == 0 {
        return Err(Error::Unsupported);
    }
    let (color_space, subsampling) = match components {
        1 => (ColorSpace::Grayscale, ChromaSubsampling::S444),
        3 if c[4] == 0x11 && c[7] == 0x11 => (
            ColorSpace::YCbCr,
            match c[1] {
                0x11 => ChromaSubsampling::S444,
                0x21 => ChromaSubsampling::S422,
                0x22 => ChromaSubsampling::S420,
                _ => return Err(Error::Unsupported),
            },
        ),
        _ => return Err(Error::Unsupported),
    };
    let info = ImageInfo {
        width,
        height,
        color_space,
        subsampling,
    };
    info.check_len()?;
    Ok(info)
}

/// The standard Annex K Huffman tables as DHT segments, for streams that
/// leave them out.
fn default_dht() -> [u8; DEFAULT_DHT_LEN] {
    let mut buf = [0; DEFAULT_DHT_LEN];
    let mut w = Writer::new(&mut buf);
    let _ = emit_dht(&mut w, 0x00, &DC_LUM_BITS, &DC_LUM_HUFFVAL);
    let _ = emit_dht(&mut w, 0x10, &AC_LUM_BITS, &AC_LUM_HUFFVAL);
    let _ = emit_dht(&mut w, 0x01, &DC_CHROM_BITS, &DC_CHROM_HUFFVAL);
    let _ = emit_dht(&mut w, 0x11, &AC_CHROM_BITS, &AC_CHROM_HUFFVAL);
    debug_assert!(w.pos == DEFAULT_DHT_LEN);
    buf
}

// ===== Quantization tables =====

const ZIGZAG: [u8; 64] = [
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21,
    28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54,
    47, 55, 62, 63,
];

const LUM_QUANT: [u8; 64] = [
    16, 11, 10, 16, 24, 40, 51, 61, 12, 12, 14, 19, 26, 58, 60, 55, 14, 13, 16, 24, 40, 57, 69, 56, 14, 17, 22, 29, 51,
    87, 80, 62, 18, 22, 37, 56, 68, 109, 103, 77, 24, 35, 55, 64, 81, 104, 113, 92, 49, 64, 78, 87, 103, 121, 120, 101,
    72, 92, 95, 98, 112, 100, 103, 99,
];

const CHROM_QUANT: [u8; 64] = [
    17, 18, 24, 47, 99, 99, 99, 99, 18, 21, 26, 66, 99, 99, 99, 99, 24, 26, 56, 99, 99, 99, 99, 99, 47, 66, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99,
];

fn scale_factor(quality: u8) -> u32 {
    let q = quality as u32;
    if q >= 50 { 200 - q * 2 } else { 5000 / q }
}

fn lum_quant_scaled(quality: u8) -> [u8; 64] {
    quant_scaled(&LUM_QUANT, quality)
}

fn chrom_quant_scaled(quality: u8) -> [u8; 64] {
    quant_scaled(&CHROM_QUANT, quality)
}

fn quant_scaled(table: &[u8; 64], quality: u8) -> [u8; 64] {
    let s = scale_factor(quality);
    let mut out = [0u8; 64];
    for (i, &v) in table.iter().enumerate() {
        let q = (v as u32 * s + 50) / 100;
        out[i] = q.clamp(1, 255) as u8;
    }
    out
}

fn load_qmem<T: Instance>(bank: usize, table: &[u8; 64]) {
    // The peripheral expects coefficients in zig-zag order, 4 per register, the first in the
    // low byte.
    for i in 0..QMEM_TABLE_REGS {
        T::regs().qmem(bank * QMEM_TABLE_REGS + i).write(|w| {
            for j in 0..4 {
                w.set_qcoef(j, table[ZIGZAG[i * 4 + j] as usize]);
            }
        });
    }
}

// ===== Annex K Huffman tables (BITS + HUFFVAL) =====

const DC_LUM_BITS: [u8; 16] = [0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0];
const DC_LUM_HUFFVAL: [u8; 12] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 0xa, 0xb];
const DC_CHROM_BITS: [u8; 16] = [0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0];
const DC_CHROM_HUFFVAL: [u8; 12] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 0xa, 0xb];

const AC_LUM_BITS: [u8; 16] = [0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d];
#[rustfmt::skip]
const AC_LUM_HUFFVAL: [u8; 162] = [
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
    0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0,
    0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
    0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
    0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
    0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5,
    0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
    0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa,
];

const AC_CHROM_BITS: [u8; 16] = [0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77];
#[rustfmt::skip]
const AC_CHROM_HUFFVAL: [u8; 162] = [
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
    0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0,
    0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34, 0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26,
    0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
    0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
    0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
    0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5,
    0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3,
    0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda,
    0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa,
];

// JPEG Annex C: convert BITS into per-symbol code length and code value.
fn bits_to_size_codes(bits: &[u8; 16], huffsize: &mut [u8; 257], huffcode: &mut [u32; 257]) -> usize {
    let mut p = 0;
    for l in 0..16 {
        let mut i = bits[l] as usize;
        while i > 0 {
            huffsize[p] = (l + 1) as u8;
            p += 1;
            i -= 1;
        }
    }
    huffsize[p] = 0;
    let last_k = p;

    let mut code: u32 = 0;
    let mut si = huffsize[0] as u32;
    let mut p = 0;
    while huffsize[p] != 0 {
        while huffsize[p] as u32 == si {
            huffcode[p] = code;
            p += 1;
            code += 1;
        }
        code <<= 1;
        si += 1;
    }
    last_k
}

fn dc_huffenc_table(bits: &[u8; 16], huffval: &[u8; 12]) -> ([u8; DC_HUFF_TABLE_SIZE], [u32; DC_HUFF_TABLE_SIZE]) {
    let mut huffsize = [0u8; 257];
    let mut huffcode = [0u32; 257];
    let last_k = bits_to_size_codes(bits, &mut huffsize, &mut huffcode);
    let mut code_len = [0u8; DC_HUFF_TABLE_SIZE];
    let mut code = [0u32; DC_HUFF_TABLE_SIZE];
    for k in 0..last_k {
        let l = huffval[k] as usize;
        code[l] = huffcode[k];
        code_len[l] = huffsize[k] - 1;
    }
    (code_len, code)
}

fn ac_huffenc_table(bits: &[u8; 16], huffval: &[u8; 162]) -> ([u8; AC_HUFF_TABLE_SIZE], [u32; AC_HUFF_TABLE_SIZE]) {
    let mut huffsize = [0u8; 257];
    let mut huffcode = [0u32; 257];
    let last_k = bits_to_size_codes(bits, &mut huffsize, &mut huffcode);
    let mut code_len = [0u8; AC_HUFF_TABLE_SIZE];
    let mut code = [0u32; AC_HUFF_TABLE_SIZE];
    for k in 0..last_k {
        // JPEG Annex C: AC symbols are remapped to 0..161 for the peripheral
        // table by mapping (run, size) → run*10 + size - 1. Special cases:
        // 0x00 (EOB) maps to 160, 0xF0 (ZRL) maps to 161.
        let mut l = huffval[k] as usize;
        if l == 0 {
            l = 160;
        } else if l == 0xF0 {
            l = 161;
        } else {
            let msb = (l >> 4) & 0xF;
            let lsb = l & 0xF;
            l = msb * 10 + lsb - 1;
        }
        code[l] = huffcode[k];
        code_len[l] = huffsize[k] - 1;
    }
    (code_len, code)
}

fn load_huffenc<T: Instance>() {
    let (acl_len, acl_code) = ac_huffenc_table(&AC_LUM_BITS, &AC_LUM_HUFFVAL);
    let (acc_len, acc_code) = ac_huffenc_table(&AC_CHROM_BITS, &AC_CHROM_HUFFVAL);
    let (dcl_len, dcl_code) = dc_huffenc_table(&DC_LUM_BITS, &DC_LUM_HUFFVAL);
    let (dcc_len, dcc_code) = dc_huffenc_table(&DC_CHROM_BITS, &DC_CHROM_HUFFVAL);

    write_ac_huffenc::<T>(0, &acl_len, &acl_code);
    write_ac_huffenc::<T>(1, &acc_len, &acc_code);
    write_dc_huffenc::<T>(0, &dcl_len, &dcl_code);
    write_dc_huffenc::<T>(1, &dcc_len, &dcc_code);
}

/// A `HUFFENC` register with entries `2 * y` and `2 * y + 1`: (length - 1, code) each.
fn huffenc_pair(lo: (u8, u32), hi: (u8, u32)) -> pac::jpeg::regs::Huffenc {
    let mut w = pac::jpeg::regs::Huffenc::default();
    for (n, (len, code)) in [lo, hi].into_iter().enumerate() {
        w.set_hlen(n, len);
        w.set_hcode(n, code as u8);
    }
    w
}

fn write_ac_huffenc<T: Instance>(table: usize, code_len: &[u8; AC_HUFF_TABLE_SIZE], code: &[u32; AC_HUFF_TABLE_SIZE]) {
    let reg = |i: usize| T::regs().huffenc_ac(table * HUFFENC_AC_TABLE_REGS + i);
    // Entries 162..175 (registers 81..87) hold values the codec uses internally, as in the C
    // HAL: length 0xF with codes 0xFF, then 0xD0..0xD7.
    for i in 81..84 {
        reg(i).write_value(huffenc_pair((0xF, 0xFF), (0xF, 0xFF)));
    }
    for (k, i) in (84..88).enumerate() {
        let c = 0xD0 + 2 * k as u32;
        reg(i).write_value(huffenc_pair((0xF, c), (0xF, c + 1)));
    }
    // Symbol entries 0..161, 2 per register.
    for i in 0..AC_HUFF_TABLE_SIZE / 2 {
        let (lo, hi) = (2 * i, 2 * i + 1);
        reg(i).write_value(huffenc_pair((code_len[lo], code[lo]), (code_len[hi], code[hi])));
    }
}

fn write_dc_huffenc<T: Instance>(table: usize, code_len: &[u8; DC_HUFF_TABLE_SIZE], code: &[u32; DC_HUFF_TABLE_SIZE]) {
    let reg = |i: usize| T::regs().huffenc_dc(table * HUFFENC_DC_TABLE_REGS + i);
    // Entries 12..15 are placeholder fill (length 0xF, code 0xFF).
    for i in 6..8 {
        reg(i).write_value(huffenc_pair((0xF, 0xFF), (0xF, 0xFF)));
    }
    for i in 0..DC_HUFF_TABLE_SIZE / 2 {
        let (lo, hi) = (2 * i, 2 * i + 1);
        reg(i).write_value(huffenc_pair((code_len[lo], code[lo]), (code_len[hi], code[hi])));
    }
}

// ===== JFIF header emission =====

fn emit_jfif_header(cfg: &EncodeConfig, dst: &mut [u8]) -> Result<usize, Error> {
    let mut w = Writer::new(dst);

    // SOI
    w.put(&[0xFF, 0xD8])?;

    // APP0 / JFIF
    w.put(&[0xFF, 0xE0, 0x00, 0x10])?;
    w.put(b"JFIF\0")?;
    w.put(&[
        0x01, 0x01, // version 1.1
        0x00, // units = no units (aspect ratio only)
        0x00, 0x01, 0x00, 0x01, // X density 1, Y density 1
        0x00, 0x00, // no thumbnail
    ])?;

    // DQT(s)
    let lum_q = lum_quant_scaled(cfg.quality);
    let chrom_q = chrom_quant_scaled(cfg.quality);
    emit_dqt(&mut w, 0, &lum_q)?;
    if matches!(cfg.color_space, ColorSpace::YCbCr) {
        emit_dqt(&mut w, 1, &chrom_q)?;
    }

    // SOF0 (baseline)
    let nf = match cfg.color_space {
        ColorSpace::Grayscale => 1,
        ColorSpace::YCbCr => 3,
    };
    let sof_len = 8 + 3 * nf;
    w.put(&[0xFF, 0xC0, (sof_len >> 8) as u8, sof_len as u8, 8])?;
    w.put(&[
        (cfg.height >> 8) as u8,
        cfg.height as u8,
        (cfg.width >> 8) as u8,
        cfg.width as u8,
    ])?;
    w.put(&[nf as u8])?;
    match cfg.color_space {
        ColorSpace::Grayscale => {
            w.put(&[1, 0x11, 0])?; // component 1: H=1 V=1, quant table 0
        }
        ColorSpace::YCbCr => {
            let (hy, vy) = match cfg.subsampling {
                ChromaSubsampling::S444 => (1, 1),
                ChromaSubsampling::S422 => (2, 1),
                ChromaSubsampling::S420 => (2, 2),
            };
            w.put(&[1, ((hy << 4) | vy) as u8, 0])?; // Y
            w.put(&[2, 0x11, 1])?; // Cb
            w.put(&[3, 0x11, 1])?; // Cr
        }
    }

    // DHT(s)
    emit_dht(&mut w, 0x00, &DC_LUM_BITS, &DC_LUM_HUFFVAL)?;
    emit_dht(&mut w, 0x10, &AC_LUM_BITS, &AC_LUM_HUFFVAL)?;
    if matches!(cfg.color_space, ColorSpace::YCbCr) {
        emit_dht(&mut w, 0x01, &DC_CHROM_BITS, &DC_CHROM_HUFFVAL)?;
        emit_dht(&mut w, 0x11, &AC_CHROM_BITS, &AC_CHROM_HUFFVAL)?;
    }

    // SOS
    let sos_len = 6 + 2 * nf;
    w.put(&[0xFF, 0xDA, (sos_len >> 8) as u8, sos_len as u8, nf as u8])?;
    match cfg.color_space {
        ColorSpace::Grayscale => {
            w.put(&[1, 0x00])?;
        }
        ColorSpace::YCbCr => {
            w.put(&[1, 0x00, 2, 0x11, 3, 0x11])?;
        }
    }
    w.put(&[0x00, 0x3F, 0x00])?; // Ss=0, Se=63, Ah=Al=0

    Ok(w.pos)
}

fn emit_dqt(w: &mut Writer, table_id: u8, table: &[u8; 64]) -> Result<(), Error> {
    w.put(&[0xFF, 0xDB, 0x00, 0x43, table_id])?;
    let mut zz = [0u8; 64];
    for i in 0..64 {
        zz[i] = table[ZIGZAG[i] as usize];
    }
    w.put(&zz)?;
    Ok(())
}

fn emit_dht(w: &mut Writer, table_id: u8, bits: &[u8; 16], huffval: &[u8]) -> Result<(), Error> {
    let len = 3 + 16 + huffval.len() as u16;
    w.put(&[0xFF, 0xC4, (len >> 8) as u8, len as u8, table_id])?;
    w.put(bits)?;
    w.put(huffval)?;
    Ok(())
}

struct Writer<'a> {
    buf: &'a mut [u8],
    pos: usize,
}

impl<'a> Writer<'a> {
    fn new(buf: &'a mut [u8]) -> Self {
        Self { buf, pos: 0 }
    }
    fn put(&mut self, bytes: &[u8]) -> Result<(), Error> {
        if self.pos + bytes.len() > self.buf.len() {
            return Err(Error::OutputTooSmall);
        }
        self.buf[self.pos..self.pos + bytes.len()].copy_from_slice(bytes);
        self.pos += bytes.len();
        Ok(())
    }
}

// ===== MCU ↔ planar =====

fn check_planes(info: &ImageInfo, y: usize, cb: usize, cr: usize) -> Result<(), Error> {
    let (cw, ch) = info.chroma_size();
    if y < info.width as usize * info.height as usize || cb < cw * ch || cr < cw * ch {
        return Err(Error::InvalidConfig);
    }
    Ok(())
}

/// Visit the 8×8 blocks of an MCU-ordered image in order. Calls
/// `f(component, x, y)` with the block's position in its plane, where
/// component 0 is Y (or gray), 1 Cb and 2 Cr.
fn for_each_block(info: &ImageInfo, mut f: impl FnMut(usize, usize, usize)) {
    let (h, v) = info.luma_blocks();
    let chroma = matches!(info.color_space, ColorSpace::YCbCr);
    for my in 0..info.mcus_y() {
        for mx in 0..info.mcus_x() {
            for by in 0..v {
                for bx in 0..h {
                    f(0, (mx * h + bx) * 8, (my * v + by) * 8);
                }
            }
            if chroma {
                f(1, mx * 8, my * 8);
                f(2, mx * 8, my * 8);
            }
        }
    }
}

/// Convert MCU-ordered pixels, as [`Jpeg::decode`] outputs, to planar Y/Cb/Cr.
///
/// The planes are cropped to the image (and chroma) size; for grayscale `cb`
/// and `cr` are unused and may be empty.
pub fn mcu_to_planar(info: &ImageInfo, mcu: &[u8], dst: PlanarYCbCrMut<'_>) -> Result<(), Error> {
    check_planes(info, dst.y.len(), dst.cb.len(), dst.cr.len())?;
    let mcu = mcu.get(..info.mcu_buffer_len()).ok_or(Error::InvalidConfig)?;
    let (cw, ch) = info.chroma_size();
    let (w, h) = (info.width as usize, info.height as usize);
    let mut blocks = mcu.as_chunks::<64>().0.iter();
    let mut planes = [dst.y, dst.cb, dst.cr];
    for_each_block(info, |c, x0, y0| {
        let block = blocks.next().unwrap();
        let (pw, ph) = if c == 0 { (w, h) } else { (cw, ch) };
        if x0 >= pw || y0 >= ph {
            return;
        }
        let n = (pw - x0).min(8);
        for r in 0..(ph - y0).min(8) {
            let at = (y0 + r) * pw + x0;
            planes[c][at..at + n].copy_from_slice(&block[r * 8..r * 8 + n]);
        }
    });
    Ok(())
}

/// Convert planar Y/Cb/Cr to MCU-ordered pixels, as [`Jpeg::encode`] takes.
///
/// MCUs that reach past the image edge are padded by repeating the last row
/// and column. For grayscale `cb` and `cr` are unused and may be empty.
pub fn planar_to_mcu(info: &ImageInfo, src: PlanarYCbCr<'_>, mcu: &mut [u8]) -> Result<(), Error> {
    check_planes(info, src.y.len(), src.cb.len(), src.cr.len())?;
    let mcu = mcu.get_mut(..info.mcu_buffer_len()).ok_or(Error::InvalidConfig)?;
    let (cw, ch) = info.chroma_size();
    let (w, h) = (info.width as usize, info.height as usize);
    let mut blocks = mcu.as_chunks_mut::<64>().0.iter_mut();
    let planes = [src.y, src.cb, src.cr];
    for_each_block(info, |c, x0, y0| {
        let block = blocks.next().unwrap();
        let (pw, ph) = if c == 0 { (w, h) } else { (cw, ch) };
        let plane = planes[c];
        for r in 0..8 {
            let row = &plane[(y0 + r).min(ph - 1) * pw..][..pw];
            let out = &mut block[r * 8..r * 8 + 8];
            if x0 + 8 <= pw {
                out.copy_from_slice(&row[x0..x0 + 8]);
            } else {
                for (i, px) in out.iter_mut().enumerate() {
                    *px = row[(x0 + i).min(pw - 1)];
                }
            }
        }
    });
    Ok(())
}

/// Moves the luma of an MCU row into a plane with a DMA channel with 2D addressing, for
/// [`mcu_to_nv12`] without the CPU: the luma is only a reordering of 8-byte block rows, which a
/// DMA does with no CPU time, while the CPU interleaves the chroma with
/// [`mcu_to_nv12_chroma`].
#[cfg(gpdma2d)]
pub struct McuLuma<'d> {
    ch: crate::dma::Channel<'d>,
    list: LumaList,
}

/// The four items of an MCU row's luma, one per 8x8 block of the MCU, aligned so that they
/// don't cross a 64 KB boundary.
#[cfg(gpdma2d)]
#[repr(C, align(128))]
struct LumaList(Table<crate::dma::TwoDItem, 4>);

#[cfg(gpdma2d)]
impl<'d> McuLuma<'d> {
    /// Use `ch`, which must have 2D addressing: on the STM32N6, HPDMA1 and GPDMA1 channels 12
    /// to 15. On the STM32N6, a secure channel ([`rcc::promote_hpdma1_channel`]).
    pub fn new(ch: crate::dma::Channel<'d>) -> Self {
        Self {
            ch,
            list: LumaList(Table::new([Default::default(); 4])),
        }
    }

    /// Start moving the luma of the 4:2:0 MCU row `mcu` into `y`, its lines `y_stride` bytes
    /// apart; the returned transfer ends when it is done. All 16 lines of every MCU are
    /// written, the edges of the image included: `y` holds `15 * y_stride + 16 * mcus` bytes,
    /// with `y_stride` at least `16 * mcus`, at most 8192, and a multiple of 8.
    ///
    /// The DMA reads and writes the memory, not the D-cache: it must hold no dirty line of
    /// `mcu` (none, as [`Jpeg::decode_rows`] hands it), and no line of `y` at all, until the
    /// transfer is done. Don't leak the transfer, for example with [`core::mem::forget`]: the DMA
    /// would go on with buffers that are no longer borrowed.
    pub fn start<'a>(
        &'a mut self,
        info: &ImageInfo,
        mcu: &'a [u8],
        y: &'a mut [u8],
        y_stride: usize,
    ) -> Result<crate::dma::LinkedListTransfer<'a>, Error> {
        self.list.0.items = luma_items(info, mcu, y, y_stride)?;
        self.list.0.link_sequential();
        dcache::clean_value(&self.list);
        let mut options = TransferOptions::default();
        options.complete_transfer_ir = true;
        Ok(unsafe { self.ch.linked_list(&mut self.list.0, options) })
    }
}

/// The items of [`McuLuma::start`], not linked yet.
#[cfg(gpdma2d)]
fn luma_items(info: &ImageInfo, mcu: &[u8], y: &mut [u8], y_stride: usize) -> Result<[crate::dma::TwoDItem; 4], Error> {
    use crate::dma::TwoDConfig;
    use crate::pac::gpdma::vals::{Ap, Dw};

    if info.color_space != ColorSpace::YCbCr || info.subsampling != ChromaSubsampling::S420 {
        return Err(Error::Unsupported);
    }
    let mcus = info.mcus_x();
    if mcu.len() != info.mcu_row_len()
        || !(1..=2048).contains(&mcus)
        || !y_stride.is_multiple_of(8)
        || y_stride < 16 * mcus
        || y_stride > 8192
        || y.len() < 15 * y_stride + 16 * mcus
        || !(mcu.as_ptr() as usize).is_multiple_of(8)
        || !(y.as_ptr() as usize).is_multiple_of(8)
    {
        return Err(Error::InvalidConfig);
    }
    let ys = y_stride as i32;
    let mut items = [crate::dma::TwoDItem::default(); 4];
    for (i, item) in items.iter_mut().enumerate() {
        // Block i of each MCU: its 8 rows of 8 bytes, one burst each, into the lines of
        // the plane; then on to the same block of the next MCU, 384 bytes on in `mcu` and
        // 16 pixels on in `y`.
        let src = mcu[i * 64..].as_ptr();
        let dst = y[(i & 1) * 8 + (i >> 1) * 8 * y_stride..].as_mut_ptr();
        let mut cfg = TwoDConfig::default();
        cfg.linear.transfer_complete_mode = crate::dma::TransferCompleteMode::LastLinkedListItem;
        cfg.block_repeat_count = (mcus - 1) as u16;
        cfg.dst_addr_offset = (ys - 8) as i16;
        cfg.block_src_addr_offset = 384 - 64;
        cfg.block_dst_addr_offset = 16 - 8 * ys;
        *item =
            unsafe { crate::dma::TwoDItem::new_copy::<u32>(src as *const u32, dst as *mut u32, 16, true, true, cfg) };
        let tr1 = &mut item.item.tr1;
        // A burst of 8 bytes: a double word on the HPDMA's 64-bit ports, two words else.
        #[cfg(stm32n6)]
        {
            tr1.set_sdw(Dw::DoubleWord);
            tr1.set_ddw(Dw::DoubleWord);
            tr1.set_ssec(true);
            tr1.set_dsec(true);
        }
        #[cfg(not(stm32n6))]
        {
            let _ = Dw::Word;
            tr1.set_sbl_1(1);
            tr1.set_dbl_1(1);
        }
        tr1.set_sap(Ap::Port0);
        tr1.set_dap(Ap::Port0);
    }
    Ok(items)
}

/// NV12 output of [`mcu_to_nv12`]: a luma plane, then a plane of interleaved
/// Cb/Cr pairs (Cb first) at half the resolution in both directions.
pub struct Nv12Mut<'a> {
    /// Luma plane: rows of `width` bytes, `y_stride` bytes apart; all of the
    /// image's, or those of the MCU rows converted.
    pub y: &'a mut [u8],
    /// Bytes from one luma row to the next, at least the width.
    pub y_stride: usize,
    /// Chroma plane: rows of `ceil(width / 2)` Cb/Cr pairs, `uv_stride` bytes
    /// apart, half as many as of luma, rounded up.
    pub uv: &'a mut [u8],
    /// Bytes from one chroma row to the next, at least the width rounded up to even.
    pub uv_stride: usize,
}

/// Convert MCU-ordered 4:2:0 pixels, as [`Jpeg::decode`] outputs, to NV12, as
/// the video encoder takes.
///
/// `mcu` holds whole MCU rows, starting at MCU row `first_row` of the image:
/// the whole image with `first_row` 0, or a part of it, to convert while the
/// codec decodes the rest, see [`Jpeg::decode_rows`]. `dst` takes the pixel
/// rows of these MCU rows, from its start, cropped to the image size.
///
/// On the STM32N6 the Cb/Cr interleave runs on Helium (MVE).
pub fn mcu_to_nv12(info: &ImageInfo, first_row: usize, mcu: &[u8], dst: Nv12Mut<'_>) -> Result<(), Error> {
    to_nv12(info, first_row, mcu, Some((dst.y, dst.y_stride)), dst.uv, dst.uv_stride)
}

/// [`mcu_to_nv12`] for the chroma only: the interleaved Cb/Cr pairs into `uv`, rows `uv_stride`
/// bytes apart. For when something else, such as a DMA with 2D addressing, moves the luma,
/// which is only a reordering of 8-byte rows.
pub fn mcu_to_nv12_chroma(
    info: &ImageInfo,
    first_row: usize,
    mcu: &[u8],
    uv: &mut [u8],
    uv_stride: usize,
) -> Result<(), Error> {
    to_nv12(info, first_row, mcu, None, uv, uv_stride)
}

/// [`mcu_to_nv12`], the luma only if `y` is given.
fn to_nv12(
    info: &ImageInfo,
    first_row: usize,
    mcu: &[u8],
    mut y: Option<(&mut [u8], usize)>,
    uv: &mut [u8],
    uv_stride: usize,
) -> Result<(), Error> {
    if info.color_space != ColorSpace::YCbCr || info.subsampling != ChromaSubsampling::S420 {
        return Err(Error::Unsupported);
    }
    let (w, h) = (info.width as usize, info.height as usize);
    let (cw, ch) = info.chroma_size();
    let row_len = info.mcu_row_len();
    if w == 0 || h == 0 || first_row >= info.mcus_y() {
        return Err(Error::InvalidConfig);
    }
    let rows = mcu.len() / row_len;
    // The luma and chroma rows of `dst`.
    let lines = (h.min((first_row + rows) * 16)).saturating_sub(first_row * 16);
    let clines = (ch.min((first_row + rows) * 8)).saturating_sub(first_row * 8);
    if rows == 0
        || mcu.len() % row_len != 0
        || first_row + rows > info.mcus_y()
        || y.as_ref()
            .is_some_and(|(y, stride)| *stride < w || y.len() < (lines - 1) * stride + w)
        || uv_stride < 2 * cw
        || uv.len() < (clines - 1) * uv_stride + 2 * cw
    {
        return Err(Error::InvalidConfig);
    }
    let full = w / 16;
    for (i, row) in mcu.chunks_exact(row_len).enumerate() {
        let my = first_row + i;
        let (mcus, edge) = row.as_chunks::<384>().0.split_at(full);
        let lines = (h - my * 16).min(16);
        let clines = (ch - my * 8).min(8);
        let mut y = y.as_mut().map(|(y, stride)| (&mut y[i * 16 * *stride..], *stride));
        let uv = &mut uv[i * 8 * uv_stride..];
        // Two MCUs at a time, row by row: each output row gets a whole 32-byte cache line.
        // The source is prefetched a few MCUs ahead, as the CPU's own prefetcher doesn't
        // follow this pattern; together that is almost twice as fast as MCU by MCU.
        for (g, pair) in mcus.chunks(2).enumerate() {
            let x0 = g * 32;
            let ahead = pair.as_ptr().cast::<u8>().wrapping_add(NV12_PREFETCH);
            // Without the luma, only the chroma: the last 128 bytes of each MCU.
            let from = if y.is_some() { 0 } else { 256 };
            for m in 0..pair.len() {
                for at in (m * 384 + from..m * 384 + 384).step_by(32) {
                    prefetch(ahead.wrapping_add(at));
                }
            }
            if let Some((y, y_stride)) = y.as_mut() {
                for r in 0..lines {
                    let at = (r / 8) * 128 + (r % 8) * 8;
                    let out = &mut y[r * *y_stride + x0..][..pair.len() * 16];
                    for (o, m) in out.as_chunks_mut::<16>().0.iter_mut().zip(pair) {
                        o[..8].copy_from_slice(&m[at..at + 8]);
                        o[8..].copy_from_slice(&m[at + 64..at + 72]);
                    }
                }
            }
            for r in 0..clines {
                let out = &mut uv[r * uv_stride + x0..][..pair.len() * 16];
                for (o, m) in out.as_chunks_mut::<16>().0.iter_mut().zip(pair) {
                    let (cb, cr) = (&m[256 + r * 8..][..8], &m[320 + r * 8..][..8]);
                    interleave8(cb.try_into().unwrap(), cr.try_into().unwrap(), o);
                }
            }
        }
        // The MCU cut by the right edge of the image.
        if let Some(m) = edge.first() {
            let x0 = full * 16;
            if let Some((y, y_stride)) = y.as_mut() {
                for r in 0..lines {
                    let at = (r / 8) * 128 + (r % 8) * 8;
                    for (x, o) in y[r * *y_stride + x0..][..w - x0].iter_mut().enumerate() {
                        *o = m[at + (x / 8) * 64 + x % 8];
                    }
                }
            }
            for r in 0..clines {
                for (x, o) in uv[r * uv_stride + x0..][..2 * cw - x0].iter_mut().enumerate() {
                    *o = m[256 + (x % 2) * 64 + r * 8 + x / 2];
                }
            }
        }
    }
    Ok(())
}

/// How far ahead [`mcu_to_nv12`] prefetches: three MCUs. Measured on the STM32N6 at
/// 1280x720; anything from two to six MCUs is within 1%.
const NV12_PREFETCH: usize = 3 * 384;

/// Hint the CPU to load the cache line at `p`. Never faults, even outside memory.
#[inline(always)]
fn prefetch(p: *const u8) {
    #[cfg(target_arch = "arm")]
    unsafe {
        core::arch::asm!("pld [{0}]", in(reg) p, options(nostack, preserves_flags, readonly))
    };
    // The unit tests.
    #[cfg(not(target_arch = "arm"))]
    let _ = p;
}

/// Interleave 8 Cb and 8 Cr bytes into 8 Cb/Cr pairs.
#[cfg(all(stm32n6, target_abi = "eabihf"))]
#[inline(always)]
fn interleave8(cb: &[u8; 8], cr: &[u8; 8], out: &mut [u8; 16]) {
    // Helium (MVE), which the Cortex-M55 has; encoded by hand, so that it assembles
    // without `-C target-cpu=cortex-m55`. MVE is enabled with the FPU (CPACR).
    unsafe {
        core::arch::asm!(
            ".inst.w 0xfd900e80", // vldrb.u16 q0, [r0]     Cb, zero-extended to 16 bits
            ".inst.w 0xfd912e80", // vldrb.u16 q1, [r1]     Cr
            ".inst.w 0xff980552", // vsli.16   q0, q1, #8   Cr into the high bytes
            ".inst.w 0xed821e00", // vstrb.8   q0, [r2]
            in("r0") cb.as_ptr(),
            in("r1") cr.as_ptr(),
            in("r2") out.as_mut_ptr(),
            out("d0") _,
            out("d1") _,
            out("d2") _,
            out("d3") _,
            options(nostack, preserves_flags),
        );
    }
}

/// Interleave 8 Cb and 8 Cr bytes into 8 Cb/Cr pairs.
#[cfg(not(all(stm32n6, target_abi = "eabihf")))]
#[inline(always)]
fn interleave8(cb: &[u8; 8], cr: &[u8; 8], out: &mut [u8; 16]) {
    for i in 0..8 {
        out[2 * i] = cb[i];
        out[2 * i + 1] = cr[i];
    }
}

// ===== Trait + macro plumbing =====

trait SealedInstance {
    fn regs() -> pac::jpeg::Jpeg;
}

/// JPEG instance trait.
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + crate::rcc::RccPeripheral + 'static + Send {
    /// Interrupt for this JPEG instance.
    type Interrupt: interrupt::typelevel::Interrupt;
}

foreach_interrupt!(
    ($inst:ident, jpeg, JPEG, GLOBAL, $irq:ident) => {
        impl Instance for peripherals::$inst {
            type Interrupt = crate::interrupt::typelevel::$irq;
        }

        impl SealedInstance for peripherals::$inst {
            fn regs() -> crate::pac::jpeg::Jpeg {
                crate::pac::$inst
            }
        }
    };
);

dma_trait!(DmaIn, Instance);
dma_trait!(DmaOut, Instance);
