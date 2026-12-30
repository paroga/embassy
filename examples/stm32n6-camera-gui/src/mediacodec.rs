//! The decoder of the Android device, in hardware. It draws into the surface of an
//! `ImageReader`, whose buffers the GPU reads (`gpu.rs`).

use std::mem::ManuallyDrop;
use std::ops::Deref;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, OnceLock, Weak};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use eframe::egui;
use ndk::hardware_buffer::{HardwareBuffer, HardwareBufferUsage};
use ndk::media::image_reader::{AcquireResult, Image, ImageFormat, ImageReader};
use ndk::media::media_codec::{
    DequeuedInputBufferResult, DequeuedOutputBufferInfoResult, MediaCodec, MediaCodecDirection,
};
use ndk::media::media_format::MediaFormat;
use ndk::media_error::MediaError;
use ndk::native_window::NativeWindow;

use crate::stream::Screen;

/// How long the decoder may take to take a frame.
const TIMEOUT: Duration = Duration::from_secs(1);

/// How many frames may be in use: the two that `gpu.rs` has, one that waits for it, the one the
/// listener brings, and the two that `acquire_latest_image` needs.
const IMAGES: i32 = 6;

/// The reader, until its last frame is gone.
struct Reader(ManuallyDrop<ImageReader>);

// Safety: the functions of `AImageReader` may be called from any thread.
unsafe impl Send for Reader {}
unsafe impl Sync for Reader {}

impl Deref for Reader {
    type Target = ImageReader;

    fn deref(&self) -> &ImageReader {
        &self.0
    }
}

impl Drop for Reader {
    fn drop(&mut self) {
        // Safety: not used again.
        let reader = Reader(ManuallyDrop::new(unsafe { ManuallyDrop::take(&mut self.0) }));
        // Deleting it waits for its listener, which may be what drops the last frame.
        thread::spawn(move || {
            let mut reader = ManuallyDrop::new(reader);
            // Safety: dropped here, and only here.
            unsafe { ManuallyDrop::drop(&mut reader.0) }
        });
    }
}

/// A decoded frame, in a buffer that goes back to the decoder once this is dropped.
pub struct Frame {
    image: Image,
    /// Dropped last: it owns the buffer.
    _reader: Arc<Reader>,
}

// Safety: the functions of `AImage` may be called from any thread.
unsafe impl Send for Frame {}

impl Frame {
    pub fn buffer(&self) -> Result<HardwareBuffer, String> {
        self.image.hardware_buffer().map_err(|e| format!("frame: {e}"))
    }

    /// The width and height of the picture.
    pub fn size(&self) -> egui::Vec2 {
        self.image.crop_rect().map_or(egui::Vec2::ZERO, |c| {
            egui::vec2((c.right - c.left) as f32, (c.bottom - c.top) as f32)
        })
    }

    /// The left, top, width and height of the picture, as parts of the buffer.
    pub fn crop(&self) -> Result<[f32; 4], String> {
        let crop = self.image.crop_rect().map_err(|e| format!("frame: {e}"))?;
        let buffer = self.buffer()?.describe();
        let (w, h) = (buffer.width as f32, buffer.height as f32);
        // Half a pixel less at each side: the filter must not mix in what is beside the picture.
        Ok([
            (crop.left as f32 + 0.5) / w,
            (crop.top as f32 + 0.5) / h,
            ((crop.right - crop.left) as f32 - 1.0) / w,
            ((crop.bottom - crop.top) as f32 - 1.0) / h,
        ])
    }
}

/// The codec, which one thread fills and another empties.
struct Codec(MediaCodec);

// Safety: the functions of `AMediaCodec` pass messages to the thread of the codec, and may be
// called from any thread; its buffers are each used by one.
unsafe impl Send for Codec {}
unsafe impl Sync for Codec {}

pub struct Decoder {
    codec: Arc<Codec>,
    /// Hands the decoded frames to `reader`, until `stop`.
    output: Option<JoinHandle<()>>,
    stop: Arc<AtomicBool>,
    /// Dropped last: the codec draws into it.
    _reader: Arc<Reader>,
    frames: u64,
}

impl Decoder {
    /// Decode frames of about `size` to `screen`.
    pub fn new((width, height): (u32, u32), screen: Arc<Screen>) -> Result<Self, String> {
        let (w, h) = (width as i32, height as i32);
        let error = |what: &str, e: MediaError| format!("{what}: {e}");
        let mut reader = ImageReader::new_with_usage(
            w,
            h,
            ImageFormat::PRIVATE,
            HardwareBufferUsage::GPU_SAMPLED_IMAGE,
            IMAGES,
        )
        .map_err(|e| error("image reader", e))?;
        // The reader, for its listener.
        let this = Arc::new(OnceLock::<Weak<Reader>>::new());
        let reader_of = this.clone();
        reader
            .set_image_listener(Box::new(move |_| {
                let Some(reader) = reader_of.get().and_then(Weak::upgrade) else {
                    return;
                };
                if let Ok(AcquireResult::Image(image)) = reader.acquire_latest_image() {
                    screen.show(Frame { image, _reader: reader });
                }
            }))
            .map_err(|e| error("image reader", e))?;
        let reader = Arc::new(Reader(ManuallyDrop::new(reader)));
        let _ = this.set(Arc::downgrade(&reader));
        let window = reader.window().map_err(|e| error("image reader", e))?;

        // Some decoders fail if asked for low latency, instead of ignoring it.
        let codec = start_codec(w, h, &window, true)
            .or_else(|_| start_codec(w, h, &window, false))
            .map_err(|e| error("decoder", e))?;

        let codec = Arc::new(Codec(codec));
        let stop = Arc::new(AtomicBool::new(false));
        let (c, s) = (codec.clone(), stop.clone());
        let output = thread::spawn(move || {
            while !s.load(Ordering::Relaxed) {
                match c.0.dequeue_output_buffer(Duration::from_millis(50)) {
                    Ok(DequeuedOutputBufferInfoResult::Buffer(b)) => {
                        let _ = c.0.release_output_buffer(b, true);
                    }
                    Ok(_) => {}
                    // `decode` gets the error too.
                    Err(_) => break,
                }
            }
        });
        Ok(Self {
            codec,
            output: Some(output),
            stop,
            _reader: reader,
            frames: 0,
        })
    }

    /// Decode an access unit.
    pub fn decode(&mut self, unit: &[u8]) -> Result<(), String> {
        let error = |e| format!("decoder: {e}");
        let DequeuedInputBufferResult::Buffer(mut input) = self.codec.0.dequeue_input_buffer(TIMEOUT).map_err(error)?
        else {
            return Err("the decoder hangs".into());
        };
        let buffer = input.buffer_mut();
        // One that doesn't fit is lost; the buffer goes back empty.
        let len = if unit.len() <= buffer.len() { unit.len() } else { 0 };
        for (to, from) in buffer.iter_mut().zip(&unit[..len]) {
            to.write(*from);
        }
        // The board sends 30 fps, without timestamps.
        let time = self.frames * 1_000_000 / 30;
        self.frames += 1;
        self.codec.0.queue_input_buffer(input, 0, len, time, 0).map_err(error)
    }
}

impl Drop for Decoder {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(output) = self.output.take() {
            let _ = output.join();
        }
        let _ = self.codec.0.stop();
    }
}

/// Start a decoder of frames of about `w` x `h`, which draws into `window`.
fn start_codec(w: i32, h: i32, window: &NativeWindow, low_latency: bool) -> ndk::media_error::Result<MediaCodec> {
    let codec = MediaCodec::from_decoder_type("video/avc").ok_or(MediaError::ErrorUnsupported)?;
    let mut format = MediaFormat::new();
    format.set_str("mime", "video/avc");
    format.set_i32("width", w);
    format.set_i32("height", h);
    // An IDR frame alone may be larger than the decoder expects.
    format.set_i32("max-input-size", (w * h).max(1 << 20));
    if low_latency {
        // From Android 11 on: each frame as soon as it is decoded.
        format.set_i32("low-latency", 1);
    }
    codec.configure(&format, Some(window), MediaCodecDirection::Decoder)?;
    codec.start()?;
    Ok(codec)
}
