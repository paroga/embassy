//! The stream over TCP, or from the UVC camera on Android, decoded in this process, where there
//! is no ffmpeg to run, as on a phone: by the hardware on Android (`mediacodec.rs`), else by
//! OpenH264 (`openh264.rs`).

use std::io::Read;
use std::net::{Shutdown, TcpStream};
#[cfg(target_os = "android")]
use std::sync::atomic::{AtomicBool, Ordering};
#[cfg(target_os = "android")]
use std::sync::mpsc::{self, TrySendError};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

#[cfg(target_os = "android")]
use crate::mediacodec::Decoder;
#[cfg(not(target_os = "android"))]
use crate::openh264::Decoder;
use crate::video::{Rate, Shared, Source};

/// How long the GUI may leave a frame before the stream ends: it is in the background then, and
/// the board has one stream for all.
const UNSEEN: Duration = Duration::from_secs(3);

/// Why a stream ended that the GUI left.
pub const PAUSED: &str = "paused";

/// How many frames may wait for the decoder.
#[cfg(target_os = "android")]
const QUEUE: usize = 8;

pub struct Video {
    /// Makes the thread end.
    stop: Box<dyn Fn()>,
    thread: Option<JoinHandle<()>>,
    pub shared: Arc<Mutex<Shared>>,
}

impl Video {
    /// Decode the stream of `source`, of frames of `size`; `repaint` is called for each frame.
    pub fn start(
        source: &Source,
        size: (u32, u32),
        repaint: impl Fn() + Send + Sync + 'static,
    ) -> std::io::Result<Self> {
        let shared = Arc::new(Mutex::new(Shared::default()));
        let screen = Arc::new(Screen::new(shared.clone(), repaint));
        type Decode = Box<dyn FnOnce(Arc<Screen>) -> Result<(), String> + Send>;
        let (decode, stop): (Decode, Box<dyn Fn()>) = match source {
            Source::Network(addr) => {
                let stream = TcpStream::connect_timeout(addr, Duration::from_millis(500))?;
                stream.set_read_timeout(Some(Duration::from_secs(5)))?;
                let input = stream.try_clone()?;
                (
                    Box::new(move |screen| decode(input, size, screen)),
                    Box::new(move || {
                        let _ = stream.shutdown(Shutdown::Both);
                    }),
                )
            }
            #[cfg(target_os = "android")]
            Source::Usb(camera) => {
                let camera = camera.clone();
                let stop = Arc::new(AtomicBool::new(false));
                let stopped = stop.clone();
                (
                    Box::new(move |screen| decode_usb(&camera, size, screen, &stopped)),
                    Box::new(move || stop.store(true, Ordering::Relaxed)),
                )
            }
            #[cfg(target_os = "linux")]
            Source::Device(_) => return Err(std::io::ErrorKind::Unsupported.into()),
        };
        let s = shared.clone();
        let thread = thread::spawn(move || {
            let end = match decode(screen.clone()) {
                Ok(()) => "the board closed the stream".into(),
                Err(e) => e,
            };
            // For the log of the system: the app connects again, and the reason is gone.
            eprintln!("video: {end}");
            s.lock().unwrap().ended = Some(end);
            (screen.repaint)();
        });
        Ok(Self {
            stop,
            thread: Some(thread),
            shared,
        })
    }
}

impl Drop for Video {
    fn drop(&mut self) {
        (self.stop)();
        // The camera must have stopped before it streams again.
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

/// Where a decoder shows its frames, from any thread.
pub struct Screen {
    shared: Arc<Mutex<Shared>>,
    rate: Mutex<Rate>,
    repaint: Box<dyn Fn() + Send + Sync>,
    /// When the GUI had taken the frame before.
    seen: Mutex<Instant>,
}

impl Screen {
    fn new(shared: Arc<Mutex<Shared>>, repaint: impl Fn() + Send + Sync + 'static) -> Self {
        Self {
            shared,
            rate: Mutex::new(Rate::new()),
            repaint: Box::new(repaint),
            seen: Mutex::new(Instant::now()),
        }
    }

    /// Show `frame`.
    #[cfg(target_os = "android")]
    pub fn show(&self, frame: crate::video::Frame) {
        if self.shared.lock().unwrap().frame.is_none() {
            *self.seen.lock().unwrap() = Instant::now();
        }
        self.rate.lock().unwrap().show(&self.shared, frame);
        (self.repaint)();
    }

    /// Show a frame, which `draw` writes as RGBA.
    #[cfg(not(target_os = "android"))]
    pub fn show(&self, size: [usize; 2], draw: impl FnOnce(&mut [u8])) {
        let mut rgba = {
            let mut shared = self.shared.lock().unwrap();
            if shared.frame.is_none() {
                *self.seen.lock().unwrap() = Instant::now();
            }
            std::mem::take(&mut shared.spare)
        };
        rgba.resize(size[0] * size[1] * 4, 0);
        draw(&mut rgba);
        self.rate.lock().unwrap().show(&self.shared, (rgba, size));
        (self.repaint)();
    }

    /// Whether the GUI leaves the frames.
    fn unseen(&self) -> bool {
        self.seen.lock().unwrap().elapsed() > UNSEEN && self.shared.lock().unwrap().frame.is_some()
    }
}

/// Decode `input` to `screen` until it ends.
fn decode(mut input: impl Read, size: (u32, u32), screen: Arc<Screen>) -> Result<(), String> {
    let mut decoder = Decoder::new(size, screen.clone())?;
    let mut units = AccessUnits::default();
    let mut buf = vec![0; 64 * 1024];
    loop {
        let n = input.read(&mut buf).map_err(|e| e.to_string())?;
        if n == 0 {
            return Ok(());
        }
        units.push(&buf[..n]);
        while let Some(unit) = units.next() {
            decoder.decode(&unit)?;
        }
        if screen.unseen() {
            return Err(PAUSED.into());
        }
    }
}

/// Decode the frames of `camera` to `screen` until `stop`.
#[cfg(target_os = "android")]
fn decode_usb(
    camera: &crate::uvc::Camera,
    size: (u32, u32),
    screen: Arc<Screen>,
    stop: &AtomicBool,
) -> Result<(), String> {
    use crate::controls::{Controls, IDR_NOW};
    use crate::uvc::{Frames, Payload};

    // The transfers hold only some 60 ms: a decoder that takes longer must not keep them waiting.
    let (queue, units) = mpsc::sync_channel::<Vec<u8>>(QUEUE);
    let show = screen.clone();
    let decoding = thread::spawn(move || {
        let mut decoder = Decoder::new(size, show)?;
        units.iter().try_for_each(|unit| decoder.decode(&unit))
    });

    let mut frames = Frames::new(camera);
    let mut end = Ok(());
    let mut last = Instant::now();
    let mut idr_asked = None::<Instant>;
    let streamed = camera.stream(size, |payload| {
        let (mut broken, mut decodes) = (false, true);
        frames.push(payload, |result| match result {
            Payload::More => {}
            Payload::Frame(frame) => {
                last = Instant::now();
                match queue.try_send(frame.to_vec()) {
                    Ok(()) => {}
                    Err(TrySendError::Full(_)) => broken = true,
                    // `decoding` has the reason.
                    Err(TrySendError::Disconnected(_)) => decodes = false,
                }
            }
            Payload::Broken => broken = true,
        });
        if !decodes {
            return false;
        }
        // The P frames after it refer to it.
        if broken && idr_asked.is_none_or(|t| t.elapsed() > Duration::from_millis(200)) {
            idr_asked = Some(Instant::now());
            let _ = camera.set(IDR_NOW, 1);
        }
        if screen.unseen() {
            end = Err(PAUSED.into());
        } else if last.elapsed() > Duration::from_secs(5) {
            end = Err("no frames from the camera".into());
        }
        end.is_ok() && !stop.load(Ordering::Relaxed)
    });
    drop(queue);
    let decoded = decoding.join().unwrap_or_else(|_| Err("the decoder panicked".into()));
    streamed.map_err(|e| format!("USB: {e}"))?;
    decoded.and(end)
}

/// Cuts an Annex B byte stream into access units, a frame each with the parameter sets before
/// it: the decoder wants all slices of a frame at once. As nothing marks the end of a frame, it
/// is complete once the next begins.
#[derive(Default)]
struct AccessUnits {
    data: Vec<u8>,
    /// Where to look for the next start code.
    at: usize,
    /// Whether a slice came before `at`.
    slice: bool,
}

impl AccessUnits {
    fn push(&mut self, data: &[u8]) {
        self.data.extend_from_slice(data);
    }

    fn next(&mut self) -> Option<Vec<u8>> {
        // The start code, the NAL header, and the first byte of the slice header.
        while let Some(w) = self.data.get(self.at..self.at + 5) {
            if w[..3] != [0, 0, 1] {
                self.at += 1;
                continue;
            }
            let slice = matches!(w[3] & 0x1f, 1 | 5);
            // `first_mb_in_slice` is 0, in Exp-Golomb code a single 1 bit; or an SEI, an SPS, a
            // PPS or a delimiter, which come before the slices.
            let first = if slice {
                w[4] & 0x80 != 0
            } else {
                matches!(w[3] & 0x1f, 6..=9)
            };
            if self.slice && first {
                // The zero byte of a start code of four bytes ends the unit: allowed there.
                let rest = self.data.split_off(self.at);
                self.at = 0;
                self.slice = false;
                return Some(std::mem::replace(&mut self.data, rest));
            }
            self.slice |= slice;
            self.at += 3;
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn access_units() {
        let units: [&[u8]; 3] = [
            // SPS, PPS, an IDR frame of two slices.
            &[
                0, 0, 1, 0x67, 1, 0, 0, 1, 0x68, 2, 0, 0, 1, 0x65, 0x88, 3, 0, 0, 1, 0x65, 0x40, 4,
            ],
            // A P frame of two slices.
            &[0, 0, 1, 0x41, 0x9a, 5, 0, 0, 1, 0x41, 0x42, 6],
            &[0, 0, 1, 0x41, 0x9a, 7],
        ];
        let stream = units.concat();
        for chunk in 1..stream.len() {
            let mut cut = AccessUnits::default();
            let mut found = Vec::new();
            for c in stream.chunks(chunk) {
                cut.push(c);
                found.extend(std::iter::from_fn(|| cut.next()));
            }
            // The last one isn't complete before another begins.
            assert_eq!(found, units[..2], "in chunks of {chunk}");
        }
    }

    /// Decode the file `H264`, e.g. a recording of the board's stream:
    /// `H264=x.h264 cargo test --release -- --ignored --nocapture`.
    #[test]
    #[ignore]
    fn file() {
        let data = std::fs::read(std::env::var("H264").unwrap()).unwrap();
        let shared = Arc::new(Mutex::new(Shared::default()));
        // What the GUI does: it takes each frame. The first takes longer, as the decoder
        // allocates its pictures.
        let seen = Arc::new(Mutex::new((None, [0; 2])));
        let (sh, se) = (shared.clone(), seen.clone());
        let take = move || {
            let mut shared = sh.lock().unwrap();
            if let Some((frame, size)) = shared.frame.take() {
                shared.spare = frame;
                let mut seen = se.lock().unwrap();
                seen.0.get_or_insert_with(Instant::now);
                seen.1 = size;
            }
        };
        let start = Instant::now();
        decode(&data[..], (0, 0), Arc::new(Screen::new(shared.clone(), take))).unwrap();
        let frames = shared.lock().unwrap().frames;
        let (first, size) = *seen.lock().unwrap();
        let first = first.expect("no frame");
        println!(
            "{frames} frames of {:?}: the first after {:?}, the others {:?} each",
            size,
            first - start,
            first.elapsed() / (frames - 1).max(1) as u32
        );
    }
}
