//! The camera's microphone on Android, recorded over USB by `uvc.rs` and played with AAudio, at
//! the volume of the GUI. Nothing is written to a file.

use std::ffi::c_void;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use ndk::audio::{AudioError, AudioFormat, AudioPerformanceMode, AudioStream, AudioStreamBuilder};

use crate::resample::Resampler;
use crate::uvc::Camera;

const RATE: i32 = 48_000;
const CHANNELS: usize = 2;
/// How much is played late, per channel, against gaps: 60 ms.
const DELAY: usize = 2880;
/// How long the GUI waits for the sound before to end, before it starts again: mostly some 10 ms.
const CLOSING: Duration = Duration::from_millis(200);

/// Whether the app is on the screen: no sound in the background.
static VISIBLE: AtomicBool = AtomicBool::new(false);
/// Whether a thread has the microphone.
static BUSY: AtomicBool = AtomicBool::new(false);

/// `MainActivity.visible(visible)`.
#[unsafe(no_mangle)]
extern "system" fn Java_dev_embassy_n6camera_MainActivity_visible(_env: *mut c_void, _class: *mut c_void, visible: u8) {
    VISIBLE.store(visible != 0, Ordering::Relaxed);
}

/// Clears `BUSY` when the thread ends, however it does.
struct Busy;

impl Drop for Busy {
    fn drop(&mut self) {
        BUSY.store(false, Ordering::Release);
    }
}

pub struct Audio {
    stop: Arc<AtomicBool>,
    thread: JoinHandle<()>,
    /// Volume, 0.0 to 1.0, as `f32` bits.
    volume: Arc<AtomicU32>,
    /// Peak of the last packet, 0.0 to 1.0, as `f32` bits.
    peak: Arc<AtomicU32>,
}

impl Audio {
    pub fn start(camera: &Arc<Camera>, volume: f32) -> Result<Self, String> {
        let asked = Instant::now();
        while BUSY.swap(true, Ordering::Acquire) {
            if asked.elapsed() >= CLOSING {
                return Err("the microphone is still in use".into());
            }
            thread::sleep(Duration::from_millis(2));
        }
        let busy = Busy;
        let stop = Arc::new(AtomicBool::new(false));
        let volume = Arc::new(AtomicU32::new(volume.to_bits()));
        let peak = Arc::new(AtomicU32::new(0));
        let (camera, s, v, p) = (camera.clone(), stop.clone(), volume.clone(), peak.clone());
        let thread = thread::spawn(move || {
            let _busy = busy;
            if let Err(e) = play(&camera, &v, &p, || {
                !s.load(Ordering::Relaxed) && VISIBLE.load(Ordering::Relaxed)
            }) {
                // To the log of the system: the GUI starts it again.
                eprintln!("audio: {e}");
            }
            p.store(0, Ordering::Relaxed);
        });
        Ok(Self {
            stop,
            thread,
            volume,
            peak,
        })
    }

    pub fn set_volume(&self, volume: f32) {
        self.volume.store(volume.to_bits(), Ordering::Relaxed);
    }

    pub fn peak(&self) -> f32 {
        f32::from_bits(self.peak.load(Ordering::Relaxed))
    }

    /// Whether it stopped by itself.
    pub fn ended(&self) -> bool {
        self.thread.is_finished()
    }
}

impl Drop for Audio {
    /// Doesn't keep the GUI waiting for the end of the thread.
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

/// Play what the microphone of `camera` records while `going`.
fn play(camera: &Camera, volume: &AtomicU32, peak: &AtomicU32, going: impl Fn() -> bool) -> Result<(), String> {
    let mut speaker = None;
    let mut error = None;
    camera
        .listen(|packet| {
            if packet.is_empty() {
                return going();
            }
            let gain = f32::from_bits(volume.load(Ordering::Relaxed));
            let mut max = 0;
            let samples = packet.chunks_exact(2 * CHANNELS).map(|s| {
                let s = [i16::from_le_bytes([s[0], s[1]]), i16::from_le_bytes([s[2], s[3]])];
                max = max.max(i32::from(s[0]).abs()).max(i32::from(s[1]).abs());
                s.map(|s| f32::from(s) * gain)
            });
            // The speaker opens with the first samples.
            let played = match &mut speaker {
                Some(speaker) => Speaker::play(speaker, samples),
                None => Speaker::open().and_then(|s| speaker.insert(s).play(samples)),
            };
            if let Err(e) = played {
                error = Some(format!("speaker: {e}"));
            }
            peak.store((max as f32 / 32768.0).to_bits(), Ordering::Relaxed);
            error.is_none() && going()
        })
        .map_err(|e| format!("microphone: {e}"))?;
    error.map_or(Ok(()), Err)
}

struct Speaker {
    stream: AudioStream,
    /// Whether it plays.
    started: bool,
    resampler: Resampler,
    samples: Vec<i16>,
}

impl Speaker {
    fn open() -> Result<Self, AudioError> {
        let stream = AudioStreamBuilder::new()?
            .sample_rate(RATE)
            .channel_count(CHANNELS as i32)
            .format(AudioFormat::PCM_I16)
            .performance_mode(AudioPerformanceMode::LowLatency)
            .buffer_capacity_in_frames(3 * DELAY as i32)
            .open_stream()?;
        // It starts to play once the buffer is full: with the silence before the first samples.
        let _ = stream.set_buffer_size_in_frames(DELAY as i32);
        stream.request_start()?;
        Ok(Self {
            stream,
            started: false,
            resampler: Resampler::new(DELAY),
            samples: Vec::new(),
        })
    }

    fn play(&mut self, samples: impl Iterator<Item = [f32; 2]>) -> Result<(), AudioError> {
        let (written, read) = (self.stream.frames_written(), self.stream.frames_read());
        if written > 0 && read == 0 {
            // The speaker takes some 100 ms to start. The samples until then would only add to
            // the delay.
            return Ok(());
        }
        if read > 0 && !self.started {
            self.started = true;
            // Room for the samples to come unevenly.
            let _ = self.stream.set_buffer_size_in_frames(3 * DELAY as i32);
        }
        let level = written - read;
        self.samples.clear();
        if level <= 0 {
            // At the start, or it ran empty: silence first, for the delay.
            self.samples.resize(DELAY * CHANNELS, 0);
            self.resampler = Resampler::new(DELAY);
        }
        let level = if level <= 0 { DELAY } else { level as usize };
        self.resampler.push(samples, level, &mut self.samples);
        // What the speaker takes no more is left out: it is late already.
        // Safety: `samples` has this many samples.
        match unsafe {
            let frames = (self.samples.len() / CHANNELS) as i32;
            self.stream.write(self.samples.as_ptr().cast(), frames, 0)
        } {
            // ndk 0.9 takes any number of samples written but 0 for an error.
            Err(AudioError::__Unknown(n)) if n > 0 => Ok(()),
            result => result.map(|_| ()),
        }
    }
}
