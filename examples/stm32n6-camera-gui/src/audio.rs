//! The camera's microphone, recorded with `parec` and played with `pacat`, through the sound
//! server, at the volume of the GUI. Nothing is written to a file.

use std::io::{Read, Write};
use std::process::{Child, Command, Stdio};
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};
use std::thread;

use crate::EndsWithUs;

const FORMAT: [&str; 3] = ["--rate=48000", "--format=s16le", "--channels=2"];

/// The source of the board's microphone, as the sound server names it.
fn find_source() -> Option<String> {
    let out = Command::new("pactl").args(["list", "short", "sources"]).output().ok()?;
    String::from_utf8_lossy(&out.stdout)
        .lines()
        .filter_map(|l| l.split('\t').nth(1))
        .find(|n| n.starts_with("alsa_input.usb-Embassy_Camera_H.264"))
        .map(str::to_owned)
}

pub struct Audio {
    record: Child,
    play: Child,
    /// Volume, 0.0 to 1.0, as `f32` bits.
    volume: Arc<AtomicU32>,
    /// Peak of the last block, 0.0 to 1.0, as `f32` bits.
    peak: Arc<AtomicU32>,
    pub source: String,
}

impl Audio {
    pub fn start(volume: f32) -> Result<Self, String> {
        let source = find_source().ok_or("no microphone of the board: is it connected, as a camera?")?;
        let mut record = Command::new("parec")
            .args(["-d", &source, "--latency-msec=10"])
            .args(FORMAT)
            .ends_with_us()
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .spawn()
            .map_err(|e| format!("parec: {e}"))?;
        let mut play = match Command::new("pacat")
            .args(["--playback", "--latency-msec=20", "--client-name=Camera H.264 GUI"])
            .args(FORMAT)
            .ends_with_us()
            .stdin(Stdio::piped())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
        {
            Ok(p) => p,
            Err(e) => {
                let _ = record.kill();
                let _ = record.wait();
                return Err(format!("pacat: {e}"));
            }
        };
        let mut input = record.stdout.take().unwrap();
        let mut output = play.stdin.take().unwrap();
        let volume = Arc::new(AtomicU32::new(volume.to_bits()));
        let peak = Arc::new(AtomicU32::new(0));
        let (v, p) = (volume.clone(), peak.clone());
        thread::spawn(move || {
            let mut buf = [0u8; 960 * 2]; // 5 ms
            while input.read_exact(&mut buf).is_ok() {
                let gain = f32::from_bits(v.load(Ordering::Relaxed));
                let mut max = 0i32;
                for b in buf.chunks_exact_mut(2) {
                    let s = i16::from_le_bytes([b[0], b[1]]);
                    max = max.max(i32::from(s).abs());
                    b.copy_from_slice(&((f32::from(s) * gain) as i16).to_le_bytes());
                }
                p.store((max as f32 / 32768.0).to_bits(), Ordering::Relaxed);
                if output.write_all(&buf).is_err() {
                    break;
                }
            }
            p.store(0, Ordering::Relaxed);
        });
        Ok(Self {
            record,
            play,
            volume,
            peak,
            source,
        })
    }

    pub fn set_volume(&self, volume: f32) {
        self.volume.store(volume.to_bits(), Ordering::Relaxed);
    }

    pub fn peak(&self) -> f32 {
        f32::from_bits(self.peak.load(Ordering::Relaxed))
    }
}

impl Drop for Audio {
    fn drop(&mut self) {
        // Ours: started in `start`.
        for child in [&mut self.record, &mut self.play] {
            let _ = child.kill();
            let _ = child.wait();
        }
    }
}
