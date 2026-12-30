//! The decoder on Linux: an ffmpeg process, which reads the camera's video device, or the
//! network.

use std::io::Read;
use std::path::Path;
use std::process::{Child, Command, Stdio};
use std::sync::{Arc, Mutex};
use std::thread;

use crate::EndsWithUs;
use crate::video::{Rate, Shared, Source};

/// Frames wider than this are scaled down to it, as the window is no larger.
const MAX_WIDTH: u32 = 1280;

/// The frame sizes the camera at `device` offers for H.264, largest first.
pub fn sizes(device: &Path) -> Vec<(u32, u32)> {
    let Ok(out) = Command::new("v4l2-ctl")
        .arg("-d")
        .arg(device)
        .arg("--list-framesizes=H264")
        .output()
    else {
        return Vec::new();
    };
    // "\tSize: Discrete 1920x1080"
    let mut sizes: Vec<(u32, u32)> = String::from_utf8_lossy(&out.stdout)
        .lines()
        .filter_map(|l| l.trim().strip_prefix("Size: Discrete "))
        .filter_map(|s| s.split_once('x'))
        .filter_map(|(w, h)| Some((w.parse().ok()?, h.parse().ok()?)))
        .collect();
    sizes.sort_by(|a, b| b.cmp(a));
    sizes
}

pub struct Video {
    child: Child,
    pub shared: Arc<Mutex<Shared>>,
}

impl Video {
    /// Decode the stream of `source`, of frames of `size`; `repaint` is called for each frame.
    pub fn start(source: &Source, size: (u32, u32), repaint: impl Fn() + Send + 'static) -> std::io::Result<Self> {
        let (width, height) = if size.0 > MAX_WIDTH {
            (MAX_WIDTH, size.1 * MAX_WIDTH / size.0)
        } else {
            size
        };
        let scale = format!("scale={width}:{height}");
        let input = format!("{}x{}", size.0, size.1);
        let mut command = Command::new("ffmpeg");
        command.args(["-hide_banner", "-loglevel", "error", "-nostdin"]).args([
            "-fflags",
            "nobuffer",
            "-flags",
            "low_delay",
            "-probesize",
            "32",
            "-analyzeduration",
            "0",
        ]);
        match source {
            Source::Device(device) => command
                .args([
                    "-f",
                    "v4l2",
                    "-input_format",
                    "h264",
                    "-video_size",
                    &input,
                    "-framerate",
                    "30",
                ])
                .arg("-i")
                .arg(device),
            // The board's Annex B byte stream, which has no timestamps.
            Source::Network(addr) => command.args(["-f", "h264", "-framerate", "30", "-i", &format!("tcp://{addr}")]),
        };
        // Each frame once: by default, ffmpeg fills gaps of the timestamps with copies of the frame
        // before. With so little probed, it gives the first packet the timestamp 0 and the next one
        // the uptime of the PC: the video would stand still for as many frames.
        let mut child = command
            .args(["-vf", &scale, "-pix_fmt", "rgba", "-fps_mode", "passthrough"])
            .args(["-f", "rawvideo", "-"])
            .stdin(Stdio::null())
            .ends_with_us()
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()?;
        let mut stdout = child.stdout.take().unwrap();
        let mut stderr = child.stderr.take().unwrap();
        let shared = Arc::new(Mutex::new(Shared::default()));
        let s = shared.clone();
        thread::spawn(move || {
            let mut rate = Rate::new();
            loop {
                let mut buf = std::mem::take(&mut s.lock().unwrap().spare);
                buf.resize(width as usize * height as usize * 4, 0);
                if stdout.read_exact(&mut buf).is_err() {
                    break;
                }
                rate.show(&s, (buf, [width as usize, height as usize]));
                repaint();
            }
            let mut err = String::new();
            let _ = stderr.read_to_string(&mut err);
            let last = err.lines().last().unwrap_or("ffmpeg ended").to_owned();
            s.lock().unwrap().ended = Some(last);
            repaint();
        });
        Ok(Self { child, shared })
    }
}

impl Drop for Video {
    fn drop(&mut self) {
        // Ours: started in `start`.
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}
