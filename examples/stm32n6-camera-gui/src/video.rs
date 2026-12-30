//! The camera's H.264 stream, and what its decoder shares with the GUI: `ffmpeg.rs` on Linux,
//! `stream.rs` elsewhere.

use std::fmt;
use std::net::SocketAddr;
#[cfg(target_os = "linux")]
use std::path::PathBuf;
#[cfg(target_os = "android")]
use std::sync::Arc;
use std::sync::Mutex;
use std::time::Instant;

/// Where the stream comes from.
#[derive(Clone)]
pub enum Source {
    /// The UVC camera's video device.
    #[cfg(target_os = "linux")]
    Device(PathBuf),
    /// The UVC camera, which the app drives itself.
    #[cfg(target_os = "android")]
    Usb(Arc<crate::uvc::Camera>),
    /// The board as a network adapter: the TCP port of its stream.
    Network(SocketAddr),
}

impl fmt::Display for Source {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            #[cfg(target_os = "linux")]
            Source::Device(d) => write!(f, "{}", d.display()),
            #[cfg(target_os = "android")]
            Source::Usb(_) => f.write_str("USB camera"),
            Source::Network(addr) => write!(f, "tcp://{addr}"),
        }
    }
}

/// RGBA, and its width and height.
#[cfg(not(target_os = "android"))]
pub type Frame = (Vec<u8>, [usize; 2]);
#[cfg(target_os = "android")]
pub use crate::mediacodec::Frame;

#[derive(Default)]
pub struct Shared {
    /// The newest frame, until the GUI takes it.
    pub frame: Option<Frame>,
    /// The memory of a frame the GUI is done with, for another.
    #[cfg(not(target_os = "android"))]
    pub spare: Vec<u8>,
    pub frames: u64,
    /// Frames in the last whole second.
    pub fps: u32,
    pub ended: Option<String>,
}

/// Counts the frames of each second.
pub struct Rate {
    second: Instant,
    count: u32,
}

impl Rate {
    pub fn new() -> Self {
        Self {
            second: Instant::now(),
            count: 0,
        }
    }

    /// Hand `frame` to the GUI.
    pub fn show(&mut self, shared: &Mutex<Shared>, frame: Frame) {
        self.count += 1;
        let mut s = shared.lock().unwrap();
        #[cfg_attr(target_os = "android", allow(unused_variables))]
        if let Some(unseen) = s.frame.replace(frame) {
            #[cfg(not(target_os = "android"))]
            {
                s.spare = unseen.0;
            }
        }
        s.frames += 1;
        if self.second.elapsed().as_secs() >= 1 {
            s.fps = self.count;
            self.count = 0;
            self.second = Instant::now();
        }
    }
}
