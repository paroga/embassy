//! A window for the camera of `camera_usb_sim` and `camera_h264_usb` (examples/stm32n6), on
//! Linux, and an app for Android and iOS: shows its video, plays its microphone, logs the
//! presses of its USER button, and sets the bitrate or the QP of its encoder, its GOP and its
//! other options, and shows what it reports about each frame.
//!
//! ```text
//! cargo run --release
//! ```
//!
//! It takes the board as a UVC camera, if there is one, else as a USB network adapter, which
//! `camera_usb_sim` is if the USER button is held at its start, and which it finds by DNS-SD:
//! the stream over TCP, port 5000, and the controls and the button over port 5001. The
//! microphone is the UVC camera's only.
//! `N6_CAMERA=<IP address>` in the environment names the board, where DNS-SD doesn't get.
//!
//! The app for Android is the driver of the UVC camera and its microphone itself, see `uvc.rs`;
//! the one for iOS takes the board as a network adapter only. See `android/build.sh` and
//! `ios/project.yml` for how to build them.
//!
//! On Linux, it needs `ffmpeg` (decodes the H.264), `parec` and `pactl` (record the
//! microphone), and access to the board's USB device for the button of the camera, e.g. with a
//! udev rule like
//! `SUBSYSTEM=="usb", ATTR{idVendor}=="c0de", ATTR{idProduct}=="cafe", TAG+="uaccess"`.
//! It opens only the video device named `Camera H.264`.

#[cfg(any(target_os = "linux", target_os = "android"))]
#[cfg_attr(target_os = "android", path = "aaudio.rs")]
mod audio;
mod button;
mod controls;
mod encoder;
#[cfg(target_os = "linux")]
mod ffmpeg;
#[cfg(target_os = "android")]
mod gpu;
#[cfg(target_os = "android")]
mod mediacodec;
mod net;
#[cfg(any(not(any(target_os = "linux", target_os = "android")), test))]
mod openh264;
#[cfg(any(target_os = "android", test))]
mod resample;
#[cfg(any(not(target_os = "linux"), test))]
#[cfg_attr(target_os = "linux", allow(dead_code))]
mod stream;
#[cfg(any(target_os = "android", test))]
#[cfg_attr(target_os = "linux", allow(dead_code))]
mod uvc;
mod video;
#[cfg(target_os = "linux")]
mod xu;

use std::sync::{Arc, Mutex, mpsc};
use std::time::{Duration, Instant};
use std::{io, thread};

use controls::Controls;
use eframe::egui;
#[cfg(target_os = "linux")]
use ffmpeg::Video;
#[cfg(not(target_os = "linux"))]
use stream::Video;
#[cfg(target_os = "android")]
use winit::platform::android::activity::AndroidApp;

/// How long an app waits to look for the board again.
const RETRY: Duration = Duration::from_secs(2);

/// How often in a row the video of a USB camera may fail before the app leaves it alone, until
/// it is plugged in again: starting it over and over may hang the device.
#[cfg(target_os = "android")]
const FAILURES: u32 = 3;

/// A child process that ends with this one, even if killed: no ffmpeg holds the camera then.
#[cfg(target_os = "linux")]
trait EndsWithUs {
    fn ends_with_us(&mut self) -> &mut Self;
}

#[cfg(target_os = "linux")]
impl EndsWithUs for std::process::Command {
    fn ends_with_us(&mut self) -> &mut Self {
        use std::os::unix::process::CommandExt;
        // Safety: only prctl, which is async-signal-safe, between fork and exec.
        unsafe {
            self.pre_exec(|| {
                libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGTERM);
                Ok(())
            })
        }
    }
}

/// Show the window, until it is closed.
pub fn run(options: eframe::NativeOptions) -> eframe::Result {
    #[cfg(target_os = "android")]
    let android = options.android_app.clone().unwrap();
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1400.0, 820.0])
            .with_title("Camera H.264"),
        ..options
    };
    eframe::run_native(
        "Camera H.264",
        options,
        Box::new(move |cc| {
            Ok(Box::new(App::new(
                &cc.egui_ctx,
                #[cfg(target_os = "android")]
                android,
            )))
        }),
    )
}

/// The start of the Android app, in a thread of its `NativeActivity`.
#[cfg(target_os = "android")]
#[unsafe(no_mangle)]
fn android_main(app: AndroidApp) {
    let options = eframe::NativeOptions {
        android_app: Some(app),
        ..Default::default()
    };
    if let Err(e) = run(options) {
        // To the log of the system.
        eprintln!("{e}");
    }
}

/// The encoder's settings, as the GUI shows them.
struct Rate {
    kbps: u32,
    fixed_qp: bool,
    qp: u32,
    qp_now: u32,
    kbps_now: u32,
    gop: u32,
    gop_now: u32,
}

struct App {
    #[cfg(target_os = "android")]
    android: AndroidApp,
    start: Instant,
    /// The answer of the thread that looks for the board on the network, and when it began.
    search: Option<mpsc::Receiver<io::Result<(net::Link, net::Board)>>>,
    searched: Instant,
    /// Where the stream comes from.
    source: Option<video::Source>,
    /// The board as a network adapter, also for the button's thread.
    net: Arc<Mutex<Option<net::Link>>>,
    video: Option<Video>,
    /// The frame sizes the camera offers, and the one it streams.
    sizes: Vec<(u32, u32)>,
    size: (u32, u32),
    #[cfg(not(target_os = "android"))]
    texture: Option<egui::TextureHandle>,
    #[cfg(target_os = "android")]
    texture: Option<gpu::Picture>,
    #[cfg(any(target_os = "linux", target_os = "android"))]
    sound: Sound,
    button: Arc<Mutex<button::Shared>>,
    controls: Option<Box<dyn Controls>>,
    controls_error: Option<String>,
    rate: Rate,
    encoder: encoder::Encoder,
    /// Whether the picture of `camera_usb_sim` moves; `None` if the camera has no such control.
    moving: Option<bool>,
    last_poll: Instant,
    /// When the GUI last asked for an IDR frame, while the video shows none yet.
    idr_asked: Option<Instant>,
    /// How often in a row the video of the USB camera failed.
    #[cfg(target_os = "android")]
    failures: u32,
}

/// The microphone.
#[cfg(any(target_os = "linux", target_os = "android"))]
struct Sound {
    audio: Option<audio::Audio>,
    error: Option<String>,
    play: bool,
    volume: f32,
    /// When it was last started.
    #[cfg(target_os = "android")]
    tried: Instant,
}

impl App {
    fn new(ctx: &egui::Context, #[cfg(target_os = "android")] android: AndroidApp) -> Self {
        let c = ctx.clone();
        let net = Arc::new(Mutex::new(None));
        let mut app = Self {
            #[cfg(target_os = "android")]
            android,
            start: Instant::now(),
            search: None,
            searched: Instant::now(),
            source: None,
            net: net.clone(),
            video: None,
            sizes: Vec::new(),
            size: (1920, 1080),
            texture: None,
            #[cfg(any(target_os = "linux", target_os = "android"))]
            sound: Sound {
                audio: None,
                error: None,
                play: true,
                volume: 0.2,
                #[cfg(target_os = "android")]
                tried: Instant::now(),
            },
            button: button::watch(move || c.request_repaint(), net),
            controls: None,
            controls_error: None,
            rate: Rate {
                kbps: 24_000,
                fixed_qp: false,
                qp: 30,
                qp_now: 0,
                kbps_now: 0,
                gop: 30,
                gop_now: 0,
            },
            encoder: encoder::Encoder::default(),
            moving: None,
            last_poll: Instant::now(),
            idr_asked: None,
            #[cfg(target_os = "android")]
            failures: 0,
        };
        app.connect(ctx);
        app
    }

    /// Find the camera, and start the video, the audio and the controls: the UVC camera if
    /// there is one, else the board over the network, once `poll_search` has it.
    fn connect(&mut self, ctx: &egui::Context) {
        self.video = None;
        self.controls = None;
        self.source = None;
        *self.net.lock().unwrap() = None;
        self.moving = None;
        self.search = None;
        #[cfg(target_os = "linux")]
        if let Some(device) = xu::find_camera() {
            match xu::Unit::open(&device) {
                Ok(c) => self.take_controls(Box::new(c)),
                Err(e) => self.controls_error = Some(e.to_string()),
            }
            self.sizes = ffmpeg::sizes(&device);
            self.source = Some(video::Source::Device(device));
            self.start(ctx);
            return;
        }
        #[cfg(target_os = "android")]
        if let Some(camera) = uvc::camera() {
            self.sizes = camera.sizes();
            self.take_controls(Box::new(camera.clone()));
            self.source = Some(video::Source::Usb(camera));
            self.searched = Instant::now();
            self.start(ctx);
            return;
        }
        let (tx, rx) = mpsc::channel();
        self.search = Some(rx);
        self.searched = Instant::now();
        let ctx = ctx.clone();
        thread::spawn(move || {
            let _ = tx.send(net::connect());
            ctx.request_repaint();
        });
    }

    /// Take the board, if the search has found it.
    fn poll_search(&mut self, ctx: &egui::Context) {
        let Some(result) = self.search.as_ref().and_then(|s| s.try_recv().ok()) else {
            return;
        };
        self.search = None;
        match result {
            Ok((link, board)) => {
                self.sizes = link.sizes();
                *self.net.lock().unwrap() = Some(link.clone());
                self.take_controls(Box::new(link));
                self.source = Some(video::Source::Network(board.video));
                self.start(ctx);
            }
            Err(e) if cfg!(target_os = "linux") => {
                self.controls_error = Some(format!("no camera named \"Camera H.264\", nor on the network: {e}"));
            }
            Err(e) => self.controls_error = Some(format!("no camera on the network: {e}")),
        }
    }

    /// Start the video and the audio of the camera found.
    fn start(&mut self, ctx: &egui::Context) {
        if !self.sizes.contains(&self.size) {
            self.size = self.sizes.first().copied().unwrap_or((1920, 1080));
        }
        self.start_video(ctx);
        #[cfg(any(target_os = "linux", target_os = "android"))]
        self.set_play(self.sound.play);
    }

    /// Look for the board again if it is gone: an app has it only while it is plugged in and in
    /// the foreground.
    fn retry(&mut self, ctx: &egui::Context) {
        let ended = match &self.video {
            Some(v) => v.shared.lock().unwrap().ended.is_some(),
            None => true,
        };
        #[cfg(target_os = "android")]
        if uvc::camera().is_none() {
            self.failures = 0;
        } else if self.failures >= FAILURES {
            return;
        }
        if ended && self.search.is_none() && self.searched.elapsed() >= RETRY {
            #[cfg(target_os = "android")]
            if let (Some(v), Some(video::Source::Usb(_))) = (&self.video, &self.source) {
                let s = v.shared.lock().unwrap();
                if s.frames > 300 || s.ended.as_deref() == Some(stream::PAUSED) {
                    self.failures = 0;
                } else {
                    self.failures += 1;
                }
                if self.failures >= FAILURES {
                    // The reason stays on the screen.
                    return;
                }
            }
            self.connect(ctx);
        }
    }

    /// Read the settings of `c`, and keep it.
    fn take_controls(&mut self, c: Box<dyn Controls>) {
        if let Ok(v) = c.get(controls::TARGET_KBPS) {
            self.rate.kbps = v;
        }
        if let Ok(v) = c.get(controls::GOP_FRAMES) {
            self.rate.gop = v;
        }
        if let Ok(v) = c.get(controls::FIXED_QP) {
            self.rate.fixed_qp = v != 0;
            if v != 0 {
                self.rate.qp = v;
            }
        }
        self.encoder = encoder::Encoder::read(c.as_ref());
        self.moving = c.get(controls::MOVING).ok().map(|v| v != 0);
        self.controls = Some(c);
        self.controls_error = None;
    }

    /// Stream at `self.size`, stopping the stream before, if any.
    fn start_video(&mut self, ctx: &egui::Context) {
        // The camera takes a new size only while it doesn't stream.
        self.video = None;
        let Some(source) = &self.source else {
            return;
        };
        if let Some(link) = &*self.net.lock().unwrap() {
            if let Err(e) = link.set_size(self.size) {
                self.controls_error = Some(e.to_string());
            }
        }
        self.idr_asked = None;
        let c = ctx.clone();
        match Video::start(source, self.size, move || c.request_repaint()) {
            Ok(v) => self.video = Some(v),
            Err(e) => self.controls_error = Some(format!("video: {e}")),
        }
    }

    #[cfg(any(target_os = "linux", target_os = "android"))]
    fn set_play(&mut self, play: bool) {
        let s = &mut self.sound;
        s.play = play;
        s.audio = None;
        s.error = None;
        #[cfg(target_os = "android")]
        {
            s.tried = Instant::now();
        }
        if play && matches!(self.source, Some(video::Source::Network(_))) {
            s.error = Some("no microphone over the network".into());
        } else if play {
            #[cfg(target_os = "android")]
            let Some(video::Source::Usb(camera)) = &self.source else {
                return;
            };
            match audio::Audio::start(
                #[cfg(target_os = "android")]
                camera,
                s.volume,
            ) {
                Ok(a) => s.audio = Some(a),
                Err(e) => s.error = Some(e),
            }
        }
    }

    fn set(&mut self, selector: u8, value: u32) {
        if let Some(c) = &self.controls {
            if let Err(e) = c.set(selector, value) {
                self.controls_error = Some(e.to_string());
            }
        }
    }

    #[cfg(any(target_os = "linux", target_os = "android"))]
    fn audio_ui(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        ui.separator();
        ui.heading("Audio");
        let mut play = self.sound.play;
        if ui.checkbox(&mut play, "Play the microphone").changed() {
            self.set_play(play);
        }
        if ui
            .add(egui::Slider::new(&mut self.sound.volume, 0.0..=1.0).text("Volume"))
            .changed()
        {
            if let Some(a) = &self.sound.audio {
                a.set_volume(self.sound.volume);
            }
        }
        if let Some(a) = &self.sound.audio {
            ui.add(egui::ProgressBar::new(a.peak()).desired_height(8.0));
            ctx.request_repaint_after(Duration::from_millis(50));
        }
        if let Some(e) = &self.sound.error {
            ui.colored_label(egui::Color32::LIGHT_RED, e);
        }
    }

    fn side_panel(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        egui::ScrollArea::vertical().show(ui, |ui| self.side_panel_contents(ui, ctx));
    }

    fn side_panel_contents(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        ui.heading("Video");
        let mut size = self.size;
        egui::ComboBox::from_label("Resolution")
            .selected_text(format!("{} x {}", size.0, size.1))
            .show_ui(ui, |ui| {
                for &s in &self.sizes {
                    ui.selectable_value(&mut size, s, format!("{} x {}", s.0, s.1));
                }
            });
        if size != self.size {
            self.size = size;
            self.start_video(ctx);
        }
        if let Some(mut moving) = self.moving {
            if ui
                .checkbox(&mut moving, "Moving picture")
                .on_hover_text("camera_usb_sim: the gradient scrolls, or stands still")
                .changed()
            {
                self.moving = Some(moving);
                self.set(controls::MOVING, moving.into());
            }
        }

        ui.separator();
        ui.heading("Encoder");
        ui.add_enabled_ui(self.controls.is_some(), |ui| {
            ui.add_enabled_ui(!self.rate.fixed_qp, |ui| {
                ui.label("Target bitrate, kbit/s");
                let r = ui.add(egui::Slider::new(&mut self.rate.kbps, 1000..=40_000).step_by(500.0));
                if r.drag_stopped() || (r.changed() && !r.dragged()) {
                    self.set(controls::TARGET_KBPS, self.rate.kbps);
                }
            });
            if ui.checkbox(&mut self.rate.fixed_qp, "Fixed QP").changed() {
                let qp = if self.rate.fixed_qp { self.rate.qp } else { 0 };
                self.set(controls::FIXED_QP, qp);
            }
            ui.add_enabled_ui(self.rate.fixed_qp, |ui| {
                let r = ui.add(egui::Slider::new(&mut self.rate.qp, 1..=51).text("QP"));
                if r.drag_stopped() || (r.changed() && !r.dragged()) {
                    self.set(controls::FIXED_QP, self.rate.qp);
                }
            });
            ui.label("GOP, frames from one IDR frame to the next");
            let r = ui.add(egui::Slider::new(&mut self.rate.gop, 1..=300).logarithmic(true));
            if r.drag_stopped() || (r.changed() && !r.dragged()) {
                self.set(controls::GOP_FRAMES, self.rate.gop);
            }
            if ui.button("Request IDR frame").clicked() {
                self.set(controls::IDR_NOW, 1);
            }
            ui.label(format!(
                "Now: QP {}, {:.1} Mbit/s, GOP {}",
                self.rate.qp_now,
                f64::from(self.rate.kbps_now) / 1000.0,
                self.rate.gop_now
            ));
            if self.rate.gop_now == 1 && self.rate.gop > 1 {
                ui.label("(no P frames at this size: IDR frames only)");
            }
            self.encoder.stats_ui(ui, self.size);
            let set = egui::CollapsingHeader::new("Encoder options")
                .show(ui, |ui| self.encoder.options_ui(ui, self.size))
                .body_returned
                .unwrap_or_default();
            for (selector, value) in set {
                self.set(selector, value);
            }
            egui::CollapsingHeader::new("Encoder hardware").show(ui, |ui| self.encoder.hardware_ui(ui));
        });
        if let Some(e) = &self.controls_error {
            ui.colored_label(egui::Color32::LIGHT_RED, e);
        }
        if ui.button("Reconnect").clicked() {
            self.connect(ctx);
        }

        #[cfg(any(target_os = "linux", target_os = "android"))]
        self.audio_ui(ui, ctx);

        ui.separator();
        ui.heading("USER button");
        let b = self.button.lock().unwrap();
        if b.connected {
            let (text, color) = if b.pressed {
                ("pressed", egui::Color32::RED)
            } else {
                ("released", egui::Color32::GRAY)
            };
            ui.horizontal(|ui| {
                let (dot, _) = ui.allocate_exact_size(egui::Vec2::splat(10.0), egui::Sense::hover());
                ui.painter().circle_filled(dot.center(), 5.0, color);
                ui.label(format!("{text}, {} presses", b.presses));
            });
        } else if let Some(e) = &b.error {
            ui.colored_label(egui::Color32::LIGHT_RED, format!("not connected: {e}"));
        }
        egui::ScrollArea::vertical().max_height(240.0).show(ui, |ui| {
            for e in b.log.iter().rev() {
                let t = e.time.duration_since(self.start).as_secs_f64();
                let what = if e.pressed { "pressed" } else { "released" };
                ui.monospace(format!("{t:9.3} s  {what:8}  #{}", e.presses));
            }
        });
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = &ui.ctx().clone();
        self.poll_search(ctx);
        if cfg!(not(target_os = "linux")) {
            self.retry(ctx);
        }
        // It ends in the background, or with an error.
        #[cfg(target_os = "android")]
        if self.sound.play
            && self.sound.audio.as_ref().is_none_or(audio::Audio::ended)
            && self.sound.tried.elapsed() >= RETRY
            && matches!(self.source, Some(video::Source::Usb(_)))
        {
            self.set_play(true);
        }
        // The encoder's values, twice a second.
        if self.last_poll.elapsed() >= Duration::from_millis(500) {
            self.last_poll = Instant::now();
            if let Some(c) = &self.controls {
                self.rate.qp_now = c.get(controls::QP_NOW).unwrap_or(0);
                self.rate.kbps_now = c.get(controls::KBPS_NOW).unwrap_or(0);
                self.rate.gop_now = c.get(controls::GOP_NOW).unwrap_or(0);
                self.encoder.read_reports(c.as_ref());
            }
        }
        ctx.request_repaint_after(Duration::from_millis(500));

        let mut status = String::new();
        if let Some(v) = &self.video {
            let mut s = v.shared.lock().unwrap();
            #[cfg(target_os = "android")]
            if let Some(frame) = s.frame.take() {
                match &mut self.texture {
                    Some(t) => t.set(frame),
                    None => self.texture = Some(gpu::Picture::new(frame)),
                }
            }
            #[cfg(not(target_os = "android"))]
            if let Some((frame, size)) = s.frame.take() {
                let image = egui::ColorImage::from_rgba_unmultiplied(size, &frame);
                s.spare = frame;
                match &mut self.texture {
                    Some(t) => t.set(image, egui::TextureOptions::LINEAR),
                    None => self.texture = Some(ctx.load_texture("video", image, egui::TextureOptions::LINEAR)),
                }
            }
            // ffmpeg drops what it reads while it looks at the stream (`-fflags nobuffer`, else
            // it stays as many frames behind), the IDR frame the stream starts with too: until
            // it shows a frame, ask for another IDR frame now and then.
            if s.frames == 0
                && s.ended.is_none()
                && self.idr_asked.is_none_or(|t| t.elapsed() >= Duration::from_millis(300))
            {
                self.idr_asked = Some(Instant::now());
                if let Some(c) = &self.controls {
                    let _ = c.set(controls::IDR_NOW, 1);
                }
                ctx.request_repaint_after(Duration::from_millis(300));
            }
            status = match &s.ended {
                Some(e) => format!("video stopped: {e}"),
                None => format!("{} fps, {} frames", s.fps, s.frames),
            };
        }

        // What the system's bars and the camera's cutout of a phone leave.
        let content = egui::UiBuilder::new().max_rect(ctx.content_rect());
        ui.scope_builder(content, |ui| self.contents(ui, ctx, &status));
    }

    /// Tell egui what Android's bars cover: winit doesn't.
    #[cfg(target_os = "android")]
    fn raw_input_hook(&mut self, ctx: &egui::Context, input: &mut egui::RawInput) {
        let content = self.android.content_rect();
        let Some(window) = self.android.native_window() else {
            return;
        };
        if content.right <= content.left || content.bottom <= content.top {
            return;
        }
        let points = |pixels: i32| pixels.max(0) as f32 / ctx.pixels_per_point();
        input.safe_area_insets = Some(egui::SafeAreaInsets(egui::epaint::MarginF32 {
            left: points(content.left),
            top: points(content.top),
            right: points(window.width() - content.right),
            bottom: points(window.height() - content.bottom),
        }));
    }
}

impl App {
    fn contents(&mut self, ui: &mut egui::Ui, ctx: &egui::Context, status: &str) {
        // The controls below the video on a phone held upright.
        let space = ui.available_size();
        if space.x < space.y {
            egui::Panel::bottom("controls below")
                .exact_size(space.y * 0.6)
                .show(ui, |ui| self.side_panel(ui, ctx));
        } else {
            egui::Panel::right("controls")
                .min_size(280.0)
                .show(ui, |ui| self.side_panel(ui, ctx));
        }
        egui::Panel::bottom("status").show(ui, |ui| {
            let device = self.source.as_ref().map_or("no camera".into(), |d| d.to_string());
            #[cfg(not(target_os = "linux"))]
            let source = "";
            #[cfg(target_os = "linux")]
            let source = self.sound.audio.as_ref().map_or("", |a| a.source.as_str());
            ui.label(format!("{device}  {status}  {source}"));
        });
        egui::CentralPanel::default().show(ui, |ui| match &self.texture {
            Some(t) => {
                // The whole space, and the image in its middle, as large as it fits.
                let space = ui.available_rect_before_wrap();
                ui.allocate_rect(space, egui::Sense::hover());
                #[cfg(target_os = "android")]
                let tex = t.size();
                #[cfg(not(target_os = "android"))]
                let tex = t.resolution_vec2();
                let fit = (space.width() / tex.x).min(space.height() / tex.y);
                let rect = egui::Rect::from_center_size(space.center(), tex * fit);
                #[cfg(target_os = "android")]
                t.paint(ui, rect);
                #[cfg(not(target_os = "android"))]
                egui::Image::new(t).paint_at(ui, rect);
                // The encoder's areas, in macroblocks of the stream.
                let (w, h) = (self.size.0 as f32, self.size.1 as f32);
                let at = |x: u32, y: u32| {
                    rect.min + egui::vec2(x as f32 * 16.0 / w * rect.width(), y as f32 * 16.0 / h * rect.height())
                };
                for (area, color) in self.encoder.areas() {
                    if let Some(a) = area {
                        let r = egui::Rect::from_min_max(at(a.left, a.top), at(a.right, a.bottom)).intersect(rect);
                        ui.painter()
                            .rect_stroke(r, 0.0, egui::Stroke::new(2.0, color), egui::StrokeKind::Inside);
                    }
                }
            }
            None => {
                ui.centered_and_justified(|ui| ui.label("waiting for video…"));
            }
        });
    }
}
