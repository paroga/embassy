//! The encoder's options, what it reports about the last frame, and what it is built with: the
//! controls 8 to 32 of the Extension Unit, see the table in `../stm32n6/src/rate_control.rs`.

use eframe::egui;

use crate::controls::Controls;

/// The selectors of the options, which the host sets: 8 to 25.
const FIRST_OPTION: u8 = 8;
const OPTIONS: usize = 18;

const ENTROPY: usize = 0;
const SLICE_ROWS: usize = 1;
const TRANSFORM_8X8: usize = 2;
const DEBLOCKING: usize = 3;
const DEBLOCK_ALPHA: usize = 4;
const DEBLOCK_BETA: usize = 5;
const CHROMA_QP: usize = 6;
const CONSTRAINED_INTRA: usize = 7;
const QUARTER_PEL: usize = 8;
const MB_QP_RANGE: usize = 9;
const MAD_QP: usize = 10;
const MAD_THRESHOLD: usize = 11;
const CIR_INTERVAL: usize = 12;
const CIR_START: usize = 13;
const INTRA_AREA: usize = 14;
const ROI1: usize = 15;
const ROI2: usize = 16;
const ROI_QP: usize = 17;

/// The firmware's defaults.
const DEFAULTS: [u32; OPTIONS] = [1, 4, 0, 0, 4, 9, 14, 0, 1, 0, 8, 16, 0, 0, 0, 0, 0, 0];

/// The selectors of the reports, which only the camera sets: 26 to 32.
const FIRST_REPORT: u8 = 26;
const REPORTS: usize = 7;

/// The colours of the areas, on the video too.
pub const INTRA_COLOR: egui::Color32 = egui::Color32::from_rgb(255, 200, 0);
pub const ROI1_COLOR: egui::Color32 = egui::Color32::from_rgb(0, 220, 0);
pub const ROI2_COLOR: egui::Color32 = egui::Color32::from_rgb(0, 200, 255);

/// A rectangle of macroblocks: columns `left..right`, rows `top..bottom`, packed as in the
/// control: left in the low byte.
#[derive(Copy, Clone, PartialEq, Eq)]
pub struct Area {
    pub left: u32,
    pub top: u32,
    pub right: u32,
    pub bottom: u32,
}

impl Area {
    fn unpack(v: u32) -> Option<Self> {
        let [left, top, right, bottom] = v.to_le_bytes().map(u32::from);
        (left < right && top < bottom).then_some(Self {
            left,
            top,
            right,
            bottom,
        })
    }

    fn pack(&self) -> u32 {
        u32::from_le_bytes([self.left, self.top, self.right, self.bottom].map(|v| v.min(255) as u8))
    }
}

/// The options as the camera has them, and its reports.
pub struct Encoder {
    options: [u32; OPTIONS],
    /// ID, configuration 1 and 2, mean QP times 100, squared error, bytes and µs of the last
    /// frame.
    reports: [u32; REPORTS],
}

impl Default for Encoder {
    fn default() -> Self {
        Self {
            options: DEFAULTS,
            reports: [0; REPORTS],
        }
    }
}

/// Send a slider's value once it stops moving.
fn done(r: &egui::Response) -> bool {
    r.drag_stopped() || (r.changed() && !r.dragged())
}

impl Encoder {
    /// The options of the camera: those it doesn't have keep their defaults.
    pub fn read(c: &dyn Controls) -> Self {
        let mut e = Self::default();
        e.read_reports(c);
        for (i, v) in e.options.iter_mut().enumerate() {
            if let Ok(value) = c.get(FIRST_OPTION + i as u8) {
                *v = value;
            }
        }
        e
    }

    pub fn read_reports(&mut self, c: &dyn Controls) {
        for (i, v) in self.reports.iter_mut().enumerate() {
            *v = c.get(FIRST_REPORT + i as u8).unwrap_or(0);
        }
    }

    /// The areas to draw on the video: intra area, ROI 1 and 2.
    pub fn areas(&self) -> [(Option<Area>, egui::Color32); 3] {
        [
            (Area::unpack(self.options[INTRA_AREA]), INTRA_COLOR),
            (Area::unpack(self.options[ROI1]), ROI1_COLOR),
            (Area::unpack(self.options[ROI2]), ROI2_COLOR),
        ]
    }

    /// The statistics of the last frame, of a `size` stream.
    pub fn stats_ui(&self, ui: &mut egui::Ui, size: (u32, u32)) {
        let [_, _, _, mean_qp, squared_error, bytes, us] = self.reports;
        let mbs = size.0.div_ceil(16) * size.1.div_ceil(16);
        // 13x13 luma pixels of each macroblock.
        let psnr = match squared_error {
            0 => "–".to_string(),
            e => format!(
                "{:.1} dB",
                10.0 * (255.0f64 * 255.0 * 169.0 * f64::from(mbs) / f64::from(e)).log10()
            ),
        };
        ui.label(format!(
            "Last frame: {:.1} KB, mean QP {:.2}, PSNR {psnr}, done {:.1} ms after its start",
            f64::from(bytes) / 1000.0,
            f64::from(mean_qp) / 100.0,
            f64::from(us) / 1000.0
        ));
    }

    /// What the encoder is built with.
    pub fn hardware_ui(&self, ui: &mut egui::Ui) {
        let [id, c1, c2, ..] = self.reports;
        if id == 0 {
            ui.label("not reported: is the firmware up to date?");
            return;
        }
        let bit = |v: u32, b: u32| if v >> b & 1 != 0 { "yes" } else { "no" };
        egui::Grid::new("hardware").num_columns(2).show(ui, |ui| {
            let mut row = |name: &str, value: String| {
                ui.label(name);
                ui.monospace(value);
                ui.end_row();
            };
            row(
                "Product",
                format!(
                    "{:04x} v{}.{} build {}",
                    id >> 16,
                    id >> 12 & 0xF,
                    id >> 4 & 0xFF,
                    id & 0xF
                ),
            );
            row("Max width", format!("{} pixels", c1 & 0xFFF));
            row("H.264 / JPEG", format!("{} / {}", bit(c1, 27), bit(c1, 25)));
            row(
                "Search area",
                format!("{} MB rows", if c1 >> 29 & 1 != 0 { 3 } else { 5 }),
            );
            row("Stabilization", bit(c1, 24).into());
            row("RGB input", bit(c1, 28).into());
            row("Downscaling", bit(c1, 30).into());
            row("Temporal layers", bit(c2, 25).into());
            row("Quality enhancement", bit(c2, 27).into());
            row("Ref. compression", format!("{}", c2 >> 28 & 3));
            row("Raw", format!("{id:08x} {c1:08x} {c2:08x}"));
        });
    }

    /// The options, for a `size` stream: the controls to set, `(selector, value)`.
    pub fn options_ui(&mut self, ui: &mut egui::Ui, size: (u32, u32)) -> Vec<(u8, u32)> {
        let mut set = Vec::new();
        let o = &mut self.options;
        let mut send = |i: usize, v: u32| set.push((FIRST_OPTION + i as u8, v));

        ui.label(format!(
            "Profile: {}",
            match (o[TRANSFORM_8X8], o[ENTROPY]) {
                (1, _) => "high",
                (_, 1) => "main",
                _ => "constrained baseline",
            }
        ));
        ui.horizontal(|ui| {
            ui.label("Entropy coding");
            for (v, name) in [(0, "CAVLC"), (1, "CABAC")] {
                if ui.radio_value(&mut o[ENTROPY], v, name).changed() {
                    send(ENTROPY, v);
                }
            }
        })
        .response
        .on_hover_text("camera_usb_sim only: CABAC is about a sixth smaller");
        let mut t8 = o[TRANSFORM_8X8] != 0;
        if ui
            .checkbox(&mut t8, "8x8 transform (high profile)")
            .on_hover_text("New SPS and PPS: an IDR frame next")
            .changed()
        {
            o[TRANSFORM_8X8] = t8.into();
            send(TRANSFORM_8X8, t8.into());
        }
        let r = ui
            .add(egui::Slider::new(&mut o[SLICE_ROWS], 0..=127).text("MB rows per slice"))
            .on_hover_text("0: one slice per frame, sent only when it is done");
        if done(&r) {
            send(SLICE_ROWS, o[SLICE_ROWS]);
        }
        let mut qpel = o[QUARTER_PEL] != 0;
        if ui.checkbox(&mut qpel, "Quarter pixel motion vectors").changed() {
            o[QUARTER_PEL] = qpel.into();
            send(QUARTER_PEL, qpel.into());
        }
        let mut ci = o[CONSTRAINED_INTRA] != 0;
        if ui
            .checkbox(&mut ci, "Constrained intra prediction")
            .on_hover_text("Errors spread less; new PPS: an IDR frame next")
            .changed()
        {
            o[CONSTRAINED_INTRA] = ci.into();
            send(CONSTRAINED_INTRA, ci.into());
        }

        ui.separator();
        ui.horizontal(|ui| {
            ui.label("Deblocking");
            for (v, name) in [(0, "on"), (1, "off"), (2, "off at slice edges")] {
                if ui.radio_value(&mut o[DEBLOCKING], v, name).changed() {
                    send(DEBLOCKING, v);
                }
            }
        });
        for (i, name) in [(DEBLOCK_ALPHA, "alpha offset / 2"), (DEBLOCK_BETA, "beta offset / 2")] {
            let mut v = o[i] as i32 - 6;
            let r = ui.add_enabled(o[DEBLOCKING] != 1, egui::Slider::new(&mut v, -6..=6).text(name));
            o[i] = (v + 6) as u32;
            if done(&r) {
                send(i, o[i]);
            }
        }
        let mut v = o[CHROMA_QP] as i32 - 12;
        let r = ui
            .add(egui::Slider::new(&mut v, -12..=12).text("chroma QP offset"))
            .on_hover_text("Higher: fewer bits for colour. New PPS: an IDR frame next");
        o[CHROMA_QP] = (v + 12) as u32;
        if done(&r) {
            send(CHROMA_QP, o[CHROMA_QP]);
        }

        ui.separator();
        ui.label("Adaptive QP");
        let r = ui
            .add(egui::Slider::new(&mut o[MB_QP_RANGE], 0..=15).text("MB rate control range"))
            .on_hover_text("0: off. Else each macroblock's QP moves by up to this from the frame's");
        if done(&r) {
            send(MB_QP_RANGE, o[MB_QP_RANGE]);
        }
        let mut v = o[MAD_QP] as i32 - 8;
        let r = ui
            .add(egui::Slider::new(&mut v, -8..=7).text("QP change of flat MBs"))
            .on_hover_text("Of the macroblocks whose prediction error is below the threshold");
        o[MAD_QP] = (v + 8) as u32;
        if done(&r) {
            send(MAD_QP, o[MAD_QP]);
        }
        let r = ui.add(egui::Slider::new(&mut o[MAD_THRESHOLD], 0..=63).text("flatness threshold / 256"));
        if done(&r) {
            send(MAD_THRESHOLD, o[MAD_THRESHOLD]);
        }

        ui.separator();
        let mbs = size.0.div_ceil(16) * size.1.div_ceil(16);
        ui.label("Cyclic intra refresh (P frames)");
        let r = ui
            .add(egui::Slider::new(&mut o[CIR_INTERVAL], 0..=mbs.max(1)).text("every n-th MB"))
            .on_hover_text("0: off");
        if done(&r) {
            send(CIR_INTERVAL, o[CIR_INTERVAL]);
        }
        let r = ui.add(egui::Slider::new(&mut o[CIR_START], 0..=mbs.max(1)).text("first MB"));
        if done(&r) {
            send(CIR_START, o[CIR_START]);
        }

        ui.separator();
        let (mb_w, mb_h) = (size.0.div_ceil(16), size.1.div_ceil(16));
        if area_ui(ui, "Intra area", INTRA_COLOR, &mut o[INTRA_AREA], mb_w, mb_h) {
            send(INTRA_AREA, o[INTRA_AREA]);
        }
        for (i, name, color, shift) in [(ROI1, "ROI 1", ROI1_COLOR, 0), (ROI2, "ROI 2", ROI2_COLOR, 4)] {
            if area_ui(ui, name, color, &mut o[i], mb_w, mb_h) {
                send(i, o[i]);
            }
            if o[i] != 0 {
                let mut q = o[ROI_QP] >> shift & 0xF;
                let r = ui.add(egui::Slider::new(&mut q, 0..=15).text(format!("{name}: QP lower by")));
                o[ROI_QP] = o[ROI_QP] & !(0xF << shift) | q << shift;
                if done(&r) {
                    send(ROI_QP, o[ROI_QP]);
                }
            }
        }

        ui.separator();
        if ui.button("Defaults").clicked() {
            for (i, (v, d)) in o.iter_mut().zip(DEFAULTS).enumerate() {
                if *v != d {
                    *v = d;
                    send(i, d);
                }
            }
        }
        set
    }
}

/// An area of macroblocks in `v`, of a picture of `mb_w` x `mb_h`: whether it changed.
fn area_ui(ui: &mut egui::Ui, name: &str, color: egui::Color32, v: &mut u32, mb_w: u32, mb_h: u32) -> bool {
    let mut on = *v != 0;
    let mut changed = false;
    ui.horizontal(|ui| {
        ui.colored_label(color, "■");
        if ui.checkbox(&mut on, name).changed() {
            // The middle quarter to start with.
            *v = if on {
                Area {
                    left: mb_w / 4,
                    top: mb_h / 4,
                    right: mb_w - mb_w / 4,
                    bottom: mb_h - mb_h / 4,
                }
                .pack()
            } else {
                0
            };
            changed = true;
        }
    });
    if let Some(mut a) = Area::unpack(*v) {
        ui.horizontal(|ui| {
            ui.label("    MB columns");
            let r1 = ui.add(egui::DragValue::new(&mut a.left).range(0..=a.right - 1));
            ui.label("to");
            let r2 = ui.add(egui::DragValue::new(&mut a.right).range(a.left + 1..=mb_w));
            ui.label("rows");
            let r3 = ui.add(egui::DragValue::new(&mut a.top).range(0..=a.bottom - 1));
            ui.label("to");
            let r4 = ui.add(egui::DragValue::new(&mut a.bottom).range(a.top + 1..=mb_h));
            if [r1, r2, r3, r4].iter().any(done) {
                changed = true;
            }
        });
        *v = a.pack();
    }
    changed
}
