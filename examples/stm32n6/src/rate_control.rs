//! The rate control of the H.264 camera examples, and the encoder's options, which the host sets
//! over a vendor-specific UVC Extension Unit: the bitrate to aim for, or a fixed QP, and the GOP,
//! the frames from one IDR frame to the next. It may also ask for an IDR frame at once. The host
//! also reads the QP, the bitrate and the GOP the encoder gets, what the encoder is built with,
//! and what it found in the last frame.
//!
//! The unit's GUID is `041a2d9f-5f8c-4952-9c52-7eab4f67ae83`. Its controls, unsigned,
//! little-endian:
//!
//! | Selector | Bytes | Control                                                                  |
//! |----------|-------|--------------------------------------------------------------------------|
//! | 1        | 4     | target bitrate in kbit/s, 1000 to 40000, 24000 by default                |
//! | 2        | 1     | fixed QP, 1 to 51, or 0, the default, for the rate control to pick it     |
//! | 3        | 1     | read-only: the QP of the last frame                                      |
//! | 4        | 4     | read-only: the bitrate of the last second in kbit/s                      |
//! | 5        | 2     | GOP in frames, 1 (IDR frames only) to 300, 30 by default                 |
//! | 6        | 1     | 1 for an IDR frame next; reads 0 once the encoder took it                |
//! | 7        | 2     | read-only: the GOP of the encoder, 1 where the size has no P frames      |
//! | 8        | 1     | entropy coding: 0 CAVLC, 1 CABAC, the default (`camera_usb_sim` only)    |
//! | 9        | 1     | macroblock rows per slice while streaming, 0 to 127, 0 for one slice;    |
//! |          |       | 4 by default                                                             |
//! | 10       | 1     | 1 for the 8x8 transform, a high profile stream                           |
//! | 11       | 1     | deblocking filter: 0 on, 1 off, 2 off at slice edges                     |
//! | 12       | 1     | deblocking alpha offset / 2, plus 6: 0 to 12, 4 (-2) by default          |
//! | 13       | 1     | deblocking beta offset / 2, plus 6: 0 to 12, 9 (3) by default            |
//! | 14       | 1     | chroma QP offset plus 12: 0 to 24, 14 (2) by default                     |
//! | 15       | 1     | 1 for constrained intra prediction                                       |
//! | 16       | 1     | 1 for quarter pixel motion vectors, the default; 0 whole pixels          |
//! | 17       | 1     | per macroblock rate control: QP range 0 (off) to 15                      |
//! | 18       | 1     | QP change of flat macroblocks plus 8: 0 to 15, 8 (none) by default       |
//! | 19       | 1     | flatness threshold / 256 of that, 0 to 63, 16 by default                 |
//! | 20       | 2     | cyclic intra refresh: every so many macroblocks, 0 (off) to 65535        |
//! | 21       | 2     | cyclic intra refresh: first macroblock                                   |
//! | 22       | 4     | intra area, in macroblocks: left, top, right, bottom bytes, the last two |
//! |          |       | after it; empty, 0, by default                                           |
//! | 23       | 4     | region of interest 1, like 22                                            |
//! | 24       | 4     | region of interest 2, like 22                                            |
//! | 25       | 1     | QP reduction in region 1 (low nibble) and 2 (high nibble), 0 to 15       |
//! | 26       | 4     | read-only: encoder ID, SWREG0                                            |
//! | 27       | 4     | read-only: encoder configuration, SWREG63                                |
//! | 28       | 4     | read-only: encoder configuration, SWREG296                               |
//! | 29       | 2     | read-only: mean QP of the macroblocks of the last frame, times 100       |
//! | 30       | 4     | read-only: squared luma error of the last frame, see `FrameStats`        |
//! | 31       | 4     | read-only: bytes of the last frame                                       |
//! | 32       | 4     | read-only: µs from the start of the last frame to its end                |
//! | 33       | 1     | 1 for a moving picture, the default; 0 to stop it (`camera_usb_sim` only) |
//!
//! The encoder takes what the host set, and the read-only controls follow it, once a frame while
//! the camera streams. A change of 10, 14 or 15, which are in the SPS or PPS, makes the next
//! frame an IDR frame. `camera-controls.py` reads and sets them on Linux. Without the camera,
//! [`get`] and [`set`] read and set them, as `camera_usb_sim` does for its TCP clients.

use core::sync::atomic::{AtomicU32, Ordering};

use embassy_stm32::venc::{Deblocking, Entropy, FrameStats, FrameType, H264Options, HardwareConfig, MbArea};
use embassy_usb::class::uvc::device::{Camera, ControlRange, ExtensionControl, ExtensionUnit};
use embassy_usb::driver::Driver;

/// `041a2d9f-5f8c-4952-9c52-7eab4f67ae83`, as it is in the descriptor.
const GUID: [u8; 16] = [
    0x9f, 0x2d, 0x1a, 0x04, 0x8c, 0x5f, 0x52, 0x49, 0x9c, 0x52, 0x7e, 0xab, 0x4f, 0x67, 0xae, 0x83,
];

const TARGET_KBPS: u8 = 1;
const FIXED_QP: u8 = 2;
const QP_NOW: u8 = 3;
const KBPS_NOW: u8 = 4;
const GOP_FRAMES: u8 = 5;
const IDR_NOW: u8 = 6;
const GOP_NOW: u8 = 7;
/// The first and the last of the encoder's options, 8 to 25, which the host sets.
const FIRST_OPTION: u8 = 8;
const LAST_OPTION: u8 = 25;
/// The first and the last of what the encoder reports, 26 to 32, in `REPORTS`.
const HW_ID: u8 = 26;
const ENCODE_US: u8 = 32;
const MOVING: u8 = 33;

/// Of the options.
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
const OPTIONS: usize = (LAST_OPTION - FIRST_OPTION + 1) as usize;

/// The bitrate the rate control aims for by default: about 100 KB per frame at 30 fps.
const DEFAULT_KBPS: u32 = 24_000;
/// The GOP by default: an IDR frame a second at 30 fps.
const DEFAULT_GOP: u32 = 30;

static CONTROLS: [ExtensionControl; 33] = [
    ExtensionControl::new(4, ControlRange::new(1000, 40_000, 1, DEFAULT_KBPS)),
    ExtensionControl::new(1, ControlRange::new(0, 51, 1, 0)),
    ExtensionControl::read_only(1, ControlRange::new(0, 51, 1, 0)),
    ExtensionControl::read_only(4, ControlRange::new(0, u32::MAX, 1, 0)),
    ExtensionControl::new(2, ControlRange::new(1, 300, 1, DEFAULT_GOP)),
    ExtensionControl::new(1, ControlRange::new(0, 1, 1, 0)),
    ExtensionControl::read_only(2, ControlRange::new(1, 300, 1, 1)),
    // The options: 8 to 25.
    ExtensionControl::new(1, ControlRange::new(0, 1, 1, OPTION_DEFAULTS[ENTROPY])),
    ExtensionControl::new(1, ControlRange::new(0, 127, 1, OPTION_DEFAULTS[SLICE_ROWS])),
    ExtensionControl::new(1, ControlRange::new(0, 1, 1, OPTION_DEFAULTS[TRANSFORM_8X8])),
    ExtensionControl::new(1, ControlRange::new(0, 2, 1, OPTION_DEFAULTS[DEBLOCKING])),
    ExtensionControl::new(1, ControlRange::new(0, 12, 1, OPTION_DEFAULTS[DEBLOCK_ALPHA])),
    ExtensionControl::new(1, ControlRange::new(0, 12, 1, OPTION_DEFAULTS[DEBLOCK_BETA])),
    ExtensionControl::new(1, ControlRange::new(0, 24, 1, OPTION_DEFAULTS[CHROMA_QP])),
    ExtensionControl::new(1, ControlRange::new(0, 1, 1, OPTION_DEFAULTS[CONSTRAINED_INTRA])),
    ExtensionControl::new(1, ControlRange::new(0, 1, 1, OPTION_DEFAULTS[QUARTER_PEL])),
    ExtensionControl::new(1, ControlRange::new(0, 15, 1, OPTION_DEFAULTS[MB_QP_RANGE])),
    ExtensionControl::new(1, ControlRange::new(0, 15, 1, OPTION_DEFAULTS[MAD_QP])),
    ExtensionControl::new(1, ControlRange::new(0, 63, 1, OPTION_DEFAULTS[MAD_THRESHOLD])),
    ExtensionControl::new(2, ControlRange::new(0, 65535, 1, OPTION_DEFAULTS[CIR_INTERVAL])),
    ExtensionControl::new(2, ControlRange::new(0, 65535, 1, OPTION_DEFAULTS[CIR_START])),
    ExtensionControl::new(4, ControlRange::new(0, u32::MAX, 1, OPTION_DEFAULTS[INTRA_AREA])),
    ExtensionControl::new(4, ControlRange::new(0, u32::MAX, 1, OPTION_DEFAULTS[ROI1])),
    ExtensionControl::new(4, ControlRange::new(0, u32::MAX, 1, OPTION_DEFAULTS[ROI2])),
    ExtensionControl::new(1, ControlRange::new(0, 255, 1, OPTION_DEFAULTS[ROI_QP])),
    // What the encoder is and does.
    ExtensionControl::read_only(4, ControlRange::new(0, u32::MAX, 1, 0)),
    ExtensionControl::read_only(4, ControlRange::new(0, u32::MAX, 1, 0)),
    ExtensionControl::read_only(4, ControlRange::new(0, u32::MAX, 1, 0)),
    ExtensionControl::read_only(2, ControlRange::new(0, 5100, 1, 0)),
    ExtensionControl::read_only(4, ControlRange::new(0, u32::MAX, 1, 0)),
    ExtensionControl::read_only(4, ControlRange::new(0, u32::MAX, 1, 0)),
    ExtensionControl::read_only(4, ControlRange::new(0, u32::MAX, 1, 0)),
    // The simulated camera.
    ExtensionControl::new(1, ControlRange::new(0, 1, 1, 1)),
];

/// The options' defaults: those of `H264Options`, CABAC, and slices of 4 macroblock rows.
const OPTION_DEFAULTS: [u32; OPTIONS] = [1, 4, 0, 0, 4, 9, 14, 0, 1, 0, 8, 16, 0, 0, 0, 0, 0, 0];

/// The QPs the rate control picks from.
const QP_MIN: u8 = 10;
const QP_MAX: u8 = 51;

/// The values of the controls, from selector 1: what the host set, and what the encoder
/// reports.
static VALUES: [AtomicU32; CONTROLS.len()] = {
    let mut values = [const { AtomicU32::new(0) }; CONTROLS.len()];
    let mut i = 0;
    while i < CONTROLS.len() {
        values[i] = AtomicU32::new(CONTROLS[i].range.def);
        i += 1;
    }
    values
};

fn value(selector: u8) -> u32 {
    VALUES[usize::from(selector - 1)].load(Ordering::Relaxed)
}

fn store(selector: u8, value: u32) {
    VALUES[usize::from(selector - 1)].store(value, Ordering::Relaxed);
}

/// The value of control `selector`, from 1, if there is one.
#[allow(dead_code)]
pub fn get(selector: u8) -> Option<u32> {
    CONTROLS.get(usize::from(selector).checked_sub(1)?)?;
    Some(value(selector))
}

/// Set control `selector`, from 1, as the host would: if it is one the host sets, and `value`
/// is in its range.
#[allow(dead_code)]
pub fn set(selector: u8, value: u32) -> Result<(), ()> {
    let c = CONTROLS
        .get(usize::from(selector).checked_sub(1).ok_or(())?)
        .ok_or(())?;
    if c.read_only || value < c.range.min || value > c.range.max {
        return Err(());
    }
    store(selector, value);
    Ok(())
}

/// The Extension Unit, for [`embassy_usb::class::uvc::device::Config::with_extension_unit`].
pub fn extension_unit() -> ExtensionUnit<'static> {
    ExtensionUnit::new(GUID, &CONTROLS)
}

/// Take what the host set, and give it what the encoder does: as often as it may change, such as
/// once a frame.
pub fn sync<'d, D: Driver<'d>>(camera: &Camera<'d, D>) {
    let changed = camera.take_extension_changed();
    for (i, c) in CONTROLS.iter().enumerate() {
        let selector = i as u8 + 1;
        if changed & 1 << i != 0 && !c.read_only {
            store(selector, camera.extension_value(selector).unwrap());
        }
    }
    // What the camera sets, and the IDR request, which goes back to 0 once the encoder took
    // it.
    for (i, c) in CONTROLS.iter().enumerate() {
        let selector = i as u8 + 1;
        if c.read_only || selector == IDR_NOW {
            camera.set_extension_value(selector, value(selector));
        }
    }
}

fn option(i: usize) -> u32 {
    value(FIRST_OPTION + i as u8)
}

/// Whether the picture of the simulated camera moves, as the host asked.
#[allow(dead_code)]
pub fn moving() -> bool {
    value(MOVING) != 0
}

/// The entropy coding the host asked for.
#[allow(dead_code)]
pub fn entropy() -> Entropy {
    match option(ENTROPY) {
        0 => Entropy::Cavlc,
        _ => Entropy::Cabac,
    }
}

/// The macroblock rows per slice the host asked for, 0 for one slice per frame.
#[allow(dead_code)]
pub fn slice_rows() -> u8 {
    option(SLICE_ROWS) as u8
}

/// A rectangle of macroblocks: left, top, right, bottom from the low byte.
fn area(v: u32) -> Option<MbArea> {
    let [left, top, right, bottom] = v.to_le_bytes();
    let a = MbArea {
        left,
        top,
        right,
        bottom,
    };
    (!a.is_empty()).then_some(a)
}

/// The encoder's options the host set.
pub fn options() -> H264Options {
    let roi_qp = option(ROI_QP) as u8;
    H264Options {
        transform_8x8: option(TRANSFORM_8X8) != 0,
        deblocking: match option(DEBLOCKING) {
            0 => Deblocking::On,
            1 => Deblocking::Off,
            _ => Deblocking::OffAtSliceEdges,
        },
        deblock_alpha: option(DEBLOCK_ALPHA) as i8 - 6,
        deblock_beta: option(DEBLOCK_BETA) as i8 - 6,
        chroma_qp_offset: option(CHROMA_QP) as i8 - 12,
        constrained_intra: option(CONSTRAINED_INTRA) != 0,
        quarter_pel: option(QUARTER_PEL) != 0,
        mb_qp_range: option(MB_QP_RANGE) as u8,
        mad_qp_delta: option(MAD_QP) as i8 - 8,
        mad_threshold: option(MAD_THRESHOLD) as u8,
        cir_interval: option(CIR_INTERVAL) as u16,
        cir_start: option(CIR_START) as u16,
        intra_area: area(option(INTRA_AREA)),
        roi: [
            area(option(ROI1)).map(|a| (a, roi_qp & 0xF)),
            area(option(ROI2)).map(|a| (a, roi_qp >> 4)),
        ],
    }
}

/// What the encoder is built with, for the host.
pub fn report_hardware(hw: HardwareConfig) {
    for (selector, v) in (HW_ID..).zip([hw.id, hw.config1, hw.config2]) {
        store(selector, v);
    }
}

/// What the encoder found in the last frame, of `len` bytes, which took `us` µs, for the host.
pub fn report_frame(stats: FrameStats, len: usize, us: u32) {
    let mean_qp = (stats.qp_sum as u64 * 100 / stats.mbs.max(1) as u64) as u32;
    for (selector, v) in (HW_ID + 3..=ENCODE_US).zip([mean_qp, stats.squared_error, len as u32, us]) {
        store(selector, v);
    }
}

/// The bitrate of the last second, for the host.
pub fn report_kbps(kbps: u32) {
    store(KBPS_NOW, kbps);
}

/// The GOP the host asked for: an IDR frame every so many frames.
// Not in camera_h264_usb, which sends IDR frames only.
#[allow(dead_code)]
pub fn gop() -> u32 {
    value(GOP_FRAMES)
}

/// Whether the host asked for an IDR frame since the last call.
#[allow(dead_code)]
pub fn take_idr_request() -> bool {
    VALUES[usize::from(IDR_NOW - 1)].swap(0, Ordering::Relaxed) != 0
}

/// The GOP the encoder uses, for the host.
#[allow(dead_code)]
pub fn report_gop(gop: u32) {
    store(GOP_NOW, gop);
}

/// Keeps the frames near the bitrate the host set, or at the QP it set: one QP step is about
/// 12 % of the size. With P frames, an IDR frame every `gop` frames gets `IDR_SHARE` times the
/// bytes of a P frame, and its own QP.
pub struct RateControl {
    /// QP of the IDR frames, and of the P frames.
    qp: [u8; 2],
    fps: u32,
    gop: u32,
    /// The largest frame the output buffer holds.
    max_frame: usize,
}

/// How many times the bytes of a P frame an IDR frame aims for.
const IDR_SHARE: usize = 4;

impl RateControl {
    /// Start at `qp`, at `fps` frames per second, of at most `max_frame` bytes, IDR frames only.
    pub const fn new(qp: u8, fps: u32, max_frame: usize) -> Self {
        Self {
            qp: [qp; 2],
            fps,
            gop: 1,
            max_frame,
        }
    }

    /// An IDR frame every `gop` frames, the others P frames: 1 for IDR frames only.
    // Not in camera_h264_usb, which sends IDR frames only.
    #[allow(dead_code)]
    pub fn set_gop(&mut self, gop: u32) {
        self.gop = gop.max(1);
    }

    /// The QP of the next frame, of `kind`.
    pub fn next_qp(&mut self, kind: FrameType) -> u8 {
        let qp = &mut self.qp[kind as usize];
        let fixed = value(FIXED_QP) as u8;
        if fixed != 0 {
            // Where the rate control goes on from, once the host lets it.
            *qp = fixed;
        }
        store(QP_NOW, (*qp).into());
        *qp
    }

    /// The bytes a frame of `kind` aims for: an even share of the bitrate, with an IDR frame
    /// `IDR_SHARE` times a P frame's.
    fn target(&self, kind: FrameType) -> usize {
        let per_frame = (value(TARGET_KBPS) * 1000 / 8 / self.fps) as usize;
        let gop = self.gop as usize;
        if gop == 1 {
            return per_frame.min(self.max_frame / 2);
        }
        // `gop` frames take `gop * per_frame`: one IDR frame, `gop - 1` P frames.
        let p = gop * per_frame / (gop - 1 + IDR_SHARE);
        match kind {
            FrameType::Idr => (p * IDR_SHARE).min(self.max_frame / 2),
            FrameType::P => p,
        }
    }

    /// A frame of `kind` and `len` bytes is done, or failed, as `too_big` if it had too many
    /// bytes: if it did not fit, or if the encoder fell behind the camera, as it takes longer
    /// the more bits it writes.
    pub fn done(&mut self, kind: FrameType, len: Option<usize>, too_big: bool) {
        let target = self.target(kind);
        let step: i8 = match len {
            Some(len) if len > target * 2 => 3,
            Some(len) if len > target * 5 / 4 => 1,
            Some(len) if len < target / 2 => -2,
            Some(len) if len < target * 4 / 5 => -1,
            Some(_) => 0,
            None if too_big => 4,
            None => 0,
        };
        let qp = &mut self.qp[kind as usize];
        *qp = qp.saturating_add_signed(step).clamp(QP_MIN, QP_MAX);
    }
}
