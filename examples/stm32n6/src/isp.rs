//! Auto exposure and auto white balance for a raw Bayer sensor on the DCMIPP's Pipe1.
//!
//! [`Isp::configure`] sets up the ISP of Pipe1: the black level, the white balance gains of the
//! exposure block, the demosaicing, the gamma, the conversion to YUV, and the statistics:
//! the means of the raw red, green and blue components over each frame, before any
//! processing. [`Isp::update`] takes those of a frame and returns the next exposure for the
//! sensor and the next white balance gains for Pipe1:
//!
//! - The white balance is gray world: it makes the means of red, green and blue equal, less
//!   the black level.
//! - The exposure brings the mean luma, less the black level and white balanced, to
//!   [`Tuning::target`], with the sensor's exposure time first and then its gain.
//!
//! Both move part of the way at each update, to settle without oscillating, and the exposure
//! waits for the sensor to apply the last change before it measures again.

use embassy_stm32::dcmipp::{
    BlackLevel, ColorMatrix, DemosaicFilters, Pipe1, RgbGains, StatMode, StatRange, StatSource,
};
use micromath::F32Ext;

/// What the sensor can do.
#[derive(Clone, Copy, defmt::Format)]
pub struct Limits {
    /// The shortest exposure, in lines.
    pub min_lines: u32,
    /// The longest exposure, in lines.
    pub max_lines: u32,
    /// The highest gain, in 0.1 dB.
    pub max_gain_db_x10: u16,
    /// The gain step, in 0.1 dB.
    pub gain_step_db_x10: u16,
}

/// An exposure of the sensor.
#[derive(Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct Exposure {
    /// Exposure time, in lines.
    pub lines: u32,
    /// Gain, in 0.1 dB.
    pub gain_db_x10: u16,
}

/// Settings of the ISP for a sensor.
#[derive(Clone, Copy, defmt::Format)]
pub struct Tuning {
    /// The sensor's black level, in its 8 most significant bits.
    pub black_level: u8,
    /// The mean luma to aim for, less the black level, in 8 bits, before the gamma. 18 %
    /// gray is about 46, which the gamma makes about 118.
    pub target: f32,
    /// The colour correction matrix, applied after the white balance, or `None`.
    pub ccm: Option<ColorMatrix>,
    /// The strengths of the demosaicing filters.
    pub demosaic: DemosaicFilters,
    /// Bad pixel removal strength, 0 to 7, or `None`.
    pub bad_pixels: Option<u8>,
}

/// What [`Isp::update`] changed.
#[derive(Clone, Copy, defmt::Format)]
pub struct Update {
    /// The sensor's next exposure, if it changed.
    pub exposure: Option<Exposure>,
    /// The next white balance gains of Pipe1, if they changed.
    pub gains: Option<RgbGains>,
}

/// Auto exposure and white balance state.
pub struct Isp {
    tuning: Tuning,
    limits: Limits,
    exposure: Exposure,
    gains: RgbGains,
    /// Frames to skip before measuring the exposure again, while the sensor applies it.
    settle: u8,
    /// The last means of red, green and blue, less the black level.
    means: [f32; 3],
}

/// Frames before an exposure the sensor is sent shows in the statistics: it applies it at the
/// next frame, which the statistics cover at the end.
const SETTLE_FRAMES: u8 = 3;
/// The part of the way to the target that each update moves, in log space.
const EXPOSURE_STEP: f32 = 0.5;
const GAINS_STEP: f32 = 0.25;
/// No exposure change within this ratio of the target.
const DEADBAND: f32 = 0.06;
/// A raw mean, in 8 bits, from which the frame is mostly clipped.
const CLIPPED: f32 = 230.0;

impl Isp {
    /// Start at `exposure`, which the sensor has, and unity white balance gains.
    pub fn new(tuning: Tuning, limits: Limits, exposure: Exposure) -> Self {
        Self {
            tuning,
            limits,
            exposure,
            gains: RgbGains::UNITY,
            settle: SETTLE_FRAMES,
            means: [0.0; 3],
        }
    }

    /// Set up the ISP of `pipe1` for a raw Bayer sensor, and its statistics for
    /// [`update`](Self::update). The output is YUV, BT.601, limited range.
    pub fn configure<T: embassy_stm32::dcmipp::Instance>(&self, pipe1: &mut Pipe1<'_, T>) {
        let bl = self.tuning.black_level;
        pipe1.set_bad_pixel_removal(self.tuning.bad_pixels);
        pipe1.set_black_level(Some(BlackLevel { r: bl, g: bl, b: bl }));
        pipe1.set_exposure(Some(self.gains));
        pipe1.set_demosaic_filters(self.tuning.demosaic);
        match self.tuning.ccm {
            Some(m) => pipe1.set_color_matrix(m),
            None => pipe1.disable_color_matrix(),
        }
        pipe1.set_contrast(None);
        pipe1.set_gamma_enable(true);
        pipe1.set_yuv_conversion(Some(ColorMatrix::RGB_TO_YUV601));
        pipe1.set_statistics_window(None);
        let avg = StatMode::Average(StatRange::All);
        pipe1.set_statistics(0, Some((StatSource::PreRed, avg)));
        pipe1.set_statistics(1, Some((StatSource::PreGreen, avg)));
        pipe1.set_statistics(2, Some((StatSource::PreBlue, avg)));
    }

    /// The sensor's exposure.
    pub fn exposure(&self) -> Exposure {
        self.exposure
    }

    /// The white balance gains.
    pub fn gains(&self) -> RgbGains {
        self.gains
    }

    /// The last means of red, green and blue, less the black level, in 8 bits.
    pub fn means(&self) -> [f32; 3] {
        self.means
    }

    /// Take the statistics of a frame of `pixels` pixels: the results of the accumulators set
    /// by [`configure`](Self::configure).
    pub fn update(&mut self, stats: [u32; 3], pixels: u32) -> Update {
        // Each accumulator sums its components / 256. A quarter of the components of raw
        // Bayer are red, half green, a quarter blue.
        let bl = self.tuning.black_level as f32;
        let mean = |acc: u32, share: f32| (acc as f32 * 256.0 / (pixels as f32 * share) - bl).max(0.5);
        let means = [mean(stats[0], 0.25), mean(stats[1], 0.5), mean(stats[2], 0.25)];
        self.means = means;

        let mut update = Update {
            exposure: None,
            gains: None,
        };

        // Gray world, a part of the way there.
        let [r, g, b] = means;
        let toward = |gain: f32, target: f32| {
            let target = target.clamp(0.25, 8.0);
            (gain.ln() + (target.ln() - gain.ln()) * GAINS_STEP).exp()
        };
        let gains = RgbGains {
            r: toward(self.gains.r, g / r),
            g: 1.0,
            b: toward(self.gains.b, g / b),
        };
        // A clipped mean says nothing about the colour.
        let clipped = means.iter().any(|&m| m + bl > CLIPPED);
        if !clipped && ((gains.r - self.gains.r).abs() > 0.005 || (gains.b - self.gains.b).abs() > 0.005) {
            self.gains = gains;
            update.gains = Some(gains);
        }

        if self.settle > 0 {
            self.settle -= 1;
            return update;
        }
        // The luma after the white balance.
        let luma = (r * self.gains.r + 2.0 * g + b * self.gains.b) / 4.0;
        let ratio = self.tuning.target / luma;
        if (ratio.ln()).abs() < DEADBAND {
            return update;
        }
        let ratio = ratio.clamp(1.0 / 8.0, 8.0).powf(EXPOSURE_STEP);
        let next = self.split(self.total() * ratio);
        if next != self.exposure {
            self.exposure = next;
            self.settle = SETTLE_FRAMES;
            update.exposure = Some(next);
        }
        update
    }

    /// The exposure as lines times the linear gain.
    fn total(&self) -> f32 {
        self.exposure.lines as f32 * 10f32.powf(self.exposure.gain_db_x10 as f32 / 200.0)
    }

    /// Split a total exposure into time, as long as it goes, and gain.
    fn split(&self, total: f32) -> Exposure {
        let l = &self.limits;
        let lines = (total as u32).clamp(l.min_lines, l.max_lines);
        let db_x10 = if total > lines as f32 {
            200.0 * (total / lines as f32).log10()
        } else {
            0.0
        };
        let step = l.gain_step_db_x10.max(1);
        let gain = ((db_x10 as u16 + step / 2) / step * step).min(l.max_gain_db_x10);
        Exposure {
            lines,
            gain_db_x10: gain,
        }
    }
}
