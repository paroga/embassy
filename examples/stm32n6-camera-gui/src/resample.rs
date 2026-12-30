//! Plays the board's samples at the pace of the speaker: each has a clock of its own, and without
//! this the buffer between them would run empty, or over, every few minutes, with a click.

/// How much faster or slower than recorded it plays at most: the RC oscillator of a
/// microcontroller is off by up to 1 %.
const MAX: f64 = 0.01;
/// The correction per sample that the buffer is off, and what it adds up to per sample played:
/// the buffer is back after some 10 s.
const GAIN: f64 = 5e-6;
const INTEGRAL: f64 = 6e-12;
/// How much of a new level counts: the level jumps with each transfer and each block played.
const SMOOTHING: f64 = 0.004;

/// Stereo samples, resampled by next to nothing, with a cubic through four of them.
pub struct Resampler {
    /// The last samples, oldest first. The output is between the middle two.
    last: [[f32; 2]; 4],
    /// Where the next output sample is between them, 0.0 to 1.0.
    at: f64,
    /// Samples in the buffer: how many there should be, and are, smoothed.
    target: f64,
    level: f64,
    /// The difference of the clocks, as found so far.
    drift: f64,
}

impl Resampler {
    /// For a buffer to hold `target` samples per channel.
    pub fn new(target: usize) -> Self {
        Self {
            last: [[0.0; 2]; 4],
            at: 0.0,
            target: target as f64,
            level: target as f64,
            drift: 0.0,
        }
    }

    /// Add `samples` to `out`, resampled for a buffer that now holds `level` per channel.
    pub fn push(&mut self, samples: impl Iterator<Item = [f32; 2]>, level: usize, out: &mut Vec<i16>) {
        self.level += (level as f64 - self.level) * SMOOTHING;
        let off = self.level - self.target;
        let step = 1.0 + (self.drift + off * GAIN).clamp(-MAX, MAX);
        for sample in samples {
            self.drift = (self.drift + off * INTEGRAL).clamp(-MAX, MAX);
            self.last.rotate_left(1);
            self.last[3] = sample;
            while self.at < 1.0 {
                for channel in 0..2 {
                    let [a, b, c, d] = self.last.map(|s| s[channel]);
                    let x = self.at as f32;
                    // Catmull-Rom.
                    let y = b + 0.5 * x * (c - a + x * (2.0 * a - 5.0 * b + 4.0 * c - d + x * (3.0 * (b - c) + d - a)));
                    out.push(y as i16);
                }
                self.at += step;
            }
            self.at -= 1.0;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Record with a clock `ppm` faster than that of the speaker, in packets of 48, for `seconds`.
    fn play(ppm: f64, seconds: usize) -> (Vec<i16>, usize, usize) {
        let mut resampler = Resampler::new(2880);
        let (mut out, mut all) = (Vec::new(), Vec::new());
        let (mut level, mut lowest, mut highest) = (2880.0, 2880, 2880);
        let mut n = 0;
        for _ in 0..seconds * 1000 {
            let samples = (n..n + 48).map(|i| {
                let phase = i as f64 / 48.0 * std::f64::consts::TAU;
                [(phase.sin() * 8000.0) as f32, ((phase / 2.0).sin() * 8000.0) as f32]
            });
            n += 48;
            resampler.push(samples, level as usize, &mut out);
            level += out.len() as f64 / 2.0 - 48.0 / (1.0 + ppm * 1e-6);
            lowest = lowest.min(level as usize);
            highest = highest.max(level as usize);
            all.append(&mut out);
        }
        (all, lowest, highest)
    }

    #[test]
    fn keeps_the_level() {
        for ppm in [-5000.0, -300.0, 0.0, 300.0, 5000.0] {
            let (_, lowest, highest) = play(ppm, 120);
            assert!(lowest > 1900 && highest < 3900, "{ppm} ppm: {lowest} to {highest}");
        }
    }

    #[test]
    fn keeps_the_tones() {
        let (out, ..) = play(3000.0, 60);
        // A sine has s[n+1] + s[n-1] = 2 cos(w) s[n]: a click or a wrong sample breaks it.
        for (channel, period) in [(0, 48.0), (1, 96.0)] {
            let s: Vec<f64> = out.iter().skip(channel).step_by(2).map(|s| f64::from(*s)).collect();
            let c = 2.0 * (std::f64::consts::TAU / period).cos();
            let worst = s[10..]
                .windows(3)
                .map(|s| (s[0] + s[2] - c * s[1]).abs())
                .fold(0.0, f64::max);
            assert!(worst < 6.0, "channel {channel}: {worst}");
        }
    }
}
