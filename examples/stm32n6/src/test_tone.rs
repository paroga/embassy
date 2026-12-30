//! A USB Audio Class 1.0 source that plays a test tone: 48 kHz, 16-bit stereo, a 1 kHz sine on
//! the left channel and a 500 Hz sine on the right, at −12 dBFS, or an octave higher, 2 kHz and
//! 1 kHz, while a button is pressed. The two tones tell the channels apart, and change
//! frequency without a jump.
//!
//! The host can mute it, all channels at once.

use embassy_time::{Instant, TICK_HZ};
use embassy_usb::Builder;
use embassy_usb::class::uac::device::source::{AudioSource, Config, ControlMonitor, FeatureUnitControls, State};
use embassy_usb::class::uac::device::{Channel, SampleWidth};
use embassy_usb::class::uac::terminal_type::TerminalType;
use embassy_usb::driver::{Driver, EndpointIn};

/// The only sample rate offered.
pub const SAMPLE_RATE_HZ: u32 = 48_000;
static SAMPLE_RATES: [u32; 1] = [SAMPLE_RATE_HZ];
static CHANNELS: [Channel; 2] = [Channel::LeftFront, Channel::RightFront];
/// The most a packet carries, in milliseconds: the USB host of some Android devices takes no
/// packet in many a millisecond, and gets the samples of those with the next.
const PACKET_MS: u8 = 2;
/// Samples per channel in a millisecond.
const FRAMES: usize = SAMPLE_RATE_HZ as usize / 1000;
/// A sample of each channel, little-endian: left, right.
const FRAME_LEN: usize = CHANNELS.len() * 2;
/// The most samples per channel to be behind; older ones are left out.
const BACKLOG: u64 = 50 * FRAMES as u64;
/// The packets of a stream before its clock starts: the driver buffers them until the host takes
/// packets, some milliseconds after it enabled the stream. To catch up on that time would take
/// packets longer than Linux accepts, 1.5 ms: it drops them.
const STARTING: u32 = 3;

/// A period of the 500 Hz tone; the 1 kHz tone takes every other sample.
const PERIOD: usize = SAMPLE_RATE_HZ as usize / 500;
/// −12 dBFS.
const AMPLITUDE: f64 = 8192.0;
static SINE: [i16; PERIOD] = sine();

const fn sine() -> [i16; PERIOD] {
    let mut table = [0; PERIOD];
    let mut i = 0;
    while i < PERIOD {
        // sin(x) on [-π, π), from its Taylor series: off by less than 1e-6 there.
        let pi = core::f64::consts::PI;
        let x = 2.0 * pi * i as f64 / PERIOD as f64 - pi;
        let x2 = x * x;
        let mut term = x;
        let mut sum = x;
        let mut k = 1;
        while k < 12 {
            term = -term * x2 / ((2 * k) as f64 * (2 * k + 1) as f64);
            sum += term;
            k += 1;
        }
        // Shifted by half a period: starts at zero, going up.
        let v = -sum * AMPLITUDE;
        table[i] = (if v < 0.0 { v - 0.5 } else { v + 0.5 }) as i16;
        i += 1;
    }
    table
}

/// Adds the audio function to `builder`: a microphone, with a mute control.
pub fn new<'d, D: Driver<'d>>(builder: &mut Builder<'d, D>, state: &'d mut State<'d>) -> AudioSource<'d, D> {
    let mut config = Config::new(&SAMPLE_RATES, SampleWidth::Width2Byte, &CHANNELS);
    config.input_terminal = TerminalType::InMicrophone;
    // Mute on the master; none on the channels.
    config.feature_unit = [
        FeatureUnitControls::MUTE,
        FeatureUnitControls::empty(),
        FeatureUnitControls::empty(),
    ]
    .into();
    config.packet_ms = PACKET_MS;
    AudioSource::new(builder, state, config)
}

/// The tones, sample by sample. Each channel steps through the table, a step a sample: 1 for
/// 500 Hz, 2 for 1 kHz, 4 for 2 kHz.
#[derive(Default)]
pub struct Tone {
    left_at: usize,
    right_at: usize,
}

impl Tone {
    /// Fill `out` with the next samples, 4 bytes for both channels, an octave higher if
    /// `pressed`, or silent if `muted`.
    pub fn fill(&mut self, out: &mut [u8], pressed: bool, muted: bool) {
        let octave = if pressed { 2 } else { 1 };
        for frame in out.chunks_exact_mut(4) {
            let (left, right) = if muted {
                (0, 0)
            } else {
                (SINE[self.left_at], SINE[self.right_at])
            };
            self.left_at = (self.left_at + 2 * octave) % PERIOD;
            self.right_at = (self.right_at + octave) % PERIOD;
            frame[0..2].copy_from_slice(&left.to_le_bytes());
            frame[2..4].copy_from_slice(&right.to_le_bytes());
        }
    }
}

/// Sends the tone as it is due, as a microphone would, while the host takes it, an octave higher
/// while `pressed` returns true.
pub async fn play<E: EndpointIn>(stream: &mut E, monitor: &ControlMonitor<'_>, pressed: fn() -> bool) -> ! {
    let mut packet = [0u8; PACKET_MS as usize * FRAMES * FRAME_LEN];
    loop {
        stream.wait_enabled().await;
        // Each stream starts at the start of the tones.
        let mut tone = Tone::default();
        let mut start = Instant::now();
        let mut sent = 0;
        let mut starting = STARTING;
        loop {
            // A millisecond ahead, the time until the host takes the packet.
            let due = start.elapsed().as_ticks() * u64::from(SAMPLE_RATE_HZ) / TICK_HZ + FRAMES as u64;
            sent = sent.max(due.saturating_sub(BACKLOG));
            let len = (due.saturating_sub(sent) as usize * FRAME_LEN).min(packet.len());
            let samples = &mut packet[..len];
            tone.fill(samples, pressed(), monitor.muted());
            if stream.write_transfer(samples, false).await.is_err() {
                break;
            }
            sent += (len / FRAME_LEN) as u64;
            if starting > 0 {
                starting -= 1;
                start = Instant::now();
                sent = 0;
            }
        }
    }
}
