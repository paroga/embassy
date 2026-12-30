extern crate std;

use std::vec::Vec;

use embassy_usb_driver::EndpointType;

use super::*;
use crate::class::uac::terminal_type::TerminalType;

/// Descriptors of a webcam-like UAC 1.0 function: a playback interface first, then a recording
/// one whose first alternate settings have no endpoint.
const UAC1_CONFIG: &[u8] = &[
    // Configuration: 3 interfaces.
    0x09, 0x02, 0x00, 0x00, 0x03, 0x01, 0x00, 0x80, 0x32, //
    // AudioControl interface 0.
    0x09, 0x04, 0x00, 0x00, 0x00, 0x01, 0x01, 0x00, 0x00, //
    // Header: bcdADC 1.00, two streaming interfaces.
    0x0a, 0x24, 0x01, 0x00, 0x01, 0x34, 0x00, 0x02, 0x01, 0x02, //
    // Playback: IT 1 (USB streaming) -> OT 2 (speaker).
    0x0c, 0x24, 0x02, 0x01, 0x01, 0x01, 0x00, 0x02, 0x03, 0x00, 0x00, 0x00, //
    0x09, 0x24, 0x03, 0x02, 0x01, 0x03, 0x00, 0x01, 0x00, //
    // Recording: IT 3 (microphone) -> FU 5 -> OT 4 (USB streaming).
    0x0c, 0x24, 0x02, 0x03, 0x01, 0x02, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, //
    0x08, 0x24, 0x06, 0x05, 0x03, 0x01, 0x03, 0x00, //
    0x09, 0x24, 0x03, 0x04, 0x01, 0x01, 0x00, 0x05, 0x00, //
    // AudioStreaming interface 1, playback: alt 1 with an OUT endpoint, 48 kHz stereo, a lock
    // delay of 2 ms.
    0x09, 0x04, 0x01, 0x00, 0x00, 0x01, 0x02, 0x00, 0x00, //
    0x09, 0x04, 0x01, 0x01, 0x01, 0x01, 0x02, 0x00, 0x00, //
    0x07, 0x24, 0x01, 0x01, 0x01, 0x01, 0x00, //
    0x0b, 0x24, 0x02, 0x01, 0x02, 0x02, 0x10, 0x01, 0x80, 0xbb, 0x00, //
    0x09, 0x05, 0x01, 0x09, 0xc0, 0x00, 0x01, 0x00, 0x00, //
    0x07, 0x25, 0x01, 0x01, 0x01, 0x02, 0x00, //
    // AudioStreaming interface 2, recording: alt 1 without endpoint, alt 2 16 kHz mono
    // without a sampling frequency control, alt 3 stereo 8..48 kHz with one.
    0x09, 0x04, 0x02, 0x00, 0x00, 0x01, 0x02, 0x00, 0x00, //
    0x09, 0x04, 0x02, 0x01, 0x00, 0x01, 0x02, 0x00, 0x00, //
    0x09, 0x04, 0x02, 0x02, 0x01, 0x01, 0x02, 0x00, 0x00, //
    0x07, 0x24, 0x01, 0x04, 0x01, 0x01, 0x00, //
    0x0b, 0x24, 0x02, 0x01, 0x01, 0x02, 0x10, 0x01, 0x80, 0x3e, 0x00, //
    0x09, 0x05, 0x87, 0x01, 0x00, 0x01, 0x04, 0x00, 0x00, //
    0x07, 0x25, 0x01, 0x00, 0x00, 0x00, 0x00, //
    0x09, 0x04, 0x02, 0x03, 0x01, 0x01, 0x02, 0x00, 0x00, //
    0x07, 0x24, 0x01, 0x04, 0x01, 0x01, 0x00, //
    0x0e, 0x24, 0x02, 0x01, 0x02, 0x02, 0x10, 0x00, 0x40, 0x1f, 0x00, 0x80, 0xbb, 0x00, //
    0x09, 0x05, 0x87, 0x05, 0xc4, 0x00, 0x04, 0x00, 0x00, //
    0x07, 0x25, 0x01, 0x01, 0x00, 0x00, 0x00, //
];

/// A UAC 2.0 headset-like function: playback with a feedback endpoint and recording, one clock
/// source. Then a UAC 1.0 AudioControl interface without streams, MIDI and DFU interfaces.
#[rustfmt::skip]
const UAC2_CONFIG: &[u8] = &[
    9, 2, 0, 0, 6, 1, 0, 0x80, 50, // Configuration
    8, 11, 0, 4, 1, 0, 32, 0, // Interface Association Descriptor
    9, 4, 0, 0, 0, 1, 1, 32, 7, // Audio Control Interface
    9, 36, 1, 0, 2, 8, 223, 0, 0, // Audio Control Header Descriptor
    8, 36, 10, 40, 1, 7, 0, 16, // Clock Source 40
    17, 36, 2, 2, 1, 1, 0, 40, 16, 0, 0, 0, 0, 18, 0, 0, 2, // Input Terminal 2: USB streaming
    // Feature Unit 10, from 2
    74, 36, 6, 10, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 15,
    12, 36, 3, 20, 1, 3, 0, 10, 40, 0, 0, 5, // Output Terminal 20: speaker, from 10
    17, 36, 2, 1, 1, 2, 0, 40, 16, 0, 0, 0, 0, 50, 0, 0, 3, // Input Terminal 1: microphone
    // Feature Unit 11, from 1
    74, 36, 6, 11, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 14,
    12, 36, 3, 22, 1, 1, 0, 11, 40, 0, 0, 4, // Output Terminal 22: USB streaming, from 11
    9, 4, 1, 0, 0, 1, 2, 32, 8, // Audio Streaming Interface 1 (Alt Setting 0)
    9, 4, 1, 1, 2, 1, 2, 32, 9, // Audio Streaming Interface 1 (Alt Setting 1)
    16, 36, 1, 2, 0, 1, 1, 0, 0, 0, 16, 0, 0, 0, 0, 18, // AS General: linked to 2, PCM, 16 channels
    6, 36, 2, 1, 4, 24, // Format Type I: 4 bytes, 24 bits
    7, 5, 1, 5, 0, 2, 1, // Endpoint 0x01 OUT, isochronous asynchronous
    8, 37, 1, 0, 0, 2, 8, 0, // AS Endpoint: lock delay 8 samples
    7, 5, 129, 17, 4, 0, 4, // Endpoint 0x81: feedback
    9, 4, 2, 0, 0, 1, 2, 32, 10, // Audio Streaming Interface 2 (Alt Setting 0)
    9, 4, 2, 1, 1, 1, 2, 32, 11, // Audio Streaming Interface 2 (Alt Setting 1)
    16, 36, 1, 22, 0, 1, 1, 0, 0, 0, 16, 0, 0, 0, 0, 50, // AS General: linked to 22
    6, 36, 2, 1, 4, 24, // Format Type I
    7, 5, 130, 5, 0, 2, 1, // Endpoint 0x82 IN
    8, 37, 1, 0, 0, 2, 8, 0, // AS Endpoint
    9, 4, 3, 0, 0, 1, 1, 0, 0, // Audio Control Interface (UAC 1)
    9, 36, 1, 0, 1, 9, 0, 1, 1, // Audio Control Header Descriptor
    9, 4, 4, 0, 2, 1, 3, 0, 0, // MIDI Streaming Interface Descriptor
    7, 36, 1, 0, 1, 61, 0, // MS Interface Header Descriptor
    6, 36, 2, 1, 51, 0, // MIDI IN Jack Descriptor (Embedded)
    6, 36, 2, 2, 52, 82, // MIDI IN Jack Descriptor (External)
    9, 36, 3, 1, 55, 1, 52, 1, 0, // MIDI OUT Jack Descriptor (Embedded)
    9, 36, 3, 2, 56, 1, 51, 1, 83, // MIDI OUT Jack Descriptor (External)
    7, 5, 131, 2, 0, 2, 0, // Endpoint Descriptor
    5, 37, 1, 1, 55, // MS Endpoint Descriptor
    7, 5, 2, 2, 0, 2, 0, // Endpoint Descriptor
    5, 37, 1, 1, 51, // MS Endpoint Descriptor
    9, 4, 5, 0, 0, 254, 1, 1, 0, // DFU Interface Descriptor
    7, 33, 7, 250, 0, 64, 0, // DFU Functional Descriptor
];

fn formats(stream: &UacStreamInfo) -> Vec<UacFormat> {
    stream.formats().copied().collect()
}

#[test]
fn finds_uac1_recording() {
    let info = find_uac(UAC1_CONFIG).unwrap();
    assert_eq!(info.version, UacVersion::V1);
    assert_eq!(info.ac_interface, 0);
    let rec = info.recording.as_ref().unwrap();
    assert_eq!(rec.kind, StreamKind::Recording);
    assert_eq!((rec.interface, rec.streaming_terminal), (2, 4));
    assert_eq!(rec.terminal, Some((3, 0x0201)));
    assert_eq!(rec.terminal_type(), Some(Ok(TerminalType::InMicrophone)));
    assert_eq!(rec.feature_unit, Some(5));
    assert_eq!(rec.clock, None);

    let formats = formats(rec);
    assert_eq!(formats.len(), 2);
    let (mono, stereo) = (formats[0], formats[1]);
    assert_eq!(
        (mono.alt, mono.channels, mono.subframe_size, mono.bit_resolution),
        (2, 1, 2, 16)
    );
    assert_eq!(
        (mono.endpoint.endpoint_address, mono.endpoint.max_packet_size),
        (0x87, 256)
    );
    assert_eq!(mono.feedback_endpoint, None);
    assert_eq!(
        mono.rates(),
        [RateRange {
            min: 16_000,
            max: 16_000,
            res: 0
        }]
    );
    assert!(!mono.sampling_freq_control);
    assert_eq!((stereo.alt, stereo.frame_bytes()), (3, 4));
    assert_eq!(
        stereo.rates(),
        [RateRange {
            min: 8_000,
            max: 48_000,
            res: 0
        }]
    );
    assert!(stereo.sampling_freq_control && stereo.rates()[0].contains(44_100));
}

#[test]
fn finds_uac1_playback() {
    let info = find_uac(UAC1_CONFIG).unwrap();
    let play = info.playback.as_ref().unwrap();
    assert_eq!(play.kind, StreamKind::Playback);
    assert_eq!((play.interface, play.streaming_terminal), (1, 1));
    assert_eq!(play.terminal_type(), Some(Ok(TerminalType::OutSpeaker)));
    assert_eq!(play.terminal.map(|t| t.0), Some(2));
    assert_eq!(play.feature_unit, None);

    let formats = formats(play);
    assert_eq!(formats.len(), 1);
    let f = formats[0];
    assert_eq!((f.alt, f.channels, f.subframe_size, f.bit_resolution), (1, 2, 2, 16));
    assert_eq!(f.endpoint.endpoint_address, 0x01);
    assert_eq!(f.feedback_endpoint, None);
    assert!(f.sampling_freq_control);
    assert_eq!(f.lock_delay, Some(LockDelay::Milliseconds(2)));
    assert_eq!(f.rates()[0].min, 48_000);
}

/// A second format descriptor in an alt setting replaces the first, and its rates.
#[test]
fn repeated_format_descriptors_do_not_add_up() {
    let format = [0x0b, 0x24, 0x02, 0x01, 0x02, 0x02, 0x10, 0x01, 0x80, 0xbb, 0x00];
    let at = UAC1_CONFIG.windows(format.len()).position(|w| w == format).unwrap();
    let mut config = UAC1_CONFIG[..at].to_vec();
    config.extend(format.repeat(2 * MAX_RATES));
    config.extend_from_slice(&UAC1_CONFIG[at..]);
    let info = find_uac(&config).unwrap();
    assert_eq!(formats(info.playback.as_ref().unwrap())[0].rates().len(), 1);
}

#[test]
fn recording_or_playback_alone() {
    // The configuration up to the recording interface.
    let end = UAC1_CONFIG.len() - 9 * 3 - 7 * 4 - 11 - 14 - 9 * 2;
    let info = find_uac(&UAC1_CONFIG[..end]).unwrap();
    assert!(info.recording.is_none() && info.playback.is_some());
    assert!(find_uac(&UAC1_CONFIG[..end - 9 - 7 - 11 - 9 - 7]).is_none());
}

#[test]
fn finds_uac2_headset() {
    let info = find_uac(UAC2_CONFIG).unwrap();
    assert_eq!(info.version, UacVersion::V2);
    assert_eq!(info.ac_interface, 0);

    let play = info.playback.as_ref().unwrap();
    assert_eq!((play.interface, play.streaming_terminal), (1, 2));
    assert_eq!(play.terminal, Some((20, TerminalType::OutSpeaker as u16)));
    assert_eq!((play.feature_unit, play.clock), (Some(10), Some(40)));
    let f = formats(play)[0];
    assert_eq!((f.alt, f.channels, f.subframe_size, f.bit_resolution), (1, 16, 4, 24));
    assert_eq!(f.endpoint.endpoint_address, 0x01);
    assert_eq!(f.feedback_endpoint.map(|e| e.endpoint_address), Some(0x81));
    assert_eq!(f.lock_delay, Some(LockDelay::Samples(8)));
    assert!(f.rates().is_empty());

    let rec = info.recording.as_ref().unwrap();
    assert_eq!((rec.interface, rec.streaming_terminal), (2, 22));
    assert_eq!(rec.terminal, Some((1, TerminalType::InMicrophone as u16)));
    assert_eq!((rec.feature_unit, rec.clock), (Some(11), Some(40)));
    let f = formats(rec)[0];
    assert_eq!(f.endpoint.endpoint_address, 0x82);
    assert_eq!(f.feedback_endpoint, None);
}

#[test]
fn a_stream_with_another_format_is_left_out() {
    // Make the playback stream's format type 0xee, which isn't PCM.
    let mut config = UAC2_CONFIG.to_vec();
    let general = config.windows(4).position(|w| w == [16, 36, 1, 2]).unwrap();
    config[general + 5] = 0xee;
    let info = find_uac(&config).unwrap();
    assert!(info.playback.is_none());
    // The endpoints of the dropped stream aren't given to the next one.
    let rec = info.recording.as_ref().unwrap();
    let f = formats(rec)[0];
    assert_eq!(f.endpoint.endpoint_address, 0x82);
    assert_eq!(f.feedback_endpoint, None);
}

#[test]
fn entities_beyond_the_table_are_ignored() {
    // 40 more clock sources before the terminals: the stream is still found, without the
    // entities that didn't fit.
    let ac_end = UAC2_CONFIG
        .windows(8)
        .position(|w| w == [8, 36, 10, 40, 1, 7, 0, 16])
        .unwrap()
        + 8;
    let mut config = UAC2_CONFIG[..ac_end].to_vec();
    for id in 100..140u8 {
        config.extend_from_slice(&[8, 36, 10, id, 1, 7, 0, 16]);
    }
    config.extend_from_slice(&UAC2_CONFIG[ac_end..]);
    assert!(find_uac(&config).is_none());
    // With fewer, everything fits.
    let mut config = UAC2_CONFIG[..ac_end].to_vec();
    for id in 100..110u8 {
        config.extend_from_slice(&[8, 36, 10, id, 1, 7, 0, 16]);
    }
    config.extend_from_slice(&UAC2_CONFIG[ac_end..]);
    assert!(find_uac(&config).unwrap().playback.is_some());
}

#[test]
fn rate_ranges() {
    let r = RateRange {
        min: 8_000,
        max: 48_000,
        res: 8_000,
    };
    assert!(r.contains(16_000) && r.contains(48_000));
    assert!(!r.contains(44_100) && !r.contains(4_000) && !r.contains(96_000));
}

#[test]
fn control_value_has_the_selector_in_the_high_byte_and_the_channel_in_the_low_byte() {
    assert_eq!(control_value(SAMPLING_FREQ_CONTROL, 0), 0x0100);
    // Volume of channel 2.
    assert_eq!(control_value(uac1::VOLUME_CONTROL, 2), 0x0202);
    assert_eq!(control_value(uac1::MUTE_CONTROL, 1), 0x0101);
}

#[test]
fn feedback() {
    // 48 kHz: 6 samples per microframe at high speed, 48 per frame at full speed.
    assert_eq!(parse_feedback(Speed::High, &[0x00, 0x00, 0x06, 0x00]), Some(6.0));
    assert_eq!(parse_feedback(Speed::High, &[0x00, 0x80, 0x05, 0x00]), Some(5.5));
    assert_eq!(parse_feedback(Speed::Full, &[0x00, 0x00, 0x0c]), Some(48.0));
    assert_eq!(parse_feedback(Speed::Full, &[0x00, 0x20, 0x0b]), Some(44.5));
    assert_eq!(parse_feedback(Speed::Full, &[0x00, 0x00]), None);
    assert_eq!(parse_feedback(Speed::Low, &[0; 4]), None);

    // Only near the nominal rate, also in the format of high speed.
    assert_eq!(feedback_rate(Speed::Full, &[0x00, 0x00, 0x0c], 48.0), Some(48.0));
    assert_eq!(feedback_rate(Speed::Full, &[0x00, 0x40, 0x30, 0x00], 48.0), Some(48.25));
    assert_eq!(feedback_rate(Speed::High, &[0x00, 0x00, 0x06, 0x00], 6.0), Some(6.0));
    assert_eq!(feedback_rate(Speed::High, &[0; 4], 6.0), None);
    assert_eq!(feedback_rate(Speed::High, &[0xff; 4], 6.0), None);
}

/// Checks the parser against the descriptors the device drivers generate.
mod device_driver {
    use super::*;
    use crate::Builder;
    use crate::class::uac::device::source::{AudioSource, Config, FeatureUnitControls, State};
    use crate::class::uac::device::speaker::{self, Speaker};
    use crate::class::uac::device::uac2::io_box::{self, Channels, IoBox};
    use crate::class::uac::device::{Channel, FeedbackRefresh, SampleWidth};
    use crate::device::test_utils::TestDriver;

    fn config_len(buf: &[u8]) -> usize {
        u16_at(buf, 2) as usize
    }

    #[test]
    fn parses_uac1_source() {
        const RATES: [u32; 2] = [16_000, 48_000];
        const CHANNELS: [Channel; 2] = [Channel::LeftFront, Channel::RightFront];
        let mut config_buf = [0u8; 512];
        let mut control_buf = [0u8; 64];
        let mut state = State::new();
        {
            let mut builder = Builder::new(
                TestDriver::default(),
                crate::Config::new(0x1234, 0x5678),
                &mut config_buf,
                &mut [],
                &mut [],
                &mut control_buf,
            );
            let mut config = Config::new(&RATES, SampleWidth::Width2Byte, &CHANNELS);
            let v = FeatureUnitControls::VOLUME | FeatureUnitControls::MUTE;
            config.feature_unit = [v, FeatureUnitControls::empty(), FeatureUnitControls::empty()]
                .into_iter()
                .collect();
            let _source = AudioSource::new(&mut builder, &mut state, config);
            let _ = builder.build();
        }

        let info = find_uac(&config_buf[..config_len(&config_buf)]).unwrap();
        assert_eq!(info.version, UacVersion::V1);
        assert_eq!(info.ac_interface, 0);
        assert!(info.playback.is_none());
        let rec = info.recording.as_ref().unwrap();
        assert_eq!(rec.interface, 1);
        // The device driver's entity IDs: input terminal 1, feature unit 2, output terminal 3.
        assert_eq!(rec.streaming_terminal, 3);
        assert_eq!(rec.terminal, Some((1, TerminalType::InMicrophone as u16)));
        assert_eq!(rec.feature_unit, Some(2));

        let formats = formats(rec);
        assert_eq!(formats.len(), 1);
        let f = formats[0];
        assert_eq!((f.alt, f.channels, f.subframe_size, f.bit_resolution), (1, 2, 2, 16));
        assert!(f.endpoint.is_in() && f.endpoint.ep_type() == EndpointType::Isochronous);
        let rates: Vec<_> = f.rates().iter().map(|r| (r.min, r.max)).collect();
        assert_eq!(rates, [(16_000, 16_000), (48_000, 48_000)]);
        assert!(f.sampling_freq_control);
    }

    #[test]
    fn parses_uac1_speaker() {
        const RATES: [u32; 1] = [48_000];
        const CHANNELS: [Channel; 2] = [Channel::LeftFront, Channel::RightFront];
        let mut config_buf = [0u8; 512];
        let mut control_buf = [0u8; 64];
        let mut state = speaker::State::new();
        {
            let mut builder = Builder::new(
                TestDriver::default(),
                crate::Config::new(0x1234, 0x5678),
                &mut config_buf,
                &mut [],
                &mut [],
                &mut control_buf,
            );
            let mut config = speaker::Config::new(
                &RATES,
                SampleWidth::Width2Byte,
                &CHANNELS,
                400,
                FeedbackRefresh::Period8Frames,
            );
            let v = speaker::FeatureUnitControls::VOLUME | speaker::FeatureUnitControls::MUTE;
            config.feature_unit = [
                v,
                speaker::FeatureUnitControls::empty(),
                speaker::FeatureUnitControls::empty(),
            ]
            .into_iter()
            .collect();
            let _speaker = Speaker::new(&mut builder, &mut state, config);
            let _ = builder.build();
        }

        let info = find_uac(&config_buf[..config_len(&config_buf)]).unwrap();
        assert_eq!(info.version, UacVersion::V1);
        assert!(info.recording.is_none());
        let play = info.playback.as_ref().unwrap();
        assert_eq!(play.terminal_type(), Some(Ok(TerminalType::OutSpeaker)));
        assert!(play.feature_unit.is_some());
        let f = formats(play)[0];
        assert_eq!((f.channels, f.subframe_size), (2, 2));
        assert!(!f.endpoint.is_in() && f.endpoint.ep_type() == EndpointType::Isochronous);
        assert!(f.feedback_endpoint.is_some_and(|e| e.is_in()));
        assert_eq!(f.rates()[0].min, 48_000);
    }

    fn io_box_config(config_buf: &mut [u8]) -> usize {
        const RATES: [u32; 2] = [48_000, 96_000];
        let mut control_buf = [0u8; 128];
        let mut state = io_box::State::<3>::new();
        {
            let mut builder = Builder::new(
                TestDriver::default(),
                crate::Config::new(0x1234, 0x5678),
                config_buf,
                &mut [],
                &mut [],
                &mut control_buf,
            );
            let mut config = io_box::Config::<3>::new(
                &RATES,
                SampleWidth::Width3Byte,
                Channels::Numbered(2),
                Channels::Numbered(2),
            );
            let v = io_box::FeatureUnitControls::VOLUME;
            config.line_in_feature_unit = [io_box::FeatureUnitControls::empty(), v, v].into_iter().collect();
            let _io = IoBox::new(&mut builder, &mut state, config);
            let _ = builder.build();
        }
        config_len(config_buf)
    }

    #[test]
    fn parses_uac2_io_box() {
        let mut config_buf = [0u8; 1024];
        let len = io_box_config(&mut config_buf);
        let info = find_uac(&config_buf[..len]).unwrap();
        assert_eq!(info.version, UacVersion::V2);
        assert_eq!(info.ac_interface, 0);

        // Line in is the second AudioStreaming interface. The device driver's entity IDs:
        // clock selector 2, line in input terminal 6, feature unit 7, output terminal 8.
        let rec = info.recording.as_ref().unwrap();
        assert_eq!((rec.interface, rec.streaming_terminal), (2, 8));
        assert_eq!(rec.clock, Some(2));
        assert_eq!(rec.terminal, Some((6, TerminalType::ExtLineConnector as u16)));
        assert_eq!(rec.feature_unit, Some(7));
        assert_eq!(info.entity(2).map(|e| e.sources().to_vec()), Some(std::vec![1]));
        let f = formats(rec)[0];
        assert_eq!((f.alt, f.channels, f.subframe_size, f.bit_resolution), (1, 2, 3, 24));
        assert!(f.endpoint.is_in() && f.endpoint.ep_type() == EndpointType::Isochronous);
        assert!(f.rates().is_empty());

        // Line out, with explicit feedback and no feature unit.
        let play = info.playback.as_ref().unwrap();
        assert_eq!(play.interface, 1);
        assert_eq!(play.clock, Some(2));
        assert_eq!(play.terminal_type(), Some(Ok(TerminalType::ExtLineConnector)));
        assert_eq!(play.feature_unit, None);
        let f = formats(play)[0];
        assert!(!f.endpoint.is_in() && f.endpoint.ep_type() == EndpointType::Isochronous);
        assert!(f.feedback_endpoint.is_some_and(|e| e.is_in()));
    }
}
