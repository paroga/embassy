//! What the configuration descriptor says about an audio function.

use embassy_usb_driver::EndpointType;

use crate::class::uac::terminal_type::TerminalType;
use crate::class::uac::{uac1_codes as uac1, uac2_codes as uac2};
use crate::host::descriptor::descriptor_type::{ENDPOINT, INTERFACE};
use crate::host::descriptor::{EndpointDescriptor, RawDescriptorIterator};

/// Most alternate settings kept per stream.
pub const MAX_FORMATS: usize = 8;
/// Most sample rates (or ranges of them) kept per UAC 1.0 format.
pub const MAX_RATES: usize = 8;
/// Most terminals, units and clocks kept from the AudioControl interfaces.
const MAX_ENTITIES: usize = 32;
/// Most inputs kept per entity: a selector picks one of them.
const MAX_SOURCES: usize = 8;

/// `bmFormats` bit of PCM in a UAC 2.0 AS_GENERAL descriptor (Audio Data Formats 2.0 §A.2.1).
const UAC2_FORMAT_PCM: u32 = 1 << 0;

/// The Audio Device Class release a device follows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum UacVersion {
    /// USB Audio 1.0: sample rates are listed per format and set on the endpoint.
    V1,
    /// USB Audio 2.0: sample rates come from a clock source, which sets them.
    V2,
}

/// Which way a stream carries audio.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum StreamKind {
    /// From the device to the host: a microphone, a line in.
    Recording,
    /// From the host to the device: a speaker, headphones, a line out.
    Playback,
}

/// Sample rates from `min` to `max` Hz in steps of `res`. A single rate has `min == max`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RateRange {
    /// Lowest rate, in Hz.
    pub min: u32,
    /// Highest rate, in Hz.
    pub max: u32,
    /// Step between rates, in Hz; 0 if any rate in between works.
    pub res: u32,
}

impl RateRange {
    /// Whether `rate` is one of these.
    pub fn contains(&self, rate: u32) -> bool {
        (self.min..=self.max).contains(&rate) && (self.res == 0 || (rate - self.min) % self.res == 0)
    }
}

/// How long a playback endpoint takes to lock to the stream's clock (UAC 1.0 §4.6.1.2, UAC 2.0
/// §4.10.1.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum LockDelay {
    /// In milliseconds.
    Milliseconds(u16),
    /// In decoded PCM samples.
    Samples(u16),
}

/// One alternate setting of an AudioStreaming interface: a PCM format and the endpoint that
/// carries it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct UacFormat {
    /// `bAlternateSetting`.
    pub alt: u8,
    /// The isochronous endpoint that carries the samples: IN for recording, OUT for playback.
    pub endpoint: EndpointDescriptor,
    /// Playback: the isochronous IN endpoint through which an asynchronous device tells the rate
    /// it consumes samples at.
    pub feedback_endpoint: Option<EndpointDescriptor>,
    /// Channels in a sample frame.
    pub channels: u8,
    /// Bytes per sample (`bSubframeSize`, UAC 2.0 `bSubslotSize`).
    pub subframe_size: u8,
    /// Bits of a sample that carry audio, the most significant ones (`bBitResolution`).
    pub bit_resolution: u8,
    /// UAC 1.0: the endpoint lets the host set the sample rate. Without, the device runs at its
    /// only rate.
    pub sampling_freq_control: bool,
    /// How long the endpoint takes to lock to the clock, if it says.
    pub lock_delay: Option<LockDelay>,
    rates: [RateRange; MAX_RATES],
    n_rates: u8,
}

impl UacFormat {
    /// Bytes per sample frame: one sample of each channel.
    pub fn frame_bytes(&self) -> usize {
        self.channels as usize * self.subframe_size as usize
    }

    /// UAC 1.0: the sample rates of this format. UAC 2.0 devices name them through their clock:
    /// see [`UacHost::sample_rates`](super::UacHost::sample_rates).
    pub fn rates(&self) -> &[RateRange] {
        &self.rates[..self.n_rates as usize]
    }
}

/// An AudioStreaming interface, and the way through the function from or to it.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct UacStreamInfo {
    /// Recording or playback.
    pub kind: StreamKind,
    /// AudioStreaming interface number.
    pub interface: u8,
    /// ID of the terminal the interface is linked to: an Output Terminal for recording, an Input
    /// Terminal for playback.
    pub streaming_terminal: u8,
    /// ID and `wTerminalType` of the terminal at the other end: the Input Terminal the audio
    /// enters by, such as a microphone (0x0201), or the Output Terminal it leaves by, such as a
    /// speaker (0x0301). See [`terminal_type`](Self::terminal_type).
    pub terminal: Option<(u8, u16)>,
    /// ID of the first Feature Unit on the way, which has the volume and mute controls.
    pub feature_unit: Option<u8>,
    /// UAC 2.0: ID of the clock entity of the stream: a source, selector or multiplier.
    pub clock: Option<u8>,
    formats: [Option<UacFormat>; MAX_FORMATS],
}

impl UacStreamInfo {
    /// The PCM alternate settings, in descriptor order.
    pub fn formats(&self) -> impl Iterator<Item = &UacFormat> {
        self.formats.iter().flatten()
    }

    /// The type of the terminal at the other end, such as [`TerminalType::InMicrophone`] or
    /// [`TerminalType::OutSpeaker`]; `Err` with the code for types it doesn't name.
    pub fn terminal_type(&self) -> Option<Result<TerminalType, u16>> {
        self.terminal.map(|(_, t)| TerminalType::try_from(t))
    }
}

/// What the configuration descriptor says about an audio function.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct UacInfo {
    /// The Audio Device Class release.
    pub version: UacVersion,
    /// AudioControl interface number. Requests to terminals, units and clocks go to it.
    pub ac_interface: u8,
    /// The first AudioStreaming interface that records PCM.
    pub recording: Option<UacStreamInfo>,
    /// The first AudioStreaming interface that plays PCM.
    pub playback: Option<UacStreamInfo>,
    entities: [Option<Entity>; MAX_ENTITIES],
}

impl UacInfo {
    /// The stream of `kind`, if the function has one.
    pub fn stream(&self, kind: StreamKind) -> Option<&UacStreamInfo> {
        match kind {
            StreamKind::Recording => self.recording.as_ref(),
            StreamKind::Playback => self.playback.as_ref(),
        }
    }

    pub(super) fn entity(&self, id: u8) -> Option<&Entity> {
        self.entities
            .iter()
            .flatten()
            .find(|e| e.ac == self.ac_interface && e.id == id)
    }

    /// The first entity that takes its input from `id`.
    fn sink_of(&self, id: u8) -> Option<&Entity> {
        self.entities
            .iter()
            .flatten()
            .find(|e| e.ac == self.ac_interface && e.sources().contains(&id))
    }
}

/// A terminal, unit or clock of an AudioControl interface.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(super) struct Entity {
    /// The AudioControl interface it belongs to.
    ac: u8,
    id: u8,
    /// `bDescriptorSubtype`.
    pub(super) kind: u8,
    /// Terminals: `wTerminalType`.
    terminal_type: u16,
    /// UAC 2.0 terminals: `bCSourceID`.
    clock: u8,
    /// The entities it takes its input from, in pin order.
    sources: [u8; MAX_SOURCES],
    n_sources: u8,
}

impl Entity {
    pub(super) fn sources(&self) -> &[u8] {
        &self.sources[..self.n_sources as usize]
    }
}

pub(super) fn u16_at(d: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([d[i], d[i + 1]])
}

fn u24_at(d: &[u8], i: usize) -> u32 {
    u32::from_le_bytes([d[i], d[i + 1], d[i + 2], 0])
}

pub(super) fn u32_at(d: &[u8], i: usize) -> u32 {
    u32::from_le_bytes([d[i], d[i + 1], d[i + 2], d[i + 3]])
}

/// Parse a terminal, unit or clock descriptor of an AudioControl interface.
fn parse_entity(version: UacVersion, ac: u8, d: &[u8]) -> Option<Entity> {
    if d.len() < 4 {
        return None;
    }
    let mut e = Entity {
        ac,
        id: d[3],
        kind: d[2],
        terminal_type: 0,
        clock: 0,
        sources: [0; MAX_SOURCES],
        n_sources: 0,
    };
    let set_sources = |e: &mut Entity, at: usize, n: usize| {
        for &s in d.get(at..).unwrap_or(&[]).iter().take(n.min(MAX_SOURCES)) {
            e.sources[e.n_sources as usize] = s;
            e.n_sources += 1;
        }
    };
    // The descriptors share their first bytes; the units with several inputs differ between the
    // releases in where they list them (UAC 1.0 §4.3.2, UAC 2.0 §4.7.2).
    match (version, d[2]) {
        (_, uac1::INPUT_TERMINAL) if d.len() >= 8 => {
            e.terminal_type = u16_at(d, 4);
            if version == UacVersion::V2 {
                e.clock = d[7];
            }
        }
        (_, uac1::OUTPUT_TERMINAL) if d.len() >= 8 => {
            e.terminal_type = u16_at(d, 4);
            set_sources(&mut e, 7, 1);
            if version == UacVersion::V2 && d.len() >= 9 {
                e.clock = d[8];
            }
        }
        // bNrInPins, baSourceID: the mixer and selector units, and the UAC 2.0 clock selector.
        (_, uac1::MIXER_UNIT | uac1::SELECTOR_UNIT) | (UacVersion::V2, uac2::ac_descriptor::CLOCK_SELECTOR)
            if d.len() >= 5 =>
        {
            set_sources(&mut e, 5, d[4] as usize)
        }
        // bSourceID: the feature unit, and the UAC 2.0 clock multiplier and sample rate converter.
        (_, uac1::FEATURE_UNIT)
        | (UacVersion::V2, uac2::ac_descriptor::CLOCK_MULTIPLIER | uac2::ac_descriptor::SAMPLE_RATE_CONVERTER)
            if d.len() >= 5 =>
        {
            set_sources(&mut e, 4, 1)
        }
        // wProcessType or wExtensionCode, bNrInPins, baSourceID.
        (UacVersion::V1, uac1::PROCESSING_UNIT | uac1::EXTENSION_UNIT)
        | (UacVersion::V2, uac2::ac_descriptor::PROCESSING_UNIT | uac2::ac_descriptor::EXTENSION_UNIT)
            if d.len() >= 7 =>
        {
            set_sources(&mut e, 7, d[6] as usize)
        }
        // wEffectType, bSourceID.
        (UacVersion::V2, uac2::ac_descriptor::EFFECT_UNIT) if d.len() >= 7 => set_sources(&mut e, 6, 1),
        (UacVersion::V2, uac2::ac_descriptor::CLOCK_SOURCE) => {}
        _ => return None,
    }
    Some(e)
}

/// An alternate setting of an AudioStreaming interface being parsed.
#[derive(Clone, Copy)]
struct PendingAlt {
    ac: u8,
    version: UacVersion,
    interface: u8,
    terminal_link: Option<u8>,
    pcm: bool,
    format: UacFormat,
    in_ep: Option<EndpointDescriptor>,
    out_ep: Option<EndpointDescriptor>,
}

/// A parsed PCM alternate setting.
#[derive(Clone, Copy)]
struct Alt {
    ac: u8,
    version: UacVersion,
    interface: u8,
    link: u8,
    kind: StreamKind,
    format: UacFormat,
}

const EMPTY_ENDPOINT: EndpointDescriptor = EndpointDescriptor {
    endpoint_address: 0,
    attributes: 0,
    max_packet_size: 0,
    interval: 0,
};

/// Most PCM alternate settings looked at, of all AudioStreaming interfaces.
const MAX_ALTS: usize = 2 * MAX_FORMATS;

/// Parse a configuration descriptor for the PCM streams of a UAC 1.0 or 2.0 function: the first
/// that records and the first that plays.
///
/// `None` if it has neither.
pub fn find_uac(config_desc: &[u8]) -> Option<UacInfo> {
    let mut entities = [None; MAX_ENTITIES];
    let mut n_entities = 0;
    let mut alts: [Option<Alt>; MAX_ALTS] = [None; MAX_ALTS];
    let mut n_alts = 0;

    // The AudioControl interface the descriptors belong to, and its release.
    let mut ac: Option<(u8, UacVersion)> = None;
    // Inside an AudioControl interface.
    let mut in_ac = false;
    let mut pending: Option<PendingAlt> = None;
    let finish = |pending: &mut Option<PendingAlt>,
                  entities: &[Option<Entity>],
                  alts: &mut [Option<Alt>; MAX_ALTS],
                  n_alts: &mut usize| {
        let Some(p) = pending.take() else {
            return;
        };
        let (Some(link), true) = (p.terminal_link, p.pcm) else {
            return;
        };
        // The terminal the interface is linked to tells the direction: an Output Terminal sends
        // to the host, an Input Terminal takes from it. A playback alt carries the samples on an
        // OUT endpoint, and may have an IN feedback endpoint.
        let terminal = entities.iter().flatten().find(|e| e.ac == p.ac && e.id == link);
        let mut format = p.format;
        let kind = match terminal.map(|e| e.kind) {
            Some(uac1::OUTPUT_TERMINAL) => {
                let Some(data) = p.in_ep else {
                    return;
                };
                format.endpoint = data;
                StreamKind::Recording
            }
            Some(uac1::INPUT_TERMINAL) => {
                let Some(data) = p.out_ep else {
                    return;
                };
                format.endpoint = data;
                format.feedback_endpoint = p.in_ep;
                StreamKind::Playback
            }
            _ => return,
        };
        if format.endpoint.max_packet_size != 0
            && format.channels != 0
            && format.subframe_size != 0
            && *n_alts < MAX_ALTS
        {
            alts[*n_alts] = Some(Alt {
                ac: p.ac,
                version: p.version,
                interface: p.interface,
                link,
                kind,
                format,
            });
            *n_alts += 1;
        }
    };

    for (_, d) in RawDescriptorIterator::new(config_desc) {
        if d.len() < 2 {
            continue;
        }
        match d[1] {
            INTERFACE if d.len() >= 9 => {
                finish(&mut pending, &entities, &mut alts, &mut n_alts);
                let (num, alt, class, sub, protocol) = (d[2], d[3], d[5], d[6], d[7]);
                in_ac = false;
                if class != uac1::USB_AUDIO_CLASS {
                    continue;
                }
                let version = if protocol == uac2::interface::protocol::IP_VERSION_02_00 {
                    UacVersion::V2
                } else {
                    UacVersion::V1
                };
                match sub {
                    uac1::USB_AUDIOCONTROL_SUBCLASS => {
                        ac = Some((num, version));
                        in_ac = true;
                    }
                    uac1::USB_AUDIOSTREAMING_SUBCLASS if alt != 0 => {
                        if let Some((ac, ac_version)) = ac {
                            pending = Some(PendingAlt {
                                ac,
                                version: ac_version,
                                interface: num,
                                terminal_link: None,
                                pcm: false,
                                format: UacFormat {
                                    alt,
                                    endpoint: EMPTY_ENDPOINT,
                                    feedback_endpoint: None,
                                    channels: 0,
                                    subframe_size: 0,
                                    bit_resolution: 0,
                                    sampling_freq_control: false,
                                    lock_delay: None,
                                    rates: [RateRange::default(); MAX_RATES],
                                    n_rates: 0,
                                },
                                in_ep: None,
                                out_ep: None,
                            });
                        }
                    }
                    _ => {}
                }
            }
            uac1::CS_INTERFACE if d.len() >= 3 => {
                if in_ac {
                    let (ac, version) = ac.unwrap();
                    if let Some(e) = parse_entity(version, ac, d)
                        && n_entities < MAX_ENTITIES
                    {
                        entities[n_entities] = Some(e);
                        n_entities += 1;
                    }
                    continue;
                }
                let Some(p) = pending.as_mut() else {
                    continue;
                };
                let f = &mut p.format;
                match (p.version, d[2]) {
                    // bTerminalLink, bDelay, wFormatTag (UAC 1.0 §4.5.2).
                    (UacVersion::V1, uac1::AS_GENERAL) if d.len() >= 7 => {
                        p.terminal_link = Some(d[3]);
                        p.pcm = u16_at(d, 5) == uac1::PCM;
                    }
                    // bTerminalLink, bmControls, bFormatType, bmFormats, bNrChannels (UAC 2.0 §4.9.2).
                    (UacVersion::V2, uac1::AS_GENERAL) if d.len() >= 11 => {
                        p.terminal_link = Some(d[3]);
                        p.pcm = d[5] == uac1::FORMAT_TYPE_I && u32_at(d, 6) & UAC2_FORMAT_PCM != 0;
                        f.channels = d[10];
                    }
                    // Type I: bNrChannels, bSubframeSize, bBitResolution, bSamFreqType and the
                    // rates (Audio Data Formats 1.0 §2.2.5).
                    (UacVersion::V1, uac1::FORMAT_TYPE) if d.len() >= 8 && d[3] == uac1::FORMAT_TYPE_I => {
                        f.channels = d[4];
                        f.subframe_size = d[5];
                        f.bit_resolution = d[6];
                        let n = d[7] as usize;
                        f.n_rates = 0;
                        if n == 0 && d.len() >= 14 {
                            f.rates[0] = RateRange {
                                min: u24_at(d, 8),
                                max: u24_at(d, 11),
                                res: 0,
                            };
                            f.n_rates = 1;
                        }
                        for i in 0..n.min(MAX_RATES) {
                            if d.len() < 8 + 3 * i + 3 {
                                break;
                            }
                            let rate = u24_at(d, 8 + 3 * i);
                            f.rates[i] = RateRange {
                                min: rate,
                                max: rate,
                                res: 0,
                            };
                            f.n_rates += 1;
                        }
                    }
                    // Type I: bSubslotSize, bBitResolution (Audio Data Formats 2.0 §2.3.1.6).
                    (UacVersion::V2, uac1::FORMAT_TYPE) if d.len() >= 6 && d[3] == uac1::FORMAT_TYPE_I => {
                        f.subframe_size = d[4];
                        f.bit_resolution = d[5];
                    }
                    _ => {}
                }
            }
            ENDPOINT if d.len() >= 7 => {
                let Some(p) = pending.as_mut() else {
                    continue;
                };
                let ep = EndpointDescriptor {
                    endpoint_address: d[2],
                    attributes: d[3],
                    max_packet_size: u16_at(d, 4),
                    interval: d[6],
                };
                if ep.ep_type() != EndpointType::Isochronous {
                    continue;
                }
                let slot = if ep.is_in() { &mut p.in_ep } else { &mut p.out_ep };
                if slot.is_none() {
                    *slot = Some(ep);
                }
            }
            // bmAttributes, then UAC 1.0: bLockDelayUnits, wLockDelay; UAC 2.0: bmControls,
            // bLockDelayUnits, wLockDelay (UAC 1.0 §4.6.1.2, UAC 2.0 §4.10.1.2).
            uac1::CS_ENDPOINT if d.len() >= 4 && d[2] == uac1::EP_GENERAL => {
                let Some(p) = pending.as_mut() else {
                    continue;
                };
                let at = match p.version {
                    UacVersion::V1 => {
                        p.format.sampling_freq_control = d[3] & uac1::EP_CS_ATTR_SAMPLING_FREQ != 0;
                        4
                    }
                    UacVersion::V2 => 5,
                };
                if d.len() >= at + 3 {
                    let delay = u16_at(d, at + 1);
                    p.format.lock_delay = match d[at] {
                        1 => Some(LockDelay::Milliseconds(delay)),
                        2 => Some(LockDelay::Samples(delay)),
                        _ => None,
                    };
                }
            }
            _ => {}
        }
    }
    finish(&mut pending, &entities, &mut alts, &mut n_alts);

    // The function is that of the first stream; the other direction must belong to it too.
    let first = *alts.iter().flatten().next()?;
    let mut info = UacInfo {
        version: first.version,
        ac_interface: first.ac,
        recording: None,
        playback: None,
        entities,
    };
    for kind in [StreamKind::Recording, StreamKind::Playback] {
        let Some(a) = alts
            .iter()
            .flatten()
            .find(|a| a.kind == kind && a.ac == info.ac_interface)
        else {
            continue;
        };
        let mut stream = UacStreamInfo {
            kind,
            interface: a.interface,
            streaming_terminal: a.link,
            terminal: None,
            feature_unit: None,
            clock: None,
            formats: [None; MAX_FORMATS],
        };
        for (slot, b) in stream.formats.iter_mut().zip(
            alts.iter()
                .flatten()
                .filter(|b| b.kind == kind && b.interface == a.interface && b.link == a.link),
        ) {
            *slot = Some(b.format);
        }
        info.walk(&mut stream);
        match kind {
            StreamKind::Recording => info.recording = Some(stream),
            StreamKind::Playback => info.playback = Some(stream),
        }
    }
    Some(info)
}

impl UacInfo {
    /// Find the far terminal, the Feature Unit and the clock of `stream`: back from the stream to
    /// where the audio enters through the first input of each unit, or forward from the stream
    /// to where it leaves through the first unit that takes it.
    fn walk(&self, stream: &mut UacStreamInfo) {
        let Some(terminal) = self.entity(stream.streaming_terminal).copied() else {
            return;
        };
        if self.version == UacVersion::V2 {
            stream.clock = Some(terminal.clock);
        }
        let (end, step): (u8, fn(&Self, &Entity) -> Option<Entity>) = match stream.kind {
            StreamKind::Recording => (uac1::INPUT_TERMINAL, |info, e| {
                e.sources().first().and_then(|&id| info.entity(id)).copied()
            }),
            StreamKind::Playback => (uac1::OUTPUT_TERMINAL, |info, e| info.sink_of(e.id).copied()),
        };
        let mut next = step(self, &terminal);
        for _ in 0..MAX_ENTITIES {
            let Some(e) = next else {
                break;
            };
            if e.kind == uac1::FEATURE_UNIT && stream.feature_unit.is_none() {
                stream.feature_unit = Some(e.id);
            }
            if e.kind == end {
                stream.terminal = Some((e.id, e.terminal_type));
                break;
            }
            next = step(self, &e);
        }
    }
}
