//! USB Audio Class (UAC) host driver.
//!
//! Records from and plays to UAC 1.0 and 2.0 devices: USB microphones, speakers, headsets,
//! sound cards, the microphone of a webcam. Samples are PCM as the device takes them, little
//! endian, the channels of a sample frame interleaved.
//!
//! Typical use:
//!
//! ```ignore
//! let (info, len) = bus.enumerate(BusRoute::Direct(speed), &mut cfg_buf).await?;
//! let mut uac = UacHost::new(&bus, &cfg_buf[..len], &info)?;
//!
//! // Record.
//! let format = *uac.info().recording.as_ref().unwrap().formats().next().unwrap();
//! let mut rec = uac.start_recording(&format, 48_000, &mut ring).await?;
//! loop {
//!     match rec.read().await {
//!         Ok(samples) => { /* format.channels interleaved samples of format.subframe_size bytes */ }
//!         Err(UacError::Lost) => { /* a packet is missing: insert silence */ }
//!         Err(e) => break,
//!     }
//! }
//!
//! // Play.
//! let format = *uac.info().playback.as_ref().unwrap().formats().next().unwrap();
//! let mut play = uac.start_playback(&format, 48_000, &mut ring).await?;
//! play.run(|buf| { /* fill buf with whole sample frames */ }).await?;
//! ```
//!
//! Limits:
//! - Only PCM (Type I) formats, and only the first AudioStreaming interface that records and the
//!   first that plays.
//! - The volume and mute controls are those of the first Feature Unit on the way between the
//!   stream and its far terminal, on the master channel. [`UacHost::entity_in`] and
//!   [`UacHost::entity_out`] reach any other control.
//!
//! References: USB Device Class Definition for Audio Devices 1.0 (UAC1) and 2.0 (UAC2), and for
//! Audio Data Formats 1.0 and 2.0.

use aligned::{A4, Aligned};
use embassy_futures::select::{Either, select};
use embassy_usb_driver::host::{HostError, PipeError, UsbHostAllocator, UsbPipe, UsbPipeReader, UsbPipeWriter, pipe};
use embassy_usb_driver::{
    Direction as UsbDirection, EndpointAddress, EndpointInfo, EndpointInterval, EndpointType, Speed,
};

use crate::class::uac::{uac1_codes as uac1, uac2_codes as uac2};
use crate::host::control::{ControlType, Recipient, RequestType, SetupPacket};
use crate::host::handler::EnumerationInfo;

mod info;

pub use info::{
    LockDelay, MAX_FORMATS, MAX_RATES, RateRange, StreamKind, UacFormat, UacInfo, UacStreamInfo, UacVersion, find_uac,
};
use info::{u16_at, u32_at};

/// Most sample rate ranges read from a UAC 2.0 clock.
const MAX_CLOCK_RANGES: usize = 16;

/// The sampling frequency control: of a UAC 1.0 endpoint (§A.10.2) and of a UAC 2.0 clock
/// source (§A.17.1). The clock selector's control (§A.17.2) and the mute and volume controls of
/// a Feature Unit (UAC 1.0 §A.10.2, UAC 2.0 §A.17.7) share the numbers.
const SAMPLING_FREQ_CONTROL: u8 = 0x01;
const CLOCK_SELECTOR_CONTROL: u8 = 0x01;

/// UAC host error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum UacError {
    /// The configuration has no AudioStreaming interface for PCM, or none of the kind asked for.
    NoInterface,
    /// No pipe could be allocated.
    NoPipe,
    /// The format doesn't offer the sample rate.
    UnsupportedRate,
    /// The device has no such control: no Feature Unit on the way to the stream, or one that
    /// lacks the control.
    NoControl,
    /// The device answered a request with an unexpected length or content.
    InvalidResponse,
    /// A packet of a recording was lost (a transaction error, a missed interval, a full ring).
    /// The stream goes on.
    Lost,
    /// A transfer failed. [`PipeError::Disconnected`] ends a stream.
    Transfer(PipeError),
    /// The host controller reported an error.
    Host(HostError),
}

impl From<PipeError> for UacError {
    fn from(e: PipeError) -> Self {
        Self::Transfer(e)
    }
}

impl From<HostError> for UacError {
    fn from(e: HostError) -> Self {
        match e {
            HostError::PipeError(e) => Self::Transfer(e),
            e => Self::Host(e),
        }
    }
}

/// A connected audio device, with its control pipe.
pub struct UacHost<'d, A: UsbHostAllocator<'d>> {
    alloc: A,
    ctrl: A::Pipe<pipe::Control, pipe::InOut>,
    info: UacInfo,
    enum_info: EnumerationInfo,
    _phantom: core::marker::PhantomData<&'d ()>,
}

impl<'d, A: UsbHostAllocator<'d> + Clone> UacHost<'d, A> {
    /// Parse `config_desc`, the active configuration, and open the device's control pipe.
    pub fn new(alloc: &A, config_desc: &[u8], enum_info: &EnumerationInfo) -> Result<Self, UacError> {
        let info = find_uac(config_desc).ok_or(UacError::NoInterface)?;
        let ep0 = EndpointInfo::new(
            EndpointAddress::from_parts(0, UsbDirection::In),
            EndpointType::Control,
            (enum_info.device_desc.max_packet_size0 as u16).min(enum_info.speed().max_packet_size()),
            EndpointInterval::NONE,
        );
        let ctrl = alloc
            .alloc_pipe::<pipe::Control, pipe::InOut>(enum_info.device_address, &ep0, enum_info.split())
            .map_err(|_| UacError::NoPipe)?;
        Ok(Self {
            alloc: alloc.clone(),
            ctrl,
            info,
            enum_info: *enum_info,
            _phantom: core::marker::PhantomData,
        })
    }

    /// What the configuration descriptor says about the function.
    pub fn info(&self) -> &UacInfo {
        &self.info
    }

    fn stream(&self, kind: StreamKind) -> Result<&UacStreamInfo, UacError> {
        self.info.stream(kind).ok_or(UacError::NoInterface)
    }

    /// The sample rates `format` of the `kind` stream offers, into `out`; returns how many there
    /// are. UAC 1.0 lists them in the format, UAC 2.0 devices tell them through their clock.
    pub async fn sample_rates(
        &mut self,
        kind: StreamKind,
        format: &UacFormat,
        out: &mut [RateRange],
    ) -> Result<usize, UacError> {
        match self.info.version {
            UacVersion::V1 => {
                let n = format.rates().len().min(out.len());
                out[..n].copy_from_slice(&format.rates()[..n]);
                Ok(n)
            }
            UacVersion::V2 => {
                let clock = self.clock_source(kind).await?;
                // wNumSubRanges, then dMIN, dMAX, dRES of each (UAC 2.0 §5.2.3.3).
                let mut buf = Aligned::<A4, _>([0u8; 2 + 12 * MAX_CLOCK_RANGES]);
                let n = self
                    .entity_in(uac2::request_code::RANGE, clock, SAMPLING_FREQ_CONTROL, 0, &mut buf[..])
                    .await?;
                if n < 2 {
                    return Err(UacError::InvalidResponse);
                }
                let ranges = (u16_at(&buf[..], 0) as usize).min((n - 2) / 12).min(out.len());
                for (i, r) in out[..ranges].iter_mut().enumerate() {
                    let at = 2 + 12 * i;
                    *r = RateRange {
                        min: u32_at(&buf[..], at),
                        max: u32_at(&buf[..], at + 4),
                        res: u32_at(&buf[..], at + 8),
                    };
                }
                Ok(ranges)
            }
        }
    }

    /// Select `format` of the recording stream at `sample_rate` Hz and start recording.
    ///
    /// The host driver keeps receiving into `ring` while the caller is busy (see
    /// [`UsbPipe::into_reader`]), one packet per service interval, so it should hold several.
    /// A packet is at most the endpoint's max packet size (a few hundred bytes for 1 ms of
    /// audio); the synopsys OTG driver rounds each up to a multiple of 32 with 4 bytes more,
    /// keeps up to 16 in flight in descriptor DMA mode, and takes 2.5 KB for its descriptor list
    /// and a discard slot: 16 KB is plenty for 1 ms packets of up to 512 bytes.
    pub async fn start_recording<'r>(
        &mut self,
        format: &UacFormat,
        sample_rate: u32,
        ring: &'r mut [u8],
    ) -> Result<RecordingStream<'d, 'r, A>, UacError>
    where
        'd: 'r,
        A: 'r,
    {
        self.select(StreamKind::Recording, format, sample_rate).await?;
        let pipe = self.alloc_endpoint::<pipe::In>(&format.endpoint)?;
        let stream = pipe.into_reader(ring)?;
        Ok(RecordingStream {
            stream,
            frame_bytes: format.frame_bytes(),
        })
    }

    /// Select `format` of the playback stream at `sample_rate` Hz, ready to play with
    /// [`PlaybackStream::run`].
    ///
    /// The host driver sends the packets queued in `ring` on its own (see
    /// [`UsbPipe::into_writer`]), so it should hold several. The queue sets the latency: the
    /// synopsys OTG driver in descriptor DMA mode takes a slot of the packet size plus 4, rounded
    /// up to 32 bytes, per service interval, and a descriptor list of 512 B at full speed and
    /// 2 KB at high speed, aligned to its size. If the format has a feedback endpoint, the
    /// second half of `ring` receives its packets (see [`UsbPipe::into_reader`]).
    pub async fn start_playback<'r>(
        &mut self,
        format: &UacFormat,
        sample_rate: u32,
        ring: &'r mut [u8],
    ) -> Result<PlaybackStream<'d, 'r, A>, UacError>
    where
        'd: 'r,
        A: 'r,
    {
        self.select(StreamKind::Playback, format, sample_rate).await?;
        let (out_ring, feedback_ring) = if format.feedback_endpoint.is_some() {
            let half = ring.len() / 2;
            ring.split_at_mut(half)
        } else {
            ring.split_at_mut(ring.len())
        };
        let output = self
            .alloc_endpoint::<pipe::Out>(&format.endpoint)?
            .into_writer(out_ring)?;
        let feedback = match &format.feedback_endpoint {
            Some(ep) => Some(self.alloc_endpoint::<pipe::In>(ep)?.into_reader(feedback_ring)?),
            None => None,
        };
        let speed = self.enum_info.speed();
        let (microframes_per_second, interval) = match speed {
            Speed::High => (8000.0, format.endpoint.endpoint_info(speed).interval.microframes()),
            _ => (1000.0, format.endpoint.endpoint_info(speed).interval.frames()),
        };
        Ok(PlaybackStream {
            output,
            feedback,
            speed,
            samples_per_microframe: sample_rate as f32 / microframes_per_second,
            nominal_rate: sample_rate as f32 / microframes_per_second,
            microframes_per_packet: interval.max(1) as f32,
            lock_delay: format.lock_delay.unwrap_or(LockDelay::Samples(0)),
            frame_bytes: format.frame_bytes(),
            max_bytes_per_packet: usize::from(format.endpoint.packet_size())
                * (1 + usize::from(format.endpoint.additional_transactions())),
        })
    }

    /// Stop the `kind` stream (selects alternate setting 0). Drop the stream first.
    pub async fn stop(&mut self, kind: StreamKind) -> Result<(), UacError> {
        let interface = self.stream(kind)?.interface;
        self.set_interface(interface, 0).await
    }

    /// Mute or unmute the `kind` stream.
    pub async fn set_mute(&mut self, kind: StreamKind, mute: bool) -> Result<(), UacError> {
        let unit = self.feature_unit(kind)?;
        let request = self.cur_request(true);
        self.entity_out(request, unit, uac1::MUTE_CONTROL, 0, &[mute as u8])
            .await
            .map_err(no_control)
    }

    /// Whether the `kind` stream is muted.
    pub async fn mute(&mut self, kind: StreamKind) -> Result<bool, UacError> {
        let unit = self.feature_unit(kind)?;
        let mut buf = Aligned::<A4, _>([0u8; 1]);
        let request = self.cur_request(false);
        let n = self
            .entity_in(request, unit, uac1::MUTE_CONTROL, 0, &mut buf[..])
            .await
            .map_err(no_control)?;
        if n != 1 {
            return Err(UacError::InvalidResponse);
        }
        Ok(buf[0] != 0)
    }

    /// Set the volume (the gain of a recording), in 1/256 dB.
    pub async fn set_volume(&mut self, kind: StreamKind, volume: i16) -> Result<(), UacError> {
        let unit = self.feature_unit(kind)?;
        let request = self.cur_request(true);
        self.entity_out(request, unit, uac1::VOLUME_CONTROL, 0, &volume.to_le_bytes())
            .await
            .map_err(no_control)
    }

    /// The volume, in 1/256 dB.
    pub async fn volume(&mut self, kind: StreamKind) -> Result<i16, UacError> {
        let unit = self.feature_unit(kind)?;
        let request = self.cur_request(false);
        self.read_i16(request, unit).await
    }

    /// The volumes the stream offers, in 1/256 dB: the lowest, the highest and the step.
    pub async fn volume_range(&mut self, kind: StreamKind) -> Result<(i16, i16, i16), UacError> {
        let unit = self.feature_unit(kind)?;
        match self.info.version {
            UacVersion::V1 => Ok((
                self.read_i16(uac1::GET_MIN, unit).await?,
                self.read_i16(uac1::GET_MAX, unit).await?,
                self.read_i16(uac1::GET_RES, unit).await?,
            )),
            UacVersion::V2 => {
                // wNumSubRanges, then wMIN, wMAX, wRES of each (UAC 2.0 §5.2.3.2).
                let mut buf = Aligned::<A4, _>([0u8; 2 + 6 * 4]);
                let n = self
                    .entity_in(uac2::request_code::RANGE, unit, uac1::VOLUME_CONTROL, 0, &mut buf[..])
                    .await
                    .map_err(no_control)?;
                let ranges = if n >= 2 {
                    (u16_at(&buf[..], 0) as usize).min((n - 2) / 6)
                } else {
                    0
                };
                if ranges == 0 {
                    return Err(UacError::InvalidResponse);
                }
                let at = |i: usize, field: usize| u16_at(&buf[..], 2 + 6 * i + 2 * field) as i16;
                Ok((at(0, 0), at(ranges - 1, 1), at(0, 2)))
            }
        }
    }

    /// A class request that writes `data` to control `selector` of channel `channel` (0: the
    /// master channel) of a terminal, unit or clock (UAC 1.0 §5.2.2, UAC 2.0 §5.2.2). `request`
    /// is, for example, SET_CUR (0x01) of UAC 1.0 or [`CUR`](crate::class::uac::uac2_codes::request_code::CUR)
    /// of UAC 2.0.
    pub async fn entity_out(
        &mut self,
        request: u8,
        entity: u8,
        selector: u8,
        channel: u8,
        data: &[u8],
    ) -> Result<(), UacError> {
        let index = ((entity as u16) << 8) | self.info.ac_interface as u16;
        let setup =
            SetupPacket::class_interface_out(request, control_value(selector, channel), index, data.len() as u16);
        self.ctrl.control_out(&setup.to_bytes(), data).await?;
        Ok(())
    }

    /// A class request that reads control `selector` of channel `channel` of a terminal, unit
    /// or clock into `data`; returns how many bytes the device sent. See
    /// [`entity_out`](Self::entity_out).
    pub async fn entity_in(
        &mut self,
        request: u8,
        entity: u8,
        selector: u8,
        channel: u8,
        data: &mut [u8],
    ) -> Result<usize, UacError> {
        let index = ((entity as u16) << 8) | self.info.ac_interface as u16;
        let setup =
            SetupPacket::class_interface_in(request, control_value(selector, channel), index, data.len() as u16);
        Ok(self.ctrl.control_in(&setup.to_bytes(), data).await?)
    }

    /// Check the rate, then select `format` and set the rate in the order the release asks for.
    async fn select(&mut self, kind: StreamKind, format: &UacFormat, sample_rate: u32) -> Result<(), UacError> {
        let interface = self.stream(kind)?.interface;
        match self.info.version {
            UacVersion::V1 => {
                if !format.rates().iter().any(|r| r.contains(sample_rate)) {
                    return Err(UacError::UnsupportedRate);
                }
                self.set_interface(interface, format.alt).await?;
                if format.sampling_freq_control {
                    // SET_CUR of the endpoint's sampling frequency control (UAC 1.0 §5.2.3.2.3.1).
                    let setup = SetupPacket {
                        request_type: RequestType {
                            direction: UsbDirection::Out,
                            control_type: ControlType::Class,
                            recipient: Recipient::Endpoint,
                        },
                        request: uac1::SET_CUR,
                        value: (SAMPLING_FREQ_CONTROL as u16) << 8,
                        index: format.endpoint.endpoint_address as u16,
                        length: 3,
                    };
                    self.ctrl
                        .control_out(&setup.to_bytes(), &sample_rate.to_le_bytes()[..3])
                        .await?;
                }
            }
            UacVersion::V2 => {
                // The clock runs whether or not a stream is selected: set it first.
                let mut ranges = [RateRange::default(); MAX_CLOCK_RANGES];
                let n = self.sample_rates(kind, format, &mut ranges).await?;
                if !ranges[..n].iter().any(|r| r.contains(sample_rate)) {
                    return Err(UacError::UnsupportedRate);
                }
                let clock = self.clock_source(kind).await?;
                // A clock with a single rate may not let the host set it.
                let mut cur = Aligned::<A4, _>([0u8; 4]);
                let n = self
                    .entity_in(uac2::request_code::CUR, clock, SAMPLING_FREQ_CONTROL, 0, &mut cur[..])
                    .await?;
                if n != 4 || u32_at(&cur[..], 0) != sample_rate {
                    self.entity_out(
                        uac2::request_code::CUR,
                        clock,
                        SAMPLING_FREQ_CONTROL,
                        0,
                        &sample_rate.to_le_bytes(),
                    )
                    .await?;
                }
                self.set_interface(interface, format.alt).await?;
            }
        }
        debug!(
            "uac: {:?} alt {} at {} Hz, {} channels of {} bytes",
            kind, format.alt, sample_rate, format.channels, format.subframe_size
        );
        Ok(())
    }

    fn alloc_endpoint<D: pipe::Direction>(
        &self,
        ep: &crate::host::descriptor::EndpointDescriptor,
    ) -> Result<A::Pipe<pipe::Isochronous, D>, UacError> {
        self.alloc
            .alloc_pipe::<pipe::Isochronous, D>(
                self.enum_info.device_address,
                &ep.endpoint_info(self.enum_info.speed()),
                self.enum_info.split(),
            )
            .map_err(|_| UacError::NoPipe)
    }

    fn feature_unit(&self, kind: StreamKind) -> Result<u8, UacError> {
        self.stream(kind)?.feature_unit.ok_or(UacError::NoControl)
    }

    /// The request that reads (`set == false`) or writes the current value of a control.
    fn cur_request(&self, set: bool) -> u8 {
        match (self.info.version, set) {
            (UacVersion::V1, true) => uac1::SET_CUR,
            (UacVersion::V1, false) => uac1::GET_CUR,
            (UacVersion::V2, _) => uac2::request_code::CUR,
        }
    }

    async fn read_i16(&mut self, request: u8, unit: u8) -> Result<i16, UacError> {
        let mut buf = Aligned::<A4, _>([0u8; 2]);
        let n = self
            .entity_in(request, unit, uac1::VOLUME_CONTROL, 0, &mut buf[..])
            .await
            .map_err(no_control)?;
        if n != 2 {
            return Err(UacError::InvalidResponse);
        }
        Ok(i16::from_le_bytes(*buf))
    }

    /// UAC 2.0: the clock source that clocks the `kind` stream, through the selectors and
    /// multipliers on the way. A multiplier's rate is that of its source.
    async fn clock_source(&mut self, kind: StreamKind) -> Result<u8, UacError> {
        let mut id = self.stream(kind)?.clock.ok_or(UacError::NoControl)?;
        for _ in 0..=u8::MAX {
            let Some(e) = self.info.entity(id).copied() else {
                return Ok(id);
            };
            id = match e.kind {
                uac2::ac_descriptor::CLOCK_SELECTOR => {
                    // A selector with one input has nothing to select, and may not have the control.
                    let pin = if let [_] = e.sources() {
                        1
                    } else {
                        let mut pin = Aligned::<A4, _>([0u8; 1]);
                        let n = self
                            .entity_in(uac2::request_code::CUR, id, CLOCK_SELECTOR_CONTROL, 0, &mut pin[..])
                            .await?;
                        if n != 1 {
                            return Err(UacError::InvalidResponse);
                        }
                        pin[0]
                    };
                    let source = (pin as usize).checked_sub(1).and_then(|i| e.sources().get(i));
                    *source.ok_or(UacError::InvalidResponse)?
                }
                uac2::ac_descriptor::CLOCK_MULTIPLIER => *e.sources().first().ok_or(UacError::InvalidResponse)?,
                _ => return Ok(id),
            };
        }
        Err(UacError::InvalidResponse)
    }

    async fn set_interface(&mut self, interface: u8, alt: u8) -> Result<(), UacError> {
        let setup = SetupPacket::set_interface(interface as u16, alt as u16);
        self.ctrl.control_out(&setup.to_bytes(), &[]).await?;
        Ok(())
    }
}

/// The `wValue` of a request to an entity: the control selector in the high byte and the
/// channel number in the low byte (UAC 1.0 §5.2.2, UAC 2.0 §5.2.2).
const fn control_value(selector: u8, channel: u8) -> u16 {
    ((selector as u16) << 8) | channel as u16
}

/// A Feature Unit that stalls a request doesn't have the control.
fn no_control(e: UacError) -> UacError {
    match e {
        UacError::Transfer(PipeError::Stall) => UacError::NoControl,
        e => e,
    }
}

/// A running recording, from [`UacHost::start_recording`].
pub struct RecordingStream<'d, 'r, A: UsbHostAllocator<'d> + 'r>
where
    'd: 'r,
{
    stream: <A::Pipe<pipe::Isochronous, pipe::In> as UsbPipe<pipe::Isochronous, pipe::In>>::Reader<'r>,
    frame_bytes: usize,
}

impl<'d, 'r, A: UsbHostAllocator<'d> + 'r> RecordingStream<'d, 'r, A>
where
    'd: 'r,
{
    /// Wait for the next packet and return its samples: whole sample frames, each the channels'
    /// samples in turn, little endian. A packet carries what the device recorded in one service
    /// interval, usually 1 ms; it can be empty.
    ///
    /// The samples stay valid until the next call. [`UacError::Lost`] reports a packet that
    /// didn't arrive, and the stream goes on; [`UacError::Transfer`] ends it, such as
    /// `UacError::Transfer(PipeError::Disconnected)`.
    pub async fn read(&mut self) -> Result<&[u8], UacError> {
        // Done with the samples of the last call.
        self.stream.clear(false);
        match self.stream.next().await {
            Ok(p) => Ok(&p[..p.len() - p.len() % self.frame_bytes]),
            // The stream has nothing to give after these.
            Err(e @ (PipeError::Disconnected | PipeError::BufferOverflow | PipeError::Unsupported)) => {
                Err(UacError::Transfer(e))
            }
            Err(e) => {
                trace!("uac: lost packet: {:?}", e);
                Err(UacError::Lost)
            }
        }
    }
}

/// A selected playback stream, from [`UacHost::start_playback`].
pub struct PlaybackStream<'d, 'r, A: UsbHostAllocator<'d> + 'r>
where
    'd: 'r,
{
    output: <A::Pipe<pipe::Isochronous, pipe::Out> as UsbPipe<pipe::Isochronous, pipe::Out>>::Writer<'r>,
    feedback: Option<<A::Pipe<pipe::Isochronous, pipe::In> as UsbPipe<pipe::Isochronous, pipe::In>>::Reader<'r>>,
    speed: Speed,
    /// The rate: samples per microframe at high speed, else per frame.
    samples_per_microframe: f32,
    /// The rate without feedback.
    nominal_rate: f32,
    /// The service interval: microframes at high speed, else frames.
    microframes_per_packet: f32,
    lock_delay: LockDelay,
    frame_bytes: usize,
    max_bytes_per_packet: usize,
}

impl<'d, 'r, A: UsbHostAllocator<'d> + 'r> PlaybackStream<'d, 'r, A>
where
    'd: 'r,
{
    /// Play: queue a packet per service interval, with as many sample frames as the rate takes.
    /// The queue paces the stream: `run` fills packets while the queue has room. A device with
    /// a feedback endpoint tells the rate it consumes samples at.
    ///
    /// `fill` gets a zeroed buffer of whole sample frames, the channels' samples in turn, little
    /// endian, for each packet. Returns only on an error, such as
    /// `UacError::Transfer(PipeError::Disconnected)` once the device is gone.
    pub async fn run(&mut self, mut fill: impl FnMut(&mut [u8])) -> Result<(), UacError> {
        let max_bytes = self.max_bytes_per_packet / self.frame_bytes * self.frame_bytes;

        // Silence for the lock delay first.
        let lock = (self.lock_delay_samples() as usize * self.frame_bytes).min(max_bytes);
        self.send(lock, &mut |_| {}).await?;

        let mut sample_accumulator = 0.0;
        loop {
            sample_accumulator += self.samples_per_microframe * self.microframes_per_packet;
            let samples = sample_accumulator as usize;
            sample_accumulator -= samples as f32;
            let n = (samples * self.frame_bytes).min(max_bytes);
            self.send(n, &mut fill).await?;
        }
    }

    /// Queue a packet of `len` bytes that `fill` writes into the zeroed slot of the stream, and
    /// take the feedback that comes in meanwhile.
    async fn send(&mut self, len: usize, fill: &mut impl FnMut(&mut [u8])) -> Result<(), UacError> {
        let fill_packet = |buf: &mut [u8]| {
            buf.fill(0);
            fill(buf);
            len
        };
        let write = self.output.write_with(len, fill_packet);
        let Some(feedback) = self.feedback.as_mut() else {
            return Ok(write.await?);
        };
        // Only the feedback is dropped before it's done, so `fill` runs once per packet even
        // where it runs before the stream has room.
        let (speed, nominal) = (self.speed, self.nominal_rate);
        let rate = &mut self.samples_per_microframe;
        let feedback = async {
            loop {
                match feedback.next().await {
                    Ok(p) => {
                        if let Some(r) = feedback_rate(speed, p, nominal) {
                            *rate = r;
                            trace!("uac: {} samples per microframe", r);
                        }
                    }
                    Err(e @ (PipeError::Disconnected | PipeError::BufferOverflow | PipeError::Unsupported)) => {
                        return UacError::Transfer(e);
                    }
                    // A lost feedback packet: the rate stays.
                    Err(_) => {}
                }
                feedback.clear(false);
            }
        };
        match select(write, feedback).await {
            Either::First(r) => Ok(r?),
            Either::Second(e) => Err(e),
        }
    }

    fn lock_delay_samples(&self) -> u16 {
        match self.lock_delay {
            LockDelay::Milliseconds(ms) => {
                let microframes_per_ms = if self.speed == Speed::High { 8.0 } else { 1.0 };
                (ms as f32 * self.samples_per_microframe * microframes_per_ms) as u16
            }
            LockDelay::Samples(samples) => samples,
        }
    }
}

/// The rate in a feedback packet, in samples per (micro)frame: 16.16 fixed point in 4 bytes at
/// high speed, 10.14 in 3 bytes at full speed (USB 2.0 §5.12.4.2).
pub fn parse_feedback(speed: Speed, data: &[u8]) -> Option<f32> {
    match speed {
        Speed::High if data.len() >= 4 => Some(u32_at(data, 0) as f32 / 65536.0),
        Speed::Full if data.len() >= 3 => {
            let raw = u32::from_le_bytes([data[0], data[1], data[2], 0]);
            Some(raw as f32 / 16384.0)
        }
        _ => None,
    }
}

/// The rate in a feedback packet, `None` if it can't be one of a stream of `nominal` samples per
/// (micro)frame: more than an eighth away from it, like the 0 of a device that hasn't measured yet.
/// Some full-speed devices send the 16.16 format of high speed.
fn feedback_rate(speed: Speed, data: &[u8], nominal: f32) -> Option<f32> {
    let plausible = |r: &f32| (r - nominal).abs() <= nominal / 8.0;
    parse_feedback(speed, data)
        .filter(plausible)
        .or_else(|| parse_feedback(Speed::High, data).filter(plausible))
}

#[cfg(test)]
mod tests;
