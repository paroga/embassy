//! USB Video Class (UVC) host driver.
//!
//! Streams frames from a UVC camera (UVC 1.0 / 1.1 / 1.5) over an isochronous or bulk
//! VideoStreaming endpoint. Formats: MJPEG, uncompressed (YUY2, NV12, ...) and frame-based
//! (H.264 etc.). The payload of each frame is handed back as-is, without decoding.
//!
//! Typical use:
//!
//! ```ignore
//! let (info, len) = bus.enumerate(BusRoute::Direct(speed), &mut cfg_buf).await?;
//! let mut cam = UvcHost::new(&bus, &cfg_buf[..len], &info)?;
//! let frame = cam.find_frame(PixelFormat::Mjpeg, 640, 480).unwrap();
//! let mut stream = cam.start(&frame, None, &mut RING).await?;
//! loop {
//!     let f = stream.read_frame(&mut FRAME_BUF).await?;
//!     // FRAME_BUF[..f.len] holds one JPEG
//! }
//! ```
//!
//! Limits:
//! - Only the first VideoStreaming interface of the camera is used.

use embassy_usb_driver::host::{HostError, PipeError, UsbHostAllocator, UsbPipe, UsbPipeReader, pipe};
use embassy_usb_driver::{Direction as UsbDirection, EndpointAddress, EndpointInfo, EndpointInterval, EndpointType};

use super::{
    CS_INTERFACE, GET_CUR, HEADER_EOF, HEADER_ERR, HEADER_FID, HEADER_PTS, HEADER_SCR, ITT_CAMERA,
    PAYLOAD_HEADER_LEN_MIN, PixelFormat, SC_VIDEOCONTROL, SC_VIDEOSTREAMING, SET_CUR, STREAM_CONTROL_LEN,
    STREAM_CONTROL_LEN_V10, STREAM_CONTROL_LEN_V11, StreamControl, USB_CLASS_VIDEO, VC_HEADER, VC_INPUT_TERMINAL,
    VC_PROCESSING_UNIT, VS_COMMIT_CONTROL, VS_FORMAT_FRAME_BASED, VS_FORMAT_MJPEG, VS_FORMAT_UNCOMPRESSED,
    VS_FRAME_FRAME_BASED, VS_FRAME_MJPEG, VS_FRAME_UNCOMPRESSED, VS_PROBE_CONTROL, u16_at, u32_at,
};
use crate::host::control::SetupPacket;
use crate::host::descriptor::descriptor_type::{ENDPOINT, INTERFACE};
use crate::host::descriptor::{EndpointDescriptor, RawDescriptorIterator};
use crate::host::handler::EnumerationInfo;

/// Most frame descriptors kept from the configuration descriptor.
pub const MAX_FRAMES: usize = 32;
/// Most VideoStreaming alternate settings kept.
pub const MAX_ALTS: usize = 16;
/// UVC host error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum UvcError {
    /// The configuration has no VideoControl + VideoStreaming interface pair.
    NoInterface,
    /// No pipe could be allocated.
    NoPipe,
    /// The VideoStreaming interface has no usable endpoint for the negotiated payload size.
    NoAltSetting,
    /// The device answered probe/commit with an unexpected length or content.
    Negotiation,
    /// The frame buffer passed to `read_frame` is smaller than `needed` bytes.
    BufferTooSmall {
        /// Bytes needed: the negotiated maximum frame size.
        needed: usize,
    },
    /// A transfer failed.
    Transfer(PipeError),
    /// The host controller reported an error.
    Host(HostError),
}

impl From<PipeError> for UvcError {
    fn from(e: PipeError) -> Self {
        Self::Transfer(e)
    }
}

impl From<HostError> for UvcError {
    fn from(e: HostError) -> Self {
        match e {
            HostError::PipeError(e) => Self::Transfer(e),
            e => Self::Host(e),
        }
    }
}

/// One frame descriptor (one resolution of one format).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct FrameInfo {
    /// Pixel format.
    pub pixel_format: PixelFormat,
    /// `bFormatIndex`.
    pub format_index: u8,
    /// `bFrameIndex`.
    pub frame_index: u8,
    /// Width in pixels.
    pub width: u16,
    /// Height in pixels.
    pub height: u16,
    /// Default frame interval, in 100 ns units (333333 = 30 fps).
    pub default_interval: u32,
    /// Shortest frame interval offered (fastest frame rate), in 100 ns units.
    pub min_interval: u32,
}

/// One alternate setting of the VideoStreaming interface and its data endpoint.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct AltSetting {
    /// `bAlternateSetting`.
    pub alt: u8,
    /// The video data endpoint.
    pub endpoint: EndpointDescriptor,
}

impl AltSetting {
    /// Bytes per (micro)frame this setting can carry.
    pub fn bandwidth(&self) -> u32 {
        self.endpoint.packet_size() as u32 * (1 + self.endpoint.additional_transactions() as u32)
    }
}

/// What the configuration descriptor says about the camera.
#[derive(Debug, Clone)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct UvcInfo {
    /// VideoControl interface number.
    pub vc_interface: u8,
    /// VideoStreaming interface number.
    pub vs_interface: u8,
    /// `bcdUVC` from the VideoControl header (0x0100, 0x0110, 0x0150).
    pub bcd_uvc: u16,
    /// `dwClockFrequency` from the VideoControl header: the rate, in Hz, of the clock of the
    /// [`Frame::pts`] and [`Scr::stc`] time stamps. UVC 1.5 devices may report it only in
    /// [`StreamControl::clock_frequency`] of [`UvcStream::commit`].
    pub clock_frequency: u32,
    /// ID of the first camera terminal, which handles the `CT_*` control selectors.
    pub camera_terminal: Option<u8>,
    /// ID of the first processing unit, which handles the `PU_*` control selectors.
    pub processing_unit: Option<u8>,
    frames: [Option<FrameInfo>; MAX_FRAMES],
    alts: [Option<AltSetting>; MAX_ALTS],
}

impl UvcInfo {
    /// The frame descriptors found, in descriptor order.
    pub fn frames(&self) -> impl Iterator<Item = &FrameInfo> {
        self.frames.iter().flatten()
    }

    /// The VideoStreaming alternate settings that have a data endpoint.
    pub fn alt_settings(&self) -> impl Iterator<Item = &AltSetting> {
        self.alts.iter().flatten()
    }

    /// Length of the probe/commit structure for this UVC version.
    pub fn probe_len(&self) -> usize {
        match self.bcd_uvc {
            0..=0x010F => STREAM_CONTROL_LEN_V10,
            0x0110..=0x014F => STREAM_CONTROL_LEN_V11,
            _ => STREAM_CONTROL_LEN,
        }
    }
}

/// Parse a configuration descriptor for a UVC function.
pub fn find_uvc(config_desc: &[u8]) -> Option<UvcInfo> {
    let mut info = UvcInfo {
        vc_interface: 0xFF,
        vs_interface: 0xFF,
        bcd_uvc: 0x0100,
        clock_frequency: 0,
        camera_terminal: None,
        processing_unit: None,
        frames: [None; MAX_FRAMES],
        alts: [None; MAX_ALTS],
    };

    // Current interface: (number, alt, subclass) if it is a video interface.
    let mut cur: Option<(u8, u8, u8)> = None;
    // Current format: (pixel format, index).
    let mut fmt: Option<(PixelFormat, u8)> = None;
    let (mut n_frames, mut n_alts) = (0usize, 0usize);

    for (_, d) in RawDescriptorIterator::new(config_desc) {
        if d.len() < 2 {
            continue;
        }
        match d[1] {
            INTERFACE if d.len() >= 9 => {
                let (num, alt, class, sub) = (d[2], d[3], d[5], d[6]);
                cur = None;
                if class != USB_CLASS_VIDEO {
                    continue;
                }
                match sub {
                    SC_VIDEOCONTROL if info.vc_interface == 0xFF => {
                        info.vc_interface = num;
                        cur = Some((num, alt, sub));
                    }
                    SC_VIDEOSTREAMING if info.vs_interface == 0xFF || info.vs_interface == num => {
                        info.vs_interface = num;
                        cur = Some((num, alt, sub));
                    }
                    _ => {}
                }
            }
            CS_INTERFACE if d.len() >= 3 => match (cur, d[2]) {
                (Some((_, _, SC_VIDEOCONTROL)), VC_HEADER) if d.len() >= 5 => {
                    info.bcd_uvc = u16_at(d, 3);
                    if d.len() >= 11 {
                        info.clock_frequency = u32_at(d, 7);
                    }
                }
                (Some((_, _, SC_VIDEOCONTROL)), VC_INPUT_TERMINAL) if d.len() >= 6 && u16_at(d, 4) == ITT_CAMERA => {
                    info.camera_terminal.get_or_insert(d[3]);
                }
                (Some((_, _, SC_VIDEOCONTROL)), VC_PROCESSING_UNIT) if d.len() >= 4 => {
                    info.processing_unit.get_or_insert(d[3]);
                }
                (Some((_, _, SC_VIDEOSTREAMING)), sub) => match sub {
                    VS_FORMAT_MJPEG if d.len() >= 11 => fmt = Some((PixelFormat::Mjpeg, d[3])),
                    VS_FORMAT_UNCOMPRESSED | VS_FORMAT_FRAME_BASED if d.len() >= 22 => {
                        let mut guid = [0u8; 16];
                        guid.copy_from_slice(&d[5..21]);
                        let pixel_format = if sub == VS_FORMAT_UNCOMPRESSED {
                            PixelFormat::from_uncompressed(guid, d[21])
                        } else {
                            // bVariableSize
                            PixelFormat::from_frame_based(guid, d[21], d.get(27).is_some_and(|&v| v != 0))
                        };
                        fmt = Some((pixel_format, d[3]));
                    }
                    VS_FRAME_MJPEG | VS_FRAME_UNCOMPRESSED | VS_FRAME_FRAME_BASED => {
                        let Some((pixel_format, format_index)) = fmt else {
                            continue;
                        };
                        // Frame-based frame descriptors have no dwMaxVideoFrameBufferSize, so the
                        // default interval and interval count sit 4 bytes earlier. The interval
                        // list doesn't, because dwBytesPerLine precedes it.
                        let (def_at, type_at) = if sub == VS_FRAME_FRAME_BASED {
                            (17, 21)
                        } else {
                            (21, 25)
                        };
                        if d.len() < type_at + 1 || n_frames >= MAX_FRAMES {
                            continue;
                        }
                        let default_interval = u32_at(d, def_at);
                        let n = d[type_at] as usize;
                        let first = 26;
                        // Discrete list: take the smallest; continuous: dwMinFrameInterval.
                        let min_interval = if n == 0 {
                            if d.len() >= first + 4 {
                                u32_at(d, first)
                            } else {
                                default_interval
                            }
                        } else {
                            (0..n)
                                .filter(|i| d.len() >= first + 4 * i + 4)
                                .map(|i| u32_at(d, first + 4 * i))
                                .min()
                                .unwrap_or(default_interval)
                        };
                        info.frames[n_frames] = Some(FrameInfo {
                            pixel_format,
                            format_index,
                            frame_index: d[3],
                            width: u16_at(d, 5),
                            height: u16_at(d, 7),
                            default_interval,
                            min_interval,
                        });
                        n_frames += 1;
                    }
                    _ => {}
                },
                _ => {}
            },
            ENDPOINT if d.len() >= 7 => {
                let Some((_, alt, SC_VIDEOSTREAMING)) = cur else {
                    continue;
                };
                let ep = EndpointDescriptor {
                    endpoint_address: d[2],
                    attributes: d[3],
                    max_packet_size: u16_at(d, 4),
                    interval: d[6],
                };
                // Only the video data endpoint: IN, isochronous or bulk.
                let is_data = ep.is_in() && matches!(ep.ep_type(), EndpointType::Isochronous | EndpointType::Bulk);
                if is_data && n_alts < MAX_ALTS && !info.alts.iter().flatten().any(|a| a.alt == alt) {
                    info.alts[n_alts] = Some(AltSetting { alt, endpoint: ep });
                    n_alts += 1;
                }
            }
            _ => {}
        }
    }

    (info.vc_interface != 0xFF && info.vs_interface != 0xFF && n_frames > 0 && n_alts > 0).then_some(info)
}

/// A connected UVC camera, with its control pipe.
pub struct UvcHost<'d, A: UsbHostAllocator<'d>> {
    alloc: A,
    ctrl: A::Pipe<pipe::Control, pipe::InOut>,
    info: UvcInfo,
    enum_info: EnumerationInfo,
    _phantom: core::marker::PhantomData<&'d ()>,
}

impl<'d, A: UsbHostAllocator<'d> + Clone> UvcHost<'d, A> {
    /// Parse `config_desc` and open the camera's control pipe.
    pub fn new(alloc: &A, config_desc: &[u8], enum_info: &EnumerationInfo) -> Result<Self, UvcError> {
        let info = find_uvc(config_desc).ok_or(UvcError::NoInterface)?;
        let ep0 = EndpointInfo::new(
            EndpointAddress::from_parts(0, UsbDirection::In),
            EndpointType::Control,
            enum_info.device_desc.max_packet_size0 as u16,
            EndpointInterval::NONE,
        );
        let ctrl = alloc
            .alloc_pipe::<pipe::Control, pipe::InOut>(enum_info.device_address, &ep0, enum_info.split())
            .map_err(|_| UvcError::NoPipe)?;
        Ok(Self {
            alloc: alloc.clone(),
            ctrl,
            info,
            enum_info: *enum_info,
            _phantom: core::marker::PhantomData,
        })
    }

    /// What the configuration descriptor says about the camera.
    pub fn info(&self) -> &UvcInfo {
        &self.info
    }

    /// The first frame descriptor of `pixel_format` with exactly this resolution.
    pub fn find_frame(&self, pixel_format: PixelFormat, width: u16, height: u16) -> Option<FrameInfo> {
        self.info
            .frames()
            .find(|f| f.pixel_format == pixel_format && f.width == width && f.height == height)
            .copied()
    }

    async fn set_interface(&mut self, alt: u8) -> Result<(), UvcError> {
        let setup = SetupPacket::set_interface(self.info.vs_interface as u16, alt as u16);
        self.ctrl.control_out(&setup.to_bytes(), &[]).await?;
        Ok(())
    }

    async fn vs_set(&mut self, selector: u8, data: &[u8]) -> Result<(), UvcError> {
        let setup = SetupPacket::class_interface_out(
            SET_CUR,
            (selector as u16) << 8,
            self.info.vs_interface as u16,
            data.len() as u16,
        );
        self.ctrl.control_out(&setup.to_bytes(), data).await?;
        Ok(())
    }

    async fn vs_get(&mut self, selector: u8, data: &mut [u8]) -> Result<usize, UvcError> {
        let setup = SetupPacket::class_interface_in(
            GET_CUR,
            (selector as u16) << 8,
            self.info.vs_interface as u16,
            data.len() as u16,
        );
        Ok(self.ctrl.control_in(&setup.to_bytes(), data).await?)
    }

    /// Send a raw class request to a unit or terminal of the VideoControl interface
    /// (brightness, exposure, focus, ...). The request is [`SET_CUR`]. `entity_id` is
    /// [`UvcInfo::camera_terminal`] for `CT_*` selectors and [`UvcInfo::processing_unit`] for `PU_*`.
    pub async fn vc_control_out(&mut self, entity_id: u8, selector: u8, data: &[u8]) -> Result<(), UvcError> {
        let index = ((entity_id as u16) << 8) | self.info.vc_interface as u16;
        let setup = SetupPacket::class_interface_out(SET_CUR, (selector as u16) << 8, index, data.len() as u16);
        self.ctrl.control_out(&setup.to_bytes(), data).await?;
        Ok(())
    }

    /// Read a VideoControl unit or terminal control. `request` is [`GET_CUR`],
    /// [`GET_MIN`](super::GET_MIN), [`GET_MAX`](super::GET_MAX), [`GET_RES`](super::GET_RES),
    /// [`GET_INFO`](super::GET_INFO) or [`GET_DEF`](super::GET_DEF). For `entity_id`, see
    /// [`vc_control_out`](Self::vc_control_out).
    pub async fn vc_control_in(
        &mut self,
        request: u8,
        entity_id: u8,
        selector: u8,
        data: &mut [u8],
    ) -> Result<usize, UvcError> {
        let index = ((entity_id as u16) << 8) | self.info.vc_interface as u16;
        let setup = SetupPacket::class_interface_in(request, (selector as u16) << 8, index, data.len() as u16);
        Ok(self.ctrl.control_in(&setup.to_bytes(), data).await?)
    }

    /// Negotiate `frame` and start streaming. `interval` is in 100 ns units (see
    /// [`interval_for_fps`](super::interval_for_fps)); `None` uses the frame's default.
    ///
    /// For an isochronous camera, the host driver keeps receiving into `ring` while the caller
    /// is busy (see [`UsbPipe::into_reader`]), one payload per service interval, so
    /// it should hold several: what it can't hold is lost, and the frame it belongs to is
    /// flagged `error`. A payload is at most 1024 bytes, or 3072 on high-bandwidth alt
    /// settings; the synopsys OTG driver needs 4 bytes more per payload, and room for at
    /// least 3. At high speed, 48 KB covers about 2 ms even with 3072-byte payloads. In
    /// descriptor DMA mode, the synopsys OTG driver also takes 5 KB for its descriptor list
    /// and a discard slot, and keeps up to 8 payloads in flight: 96 KB leaves 2 ms.
    ///
    /// A bulk camera's packets are received into `ring` too, typically one per
    /// [`UvcStream`] call (see [`UsbPipeRequestReader`](embassy_usb_driver::host::UsbPipeRequestReader)):
    /// `ring` needs room for two packets of the endpoint (512 bytes each at high speed), or
    /// a whole frame for [`UvcStream::read_frame_held`].
    pub async fn start<'r>(
        &mut self,
        frame: &FrameInfo,
        interval: Option<u32>,
        ring: &'r mut [u8],
    ) -> Result<UvcStream<'d, 'r, A>, UvcError>
    where
        'd: 'r,
        A: 'r,
    {
        let len = self.info.probe_len();
        // Alt 0: no isochronous bandwidth while negotiating.
        self.stop().await?;

        let probe = StreamControl {
            hint: 1, // keep dwFrameInterval
            format_index: frame.format_index,
            frame_index: frame.frame_index,
            frame_interval: interval.unwrap_or(frame.default_interval),
            ..Default::default()
        };

        self.vs_set(VS_PROBE_CONTROL, &probe.to_bytes()[..len]).await?;
        let mut buf = [0; STREAM_CONTROL_LEN];
        let n = self.vs_get(VS_PROBE_CONTROL, &mut buf[..len]).await?;
        let mut got = StreamControl::parse(&buf[..n]).ok_or(UvcError::Negotiation)?;
        // The camera may answer with another frame than asked for, of another size.
        if (got.format_index, got.frame_index) != (frame.format_index, frame.frame_index) {
            return Err(UvcError::Negotiation);
        }
        got.max_video_frame_size = max_video_frame_size(frame, got.max_video_frame_size);
        self.vs_set(VS_COMMIT_CONTROL, &got.to_bytes()[..len]).await?;
        debug!(
            "uvc: committed format {} frame {} interval {} max frame {} max payload {}",
            got.format_index,
            got.frame_index,
            got.frame_interval,
            got.max_video_frame_size,
            got.max_payload_transfer_size
        );

        let payload = got.max_payload_transfer_size;
        let speed = self.enum_info.speed();
        let split = self.enum_info.split();
        let addr = self.enum_info.device_address;

        // Bulk camera: the data endpoint is on alt 0.
        if let Some(bulk) = self
            .info
            .alt_settings()
            .find(|a| a.alt == 0 && a.endpoint.ep_type() == EndpointType::Bulk)
            .copied()
        {
            let ep_info = bulk.endpoint.endpoint_info(speed);
            let pipe = self
                .alloc
                .alloc_pipe::<pipe::Bulk, pipe::In>(addr, &ep_info, split)
                .map_err(|_| UvcError::NoPipe)?;
            let max_packet = bulk.endpoint.packet_size() as usize;
            let stream = pipe.into_reader(ring).map_err(UvcError::Host)?;
            let payloads = BulkPayloads {
                max_packet,
                max_payload: (payload as usize).max(max_packet),
                cur: None,
            };
            return Ok(UvcStream::new(DataPipe::Bulk(stream), Some(payloads), got));
        }

        // Isochronous: the smallest alt that carries the payload, else the largest there is.
        // High-bandwidth alts (several transactions per microframe) only if the host driver
        // supports them: else the best of the others.
        let pick = |high_bandwidth: bool| {
            let usable = || {
                self.info.alt_settings().filter(move |a| {
                    a.endpoint.ep_type() == EndpointType::Isochronous
                        && (high_bandwidth || a.endpoint.additional_transactions() == 0)
                })
            };
            usable()
                .filter(|a| a.bandwidth() >= payload)
                .min_by_key(|a| a.bandwidth())
                .or_else(|| usable().max_by_key(|a| a.bandwidth()))
                .copied()
        };
        let mut alt = pick(true).ok_or(UvcError::NoAltSetting)?;
        let pipe =
            match self
                .alloc
                .alloc_pipe::<pipe::Isochronous, pipe::In>(addr, &alt.endpoint.endpoint_info(speed), split)
            {
                Ok(p) => p,
                Err(e) if alt.endpoint.additional_transactions() != 0 => {
                    debug!("uvc: high-bandwidth alt {} not supported by the host: {:?}", alt.alt, e);
                    alt = pick(false).ok_or(UvcError::NoAltSetting)?;
                    self.alloc
                        .alloc_pipe::<pipe::Isochronous, pipe::In>(addr, &alt.endpoint.endpoint_info(speed), split)
                        .map_err(|_| UvcError::NoPipe)?
                }
                Err(_) => return Err(UvcError::NoPipe),
            };
        if alt.bandwidth() < payload {
            warn!(
                "uvc: camera wants {} B per interval, best usable alt {} carries {} B; try a lower resolution or frame rate",
                payload,
                alt.alt,
                alt.bandwidth()
            );
        }

        self.set_interface(alt.alt).await?;
        let stream = pipe.into_reader(ring).map_err(UvcError::Host)?;
        // A payload is everything received in one service interval, all transactions included.
        Ok(UvcStream::new(DataPipe::Iso(stream), None, got))
    }

    /// Stop isochronous streaming (selects alt setting 0). Drop the stream first.
    pub async fn stop(&mut self) -> Result<(), UvcError> {
        match self.set_interface(0).await {
            // A device may refuse it on an interface without other alt settings (USB 2.0
            // §9.4.10), like that of a bulk camera.
            Err(UvcError::Transfer(PipeError::Stall)) if self.info.alt_settings().all(|a| a.alt == 0) => Ok(()),
            r => r,
        }
    }
}

enum DataPipe<'d, 'r, A: UsbHostAllocator<'d> + 'r>
where
    'd: 'r,
{
    Iso(<A::Pipe<pipe::Isochronous, pipe::In> as UsbPipe<pipe::Isochronous, pipe::In>>::Reader<'r>),
    Bulk(<A::Pipe<pipe::Bulk, pipe::In> as UsbPipe<pipe::Bulk, pipe::In>>::Reader<'r>),
}

/// One received frame. Its bytes are `buf[..len]` of the buffer passed to `read_frame`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Frame {
    /// Length in bytes.
    pub len: usize,
    /// Presentation time stamp from the payload header: when the camera captured the frame, in
    /// ticks of its clock (`dwClockFrequency`).
    pub pts: Option<u32>,
    /// Source clock reference from the first payload header of the frame that has one. With
    /// [`pts`](Self::pts), it relates the camera clock to the USB (micro)frame number, to
    /// recover when the frame was captured in host time.
    pub scr: Option<Scr>,
    /// The camera flagged an error, packets were lost, or the frame overflowed the buffer.
    /// The data may be incomplete.
    pub error: bool,
    /// Ended by an end-of-frame bit (`true`) or by the next frame starting (`false`).
    pub eof: bool,
}

/// Source clock reference (`SCR`) of a payload header (UVC 1.5 §2.4.3.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Scr {
    /// Source time clock: the camera clock, in the units of the PTS, when the camera started
    /// sending the payload.
    pub stc: u32,
    /// The USB frame number (SOF token counter, 11 bits) at the time `stc` was sampled.
    pub sof: u16,
}

/// Parsed UVC payload header (UVC 1.5 §2.4.3.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Header {
    len: usize,
    fid: bool,
    eof: bool,
    err: bool,
    pts: Option<u32>,
    scr: Option<Scr>,
}

fn parse_header(p: &[u8]) -> Option<Header> {
    if p.len() < PAYLOAD_HEADER_LEN_MIN {
        return None;
    }
    let (hl, bits) = (p[0] as usize, p[1]);
    // It may be longer than the fields below: later versions can add some.
    if hl < PAYLOAD_HEADER_LEN_MIN || hl > p.len() {
        return None;
    }
    // The PTS, then the SCR, follow the two fixed bytes, each only if its flag is set.
    let mut at = PAYLOAD_HEADER_LEN_MIN;
    let mut field = |flag: u8, len: usize| {
        let present = bits & flag != 0 && at + len <= hl;
        let start = at;
        if present {
            at += len;
        }
        present.then_some(start)
    };
    let pts = field(HEADER_PTS, 4).map(|i| u32_at(p, i));
    let scr = field(HEADER_SCR, 6).map(|i| Scr {
        stc: u32_at(p, i),
        sof: u16_at(p, i + 4) & 0x7ff,
    });
    Some(Header {
        len: hl,
        fid: bits & HEADER_FID != 0,
        eof: bits & HEADER_EOF != 0,
        err: bits & HEADER_ERR != 0,
        pts,
        scr,
    })
}

/// How the packets of a bulk stream make up payloads: a payload goes on over packets of
/// `max_packet` bytes until a shorter one, or `max_payload` bytes. Only its first packet starts
/// with a header.
struct BulkPayloads {
    max_packet: usize,
    max_payload: usize,
    /// The payload going on: the header of its first packet (`None` if the payload is dropped),
    /// and its bytes so far.
    cur: Option<(Option<Header>, usize)>,
}

/// Builds frames from the packets of a stream.
struct Assembler {
    /// FID of the frame being built, `None` before its first payload.
    fid: Option<bool>,
    /// FID of the last frame handed out; its stray payloads are dropped.
    done_fid: Option<bool>,
    pos: usize,
    error: bool,
    pts: Option<u32>,
    scr: Option<Scr>,
    /// `None` on an isochronous stream: each packet is a payload.
    bulk: Option<BulkPayloads>,
}

impl Assembler {
    const fn new(bulk: Option<BulkPayloads>) -> Self {
        Self {
            fid: None,
            done_fid: None,
            pos: 0,
            error: false,
            pts: None,
            scr: None,
            bulk,
        }
    }

    fn finish(&mut self, eof: bool) -> Frame {
        let f = Frame {
            len: self.pos,
            pts: self.pts,
            scr: self.scr,
            error: self.error,
            eof,
        };
        self.done_fid = self.fid;
        self.fid = None;
        self.pos = 0;
        self.error = false;
        self.pts = None;
        self.scr = None;
        f
    }

    /// Start a frame with a payload of header `h` that is still in the ring.
    fn begin_held(&mut self, h: Header) {
        self.pos = 0;
        self.fid = Some(h.fid);
        self.pts = h.pts;
        self.scr = h.scr;
        self.error = h.err;
    }

    /// Note a transfer that was lost (CRC error, missed microframe).
    fn lost(&mut self) {
        // Between two frames, the start of the next one may be lost.
        self.error = true;
        // Where the payloads of a bulk stream start is lost too: drop packets up to the end of
        // a payload.
        if let Some(b) = &mut self.bulk {
            b.cur = Some((None, 0));
        }
    }

    /// Start a call that builds a frame. Returns true if the call before was dropped, or failed, in
    /// the middle of one: what it got is gone, and the rest is flagged `error`.
    fn resume(&mut self) -> bool {
        let unfinished = self.fid.is_some();
        if unfinished {
            self.overflow();
        }
        unfinished
    }

    /// Discard what has been built: the next payload would not fit in the buffer.
    fn overflow(&mut self) {
        self.pos = 0;
        self.error = true;
    }

    /// Decide what to do with packet `p`. The header [`Step`] returns says where the body
    /// starts in `p` (`len`), and whether the frame ends with it (`eof`).
    fn step(&mut self, p: &[u8]) -> Step {
        let Some(b) = &mut self.bulk else {
            return self.payload(p);
        };
        if let Some((h, got)) = b.cur.take() {
            // More of a payload: all body.
            let got = got + p.len();
            let end = p.len() < b.max_packet || got >= b.max_payload;
            if !end {
                b.cur = Some((h, got));
            }
            return match h {
                Some(h) => Step::Append(Header {
                    len: 0,
                    eof: h.eof && end,
                    ..h
                }),
                None => Step::Skip,
            };
        }
        let end = p.len() < b.max_packet || p.len() >= b.max_payload;
        let step = self.payload(p);
        if end {
            // Even garbage: the next packet starts a payload.
            if let Some(b) = &mut self.bulk {
                b.cur = None;
            }
            return step;
        }
        // The frame can end only with the last packet of the payload.
        let (step, h) = match step {
            Step::Skip => (Step::Skip, None),
            Step::Next(h) => (Step::Next(Header { eof: false, ..h }), Some(h)),
            Step::Append(h) => (Step::Append(Header { eof: false, ..h }), Some(h)),
        };
        if let Some(b) = &mut self.bulk {
            b.cur = Some((h, p.len()));
        }
        step
    }

    /// Decide what to do with the packet `p` that starts a payload, from its header.
    fn payload(&mut self, p: &[u8]) -> Step {
        let Some(h) = parse_header(p) else {
            // Zero-length isochronous packets are normal; anything else is garbage.
            if !p.is_empty() {
                self.lost();
            }
            return Step::Skip;
        };
        if self.fid.is_none() {
            if Some(h.fid) == self.done_fid {
                // Trailing payload of the frame already returned.
                return Step::Skip;
            }
            self.fid = Some(h.fid);
            self.pts = h.pts;
            self.scr = h.scr;
        } else if self.fid != Some(h.fid) {
            return Step::Next(h);
        }
        self.error |= h.err;
        self.scr = self.scr.or(h.scr);
        Step::Append(h)
    }

    /// `len` bytes of the body of a payload with header `h` were appended to the frame.
    fn appended(&mut self, h: Header, len: usize) -> Option<Frame> {
        self.pos += len;
        h.eof.then(|| self.finish(true))
    }

    /// Append `body`, of a payload with header `h`, to a frame of at most `max_len` bytes, giving
    /// it to `put`.
    async fn append_with(
        &mut self,
        h: Header,
        body: &[u8],
        max_len: usize,
        put: &mut impl AsyncFnMut(usize, &[u8]),
    ) -> Option<Frame> {
        if max_len - self.pos < body.len() {
            self.overflow();
        }
        let n = body.len().min(max_len);
        if n > 0 {
            put(self.pos, &body[..n]).await;
        }
        self.appended(h, n)
    }
}

/// What [`Assembler::step`] decided to do with a payload.
enum Step {
    /// Nothing to keep: a zero-length packet, garbage, or a payload of the frame already
    /// returned.
    Skip,
    /// The payload starts the next frame: end this one, and start the next with it.
    Next(Header),
    /// Append the body to the frame, then [`Assembler::appended`].
    Append(Header),
}

/// An active video stream. Drop it, then call [`UvcHost::stop`], to stop.
pub struct UvcStream<'d, 'r, A: UsbHostAllocator<'d> + 'r>
where
    'd: 'r,
{
    pipe: DataPipe<'d, 'r, A>,
    commit: StreamControl,
    asm: Assembler,
    held: HeldState,
}

impl<'d, 'r, A: UsbHostAllocator<'d> + 'r> UvcStream<'d, 'r, A>
where
    'd: 'r,
{
    fn new(pipe: DataPipe<'d, 'r, A>, bulk: Option<BulkPayloads>, commit: StreamControl) -> Self {
        Self {
            pipe,
            commit,
            asm: Assembler::new(bulk),
            held: HeldState::new(),
        }
    }

    /// The negotiated probe/commit block.
    pub fn commit(&self) -> &StreamControl {
        &self.commit
    }

    /// Smallest buffer `read_frame` accepts.
    pub fn buffer_size(&self) -> usize {
        self.commit.max_video_frame_size as usize
    }

    /// Receive the next frame into `buf`. Returns frames flagged `error` instead of
    /// dropping them; returns `Err` only when the device is gone or the pipe fails hard.
    ///
    /// If a call is dropped before it returns, the next one returns the rest of its frame,
    /// flagged `error`. The other `read_frame_` methods do the same.
    pub async fn read_frame(&mut self, buf: &mut [u8]) -> Result<Frame, UvcError> {
        let needed = self.buffer_size();
        if buf.len() < needed {
            return Err(UvcError::BufferTooSmall { needed });
        }
        let max = buf.len();
        self.read_frame_with(max, async |at, data| buf[at..at + data.len()].copy_from_slice(data))
            .await
    }

    /// Receive the next frame without copying it: its payload bodies
    /// stay in the stream's ring, and `pieces` gets where they are. A DMA can then gather
    /// them, for example only if the frame is good.
    ///
    /// The pieces stay valid until the next call, which frees their slots, so the ring has to
    /// hold a whole frame (one packet per service interval), and what comes in until the next
    /// call. If the held packets fill it, they are freed, and the frame is returned flagged
    /// `error`, without them. If `pieces` is too short, the frame starts over the same way.
    ///
    /// On a bulk stream, each packet of a payload is a piece of its own.
    pub async fn read_frame_held<'s>(&'s mut self, pieces: &'s mut [HeldPiece]) -> Result<HeldFrame<'s>, UvcError> {
        let Self { pipe, asm, held, .. } = self;
        let (frame, n) = match pipe {
            DataPipe::Iso(s) => read_held(s, asm, held, pieces).await?,
            DataPipe::Bulk(s) => read_held(s, asm, held, pieces).await?,
        };
        Ok(HeldFrame {
            frame,
            pieces: &pieces[..n],
        })
    }

    /// Receive the next frame without a frame buffer: `put(offset,
    /// data)` gets each piece of it, to store at `offset` of a frame of at most `max_len` bytes.
    /// `data` points into the stream's ring, so `put` must be done with it when it returns: it
    /// may hand it to a DMA, or to a decoder, and wait for it to finish.
    ///
    /// The pieces come in order, each at the offset after the previous one; after an overflow,
    /// the frame starts over at offset 0 and is flagged `error`. Returns the frame like
    /// [`Self::read_frame`]; `len` is the number of bytes `put` got since the last offset 0.
    pub async fn read_frame_with(
        &mut self,
        max_len: usize,
        mut put: impl AsyncFnMut(usize, &[u8]),
    ) -> Result<Frame, UvcError> {
        let Self { pipe, asm, held, .. } = self;
        match pipe {
            DataPipe::Iso(s) => read_with(s, asm, held, max_len, &mut put).await,
            DataPipe::Bulk(s) => read_with(s, asm, held, max_len, &mut put).await,
        }
    }
}

/// Whether the stream goes on after error `e`, with a transfer lost.
fn is_loss(e: PipeError) -> bool {
    !matches!(e, PipeError::Disconnected | PipeError::Stall | PipeError::Unsupported)
}

/// Where a payload body of a [`HeldFrame`] is, in the stream's ring.
#[derive(Debug, Clone, Copy)]
pub struct HeldPiece {
    ptr: *const u8,
    len: usize,
}

impl HeldPiece {
    /// To fill the array passed to [`UvcStream::read_frame_held`] with.
    pub const EMPTY: Self = Self {
        ptr: core::ptr::null(),
        len: 0,
    };

    fn new(body: &[u8]) -> Self {
        Self {
            ptr: body.as_ptr(),
            len: body.len(),
        }
    }
}

/// A frame whose payload bodies are still in the stream's ring, from
/// [`UvcStream::read_frame_held`].
pub struct HeldFrame<'s> {
    frame: Frame,
    pieces: &'s [HeldPiece],
}

impl<'s> HeldFrame<'s> {
    /// The frame: `len` is the total length of the pieces.
    pub fn frame(&self) -> &Frame {
        &self.frame
    }

    /// The payload bodies, in order, none empty. They are valid until the next
    /// [`UvcStream::read_frame_held`] call, which the borrow of the stream ensures.
    pub fn pieces(&self) -> impl Iterator<Item = &'s [u8]> + '_ {
        // SAFETY: the stream holds the slots of the pieces until the next call.
        self.pieces
            .iter()
            .map(|p| unsafe { core::slice::from_raw_parts(p.ptr, p.len) })
    }
}

/// [`UvcStream::read_frame_with`] on stream `s`. Each payload is freed once `put` got it, but
/// the one that ends a frame by starting the next: it stays in the ring until the next call.
async fn read_with<S: UsbPipeReader>(
    s: &mut S,
    asm: &mut Assembler,
    st: &mut HeldState,
    max_len: usize,
    put: &mut impl AsyncFnMut(usize, &[u8]),
) -> Result<Frame, UvcError> {
    if asm.resume() {
        s.clear(false);
    }
    if let Some(keep_last) = st.clear.take() {
        s.clear(keep_last);
    }
    if let Some((h, piece)) = st.carry.take() {
        asm.begin_held(h);
        // SAFETY: the stream holds the slot of the payload until the `clear` below.
        let body = unsafe { core::slice::from_raw_parts(piece.ptr, piece.len) };
        let f = asm.append_with(h, body, max_len, put).await;
        s.clear(false);
        if let Some(f) = f {
            return Ok(f);
        }
    }
    loop {
        match s.next().await {
            Ok(p) => match asm.step(p) {
                Step::Skip => s.clear(false),
                Step::Next(h) => {
                    st.carry = Some((h, HeldPiece::new(&p[h.len..])));
                    return Ok(asm.finish(false));
                }
                Step::Append(h) => {
                    let f = asm.append_with(h, &p[h.len..], max_len, put).await;
                    s.clear(false);
                    if let Some(f) = f {
                        return Ok(f);
                    }
                }
            },
            // With no packet held, the ring is too small.
            Err(e) if e == PipeError::BufferOverflow || !is_loss(e) => return Err(UvcError::Transfer(e)),
            Err(e) => {
                trace!("uvc: lost transfer: {:?}", e);
                asm.lost();
            }
        }
    }
}

/// State of [`UvcStream::read_frame_held`] and [`UvcStream::read_frame_with`] between calls.
struct HeldState {
    /// Free the packets of the frame returned last: all, or all but the last one (it starts
    /// the next frame).
    clear: Option<bool>,
    /// The payload that ended the frame returned last by starting the next one.
    carry: Option<(Header, HeldPiece)>,
}

impl HeldState {
    const fn new() -> Self {
        Self {
            clear: None,
            carry: None,
        }
    }
}

/// [`UvcStream::read_frame_held`] on stream `s`: returns the frame and the number of pieces.
async fn read_held<S: UsbPipeReader>(
    s: &mut S,
    asm: &mut Assembler,
    st: &mut HeldState,
    pieces: &mut [HeldPiece],
) -> Result<(Frame, usize), UvcError> {
    if pieces.is_empty() {
        return Err(UvcError::BufferTooSmall { needed: 1 });
    }
    if asm.resume() {
        s.clear(false);
    }
    if let Some(keep_last) = st.clear.take() {
        s.clear(keep_last);
    }
    let mut n = 0;
    let mut push = |asm: &mut Assembler, n: &mut usize, h: Header, piece: HeldPiece| {
        // Header-only payloads add nothing.
        if piece.len > 0 {
            if *n == pieces.len() {
                asm.overflow();
                *n = 0;
            }
            pieces[*n] = piece;
            *n += 1;
        }
        asm.appended(h, piece.len)
    };
    if let Some((h, piece)) = st.carry.take() {
        asm.begin_held(h);
        if let Some(f) = push(asm, &mut n, h, piece) {
            st.clear = Some(false);
            return Ok((f, n));
        }
    }
    let mut full = false;
    loop {
        let next = s.next().await;
        full &= next.is_err();
        match next {
            Ok(p) => match asm.step(p) {
                // Before the frame's first piece, no packet is needed: a camera that sends none for a
                // while, just empty packets, would fill the ring with these.
                Step::Skip if n == 0 => s.clear(false),
                Step::Skip => {}
                Step::Next(h) => {
                    st.carry = Some((h, HeldPiece::new(&p[h.len..])));
                    st.clear = Some(true);
                    return Ok((asm.finish(false), n));
                }
                Step::Append(h) => {
                    if let Some(f) = push(asm, &mut n, h, HeldPiece::new(&p[h.len..])) {
                        st.clear = Some(false);
                        return Ok((f, n));
                    }
                    if n == 0 {
                        s.clear(false);
                    }
                }
            },
            Err(e) if !is_loss(e) => return Err(UvcError::Transfer(e)),
            Err(PipeError::BufferOverflow) => {
                if core::mem::replace(&mut full, true) {
                    // Even with none held: the ring is too small.
                    return Err(UvcError::Transfer(PipeError::BufferOverflow));
                }
                // The held packets fill the ring: drop the frame's to make room.
                trace!("uvc: ring full of held packets");
                s.clear(false);
                if asm.fid.is_some() {
                    asm.overflow();
                }
                n = 0;
            }
            Err(e) => {
                trace!("uvc: lost transfer: {:?}", e);
                asm.lost();
            }
        }
    }
}

/// `dwMaxVideoFrameSize` to commit for `frame`, given the value the device returned from
/// `VS_PROBE_CONTROL`.
///
/// An uncompressed frame has a fixed size: `width * height * bBitsPerPixel / 8`, with
/// `bBitsPerPixel` from the format descriptor (UVC 1.5 Uncompressed Payload §3.1.1,
/// Table 3-1), so use that. Some cameras
/// report the largest frame of any format instead (one reports 1843200 B for every frame,
/// down to YUY2 320x240), which would make the frame buffer needlessly large. Linux does the
/// same in `uvc_fixup_video_ctrl()`. For compressed formats the device's value is kept; if the
/// device left it at zero, assume 2 bytes per pixel.
///
/// A size past `u32::MAX` saturates.
fn max_video_frame_size(frame: &FrameInfo, reported: u32) -> u32 {
    let pixels = frame.width as u64 * frame.height as u64;
    let size = if frame.pixel_format == PixelFormat::Mjpeg || frame.pixel_format.is_frame_based() {
        if reported == 0 { pixels * 2 } else { reported as u64 }
    } else {
        pixels * frame.pixel_format.bits_per_pixel() as u64 / 8
    };
    u32::try_from(size).unwrap_or(u32::MAX)
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::super::fourcc_guid;
    use super::*;

    /// Config descriptor of a typical isochronous MJPEG + YUY2 webcam (trimmed).
    fn webcam_config() -> std::vec::Vec<u8> {
        let mut v = std::vec![9, 2, 0, 0, 2, 1, 0, 0x80, 0xFA];
        // IAD
        v.extend_from_slice(&[8, 0x0B, 0, 2, 0x0E, 0x03, 0, 0]);
        // VC interface 0
        v.extend_from_slice(&[9, 4, 0, 0, 1, 0x0E, 0x01, 0, 0]);
        v.extend_from_slice(&[13, 0x24, 0x01, 0x00, 0x01, 0x4D, 0, 0x80, 0x8D, 0x5B, 0x00, 1, 1]);
        // Composite video input terminal 1 (not a camera), camera terminal 2, processing unit 3,
        // USB streaming output terminal 4
        v.extend_from_slice(&[8, 0x24, 0x02, 1, 0x01, 0x04, 0, 0]);
        v.extend_from_slice(&[18, 0x24, 0x02, 2, 0x01, 0x02, 0, 0, 0, 0, 0, 0, 0, 0, 3, 0, 0, 0]);
        v.extend_from_slice(&[11, 0x24, 0x05, 3, 2, 0, 0, 2, 0, 0, 0]);
        v.extend_from_slice(&[9, 0x24, 0x03, 4, 0x01, 0x01, 0, 3, 0]);
        // VC interrupt endpoint (must be ignored)
        v.extend_from_slice(&[7, 5, 0x83, 0x03, 16, 0, 6]);
        // VS interface 1 alt 0, no endpoints
        v.extend_from_slice(&[9, 4, 1, 0, 0, 0x0E, 0x02, 0, 0]);
        // MJPEG format 1 with two frames
        v.extend_from_slice(&[11, 0x24, 0x06, 1, 2, 1, 1, 0, 0, 0, 0]);
        let fr = |idx: u8, w: u16, h: u16, intervals: &[u32]| {
            let mut d = std::vec![0, 0x24, 0x07, idx, 0];
            d.extend_from_slice(&w.to_le_bytes());
            d.extend_from_slice(&h.to_le_bytes());
            d.extend_from_slice(&[0; 12]);
            d.extend_from_slice(&intervals[0].to_le_bytes());
            d.push(intervals.len() as u8);
            for i in intervals {
                d.extend_from_slice(&i.to_le_bytes());
            }
            d[0] = d.len() as u8;
            d
        };
        v.extend(fr(1, 640, 480, &[333333, 666666]));
        v.extend(fr(2, 1280, 720, &[666666, 333333]));
        // Uncompressed YUY2 format 2 with one frame
        let mut f = std::vec![27, 0x24, 0x04, 2, 1];
        f.extend_from_slice(&fourcc_guid(*b"YUY2"));
        f.extend_from_slice(&[16, 1, 0, 0, 0, 0]);
        v.extend(f);
        let mut d = std::vec![0, 0x24, 0x05, 1, 0];
        d.extend_from_slice(&320u16.to_le_bytes());
        d.extend_from_slice(&240u16.to_le_bytes());
        d.extend_from_slice(&[0; 12]);
        d.extend_from_slice(&333333u32.to_le_bytes());
        d.push(1);
        d.extend_from_slice(&333333u32.to_le_bytes());
        d[0] = d.len() as u8;
        v.extend(d);
        // Alt 1: 128 B, alt 2: 1024 B, alt 3: 3x1024 B (high bandwidth)
        for (alt, mps) in [(1u8, 128u16), (2, 1024), (3, 0x1400)] {
            v.extend_from_slice(&[9, 4, 1, alt, 1, 0x0E, 0x02, 0, 0]);
            let m = mps.to_le_bytes();
            v.extend_from_slice(&[7, 5, 0x81, 0x05, m[0], m[1], 1]);
        }
        let total = (v.len() as u16).to_le_bytes();
        v[2] = total[0];
        v[3] = total[1];
        v
    }

    #[test]
    fn max_video_frame_size_of_uncompressed_frames_is_exact() {
        let frame = |pixel_format| FrameInfo {
            pixel_format,
            format_index: 1,
            frame_index: 1,
            width: 320,
            height: 240,
            default_interval: 333333,
            min_interval: 333333,
        };
        // A camera that reports the largest frame of any format for every frame.
        let reported = 1_843_200;
        assert_eq!(max_video_frame_size(&frame(PixelFormat::Yuy2), reported), 153_600);
        assert_eq!(max_video_frame_size(&frame(PixelFormat::Nv12), reported), 115_200);
        assert_eq!(max_video_frame_size(&frame(PixelFormat::Yuy2), 0), 153_600);
        // Compressed formats keep the device's value, or 2 bytes per pixel if it is zero.
        assert_eq!(max_video_frame_size(&frame(PixelFormat::Mjpeg), reported), reported);
        assert_eq!(max_video_frame_size(&frame(PixelFormat::H264), reported), reported);
        assert_eq!(max_video_frame_size(&frame(PixelFormat::Mjpeg), 0), 153_600);
    }

    #[test]
    fn maps_guids_to_pixel_formats() {
        for f in [PixelFormat::Yuy2, PixelFormat::Nv12, PixelFormat::I420] {
            assert_eq!(PixelFormat::from_uncompressed(f.guid().unwrap(), f.bits_per_pixel()), f);
        }
        let guid = fourcc_guid(*b"UYVY");
        assert_eq!(
            PixelFormat::from_uncompressed(guid, 16),
            PixelFormat::Uncompressed {
                guid,
                bits_per_pixel: 16
            }
        );

        let h264 = fourcc_guid(*b"H264");
        assert_eq!(PixelFormat::from_frame_based(h264, 0, true), PixelFormat::H264);
        let guid = fourcc_guid(*b"H265");
        assert_eq!(
            PixelFormat::from_frame_based(guid, 12, true),
            PixelFormat::FrameBased {
                guid,
                bits_per_pixel: 12,
                variable_size: true
            }
        );
    }

    #[test]
    fn parses_payload_header_timestamps() {
        let scr = Some(Scr {
            stc: 0x4433_2211,
            sof: 0x0655,
        });
        // PTS and SCR; the reserved bits above the 11-bit SOF counter are dropped.
        let h = parse_header(&[12, 0x8D, 0xDD, 0xCC, 0xBB, 0xAA, 0x11, 0x22, 0x33, 0x44, 0x55, 0xFE, 9]).unwrap();
        assert_eq!((h.len, h.fid, h.pts, h.scr), (12, true, Some(0xAABB_CCDD), scr));
        // SCR without PTS follows the two fixed bytes.
        let h = parse_header(&[8, 0x88, 0x11, 0x22, 0x33, 0x44, 0x55, 0x06]).unwrap();
        assert_eq!((h.pts, h.scr), (None, scr));
        // PTS only, and a header too short for the SCR its flag announces.
        let h = parse_header(&[6, 0x8C, 0xDD, 0xCC, 0xBB, 0xAA, 9]).unwrap();
        assert_eq!((h.len, h.pts, h.scr), (6, Some(0xAABB_CCDD), None));
        let h = parse_header(&[2, 0x80]).unwrap();
        assert_eq!((h.pts, h.scr), (None, None));
    }

    #[test]
    fn parses_webcam() {
        let info = find_uvc(&webcam_config()).unwrap();
        assert_eq!((info.vc_interface, info.vs_interface, info.bcd_uvc), (0, 1, 0x0100));
        assert_eq!(info.clock_frequency, 6_000_000);
        assert_eq!((info.camera_terminal, info.processing_unit), (Some(2), Some(3)));
        assert_eq!(info.probe_len(), 26);
        let frames: std::vec::Vec<_> = info.frames().copied().collect();
        assert_eq!(frames.len(), 3);
        assert_eq!(
            (frames[0].pixel_format, frames[0].width, frames[0].height),
            (PixelFormat::Mjpeg, 640, 480)
        );
        assert_eq!(frames[1].min_interval, 333333);
        assert_eq!((frames[2].pixel_format, frames[2].format_index), (PixelFormat::Yuy2, 2));
        let alts: std::vec::Vec<_> = info.alt_settings().map(|a| (a.alt, a.bandwidth())).collect();
        assert_eq!(alts, [(1, 128), (2, 1024), (3, 3072)]);
    }

    #[test]
    fn parses_frame_based_frame() {
        let mut v = std::vec![9, 2, 0, 0, 2, 1, 0, 0x80, 0xFA];
        v.extend_from_slice(&[9, 4, 0, 0, 0, 0x0E, 0x01, 0, 0]);
        v.extend_from_slice(&[9, 4, 1, 0, 0, 0x0E, 0x02, 0, 0]);
        // H.264 format 1, variable size, with one frame
        v.extend_from_slice(&[28, 0x24, 0x10, 1, 1]);
        v.extend_from_slice(&fourcc_guid(*b"H264"));
        v.extend_from_slice(&[16, 1, 0, 0, 0, 0, 1]);
        v.extend_from_slice(&[34, 0x24, 0x11, 1, 0]);
        v.extend_from_slice(&640u16.to_le_bytes());
        v.extend_from_slice(&480u16.to_le_bytes());
        v.extend_from_slice(&[0; 8]); // bit rates
        v.extend_from_slice(&666666u32.to_le_bytes());
        v.push(2);
        v.extend_from_slice(&[0; 4]); // dwBytesPerLine
        v.extend_from_slice(&666666u32.to_le_bytes());
        v.extend_from_slice(&333333u32.to_le_bytes());
        v.extend_from_slice(&[9, 4, 1, 1, 1, 0x0E, 0x02, 0, 0]);
        v.extend_from_slice(&[7, 5, 0x81, 0x05, 0, 2, 1]);
        let total = (v.len() as u16).to_le_bytes();
        v[2..4].copy_from_slice(&total);

        let info = find_uvc(&v).unwrap();
        let frame = info.frames().next().unwrap();
        assert_eq!(
            (frame.pixel_format, frame.width, frame.height),
            (PixelFormat::H264, 640, 480)
        );
        assert_eq!((frame.default_interval, frame.min_interval), (666666, 333333));
    }

    /// A stream that holds packets, from a list; `None` is a lost packet. It frees held packets
    /// on `release`, and fails with `BufferOverflow` once more than `capacity` are held.
    struct HeldStream {
        packets: std::vec::Vec<Option<std::vec::Vec<u8>>>,
        next: usize,
        /// Index of the oldest held packet.
        oldest: usize,
        capacity: usize,
        clears: std::vec::Vec<bool>,
    }

    impl HeldStream {
        /// Payloads with a 2-byte header of `bits`.
        fn new(payloads: &[Option<(u8, &[u8])>], capacity: usize) -> Self {
            let packets = payloads
                .iter()
                .map(|p| {
                    p.map(|(bits, body)| {
                        let mut v = std::vec![2, 0x80 | bits];
                        v.extend_from_slice(body);
                        v
                    })
                })
                .collect();
            Self::raw(packets, capacity)
        }

        fn raw(packets: std::vec::Vec<Option<std::vec::Vec<u8>>>, capacity: usize) -> Self {
            Self {
                packets,
                next: 0,
                oldest: 0,
                capacity,
                clears: std::vec::Vec::new(),
            }
        }
    }

    impl UsbPipeReader for HeldStream {
        async fn next(&mut self) -> Result<&[u8], PipeError> {
            if self.next - self.oldest >= self.capacity {
                return Err(PipeError::BufferOverflow);
            }
            let i = self.next;
            self.next += 1;
            match &self.packets[i] {
                Some(p) => Ok(p),
                None => {
                    // A lost packet takes no slot.
                    if self.oldest == i {
                        self.oldest += 1;
                    }
                    Err(PipeError::BadResponse)
                }
            }
        }

        fn clear(&mut self, keep_last: bool) {
            self.clears.push(keep_last);
            self.oldest = if keep_last { self.next - 1 } else { self.next };
        }
    }

    fn read_held_frames(s: &mut HeldStream, frames: usize) -> std::vec::Vec<(Frame, std::vec::Vec<u8>)> {
        let (mut asm, mut st) = (Assembler::new(None), HeldState::new());
        let mut pieces = [HeldPiece::EMPTY; 4];
        embassy_futures::block_on(async {
            let mut out = std::vec::Vec::new();
            for _ in 0..frames {
                let (f, n) = read_held(s, &mut asm, &mut st, &mut pieces).await.unwrap();
                let data: std::vec::Vec<u8> = pieces[..n]
                    .iter()
                    .flat_map(|p| unsafe { core::slice::from_raw_parts(p.ptr, p.len) }.iter().copied())
                    .collect();
                assert_eq!(data.len(), f.len);
                out.push((f, data));
            }
            out
        })
    }

    #[test]
    fn holds_frames_in_the_ring() {
        let mut s = HeldStream::new(
            &[
                Some((0, b"ab")),
                Some((0, b"")),
                Some((0x02, b"c")),
                // Stray payload of the frame returned, then a frame ended by a FID toggle.
                Some((0, b"zz")),
                Some((1, b"one")),
                None,
                Some((0, b"two")),
                Some((0x02, b"!")),
            ],
            8,
        );
        let f = read_held_frames(&mut s, 3);
        assert_eq!((&f[0].1[..], f[0].0.eof, f[0].0.error), (&b"abc"[..], true, false));
        // The lost packet flags the frame.
        assert_eq!((&f[1].1[..], f[1].0.eof, f[1].0.error), (&b"one"[..], false, true));
        // The payload that toggled the FID starts the next frame, from the ring.
        assert_eq!((&f[2].1[..], f[2].0.eof, f[2].0.error), (&b"two!"[..], true, false));
        // Freed all after the first frame and the stray payload, all but the toggling payload after
        // the second frame.
        assert_eq!(s.clears, [false, false, true]);
    }

    #[test]
    fn drops_frames_that_fill_the_ring() {
        let mut s = HeldStream::new(
            &[
                Some((0, b"a")),
                Some((0, b"b")),
                Some((0, b"c")),
                Some((0, b"d")),
                Some((0x02, b"e")),
                Some((1 | 0x02, b"next")),
            ],
            3,
        );
        let f = read_held_frames(&mut s, 2);
        // The ring filled after three packets: they were freed, and the frame flagged.
        assert_eq!((&f[0].1[..], f[0].0.error), (&b"de"[..], true));
        assert_eq!((&f[1].1[..], f[1].0.error), (&b"next"[..], false));
    }

    #[test]
    fn assembles_payloads_with_put() {
        let mut s = HeldStream::new(
            &[
                // A zero-length body adds nothing.
                Some((0, b"abc")),
                Some((0, b"")),
                Some((0x02, b"de")),
                // A FID toggle ends the frame; the next one starts with the payload that
                // toggled it.
                Some((0x01, b"one")),
                Some((0x00, b"two")),
                Some((0x02, b"!")),
                // An overflow starts the frame over at offset 0, flagged.
                Some((0x01, b"0123456789")),
                Some((0x01 | 0x02, b"abcdefghij")),
            ],
            // The toggling payload is the only one held.
            1,
        );
        let f = read_with_frames(&mut s, &mut Assembler::new(None), 16, 4);
        assert_eq!((&f[0].1[..], f[0].0.eof, f[0].0.error), (&b"abcde"[..], true, false));
        assert_eq!((&f[1].1[..], f[1].0.eof, f[1].0.error), (&b"one"[..], false, false));
        assert_eq!((&f[2].1[..], f[2].0.eof, f[2].0.error), (&b"two!"[..], true, false));
        assert_eq!((&f[3].1[..], f[3].0.error), (&b"abcdefghij"[..], true));
        assert!(s.clears.iter().all(|&keep_last| !keep_last));
    }

    /// [`read_with`] on `s`, `frames` times, into a frame of `max` bytes.
    fn read_with_frames(
        s: &mut HeldStream,
        asm: &mut Assembler,
        max: usize,
        frames: usize,
    ) -> std::vec::Vec<(Frame, std::vec::Vec<u8>)> {
        let mut st = HeldState::new();
        let mut frame = std::vec![0u8; max];
        embassy_futures::block_on(async {
            let mut out = std::vec::Vec::new();
            for _ in 0..frames {
                let mut put = async |at: usize, d: &[u8]| frame[at..at + d.len()].copy_from_slice(d);
                let f = read_with(s, asm, &mut st, max, &mut put).await.unwrap();
                out.push((f, frame[..f.len].to_vec()));
            }
            out
        })
    }

    #[test]
    fn assembles_on_eof() {
        let mut s = HeldStream::raw(
            std::vec![
                Some(std::vec![2, 0x80, b'a', b'b', b'c']),
                Some(std::vec![2, 0x82, b'd', b'e']),
                // Trailing header-only and stray payloads with the old FID are dropped.
                Some(std::vec![2, 0x80]),
                Some(std::vec![2, 0x80, b'z', b'z']),
                // Zero-length packet: ignored.
                Some(std::vec![]),
                Some(std::vec![2, 0x83, b'n', b'e', b'x', b't']),
            ],
            1,
        );
        let f = read_with_frames(&mut s, &mut Assembler::new(None), 64, 2);
        assert_eq!((&f[0].1[..], f[0].0.eof, f[0].0.error), (&b"abcde"[..], true, false));
        assert_eq!((&f[1].1[..], f[1].0.eof, f[1].0.error), (&b"next"[..], true, false));
    }

    #[test]
    fn flags_errors() {
        let mut s = HeldStream::new(
            &[
                Some((0, b"ab")),
                None,
                Some((0x02, b"c")),
                Some((0x01 | 0x40 | 0x02, b"x")),
            ],
            1,
        );
        let f = read_with_frames(&mut s, &mut Assembler::new(None), 64, 2);
        assert_eq!((&f[0].1[..], f[0].0.error), (&b"abc"[..], true));
        assert_eq!((&f[1].1[..], f[1].0.error), (&b"x"[..], true));
    }

    #[test]
    fn assembles_bulk_payloads() {
        let p = |b: &[u8]| Some(b.to_vec());
        let mut s = HeldStream::raw(
            std::vec![
                // A payload ended by a short packet; only the first packet has a header.
                p(&[2, 0x80, b'a', b'b']),
                p(b"cdef"),
                p(b"gh"),
                // A payload of the most bytes: its EOF bit ends the frame after its last packet.
                p(&[2, 0x82, b'i', b'j']),
                p(b"klmn"),
                p(b"opqr"),
                // A payload ended by a zero-length packet, then one that toggles the FID.
                p(&[2, 0x81, b's', b't']),
                p(b"uvwx"),
                p(b""),
                p(&[2, 0x80, b'y']),
                p(&[2, 0x82, b'!']),
                // After a lost packet, packets are dropped up to the end of a payload.
                None,
                p(b"garb"),
                p(b"x"),
                p(&[2, 0x83, b'k']),
            ],
            1,
        );
        let mut asm = Assembler::new(Some(BulkPayloads {
            max_packet: 4,
            max_payload: 12,
            cur: None,
        }));
        let f = read_with_frames(&mut s, &mut asm, 64, 4);
        assert_eq!((&f[0].1[..], f[0].0.eof), (&b"abcdefghijklmnopqr"[..], true));
        assert_eq!((&f[1].1[..], f[1].0.eof), (&b"stuvwx"[..], false));
        assert_eq!((&f[2].1[..], f[2].0.eof), (&b"y!"[..], true));
        // What was lost may have been the start of the frame.
        assert_eq!((&f[3].1[..], f[3].0.eof), (&b"k"[..], true));
        assert_eq!(
            f.iter().map(|(f, _)| f.error).collect::<std::vec::Vec<_>>(),
            [false, false, false, true]
        );
    }

    #[test]
    fn goes_on_after_a_short_garbage_bulk_packet() {
        let p = |b: &[u8]| Some(b.to_vec());
        let mut s = HeldStream::raw(
            std::vec![p(&[0xff]), p(&[2, 0x80, b'a', b'b']), p(b"c"), p(&[2, 0x82])],
            1,
        );
        let mut asm = Assembler::new(Some(BulkPayloads {
            max_packet: 4,
            max_payload: 12,
            cur: None,
        }));
        let f = read_with_frames(&mut s, &mut asm, 64, 1);
        assert_eq!((&f[0].1[..], f[0].0.error), (&b"abc"[..], true));
    }

    #[test]
    fn a_dropped_call_leaves_a_frame_flagged() {
        let payloads = [Some((0, &b"ab"[..])), Some((0x02, b"c")), Some((0x03, b"x"))];
        let mut s = HeldStream::new(&payloads, 4);
        let (mut asm, mut st) = (Assembler::new(None), HeldState::new());
        let mut put = async |_: usize, _: &[u8]| core::future::pending().await;
        assert!(embassy_futures::poll_once(read_with(&mut s, &mut asm, &mut st, 64, &mut put)).is_pending());
        let f = read_with_frames(&mut s, &mut asm, 64, 2);
        assert_eq!((&f[0].1[..], f[0].0.error), (&b"c"[..], true));
        assert_eq!((&f[1].1[..], f[1].0.error), (&b"x"[..], false));
    }

    #[test]
    fn packets_without_data_do_not_fill_the_ring() {
        // More than the ring takes: empty packets, then headers of the frame to come.
        let mut packets = std::vec![Some(std::vec![]); 10];
        packets.extend(std::vec![Some(std::vec![2, 0x80]); 10]);
        packets.push(Some(std::vec![2, 0x82, b'a']));
        let mut s = HeldStream::raw(packets, 4);
        let f = read_held_frames(&mut s, 1);
        assert_eq!((&f[0].1[..], f[0].0.error), (&b"a"[..], false));
    }

    #[test]
    fn a_ring_that_holds_no_packet_is_an_error() {
        let (mut asm, mut st) = (Assembler::new(None), HeldState::new());
        let mut s = HeldStream::new(&[], 0);
        let overflow = Err(UvcError::Transfer(PipeError::BufferOverflow));
        let mut put = async |_: usize, _: &[u8]| {};
        let f = embassy_futures::block_on(read_with(&mut s, &mut asm, &mut st, 64, &mut put));
        assert_eq!(f, overflow);
        let mut pieces = [HeldPiece::EMPTY; 4];
        let f = embassy_futures::block_on(read_held(&mut s, &mut asm, &mut st, &mut pieces));
        assert_eq!(f.map(|(f, _)| f), overflow);
        assert!(embassy_futures::block_on(read_held(&mut s, &mut asm, &mut st, &mut [])).is_err());
    }

    /// Checks the host driver against what the device driver sends.
    mod device_driver {
        use super::super::super::device::{
            Camera, CameraControls, Config, ControlRange, Format, Frame as DeviceFrame, PayloadTimestamp,
            ProcessingControls, State,
        };
        use super::super::super::{BCD_UVC_15, INPUT_TERMINAL_ID, PROCESSING_UNIT_ID};
        use super::*;
        use crate::device::test_utils::TestDriver;
        use crate::{Builder, UsbDeviceSpeed};

        const INTERVALS: [u32; 2] = [666_666, 333_333];
        const FRAMES: [DeviceFrame; 2] = [
            DeviceFrame::new(160, 120, &INTERVALS),
            DeviceFrame::new(320, 240, &INTERVALS),
        ];
        const FORMATS: [Format; 3] = [
            Format::new(PixelFormat::Yuy2, &FRAMES),
            Format::new(PixelFormat::Mjpeg, &FRAMES),
            Format::new(PixelFormat::H264, &FRAMES),
        ];

        #[test]
        fn parses_config_descriptor() {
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
                let config = Config::new(&FORMATS, UsbDeviceSpeed::Full)
                    .with_processing_controls(ProcessingControls {
                        brightness: Some(ControlRange::new(-64, 64, 1, 0)),
                        ..ProcessingControls::none()
                    })
                    .with_camera_controls(CameraControls {
                        exposure_time_abs: Some(ControlRange::new(10, 1000, 1, 100)),
                        ..CameraControls::none()
                    });
                let _camera = Camera::new(&mut builder, &mut state, config);
                let _ = builder.build();
            }

            let total = u16_at(&config_buf, 2) as usize;
            let info = find_uvc(&config_buf[..total]).unwrap();
            assert_eq!((info.vc_interface, info.vs_interface), (0, 1));
            assert_eq!((info.bcd_uvc, info.probe_len()), (BCD_UVC_15, STREAM_CONTROL_LEN));
            assert_eq!(info.camera_terminal, Some(INPUT_TERMINAL_ID));
            assert_eq!(info.processing_unit, Some(PROCESSING_UNIT_ID));

            let mut frames = info.frames();
            for (i, format) in FORMATS.iter().enumerate() {
                for (j, frame) in FRAMES.iter().enumerate() {
                    let expected = FrameInfo {
                        pixel_format: format.pixel_format,
                        format_index: i as u8 + 1,
                        frame_index: j as u8 + 1,
                        width: frame.width,
                        height: frame.height,
                        default_interval: INTERVALS[0],
                        min_interval: INTERVALS[1],
                    };
                    assert_eq!(frames.next(), Some(&expected));
                }
            }
            assert_eq!(frames.next(), None);

            let alts: std::vec::Vec<_> = info.alt_settings().map(|a| (a.alt, a.bandwidth())).collect();
            assert_eq!(alts, [(1, 1023)]);
        }

        #[test]
        fn assembles_frames() {
            let driver = TestDriver::default();
            let io = driver.io();
            let mut config_buf = [0u8; 512];
            let mut control_buf = [0u8; 64];
            let mut state = State::new();
            let mut builder = Builder::new(
                driver,
                crate::Config::new(0x1234, 0x5678),
                &mut config_buf,
                &mut [],
                &mut [],
                &mut control_buf,
            );
            let mut config = Config::new(&FORMATS, UsbDeviceSpeed::Full);
            config.max_packet_size = 16;
            let mut camera = Camera::new(&mut builder, &mut state, config);
            io.set_enabled(0x81, true);

            // Several packets, exactly two full packets, and a single packet.
            let data: std::vec::Vec<u8> = (0..100).collect();
            let timestamp = PayloadTimestamp {
                pts: 0x1122_3344,
                scr_stc: Some((0xAABB_CCDD, 0x0102)),
            };
            embassy_futures::block_on(async {
                camera.write_frame(&data).await.unwrap();
                camera.write_frame(&data[..28]).await.unwrap();
                camera.write_frame_with_timestamp(&data[..50], timestamp).await.unwrap();
                let mut aborted = camera.start_frame();
                aborted.write(&data[..20]).await.unwrap();
                aborted.abort().await.unwrap();
                camera.write_frame(&data[..5]).await.unwrap();
            });

            let packets = io.writes(0x81).into_iter().map(|(p, _)| Some(p.to_vec())).collect();
            let mut stream = HeldStream::raw(packets, 1);
            let mut frames = std::vec::Vec::new();
            for (f, bytes) in read_with_frames(&mut stream, &mut Assembler::new(None), 128, 5) {
                assert_eq!(bytes[..], data[..f.len]);
                frames.push(f);
            }
            let frame = |len, pts, scr, error| Frame {
                len,
                pts,
                scr,
                error,
                eof: true,
            };
            assert_eq!(
                frames,
                [
                    frame(100, None, None, false),
                    frame(28, None, None, false),
                    frame(
                        50,
                        Some(timestamp.pts),
                        Some(Scr {
                            stc: 0xAABB_CCDD,
                            sof: 0x0102
                        }),
                        false
                    ),
                    frame(20, None, None, true),
                    frame(5, None, None, false),
                ]
            );
        }
    }
}
