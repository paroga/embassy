//! The board as a UVC camera on Android, which has no driver for it, or none for apps: the app
//! is the driver, with nusb. `MainActivity` asks for the device, and opens it.
//!
//! Android has a driver for the microphone, but on some devices one start in ten stays silent,
//! which takes it 10 s to notice, so the app is the driver of that one too.

use std::io;
use std::os::fd::OwnedFd;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use nusb::MaybeFuture;
use nusb::transfer::{ControlIn, ControlOut, ControlType, In, Isochronous, Recipient};

use crate::controls::{Controls, GUID, LENS};

const VIDEO: u8 = 0x0e;
const VIDEO_CONTROL: u8 = 1;
const VIDEO_STREAMING: u8 = 2;
const AUDIO: u8 = 1;
const AUDIO_CONTROL: u8 = 1;
const AUDIO_STREAMING: u8 = 2;
const VENDOR: u8 = 0xff;
/// The control interface of `button_events.rs`, and its request.
const BUTTON_CONTROL: u8 = 1;
const GET_STATE: u8 = 2;

const INTERFACE: u8 = 0x04;
const ENDPOINT: u8 = 0x05;
const CS_INTERFACE: u8 = 0x24;
const VC_EXTENSION_UNIT: u8 = 0x06;
const VS_FORMAT_FRAME_BASED: u8 = 0x10;
const VS_FRAME_FRAME_BASED: u8 = 0x11;
const AS_FORMAT_TYPE: u8 = 0x02;
/// Type I, 2 channels, 2 bytes, 16 bits, and one rate, 48 kHz.
const PCM: [u8; 8] = [1, 2, 2, 16, 1, 0x80, 0xbb, 0];

const SET_CUR: u8 = 0x01;
const GET_CUR: u8 = 0x81;
const VS_PROBE_CONTROL: u16 = 1 << 8;
const VS_COMMIT_CONTROL: u16 = 2 << 8;

const TIMEOUT: Duration = Duration::from_millis(500);
/// Transfers in flight, and packets of each: 64 ms at a packet per microframe. The kernel needs
/// contiguous memory for each transfer, of which it may not find much more than these 24 KB.
const TRANSFERS: usize = 64;
const PACKETS: usize = 8;
/// The most packets in a microframe.
const MAX_PACKETS: usize = 3;
/// Of the microphone: 64 ms at a packet per millisecond.
const AUDIO_TRANSFERS: usize = 16;
const AUDIO_PACKETS: usize = 4;
/// The microphone sends all the time: after this long without samples, it is started again.
const SILENT: Duration = Duration::from_millis(60);
/// How often in a row, before the app waits a while.
const STARTS: u32 = 5;

/// The camera plugged in, which `MainActivity` sets.
static CAMERA: Mutex<Option<Arc<Camera>>> = Mutex::new(None);

pub fn camera() -> Option<Arc<Camera>> {
    CAMERA.lock().unwrap().clone()
}

/// `MainActivity.usb`: the file descriptor of the connection, which stays Java's, or -1 once the
/// camera is gone.
#[cfg(target_os = "android")]
#[unsafe(no_mangle)]
extern "system" fn Java_dev_embassy_n6camera_MainActivity_usb(
    _env: *mut std::ffi::c_void,
    _class: *mut std::ffi::c_void,
    fd: i32,
) {
    use std::os::fd::BorrowedFd;
    let camera = (fd >= 0).then(|| {
        // Safety: Java keeps it open during the call.
        Camera::open(unsafe { BorrowedFd::borrow_raw(fd) }.try_clone_to_owned()?)
    });
    let camera = match camera.transpose() {
        Ok(c) => c,
        Err(e) => {
            eprintln!("USB camera: {e}");
            None
        }
    };
    *CAMERA.lock().unwrap() = camera.map(Arc::new);
}

pub struct Camera {
    controls: nusb::Interface,
    button: nusb::Interface,
    /// Streaming, control: given back to Android in this order.
    microphone: Option<[nusb::Interface; 2]>,
    device: nusb::Device,
    info: Info,
}

impl Camera {
    fn open(fd: OwnedFd) -> io::Result<Self> {
        let device = nusb::Device::from_fd(fd).wait()?;
        let info = Info::parse(device.active_configuration()?.as_bytes())
            .ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, "not the camera of the board"))?;
        let microphone = info.microphone.as_ref().map(|m| -> io::Result<_> {
            // Its driver is on the control interface, and then lets go of the other.
            let control = device.detach_and_claim_interface(m.control).wait()?;
            Ok([device.detach_and_claim_interface(m.streaming).wait()?, control])
        });
        let microphone = microphone.transpose().unwrap_or_else(|e| {
            eprintln!("microphone: {e}");
            None
        });
        Ok(Self {
            microphone,
            // Some phones have a driver for cameras, which is on this interface.
            controls: device.detach_and_claim_interface(info.control).wait()?,
            button: device.claim_interface(info.button).wait()?,
            device,
            info,
        })
    }

    /// The frame sizes the camera offers, largest first.
    pub fn sizes(&self) -> Vec<(u32, u32)> {
        let mut sizes: Vec<_> = self.info.frames.iter().map(|f| f.size).collect();
        sizes.sort_by(|a, b| b.cmp(a));
        sizes
    }

    /// Whether the USER button is pressed, and how often it was.
    pub fn button(&self) -> io::Result<(bool, u16)> {
        let request = ControlIn {
            control_type: ControlType::Vendor,
            recipient: Recipient::Interface,
            request: GET_STATE,
            value: 0,
            index: self.info.button.into(),
            length: 4,
        };
        match self.button.control_in(request, TIMEOUT).wait()?[..] {
            [pressed, _, low, high] => Ok((pressed != 0, u16::from_le_bytes([low, high]))),
            _ => Err(io::ErrorKind::UnexpectedEof.into()),
        }
    }

    /// Stream frames of `size`, and hand each payload to `payload`, `None` for one that got
    /// lost, or an empty one if there was nothing for a while, until it returns `false`.
    pub fn stream(&self, size: (u32, u32), mut payload: impl FnMut(Option<&[u8]>) -> bool) -> io::Result<()> {
        let info = &self.info;
        let frame = info
            .frames
            .iter()
            .find(|f| f.size == size)
            .ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, "the camera has no such size"))?;
        // The driver may hold this one until nothing uses its camera any more.
        let video = self.device.detach_and_claim_interface(info.streaming).wait()?;
        // Stopped, if an app before left it streaming.
        video.set_alt_setting(0).wait()?;
        // The probe and commit control of UVC 1.5: the camera fills in what is 0.
        let mut probe = [0u8; 48];
        probe[0] = 1; // bmHint: keep dwFrameInterval
        probe[2] = info.format;
        probe[3] = frame.index;
        probe[4..8].copy_from_slice(&frame.interval.to_le_bytes());
        let index = info.streaming.into();
        video
            .control_out(set_cur(VS_PROBE_CONTROL, index, &probe), TIMEOUT)
            .wait()?;
        let probe = video
            .control_in(get_cur(VS_PROBE_CONTROL, index, probe.len() as u16), TIMEOUT)
            .wait()?;
        video
            .control_out(set_cur(VS_COMMIT_CONTROL, index, &probe), TIMEOUT)
            .wait()?;
        video.set_alt_setting(info.alternate).wait()?;

        let mut endpoint = video.endpoint::<Isochronous, In>(info.endpoint)?;
        for _ in 0..TRANSFERS {
            endpoint.submit(endpoint.allocate(PACKETS, info.payload_len));
        }
        let result = 'stream: loop {
            let Some(transfer) = endpoint.wait_next_complete(Duration::from_millis(100)) else {
                if !payload(Some(&[])) {
                    break Ok(());
                }
                continue;
            };
            // Not even a fault may be passed over: the USB host of a tablet got stuck, and the
            // tablet with it, when the stream went on after one. The app starts it again.
            if let Err(e) = transfer.status {
                break Err(e.into());
            }
            for packet in transfer.buffer.packets() {
                if !payload(packet.ok()) {
                    break 'stream Ok(());
                }
            }
            endpoint.submit(transfer.buffer);
        };
        // The alternate setting changes only without transfers.
        endpoint.cancel_all();
        while endpoint.pending() > 0 && endpoint.wait_next_complete(Duration::from_secs(1)).is_some() {}
        drop(endpoint);
        // Fails without the device.
        let _ = video.set_alt_setting(0).wait();
        result
    }

    /// Record 48 kHz, 16-bit stereo, and hand each packet to `samples`, or an empty one if there
    /// was nothing for a while, until it returns `false`.
    #[cfg_attr(not(target_os = "android"), allow(dead_code))]
    pub fn listen(&self, mut samples: impl FnMut(&[u8]) -> bool) -> io::Result<()> {
        let (Some([streaming, _]), Some(info)) = (&self.microphone, &self.info.microphone) else {
            return Err(io::Error::new(io::ErrorKind::NotFound, "no microphone"));
        };
        // Without samples since.
        let mut starts = 0;
        loop {
            starts += 1;
            // Stopped, if it was silent, or an app before left it streaming.
            streaming.set_alt_setting(0).wait()?;
            streaming.set_alt_setting(info.alternate).wait()?;
            let mut endpoint = streaming.endpoint::<Isochronous, In>(info.endpoint)?;
            for _ in 0..AUDIO_TRANSFERS {
                endpoint.submit(endpoint.allocate(AUDIO_PACKETS, info.payload_len));
            }
            let mut heard = Instant::now();
            // `None` to start again.
            let end = 'stream: loop {
                let transfer = endpoint.wait_next_complete(Duration::from_millis(20));
                if !samples(&[]) {
                    break Some(Ok(()));
                }
                if let Some(transfer) = transfer {
                    if let Err(e) = transfer.status {
                        break Some(Err(e.into()));
                    }
                    for packet in transfer.buffer.packets() {
                        let Some(packet) = packet.ok().filter(|p| !p.is_empty()) else {
                            continue;
                        };
                        heard = Instant::now();
                        starts = 0;
                        if !samples(packet) {
                            break 'stream Some(Ok(()));
                        }
                    }
                    endpoint.submit(transfer.buffer);
                }
                if heard.elapsed() > SILENT {
                    break None;
                }
            };
            // The alternate setting changes only without transfers.
            endpoint.cancel_all();
            while endpoint.pending() > 0 && endpoint.wait_next_complete(Duration::from_secs(1)).is_some() {}
            drop(endpoint);
            if let Some(result) = end {
                // Fails without the device.
                let _ = streaming.set_alt_setting(0).wait();
                return result;
            }
            if starts >= STARTS {
                let _ = streaming.set_alt_setting(0).wait();
                return Err(io::Error::new(io::ErrorKind::TimedOut, "silent"));
            }
            eprintln!("microphone: silent, started again");
        }
    }

    fn unit_index(&self) -> u16 {
        u16::from(self.info.unit) << 8 | u16::from(self.info.control)
    }
}

/// The class requests of UVC to an interface.
fn get_cur(value: u16, index: u16, length: u16) -> ControlIn {
    ControlIn {
        control_type: ControlType::Class,
        recipient: Recipient::Interface,
        request: GET_CUR,
        value,
        index,
        length,
    }
}

fn set_cur(value: u16, index: u16, data: &[u8]) -> ControlOut<'_> {
    ControlOut {
        control_type: ControlType::Class,
        recipient: Recipient::Interface,
        request: SET_CUR,
        value,
        index,
        data,
    }
}

impl Controls for Camera {
    fn get(&self, selector: u8) -> io::Result<u32> {
        let len = LENS[usize::from(selector) - 1];
        let request = get_cur(u16::from(selector) << 8, self.unit_index(), len);
        let data = self.controls.control_in(request, TIMEOUT).wait()?;
        let mut value = [0; 4];
        let len = data.len().min(4);
        value[..len].copy_from_slice(&data[..len]);
        Ok(u32::from_le_bytes(value))
    }

    fn set(&self, selector: u8, value: u32) -> io::Result<()> {
        let data = &value.to_le_bytes()[..usize::from(LENS[usize::from(selector) - 1])];
        let request = set_cur(u16::from(selector) << 8, self.unit_index(), data);
        Ok(self.controls.control_out(request, TIMEOUT).wait()?)
    }
}

/// A frame size of the camera's.
#[derive(Debug, PartialEq)]
struct FrameSize {
    index: u8,
    size: (u32, u32),
    /// In 100 ns.
    interval: u32,
}

/// The microphone's interfaces, the alternate setting that streams, and its endpoint.
#[derive(Debug, Default, PartialEq)]
struct Microphone {
    control: u8,
    streaming: u8,
    alternate: u8,
    endpoint: u8,
    payload_len: usize,
}

/// What the descriptors tell.
#[derive(Debug, Default, PartialEq)]
struct Info {
    /// The VideoControl interface, and its Extension Unit.
    control: u8,
    unit: u8,
    /// The VideoStreaming interface, and its H.264 format.
    streaming: u8,
    format: u8,
    frames: Vec<FrameSize>,
    /// The alternate setting that streams, its endpoint, and the bytes of a microframe.
    alternate: u8,
    endpoint: u8,
    payload_len: usize,
    /// The bytes of a packet, of which a microframe has up to three.
    packet_len: usize,
    /// The control interface of the button.
    button: u8,
    microphone: Option<Microphone>,
}

impl Info {
    fn parse(mut config: &[u8]) -> Option<Self> {
        let mut info = Self::default();
        let mut button = None;
        let mut audio_control = 0;
        let mut pcm = false;
        // Number, alternate setting, class and subclass.
        let mut interface = [0u8; 4];
        while let [len, kind, ..] = *config {
            let d = config.get(..usize::from(len.max(2)))?;
            config = &config[d.len()..];
            if kind == INTERFACE && d.len() >= 9 {
                interface = [d[2], d[3], d[5], d[6]];
                if interface[2..] == [VENDOR, BUTTON_CONTROL] {
                    button = Some(d[2]);
                }
                if interface[2..] == [AUDIO, AUDIO_CONTROL] {
                    audio_control = d[2];
                }
                pcm = false;
                continue;
            }
            let [number, alternate, class, subclass] = interface;
            match (class, subclass, kind) {
                (VIDEO, VIDEO_CONTROL, CS_INTERFACE)
                    if d.len() >= 20 && d[2] == VC_EXTENSION_UNIT && d[4..20] == GUID =>
                {
                    info.control = number;
                    info.unit = d[3];
                }
                (VIDEO, VIDEO_STREAMING, CS_INTERFACE)
                    if d.len() >= 9 && d[2] == VS_FORMAT_FRAME_BASED && d[5..9] == *b"H264" =>
                {
                    info.streaming = number;
                    info.format = d[3];
                }
                (VIDEO, VIDEO_STREAMING, CS_INTERFACE)
                    if d.len() >= 21 && d[2] == VS_FRAME_FRAME_BASED && info.format != 0 =>
                {
                    info.frames.push(FrameSize {
                        index: d[3],
                        size: (
                            u16::from_le_bytes([d[5], d[6]]).into(),
                            u16::from_le_bytes([d[7], d[8]]).into(),
                        ),
                        interval: u32::from_le_bytes([d[17], d[18], d[19], d[20]]),
                    });
                }
                (AUDIO, AUDIO_STREAMING, CS_INTERFACE) if d.len() >= 11 && d[2] == AS_FORMAT_TYPE => {
                    pcm = d[3..11] == PCM;
                }
                // Isochronous, IN.
                (AUDIO, AUDIO_STREAMING, ENDPOINT) if d.len() >= 7 && pcm && d[2] & 0x80 != 0 && d[3] & 3 == 1 => {
                    info.microphone = Some(Microphone {
                        control: audio_control,
                        streaming: number,
                        alternate,
                        endpoint: d[2],
                        payload_len: u16::from_le_bytes([d[4], d[5]]).into(),
                    });
                }
                // Isochronous.
                (VIDEO, VIDEO_STREAMING, ENDPOINT) if d.len() >= 7 && d[3] & 3 == 1 => {
                    let size = u16::from_le_bytes([d[4], d[5]]);
                    let len = usize::from(size & 0x7ff) * (usize::from(size >> 11 & 3) + 1);
                    if len > info.payload_len {
                        info.alternate = alternate;
                        info.endpoint = d[2];
                        info.payload_len = len;
                        info.packet_len = usize::from(size & 0x7ff);
                    }
                }
                _ => {}
            }
        }
        info.button = button?;
        (info.unit != 0 && !info.frames.is_empty() && info.payload_len != 0).then_some(info)
    }
}

const FID: u8 = 1 << 0;
const EOF: u8 = 1 << 1;
const ERR: u8 = 1 << 6;

/// What came of a payload.
#[derive(Debug, PartialEq)]
pub enum Payload<'a> {
    /// Its frame goes on.
    More,
    /// It ended a frame, here whole.
    Frame(&'a [u8]),
    /// It ended a frame with a gap.
    Broken,
}

/// Puts the frames together from their payloads.
///
/// A payload is up to three packets, which the host takes in one microframe. When it gets only the
/// first ones, the board sends the whole payload again, in a later microframe, so a payload may
/// come after a piece of itself. Taken for two, they would have some KB twice in the frame, which
/// a decoder shows as wrong lines.
#[derive(Default)]
pub struct Frames {
    /// The bytes of a full packet.
    packet_len: usize,
    /// A payload that ended with a full packet, but with fewer than others have: a piece, if the
    /// next one starts with it. Else empty.
    piece: Vec<u8>,
    data: Vec<u8>,
    broken: bool,
    /// Whether `data` is a whole frame, handed out before.
    ended: bool,
    fid: Option<u8>,
}

impl Frames {
    pub fn new(camera: &Camera) -> Self {
        Self {
            packet_len: camera.info.packet_len,
            ..Self::default()
        }
    }

    /// Hand what comes of the next payload to `result`. `None` for one that got lost.
    pub fn push(&mut self, payload: Option<&[u8]>, mut result: impl FnMut(Payload<'_>)) {
        // An empty packet: nothing to send in this microframe.
        if payload.is_some_and(<[u8]>::is_empty) {
            return;
        }
        if !self.piece.is_empty() {
            let piece = std::mem::take(&mut self.piece);
            if !payload.is_some_and(|p| p.starts_with(&piece)) {
                result(self.add(Some(&piece)));
            }
        }
        match payload {
            Some(p) if p.len() < MAX_PACKETS * self.packet_len && p.len() % self.packet_len == 0 => {
                self.piece.extend_from_slice(p);
            }
            _ => result(self.add(payload)),
        }
    }

    fn add(&mut self, payload: Option<&[u8]>) -> Payload<'_> {
        let Some(payload) = payload else {
            self.broken = true;
            return Payload::More;
        };
        let [len, info, ..] = *payload else {
            self.broken = true;
            return Payload::More;
        };
        let len = usize::from(len);
        if len < 2 || len > payload.len() {
            self.broken = true;
            return Payload::More;
        }
        if self.ended {
            self.data.clear();
            self.ended = false;
        }
        // The end of the frame before got lost, or this is the first frame, whose start did.
        let mut lost = false;
        if self.fid != Some(info & FID) {
            lost = !self.data.is_empty() || self.broken;
            self.data.clear();
            self.broken = false;
            self.fid = Some(info & FID);
        }
        self.broken |= info & ERR != 0;
        self.data.extend_from_slice(&payload[len..]);
        if info & EOF == 0 {
            return if lost { Payload::Broken } else { Payload::More };
        }
        self.ended = true;
        // The next frame has the other FID.
        self.fid = Some(info & FID ^ FID);
        if std::mem::take(&mut self.broken) || self.data.is_empty() {
            return Payload::Broken;
        }
        Payload::Frame(&self.data)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn descriptors() {
        let mut guid = [0u8; 16];
        guid[..4].copy_from_slice(b"H264");
        let mut unit = vec![31, CS_INTERFACE, VC_EXTENSION_UNIT, 2];
        unit.extend(GUID);
        unit.resize(31, 0);
        let mut format = vec![28, CS_INTERFACE, VS_FORMAT_FRAME_BASED, 1, 1];
        format.extend(guid);
        format.resize(28, 0);
        let mut frame = vec![30, CS_INTERFACE, VS_FRAME_FRAME_BASED, 1, 0, 0x80, 7, 0x38, 4];
        frame.resize(17, 0);
        frame.extend(333_333u32.to_le_bytes());
        frame.resize(30, 0);
        let interface = |n, alt, class, sub| vec![9, INTERFACE, n, alt, 0, class, sub, 0, 0];
        let config = [
            vec![9, 2, 0, 0, 5, 1, 0, 0x80, 50],
            interface(0, 0, VIDEO, VIDEO_CONTROL),
            unit,
            interface(1, 0, VIDEO, VIDEO_STREAMING),
            format,
            frame,
            interface(1, 1, VIDEO, VIDEO_STREAMING),
            vec![7, ENDPOINT, 0x81, 5, 0x00, 0x14, 1],
            interface(2, 0, AUDIO, AUDIO_CONTROL),
            interface(3, 0, AUDIO, AUDIO_STREAMING),
            interface(3, 1, AUDIO, AUDIO_STREAMING),
            [&[11, CS_INTERFACE, AS_FORMAT_TYPE][..], &PCM].concat(),
            vec![9, ENDPOINT, 0x82, 5, 0x84, 1, 4, 0, 0],
            interface(4, 0, VENDOR, BUTTON_CONTROL),
        ]
        .concat();
        let info = Info {
            control: 0,
            unit: 2,
            streaming: 1,
            format: 1,
            frames: vec![FrameSize {
                index: 1,
                size: (1920, 1080),
                interval: 333_333,
            }],
            alternate: 1,
            endpoint: 0x81,
            payload_len: 3072,
            packet_len: 1024,
            button: 4,
            microphone: Some(Microphone {
                control: 2,
                streaming: 3,
                alternate: 1,
                endpoint: 0x82,
                payload_len: 388,
            }),
        };
        assert_eq!(Info::parse(&config), Some(info));
        // Cut anywhere, it is no camera, and no panic.
        for len in 0..config.len() {
            assert_eq!(Info::parse(&config[..len]), None);
        }
    }

    #[test]
    fn frames() {
        let mut f = Frames {
            packet_len: 1024,
            ..Frames::default()
        };
        let mut push = |payload| {
            let mut all = Vec::new();
            f.push(payload, |r| {
                all.push(match r {
                    Payload::More => None,
                    Payload::Frame(data) => Some(data.to_vec()),
                    Payload::Broken => Some(Vec::new()),
                })
            });
            all
        };
        assert_eq!(push(Some(&[2, 0, 1, 2])), [None]);
        assert_eq!(push(Some(&[])), []);
        assert_eq!(push(Some(&[2, EOF, 3])), [Some(vec![1, 2, 3])]);
        // One payload.
        assert_eq!(push(Some(&[2, FID | EOF, 4])), [Some(vec![4])]);
        // A lost payload in the frame.
        assert_eq!(push(Some(&[2, 0, 5])), [None]);
        assert_eq!(push(None), [None]);
        assert_eq!(push(Some(&[2, EOF, 6])), [Some(vec![])]);
        // The end lost.
        assert_eq!(push(Some(&[2, FID, 7])), [None]);
        assert_eq!(push(None), [None]);
        assert_eq!(push(Some(&[2, 0, 8])), [Some(vec![])]);
        assert_eq!(push(Some(&[2, EOF, 9])), [Some(vec![8, 9])]);
        // The camera's own error, and a header longer than its payload.
        assert_eq!(push(Some(&[2, FID | ERR | EOF, 1])), [Some(vec![])]);
        assert_eq!(push(Some(&[12, 0])), [None]);
        assert_eq!(push(Some(&[2, EOF, 1])), [Some(vec![])]);
        assert_eq!(push(Some(&[2, FID | EOF, 1])), [Some(vec![1])]);
    }

    /// The host got only the first packets of a payload, and then all of it.
    #[test]
    fn pieces() {
        let frame: Vec<u8> = (0..9000u32).map(|i| (i * i >> 7) as u8).collect();
        let payloads: Vec<Vec<u8>> = frame
            .chunks(3070)
            .enumerate()
            .map(|(i, data)| [&[2, if i == 2 { EOF } else { 0 }][..], data].concat())
            .collect();
        // Each payload, cut to each number of packets, with an empty microframe before the rest.
        for (i, packets) in (0..3).flat_map(|i| [(i, 1), (i, 2)]) {
            let mut f = Frames {
                packet_len: 1024,
                ..Frames::default()
            };
            let mut got = Vec::new();
            for (k, payload) in payloads.iter().enumerate() {
                let piece = &payload[..packets * 1024];
                let sent = [piece, &[], payload];
                for p in if k == i { &sent[..] } else { &sent[2..] } {
                    f.push(Some(p), |r| {
                        assert_ne!(r, Payload::Broken);
                        if let Payload::Frame(data) = r {
                            got.push(data.to_vec());
                        }
                    });
                }
            }
            assert_eq!(got, [frame.clone()], "payload {i}, {packets} packets");
        }
        // A frame that ends with a full packet by itself is only late.
        let mut f = Frames {
            packet_len: 1024,
            ..Frames::default()
        };
        let mut end = vec![7; 1024];
        end[..2].copy_from_slice(&[2, EOF]);
        f.push(Some(&end), |r| panic!("{r:?}"));
        let mut got = Vec::new();
        f.push(Some(&[2, FID, 1]), |r| got.push(r != Payload::More));
        assert_eq!(got, [true, false]);
    }
}
