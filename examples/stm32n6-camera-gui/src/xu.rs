//! The board's video device, and the rate control and encoder options in the Extension Unit of
//! its camera (see `../stm32n6/src/rate_control.rs`), through the `UVCIOC_CTRL_QUERY` ioctl of
//! uvcvideo.

use std::fs::{self, File, OpenOptions};
use std::io;
use std::os::fd::AsRawFd;
use std::path::{Path, PathBuf};

use crate::controls::{GUID, LENS};

/// The name of the board's camera, as its video devices are called.
const CAMERA_NAME: &str = "Camera H.264";

const CS_INTERFACE: u8 = 0x24;
const VC_EXTENSION_UNIT: u8 = 0x06;
const SET_CUR: u8 = 0x01;
const GET_CUR: u8 = 0x81;

/// `struct uvc_xu_control_query` of `linux/uvcvideo.h`.
#[repr(C)]
struct XuQuery {
    unit: u8,
    selector: u8,
    query: u8,
    size: u16,
    data: *mut u8,
}

/// `_IOWR('u', 0x21, struct uvc_xu_control_query)`.
const UVCIOC_CTRL_QUERY: u64 = (3 << 30) | ((size_of::<XuQuery>() as u64) << 16) | ((b'u' as u64) << 8) | 0x21;

/// The first video device of the board's camera, `/dev/videoN`, found by its name: never
/// another camera's.
pub fn find_camera() -> Option<PathBuf> {
    let mut found: Vec<String> = Vec::new();
    for entry in fs::read_dir("/sys/class/video4linux").ok()?.flatten() {
        let path = entry.path();
        let name = fs::read_to_string(path.join("name")).unwrap_or_default();
        let index = fs::read_to_string(path.join("index")).unwrap_or_default();
        if name.trim() == CAMERA_NAME && index.trim() == "0" {
            found.push(entry.file_name().to_string_lossy().into_owned());
        }
    }
    // video2 before video10.
    found.sort_by_key(|n| (n.len(), n.clone()));
    found.first().map(|n| Path::new("/dev").join(n))
}

/// The Extension Unit of the camera at `device`.
pub struct Unit {
    file: File,
    unit: u8,
}

impl crate::controls::Controls for Unit {
    fn get(&self, selector: u8) -> io::Result<u32> {
        let mut data = [0u8; 4];
        self.query(selector, GET_CUR, &mut data)?;
        Ok(u32::from_le_bytes(data))
    }

    fn set(&self, selector: u8, value: u32) -> io::Result<()> {
        let mut data = value.to_le_bytes();
        self.query(selector, SET_CUR, &mut data)
    }
}

impl Unit {
    pub fn open(device: &Path) -> io::Result<Self> {
        let unit = find_unit(device)?;
        let file = OpenOptions::new().read(true).write(true).open(device)?;
        Ok(Self { file, unit })
    }

    fn query(&self, selector: u8, query: u8, data: &mut [u8; 4]) -> io::Result<()> {
        let mut q = XuQuery {
            unit: self.unit,
            selector,
            query,
            size: LENS[usize::from(selector) - 1],
            data: data.as_mut_ptr(),
        };
        // Safety: `q` points at `data`, of at least `size` bytes, for the time of the call.
        let r = unsafe { libc::ioctl(self.file.as_raw_fd(), UVCIOC_CTRL_QUERY as _, &mut q) };
        if r < 0 { Err(io::Error::last_os_error()) } else { Ok(()) }
    }
}

/// The ID of the Extension Unit, from the USB descriptors of the camera of `device`.
fn find_unit(device: &Path) -> io::Result<u8> {
    let name = device.file_name().unwrap_or_default();
    // The video device's interface, then the USB device with the descriptors.
    let intf = fs::canonicalize(Path::new("/sys/class/video4linux").join(name).join("device"))?;
    let desc = fs::read(intf.parent().unwrap_or(&intf).join("descriptors"))?;
    let mut i = 0;
    while i + 2 <= desc.len() && desc[i] >= 2 {
        let d = &desc[i..(i + usize::from(desc[i])).min(desc.len())];
        if d.len() >= 20 && d[1] == CS_INTERFACE && d[2] == VC_EXTENSION_UNIT && d[4..20] == GUID {
            return Ok(d[3]);
        }
        i += usize::from(desc[i]);
    }
    Err(io::Error::new(
        io::ErrorKind::NotFound,
        "the camera has no rate control unit: is its firmware up to date?",
    ))
}
