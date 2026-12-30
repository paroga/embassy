//! The controls of `../stm32n6/src/rate_control.rs`, by selector.

use std::io;

/// The controls, over the UVC Extension Unit, or the network.
pub trait Controls {
    fn get(&self, selector: u8) -> io::Result<u32>;
    fn set(&self, selector: u8, value: u32) -> io::Result<()>;
}

#[cfg(target_os = "android")]
impl<T: Controls> Controls for std::sync::Arc<T> {
    fn get(&self, selector: u8) -> io::Result<u32> {
        (**self).get(selector)
    }

    fn set(&self, selector: u8, value: u32) -> io::Result<()> {
        (**self).set(selector, value)
    }
}

/// Control selectors.
pub const TARGET_KBPS: u8 = 1;
pub const FIXED_QP: u8 = 2;
pub const QP_NOW: u8 = 3;
pub const KBPS_NOW: u8 = 4;
pub const GOP_FRAMES: u8 = 5;
pub const IDR_NOW: u8 = 6;
pub const GOP_NOW: u8 = 7;
/// Whether the picture of `camera_usb_sim` moves.
pub const MOVING: u8 = 33;

/// The length of the value of each control, from selector 1.
#[cfg(any(target_os = "linux", target_os = "android"))]
pub const LENS: [u16; 33] = [
    4, 1, 1, 4, 2, 1, 2, // rate control
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2, 4, 4, 4, 1, // options
    4, 4, 4, 2, 4, 4, 4, // reports
    1, // the simulated camera
];

/// The GUID of the Extension Unit, `041a2d9f-5f8c-4952-9c52-7eab4f67ae83`, as it is in the descriptor.
#[cfg(any(target_os = "linux", target_os = "android"))]
pub const GUID: [u8; 16] = [
    0x9f, 0x2d, 0x1a, 0x04, 0x8c, 0x5f, 0x52, 0x49, 0x9c, 0x52, 0x7e, 0xab, 0x4f, 0x67, 0xae, 0x83,
];
