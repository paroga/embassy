//! OpenH264, where the stream has no other decoder: in software, on one core, which takes a
//! fast one for 1920x1080 at 24 Mbit/s.

use std::sync::Arc;

use openh264::formats::YUVSource;

use crate::stream::Screen;

pub struct Decoder {
    decoder: openh264::decoder::Decoder,
    screen: Arc<Screen>,
}

impl Decoder {
    /// Decode to `screen`.
    pub fn new(_size: (u32, u32), screen: Arc<Screen>) -> Result<Self, String> {
        let decoder = openh264::decoder::Decoder::new().map_err(|e| e.to_string())?;
        Ok(Self { decoder, screen })
    }

    /// Decode an access unit.
    pub fn decode(&mut self, unit: &[u8]) -> Result<(), String> {
        // An error is a frame that can't be shown, e.g. a P frame without its reference: the
        // next IDR frame can.
        if let Ok(Some(yuv)) = self.decoder.decode(unit) {
            let (w, h) = yuv.dimensions();
            self.screen.show([w, h], |rgba| yuv.write_rgba8(rgba));
        }
        Ok(())
    }
}
