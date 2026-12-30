//! A text and box overlay for NV12 frames, drawn a band of 16 lines at a time: the uptime, the
//! frame number and a frame rate at the top left, and a box that bounces around the image.

use core::fmt::Write as _;

use embassy_time::Instant;

/// Luma and chroma of the overlay colors.
pub const WHITE: (u8, u8, u8) = (235, 128, 128);
pub const BLACK: (u8, u8, u8) = (16, 128, 128);
pub const BLUE: (u8, u8, u8) = (41, 240, 110);
// Not every example that draws the overlay changes its color.
#[allow(dead_code)]
pub const RED: (u8, u8, u8) = (81, 90, 240);
/// Glyph scale: 5x7 glyphs drawn at 20x28 pixels.
const SCALE: usize = 4;
/// Size of the moving box, and the width of its border.
const BOX: (usize, usize, usize) = (240, 180, 8);
/// The top left corner of the text.
const TEXT_AT: (usize, usize) = (24, 24);

/// The overlay of a frame: a text line at the top left with the uptime, the frame number and
/// the output frame rate, and a box that bounces around the image. It is drawn a band of the
/// image at a time.
pub struct Overlay {
    /// Width and height of the image.
    size: (usize, usize),
    text: heapless::String<48>,
    /// The top left corner of the box.
    at: (usize, usize),
    /// The color of the border of the box.
    color: (u8, u8, u8),
}

impl Overlay {
    /// The overlay of frame `number` of a `width` x `height` image, at `fps` frames per second.
    pub fn new(width: usize, height: usize, number: u32, fps: u32) -> Self {
        let ms = Instant::now().as_millis();
        let mut text = heapless::String::new();
        let _ = core::write!(
            text,
            "T {:02}:{:02}:{:02}.{:03} #{} FPS {}",
            ms / 3_600_000,
            ms / 60_000 % 60,
            ms / 1000 % 60,
            ms % 1000,
            number,
            fps
        );
        let x = bounce(number as usize * 10, width - BOX.0);
        let y = bounce(number as usize * 7, height - BOX.1);
        Self {
            size: (width, height),
            text,
            at: (x, y),
            color: BLUE,
        }
    }

    /// Draws the border of the box in `color` (Y, U, V), instead of blue.
    #[allow(dead_code)]
    pub fn with_box_color(mut self, color: (u8, u8, u8)) -> Self {
        self.color = color;
        self
    }

    /// Draw the part of the overlay in the band of 16 lines from line `top`: its luma in `y`,
    /// its chroma in `uv`, NV12, as many bytes per line as the image is wide.
    pub fn draw(&self, top: usize, y: &mut [u8], uv: &mut [u8]) {
        let (w, h) = self.size;
        let mut band = Band { w, h, top, y, uv };
        let (tx, ty) = TEXT_AT;
        let (tw, th) = (self.text.len() * 6 * SCALE + SCALE, 9 * SCALE);
        if band.meets(ty, th) {
            band.fill(tx, ty, tw, th, BLACK);
            for (i, c) in self.text.bytes().enumerate() {
                let gx = tx + SCALE + i * 6 * SCALE;
                for (row, bits) in glyph(c).iter().enumerate() {
                    let gy = ty + SCALE + row * SCALE;
                    if !band.meets(gy, SCALE) {
                        continue;
                    }
                    for col in 0..5 {
                        if bits & (0x10 >> col) != 0 {
                            // Only the luma: the text takes the chroma of what is under it.
                            band.fill_luma(gx + col * SCALE, gy, SCALE, SCALE, WHITE.0);
                        }
                    }
                }
            }
        }
        let ((x, y), (bw, bh, b)) = (self.at, BOX);
        if band.meets(y, bh) {
            band.fill(x, y, bw, b, self.color);
            band.fill(x, y + bh - b, bw, b, self.color);
            band.fill(x, y, b, bh, self.color);
            band.fill(x + bw - b, y, b, bh, self.color);
        }
    }
}

/// A band of 16 lines of the image, from line `top`, NV12.
struct Band<'a> {
    w: usize,
    h: usize,
    top: usize,
    y: &'a mut [u8],
    uv: &'a mut [u8],
}

impl Band<'_> {
    /// Whether lines `y0..y0 + h` meet the band.
    fn meets(&self, y0: usize, h: usize) -> bool {
        y0 < self.top + 16 && y0 + h > self.top
    }

    /// Paint the part of the rectangle at `(x0, y0)` in the band, clipped to the image.
    fn fill(&mut self, x0: usize, y0: usize, w: usize, h: usize, color: (u8, u8, u8)) {
        self.fill_luma(x0, y0, w, h, color.0);
        // One Cb and one Cr sample per 2x2 pixels, interleaved.
        let x1 = (x0 + w).min(self.w);
        // Nothing, if it starts right of the image, as the text in a narrow one.
        let x0 = x0.min(x1);
        let (c0, c1) = (y0 / 2, (y0 + h).min(self.h).div_ceil(2));
        let top = self.top / 2;
        for cy in c0.max(top)..c1.min(top + 8) {
            let line = &mut self.uv[(cy - top) * self.w..][..self.w];
            for pair in line[x0 / 2 * 2..x1.div_ceil(2) * 2].chunks_exact_mut(2) {
                pair[0] = color.1;
                pair[1] = color.2;
            }
        }
    }

    /// Paint the luma of the part of the rectangle at `(x0, y0)` in the band, clipped to the
    /// image.
    fn fill_luma(&mut self, x0: usize, y0: usize, w: usize, h: usize, luma: u8) {
        let x1 = (x0 + w).min(self.w);
        let x0 = x0.min(x1);
        let y1 = (y0 + h).min(self.h).min(self.top + 16);
        for y in y0.max(self.top)..y1 {
            self.y[(y - self.top) * self.w..][x0..x1].fill(luma);
        }
    }
}

/// `t` folded back and forth into `0..=max`.
fn bounce(t: usize, max: usize) -> usize {
    let t = t % (2 * max);
    if t <= max { t } else { 2 * max - t }
}

/// The 5x7 glyph of `c`, one row per byte, the leftmost pixel in bit 4. Blank for the
/// characters the overlay doesn't use.
fn glyph(c: u8) -> [u8; 7] {
    match c {
        b'0' => [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
        b'1' => [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
        b'2' => [0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F],
        b'3' => [0x1F, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0E],
        b'4' => [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
        b'5' => [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
        b'6' => [0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E],
        b'7' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
        b'8' => [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
        b'9' => [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C],
        b':' => [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00],
        b'.' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C],
        b'#' => [0x0A, 0x0A, 0x1F, 0x0A, 0x1F, 0x0A, 0x0A],
        b'F' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        b'P' => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
        b'S' => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
        b'T' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        _ => [0; 7],
    }
}
