// required-features: dcmipp
#![no_std]
#![no_main]

//! The DCMIPP with a simulated sensor on its parallel interface, without any wires: its pins are
//! inputs, and the CPU sets their levels with the internal pull-ups and pull-downs. Each block of
//! the ISP has to give what a model in software does.

#[path = "../common.rs"]
mod common;

use common::*;
use embassy_executor::Spawner;
use embassy_futures::join::join3;
use embassy_futures::yield_now;
use embassy_stm32::dcmipp::{
    BayerPattern, BlackLevel, ChannelGains, Clamp, ColorMatrix, CropConfig, Dcmipp, Decimate, DecimationConfig,
    DemosaicFilters, DownsizeConfig, Error, InputSource, LineRemoval, LineWidth, Pipe1, Pipe1Config, Pipe2,
    Pipe2Config, PixelFormat, Region, RgbGains, StatBins, StatMode, StatRange, StatSource,
};
use embassy_stm32::pac;
use embassy_stm32::pac::dcmipp::vals::Prformat;
use embassy_stm32::pac::gpio::{Gpio, vals};
use embassy_stm32::peripherals::DCMIPP;
use embassy_time::{Duration, TimeoutError, with_timeout};
use static_cell::ConstStaticCell;

const W: usize = 32;
const H: usize = 16;

type Pixel = [u8; 3];

const VSYNC: u32 = 1 << 8;
const HSYNC: u32 = 1 << 9;
const CLOCK: (Gpio, usize) = (pac::GPIOG, 1);

/// The pins of a port: their number, and their bit in the bus of [`Sensor::set`], D0 to D7 and the
/// above.
struct Port {
    gpio: Gpio,
    pins: &'static [(usize, u32)],
}

/// Pins with nothing on the board that holds them.
const PORTS: [Port; 4] = [
    Port {
        gpio: pac::GPIOB,
        pins: &[(6, 6), (7, 7), (8, 8)],
    },
    Port {
        gpio: pac::GPIOC,
        pins: &[(7, 1), (8, 2), (9, 3), (11, 4)],
    },
    Port {
        gpio: pac::GPIOD,
        pins: &[(7, 0), (0, 9)],
    },
    Port {
        gpio: pac::GPIOE,
        pins: &[(4, 5)],
    },
];

/// A camera sensor on the parallel interface.
struct Sensor {
    pupdr: [u32; 4],
    format: Prformat,
}

impl Sensor {
    fn new() -> Self {
        for port in PORTS {
            for &(n, _) in port.pins {
                port.gpio.afr(n / 8).modify(|w| w.set_afr(n % 8, 9));
                port.gpio.moder().modify(|w| w.set_moder(n, vals::Moder::Alternate));
            }
        }
        let (gpio, pin) = CLOCK;
        gpio.afr(pin / 8).modify(|w| w.set_afr(pin % 8, 9));
        let mut sensor = Self {
            pupdr: PORTS.map(|p| p.gpio.pupdr().read().0),
            format: Prformat::Rgb888,
        };
        sensor.set(VSYNC | HSYNC);
        sensor.set_format(Prformat::Rgb888);
        sensor
    }

    /// Bring the pins to the levels in `bus`.
    fn set(&mut self, bus: u32) {
        let mut levels = [(0, 0); 4];
        for ((port, pupdr), (mask, level)) in PORTS.iter().zip(&mut self.pupdr).zip(&mut levels) {
            let before = *pupdr;
            for &(pin, bit) in port.pins {
                let high = bus >> bit & 1;
                // 1 pulls up, 2 down.
                *pupdr = *pupdr & !(3 << (2 * pin)) | (2 - high) << (2 * pin);
                *mask |= 1 << pin;
                *level |= high << pin;
            }
            if *pupdr != before {
                port.gpio.pupdr().write_value(pac::gpio::regs::Pupdr(*pupdr));
            }
        }
        for (port, (mask, level)) in PORTS.iter().zip(levels) {
            while port.gpio.idr().read().0 & mask != level {}
        }
    }

    /// Clock the levels in `bus` in. The edges of the pulls are slow enough to clock twice. So the
    /// pin is an output while its level changes, when the DCMIPP doesn't see it, and the pull then
    /// holds the level.
    fn clock(&mut self, bus: u32) {
        self.set(bus);
        for high in [true, false] {
            let (gpio, pin) = CLOCK;
            gpio.bsrr()
                .write(|w| if high { w.set_bs(pin, true) } else { w.set_br(pin, true) });
            gpio.pupdr().modify(|w| {
                w.set_pupdr(
                    pin,
                    if high {
                        vals::Pupdr::PullUp
                    } else {
                        vals::Pupdr::PullDown
                    },
                )
            });
            gpio.moder().modify(|w| w.set_moder(pin, vals::Moder::Output));
            while (gpio.idr().read().idr(pin) == vals::Idr::High) != high {}
            cortex_m::asm::delay(50);
            gpio.moder().modify(|w| w.set_moder(pin, vals::Moder::Alternate));
            cortex_m::asm::delay(50);
        }
    }

    /// Set the format of the interface. It then misses the next frame.
    fn set_format(&mut self, format: Prformat) {
        let prcr = pac::DCMIPP.prcr();
        prcr.write(|w| {
            w.set_format(format);
            w.set_vspol(true);
            w.set_hspol(true);
            w.set_pckpol(true);
        });
        prcr.modify(|w| w.set_enable(true));
        self.format = format;
        self.frame(picture);
    }

    /// Send a frame of `W` x `H` pixels.
    fn frame(&mut self, pixel: fn(usize, usize) -> Pixel) {
        let cycles = match self.format {
            Prformat::Rgb888 => 3,
            _ => 1,
        };
        let blank = |sensor: &mut Self| {
            for _ in 0..200 {
                sensor.clock(VSYNC | HSYNC);
            }
        };
        blank(self);
        for y in 0..H {
            for x in 0..W {
                for c in &pixel(x, y)[..cycles] {
                    self.clock(*c as u32);
                }
            }
            for _ in 0..40 {
                self.clock(HSYNC);
            }
        }
        blank(self);
    }
}

#[repr(align(32))]
struct Aligned([u8; W * H * 4]);

struct Rig {
    sensor: Sensor,
    pipe1: Pipe1<'static, DCMIPP>,
    pipe2: Pipe2<'static, DCMIPP>,
    out1: &'static mut Aligned,
    out2: &'static mut Aligned,
    checks: usize,
    failed: usize,
}

impl Rig {
    /// Capture a frame of the sensor on both pipes.
    async fn capture(&mut self, pixel: fn(usize, usize) -> Pixel) {
        let limit = Duration::from_millis(100);
        self.out1.0.fill(0x5a);
        self.out2.0.fill(0x5a);
        let (a, b, ()) = join3(
            with_timeout(limit, self.pipe1.capture(&mut self.out1.0)),
            with_timeout(limit, self.pipe2.capture(&mut self.out2.0)),
            async {
                yield_now().await;
                self.sensor.frame(pixel);
            },
        )
        .await;
        defmt::assert_eq!(a, Ok(Ok(())));
        defmt::assert_eq!(b, Ok(Ok(())));
    }

    /// Capture `picture` as RGB with the settings the pipes have.
    async fn rgb(&mut self) {
        self.capture(picture).await;
    }

    /// Compare the RGB image of `w` x `h` pixels that Pipe1 (or 2) wrote with `expected`.
    fn check(
        &mut self,
        what: &str,
        pipe: usize,
        (w, h): (usize, usize),
        limit: u8,
        expected: impl Fn(usize, usize) -> Pixel,
    ) {
        let out = if pipe == 1 { &self.out1.0 } else { &self.out2.0 };
        let mut worst = 0;
        let mut at = (0, 0, [0; 3], [0; 3]);
        for y in 0..h {
            for x in 0..w {
                // In memory it's B, G, R.
                let p = &out[y * W * 3 + x * 3..];
                let got = [p[2], p[1], p[0]];
                let want = expected(x, y);
                for (g, e) in got.iter().zip(want) {
                    if g.abs_diff(e) > worst {
                        worst = g.abs_diff(e);
                        at = (x, y, got, want);
                    }
                }
            }
        }
        // Not a pixel more, but for the end of the last 32-bit word.
        let end = &out[(h - 1) * W * 3 + (w * 3).next_multiple_of(4)..];
        let more = end[..32].iter().any(|&b| b != 0x5a);
        let (x, y, got, want) = at;
        if worst > limit || more {
            error!("{}: {} for {} at {}, {}, more: {}", what, got, want, x, y, more);
            self.failed += 1;
        }
        self.checks += 1;
    }

    fn expect<V: PartialEq + defmt::Format>(&mut self, what: &str, got: V, want: V) {
        if got != want {
            error!("{}: {} for {}", what, got, want);
            self.failed += 1;
        }
        self.checks += 1;
    }
}

/// The picture: slopes, and a blue that jumps from pixel to pixel.
fn picture(x: usize, y: usize) -> Pixel {
    [(x * 8 + y % 8) as u8, (255 - y * 14 - x) as u8, (x * 37 + y * 91) as u8]
}

/// Pipe1 as it is, but for what `set` changes.
fn pipe1_config(set: impl FnOnce(&mut Pipe1Config)) -> Pipe1Config {
    let mut config = Pipe1Config::new(InputSource::Parallel, PixelFormat::Rgb888, (W * 3) as u16);
    set(&mut config);
    config
}

/// Pipe2 as it is, but for what `set` changes.
fn pipe2_config(set: impl FnOnce(&mut Pipe2Config)) -> Pipe2Config {
    let mut config = Pipe2Config::new(InputSource::Parallel, PixelFormat::Rgb888, (W * 3) as u16);
    set(&mut config);
    config
}

fn round(v: f32) -> i32 {
    libm::roundf(v) as i32
}

fn clamp(v: f32, (low, high): (u8, u8)) -> u8 {
    round(v).clamp(low as i32, high as i32) as u8
}

fn matrix(m: &ColorMatrix, p: Pixel) -> Pixel {
    let ranges = match m.clamp {
        Clamp::Full => [(0, 255); 3],
        Clamp::Rgb => [(16, 235); 3],
        Clamp::Yuv => [(16, 240), (16, 235), (16, 240)],
    };
    [0, 1, 2].map(|n| {
        let c = m.coeffs[n];
        let v = c[0] * p[0] as f32 + c[1] * p[1] as f32 + c[2] * p[2] as f32 + m.offsets[n];
        clamp(v, ranges[n])
    })
}

/// The gamma, from the way-points in RM0486.
fn gamma(v: u8) -> u8 {
    let points = [
        (0, 0),
        (4, 39),
        (8, 53),
        (16, 72),
        (32, 99),
        (64, 136),
        (128, 186),
        (256, 256),
    ];
    let n = points.iter().rposition(|p| p.0 <= v as i32).unwrap();
    let ((x0, y0), (x1, y1)) = (points[n], points[n + 1]);
    clamp(
        y0 as f32 + (v as i32 - x0) as f32 * (y1 - y0) as f32 / (x1 - x0) as f32,
        (0, 255),
    )
}

fn luma(p: Pixel) -> u32 {
    (p[0] as u32 + 2 * p[1] as u32 + p[2] as u32) / 4
}

fn contrast(lut: &[u8; 9], p: Pixel) -> Pixel {
    let points = [0, 16, 32, 48, 64, 96, 128, 192, 256];
    let l = luma(p);
    let n = points.iter().rposition(|&p| p <= l).unwrap();
    let (a, b) = (lut[n] as f32, lut[n + 1] as f32);
    let factor = a + (b - a) * (l - points[n]) as f32 / (points[n + 1] - points[n]) as f32;
    p.map(|c| clamp(c as f32 * factor / 16.0, (0, 255)))
}

/// The blocks that work pixel by pixel.
async fn pixels(rig: &mut Rig) {
    rig.pipe1.configure(&pipe1_config(|_| ()));
    rig.pipe2.configure(&pipe2_config(|_| ()));
    rig.rgb().await;
    rig.check("nothing", 1, (W, H), 0, picture);
    rig.check("nothing, Pipe2", 2, (W, H), 0, picture);

    let level = BlackLevel { r: 10, g: 40, b: 100 };
    rig.pipe1.set_black_level(Some(level));
    rig.rgb().await;
    let black = |x, y| {
        let [r, g, b] = picture(x, y);
        [
            r.saturating_sub(level.r),
            g.saturating_sub(level.g),
            b.saturating_sub(level.b),
        ]
    };
    rig.check("black level", 1, (W, H), 0, black);
    rig.check("black level, Pipe2", 2, (W, H), 0, black);
    rig.pipe1.set_black_level(None);

    for g in [[1.0, 1.0, 1.0], [1.5, 0.5, 2.0], [0.1, 3.3, 7.9], [0.0, 100.0, 255.0]] {
        rig.pipe1.set_exposure(Some(RgbGains {
            r: g[0],
            g: g[1],
            b: g[2],
        }));
        rig.rgb().await;
        rig.check("exposure", 1, (W, H), 2, |x, y| {
            let p = picture(x, y);
            [0, 1, 2].map(|n| clamp(p[n] as f32 * g[n], (0, 255)))
        });
    }
    rig.pipe1.set_exposure(None);

    let mix = ColorMatrix {
        coeffs: [[1.5, -0.25, -0.25], [0.0, 0.25, 0.75], [-1.0, 3.5, 0.0]],
        offsets: [-20.0, 30.0, -300.0],
        clamp: Clamp::Full,
    };
    for (what, m) in [
        ("identity matrix", ColorMatrix::IDENTITY),
        ("matrix", mix),
        (
            "matrix to RGB range",
            ColorMatrix {
                clamp: Clamp::Rgb,
                ..mix
            },
        ),
        (
            "matrix to YUV range",
            ColorMatrix {
                clamp: Clamp::Yuv,
                ..mix
            },
        ),
        ("YUV601_TO_RGB", ColorMatrix::YUV601_TO_RGB),
        ("YUV709_FULL_TO_RGB", ColorMatrix::YUV709_FULL_TO_RGB),
    ] {
        rig.pipe1.set_color_matrix(m);
        rig.rgb().await;
        rig.check(what, 1, (W, H), 2, |x, y| matrix(&m, picture(x, y)));
    }
    rig.pipe1.set_color_gains(ChannelGains {
        r: 0.5,
        g: 1.25,
        b: 2.0,
    });
    rig.rgb().await;
    rig.check("colour gains", 1, (W, H), 1, |x, y| {
        let [r, g, b] = picture(x, y).map(f32::from);
        [r * 0.5, g * 1.25, b * 2.0].map(|v| clamp(v, (0, 255)))
    });
    rig.pipe1.disable_color_matrix();

    for lut in [
        [16; 9],
        [32, 32, 32, 27, 23, 20, 18, 17, 16],
        [0, 8, 63, 4, 40, 10, 30, 2, 16],
    ] {
        rig.pipe1.set_contrast(Some(lut));
        rig.rgb().await;
        rig.check("contrast", 1, (W, H), 8, |x, y| contrast(&lut, picture(x, y)));
    }
    rig.pipe1.set_contrast(None);

    rig.pipe1.set_gamma_enable(true);
    rig.rgb().await;
    rig.check("gamma", 1, (W, H), 1, |x, y| picture(x, y).map(gamma));
    rig.check("no gamma on Pipe2", 2, (W, H), 0, picture);
    rig.pipe1.set_gamma_enable(false);
    rig.pipe2.set_gamma_enable(true);
    rig.rgb().await;
    rig.check("no gamma on Pipe1", 1, (W, H), 0, picture);
    rig.check("gamma on Pipe2", 2, (W, H), 1, |x, y| picture(x, y).map(gamma));
    rig.pipe2.set_gamma_enable(false);

    // The packer doesn't mind that it's YUV.
    for (what, m) in [
        ("RGB_TO_YUV601", ColorMatrix::RGB_TO_YUV601),
        ("RGB_TO_YUV601_FULL", ColorMatrix::RGB_TO_YUV601_FULL),
        ("RGB_TO_YUV709", ColorMatrix::RGB_TO_YUV709),
        ("RGB_TO_YUV709_FULL", ColorMatrix::RGB_TO_YUV709_FULL),
    ] {
        rig.pipe1.set_yuv_conversion(Some(m));
        rig.rgb().await;
        rig.check(what, 1, (W, H), 2, |x, y| matrix(&m, picture(x, y)));
        rig.check("RGB on Pipe2", 2, (W, H), 0, picture);
    }
    rig.pipe1.set_yuv_conversion(None);
}

/// The blocks that change the size.
async fn sizes(rig: &mut Rig) {
    let removal = |first, keep| pipe1_config(|c| c.line_removal = Some(LineRemoval { first, keep }));
    rig.pipe1.configure(&removal(3, Some(10)));
    rig.rgb().await;
    rig.check("lines 3 to 12", 1, (W, 10), 0, |x, y| picture(x, y + 3));
    rig.pipe1.configure(&removal(7, None));
    rig.rgb().await;
    rig.check("lines from 7", 1, (W, H - 7), 0, |x, y| picture(x, y + 7));

    let by = |horizontal, vertical| Some(DecimationConfig { horizontal, vertical });
    for (d, dx, dy) in [
        (by(Decimate::By2, Decimate::All), 2, 1),
        (by(Decimate::All, Decimate::By4), 1, 4),
        (by(Decimate::By8, Decimate::By2), 8, 2),
        (by(Decimate::By4, Decimate::By8), 4, 8),
    ] {
        let size = (W / dx, H / dy);
        rig.pipe1.configure(&pipe1_config(|c| c.input_decimation = d));
        rig.rgb().await;
        rig.check("input decimation", 1, size, 0, |x, y| picture(x * dx, y * dy));
        rig.check("input decimation, Pipe2", 2, size, 0, |x, y| picture(x * dx, y * dy));

        rig.pipe1.configure(&pipe1_config(|c| c.decimation = d));
        rig.rgb().await;
        rig.check("decimation", 1, size, 0, |x, y| picture(x * dx, y * dy));
        rig.check("no decimation on Pipe2", 2, (W, H), 0, picture);

        rig.pipe1.configure(&pipe1_config(|_| ()));
        rig.pipe2.configure(&pipe2_config(|c| c.decimation = d));
        rig.rgb().await;
        rig.check("no decimation on Pipe1", 1, (W, H), 0, picture);
        rig.check("decimation on Pipe2", 2, size, 0, |x, y| picture(x * dx, y * dy));
        rig.pipe2.configure(&pipe2_config(|_| ()));
    }

    // Crop, then decimate, then downsize.
    let crop = CropConfig {
        origin: (5, 1),
        size: (24, 13),
    };
    let decimation = by(Decimate::By2, Decimate::By2);
    let mut config = pipe1_config(|c| {
        c.crop = Some(crop);
        c.decimation = decimation;
    });
    rig.pipe1.configure(&config);
    rig.rgb().await;
    rig.check("crop and decimation", 1, (12, 7), 0, |x, y| {
        picture(5 + 2 * x, 1 + 2 * y)
    });
    // The buffer has to hold what comes out of the decimation, not of the crop.
    let short = &mut rig.out1.0[..7 * W * 3 - 1];
    let r = with_timeout(Duration::from_millis(1), rig.pipe1.capture(short)).await;
    rig.expect("buffer too small", r, Ok(Err(Error::BufferTooSmall)));
    let enough = &mut rig.out1.0[..7 * W * 3];
    let r = with_timeout(Duration::from_millis(1), rig.pipe1.capture(enough)).await;
    rig.expect("buffer large enough", r, Err(TimeoutError));

    config.crop = Some(CropConfig { size: (24, 12), ..crop });
    config.downsize = Some(DownsizeConfig {
        input: (12, 6),
        output: (6, 3),
    });
    rig.pipe1.configure(&config);
    rig.rgb().await;
    rig.check("crop, decimation, downsize", 1, (6, 3), 2, |x, y| {
        let p = [(0, 0), (1, 0), (0, 1), (1, 1)].map(|(i, j)| picture(5 + 2 * (2 * x + i), 1 + 2 * (2 * y + j)));
        [0, 1, 2].map(|n| (p.iter().map(|p| p[n] as u32).sum::<u32>() / 4) as u8)
    });
    rig.pipe1.configure(&pipe1_config(|_| ()));
}

/// The outlines of regions.
async fn regions(rig: &mut Rig) {
    static REGIONS: [Region; 2] = [
        Region {
            origin: (2, 3),
            size: (8, 5),
            color: [255, 0, 0],
        },
        Region {
            origin: (20, 1),
            size: (4, 6),
            color: [85, 170, 255],
        },
    ];
    let draw = |regions: &'static [Region], line: usize| {
        move |x: usize, y: usize| {
            for r in regions {
                // Within a rectangle that starts `inset` pixels into the outline.
                let within = |inset: usize, extra: usize| {
                    let from = (r.origin.0 as usize + inset, r.origin.1 as usize + inset);
                    let to = (from.0 + r.size.0 as usize + extra, from.1 + r.size.1 as usize + extra);
                    (from.0..to.0).contains(&x) && (from.1..to.1).contains(&y)
                };
                if within(0, 2 * line) && !within(line, 0) {
                    return r.color;
                }
            }
            picture(x, y)
        }
    };
    for (width, line) in [(LineWidth::Px1, 1), (LineWidth::Px2, 2), (LineWidth::Px4, 4)] {
        rig.pipe1.set_regions(&REGIONS, width);
        rig.pipe2.set_regions(&REGIONS[1..], width);
        rig.rgb().await;
        rig.check("regions", 1, (W, H), 0, draw(&REGIONS, line));
        rig.check("regions on Pipe2", 2, (W, H), 0, draw(&REGIONS[1..], line));
    }
    rig.pipe1.set_regions(&[], LineWidth::Px1);
    rig.pipe2.set_regions(&[], LineWidth::Px1);
    rig.rgb().await;
    rig.check("no regions", 1, (W, H), 0, picture);
    rig.check("no regions, Pipe2", 2, (W, H), 0, picture);
}

/// The statistics of RGB frames.
async fn statistics(rig: &mut Rig) {
    let level = BlackLevel { r: 20, g: 20, b: 20 };
    rig.pipe1.set_black_level(Some(level));
    let window = CropConfig {
        origin: (3, 2),
        size: (20, 11),
    };
    for window in [None, Some(window)] {
        rig.pipe1.set_statistics_window(window);
        let ((x0, y0), (w, h)) = window.map_or(((0, 0), (W as u16, H as u16)), |w| (w.origin, w.size));
        let sum = |f: &dyn Fn(Pixel) -> u32| {
            let mut sum = 0;
            for y in y0 as usize..(y0 + h) as usize {
                for x in x0 as usize..(x0 + w) as usize {
                    sum += f(picture(x, y));
                }
            }
            sum
        };

        for (range, low, high) in [
            (StatRange::All, 0, 256),
            (StatRange::Within16, 16, 240),
            (StatRange::Within32, 32, 224),
            (StatRange::Within64, 64, 192),
        ] {
            for (post, sources) in [
                (false, [StatSource::PreRed, StatSource::PreGreen, StatSource::PreBlue]),
                (true, [StatSource::PostRed, StatSource::PostGreen, StatSource::PostBlue]),
            ] {
                for n in 0..3 {
                    rig.pipe1
                        .set_statistics(n, Some((sources[n], StatMode::Average(range))));
                }
                rig.rgb().await;
                let got = rig.pipe1.statistics();
                let want = [0, 1, 2].map(|n| {
                    let f = |p: Pixel| {
                        let v = p[n].saturating_sub(if post { 20 } else { 0 }) as u32;
                        if v >= low && v < high { v } else { 0 }
                    };
                    sum(&f) / 256
                });
                rig.expect("average", got, want);
            }
        }

        for (source, post) in [(StatSource::PreLuma, false), (StatSource::PostLuma, true)] {
            for (bins, thresholds) in [
                (StatBins::Low, [4, 8, 16]),
                (StatBins::LowMid, [32, 64, 128]),
                (StatBins::HighMid, [128, 192, 224]),
                (StatBins::High, [240, 248, 252]),
            ] {
                for n in 0..3 {
                    rig.pipe1.set_statistics(n, Some((source, StatMode::Bins(bins))));
                }
                rig.rgb().await;
                let got = rig.pipe1.statistics();
                let below = matches!(bins, StatBins::Low | StatBins::LowMid);
                let want = thresholds.map(|t| {
                    sum(&|p| {
                        let p = if post { p.map(|c| c.saturating_sub(20)) } else { p };
                        ((luma(p) < t) == below) as u32
                    })
                });
                rig.expect("luma bins", got, want);
            }
        }
    }
    rig.pipe1.set_black_level(None);
    rig.pipe1.enable_rgb_stats(W as u16, H as u16);
    rig.rgb().await;
    let sums = [0, 1, 2].map(|n| (0..W * H).map(|i| picture(i % W, i / W)[n] as u32).sum::<u32>() / 256);
    rig.expect("means", rig.pipe1.read_rgb_means(), sums.into());
    for n in 0..3 {
        rig.pipe1.set_statistics(n, None);
    }
}

/// A flat colour in raw Bayer, RGGB.
fn bayer(x: usize, y: usize) -> Pixel {
    let c = match (x % 2, y % 2) {
        (0, 0) => FLAT[0],
        (1, 1) => FLAT[2],
        _ => FLAT[1],
    };
    [c, 0, 0]
}

const FLAT: Pixel = [200, 120, 50];

/// The same with 4 bad pixels.
fn bad_bayer(x: usize, y: usize) -> Pixel {
    if y % 4 == 1 && x == 11 {
        [250, 0, 0]
    } else {
        bayer(x, y)
    }
}

/// The blocks for raw Bayer.
async fn raw(rig: &mut Rig) {
    rig.sensor.set_format(Prformat::Raw8);
    let all = StatMode::Average(StatRange::All);
    for (n, s) in [StatSource::PreRed, StatSource::PreGreen, StatSource::PreBlue]
        .into_iter()
        .enumerate()
    {
        rig.pipe1.set_statistics(n, Some((s, all)));
    }

    // Another pattern is the picture a pixel or a line further.
    for (pattern, sent) in [
        (BayerPattern::Rggb, bayer as fn(usize, usize) -> Pixel),
        (BayerPattern::Grbg, |x, y| bayer(x + 1, y)),
        (BayerPattern::Gbrg, |x, y| bayer(x, y + 1)),
        (BayerPattern::Bggr, |x, y| bayer(x + 1, y + 1)),
    ] {
        rig.pipe1.configure(&pipe1_config(|c| c.demosaic = Some(pattern)));
        for [edge, line_h, line_v, peak] in [[7; 4], [6, 4, 4, 2], [0; 4]] {
            rig.pipe1.set_demosaic_filters(DemosaicFilters {
                edge,
                line_h,
                line_v,
                peak,
            });
            rig.capture(sent).await;
            rig.check("demosaicing", 1, (W, H), 0, |_, _| FLAT);
            let n = (W * H / 4) as u32;
            let [r, g, b] = FLAT.map(u32::from);
            let want = [n * r / 256, 2 * n * g / 256, n * b / 256];
            rig.expect("raw average", rig.pipe1.statistics(), want);
        }
    }

    rig.pipe1
        .configure(&pipe1_config(|c| c.demosaic = Some(BayerPattern::Rggb)));
    rig.pipe1.set_bad_pixel_removal(Some(3));
    rig.capture(bad_bayer).await;
    rig.check("bad pixels", 1, (W, H), 0, |_, _| FLAT);
    rig.expect("bad pixels", rig.pipe1.bad_pixel_count(), 4);
    rig.pipe1.set_bad_pixel_removal(None);
    rig.capture(bad_bayer).await;
    rig.expect("no bad pixel removal", rig.pipe1.bad_pixel_count(), 0);
    // In B, G, R.
    rig.expect("bad pixel", rig.out1.0[(W + 11) * 3], 250);

    rig.pipe1.configure(&pipe1_config(|c| {
        c.demosaic = Some(BayerPattern::Rggb);
        c.input_decimation = Some(DecimationConfig {
            horizontal: Decimate::By2,
            vertical: Decimate::By4,
        });
    }));
    rig.capture(bayer).await;
    rig.check("raw decimation", 1, (W / 2, H / 4), 0, |_, _| FLAT);
}

#[embassy_executor::main(executor = "common::Executor", entry = "cortex_m_rt::entry")]
async fn main(_spawner: Spawner) {
    let p: embassy_stm32::Peripherals = init();
    static OUT: ConstStaticCell<[Aligned; 2]> = ConstStaticCell::new([const { Aligned([0; W * H * 4]) }; 2]);
    let [out1, out2] = OUT.take();

    let (_, pipe1, pipe2) = Dcmipp::new(p.DCMIPP, irqs!(DCMIPP)).split();
    let mut rig = Rig {
        sensor: Sensor::new(),
        pipe1,
        pipe2,
        out1,
        out2,
        checks: 0,
        failed: 0,
    };
    pixels(&mut rig).await;
    sizes(&mut rig).await;
    regions(&mut rig).await;
    statistics(&mut rig).await;
    raw(&mut rig).await;
    info!("{} checks, {} failed", rig.checks, rig.failed);
    defmt::assert_eq!(rig.failed, 0);

    info!("Test OK");
    cortex_m::asm::bkpt();
}
