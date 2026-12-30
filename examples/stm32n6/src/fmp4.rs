//! A muxer for a live fragmented MP4 (ISO/IEC 14496-12) of H.264 video and PCM audio.
//!
//! The stream starts with an initialization segment, `ftyp` and `moov`. Then each video frame
//! makes a fragment of its own, `moof` and `mdat`, with the audio of the same time, so that a
//! player can show it as soon as it arrived.
//!
//! The video is an `avc1` track: the NAL units of the encoder's byte stream (Annex B), with their
//! length in front instead of a start code, and the parameter sets in the `avcC` box. The audio
//! is an `ipcm` track (ISO/IEC 23003-5): 16-bit little-endian samples, as they are.
//!
//! Both tracks have no gaps: a frame lasts until the next one is due by the clock, and the audio
//! is cut to match. So the stream keeps pace with the clock when the frame rate is a bit off, and
//! a frame that is missing makes the one after it last longer.

/// Ticks per second of the video track.
const VIDEO_TIMESCALE: u32 = 90_000;
const VIDEO_TRACK: u32 = 1;
const AUDIO_TRACK: u32 = 2;
/// The bounds of a frame's duration, in video ticks: 1/120 s to half a second.
const MIN_DURATION: u64 = VIDEO_TIMESCALE as u64 / 120;
const MAX_DURATION: u64 = VIDEO_TIMESCALE as u64 / 2;
/// The largest parameter set.
const MAX_PS: usize = 64;
/// The largest initialization segment, and more than a fragment's header.
pub const HEADER_LEN: usize = 1536;

const NAL_IDR: u8 = 5;
const NAL_SPS: u8 = 7;
const NAL_PPS: u8 = 8;
const NAL_AUD: u8 = 9;

/// The NAL units of an H.264 byte stream, without their start codes.
pub fn nals(data: &[u8]) -> impl Iterator<Item = &[u8]> {
    let mut at = start_code(data, 0).map(|i| i + 3);
    core::iter::from_fn(move || {
        let start = at?;
        let next = start_code(data, start);
        at = next.map(|i| i + 3);
        let mut nal = &data[start..next.unwrap_or(data.len())];
        // The zeros before the next start code. A NAL unit never ends with one.
        while let [rest @ .., 0] = nal {
            nal = rest;
        }
        Some(nal)
    })
    .filter(|nal| !nal.is_empty())
}

/// The NAL units that go into the samples of the video track: the slices, but not the parameter
/// sets, which are in the `avcC` box, nor the delimiters.
pub fn sample_nals(data: &[u8]) -> impl Iterator<Item = &[u8]> {
    nals(data).filter(|nal| !matches!(nal[0] & 0x1f, NAL_SPS | NAL_PPS | NAL_AUD))
}

/// Where the next 00 00 01 is in `data`, from `from`.
fn start_code(data: &[u8], from: usize) -> Option<usize> {
    let mut i = from + 2;
    while i < data.len() {
        match data[i] {
            0 => i += 1,
            1 if data[i - 1] == 0 && data[i - 2] == 0 => return Some(i - 2),
            _ => i += 3,
        }
    }
    None
}

/// Writes boxes into a buffer. Panics if it is too small.
struct Boxes<'a> {
    buf: &'a mut [u8],
    len: usize,
}

impl Boxes<'_> {
    fn bytes(&mut self, data: &[u8]) {
        self.buf[self.len..][..data.len()].copy_from_slice(data);
        self.len += data.len();
    }

    fn zeros(&mut self, n: usize) {
        self.buf[self.len..][..n].fill(0);
        self.len += n;
    }

    fn u8(&mut self, v: u8) {
        self.bytes(&[v]);
    }

    fn u16(&mut self, v: u16) {
        self.bytes(&v.to_be_bytes());
    }

    fn u32(&mut self, v: u32) {
        self.bytes(&v.to_be_bytes());
    }

    fn u64(&mut self, v: u64) {
        self.bytes(&v.to_be_bytes());
    }

    fn set_u32(&mut self, at: usize, v: u32) {
        self.buf[at..at + 4].copy_from_slice(&v.to_be_bytes());
    }

    /// A box of type `kind`, with what `content` writes.
    fn boxed(&mut self, kind: &[u8; 4], content: impl FnOnce(&mut Self)) {
        let start = self.len;
        self.u32(0);
        self.bytes(kind);
        content(self);
        self.set_u32(start, (self.len - start) as u32);
    }

    /// A box with a version and flags.
    fn full(&mut self, kind: &[u8; 4], version: u8, flags: u32, content: impl FnOnce(&mut Self)) {
        self.boxed(kind, |b| {
            b.u32((version as u32) << 24 | flags);
            content(b);
        });
    }

    /// The identity matrix of `mvhd` and `tkhd`.
    fn matrix(&mut self) {
        for v in [0x1_0000, 0, 0, 0, 0x1_0000, 0, 0, 0, 0x4000_0000] {
            self.u32(v);
        }
    }

    /// A `trak` box. `media_header` and `sample_entry` write the boxes that depend on the kind.
    fn track(
        &mut self,
        id: u32,
        timescale: u32,
        (width, height): (u16, u16),
        handler: &[u8; 4],
        media_header: impl FnOnce(&mut Self),
        sample_entry: impl FnOnce(&mut Self),
    ) {
        let audio = handler == b"soun";
        self.boxed(b"trak", |b| {
            // Enabled, and part of the movie.
            b.full(b"tkhd", 0, 3, |b| {
                b.zeros(8); // creation and modification time
                b.u32(id);
                b.zeros(4);
                b.u32(0); // duration: in the fragments
                b.zeros(8);
                b.u16(0); // layer
                b.u16(0); // alternate group
                b.u16(if audio { 0x100 } else { 0 }); // volume
                b.zeros(2);
                b.matrix();
                b.u32((width as u32) << 16);
                b.u32((height as u32) << 16);
            });
            b.boxed(b"mdia", |b| {
                b.full(b"mdhd", 0, 0, |b| {
                    b.zeros(8);
                    b.u32(timescale);
                    b.u32(0);
                    b.u16(0x55c4); // language: undetermined
                    b.u16(0);
                });
                b.full(b"hdlr", 0, 0, |b| {
                    b.zeros(4);
                    b.bytes(handler);
                    b.zeros(12);
                    b.u8(0); // name
                });
                b.boxed(b"minf", |b| {
                    media_header(b);
                    b.boxed(b"dinf", |b| {
                        b.full(b"dref", 0, 0, |b| {
                            b.u32(1);
                            b.full(b"url ", 0, 1, |_| {}); // in this file
                        });
                    });
                    b.boxed(b"stbl", |b| {
                        b.full(b"stsd", 0, 0, |b| {
                            b.u32(1);
                            sample_entry(b);
                        });
                        // The samples are in the fragments.
                        b.full(b"stts", 0, 0, |b| b.u32(0));
                        b.full(b"stsc", 0, 0, |b| b.u32(0));
                        b.full(b"stsz", 0, 0, |b| b.zeros(8));
                        b.full(b"stco", 0, 0, |b| b.u32(0));
                    });
                });
            });
        });
    }
}

/// A parameter set.
struct ParameterSet {
    data: [u8; MAX_PS],
    len: usize,
}

impl ParameterSet {
    fn new(nal: &[u8]) -> Option<Self> {
        let mut data = [0; MAX_PS];
        data.get_mut(..nal.len())?.copy_from_slice(nal);
        Some(Self { data, len: nal.len() })
    }

    fn get(&self) -> &[u8] {
        &self.data[..self.len]
    }
}

/// A fragment, whose header [`Muxer::fragment`] wrote.
pub struct Fragment {
    /// The bytes of the header.
    pub header_len: usize,
    /// The samples of audio per channel to write after the video.
    pub audio_frames: usize,
}

/// Why a frame can't go into the stream.
#[derive(Debug, PartialEq, Eq)]
pub enum Error {
    /// The parameter sets changed: this takes a new stream, with a new initialization segment.
    ParameterSets,
}

/// The state of a stream.
pub struct Muxer {
    sps: ParameterSet,
    pps: ParameterSet,
    size: (u16, u16),
    sample_rate: u32,
    channels: u16,
    sequence: u32,
    /// Where the next fragment starts, in video ticks and in audio samples per channel.
    video_time: u64,
    audio_time: u64,
}

impl Muxer {
    /// Start a stream with the byte stream `frame`, of `size`. `None` if it can't start with it:
    /// it takes an IDR frame, with its parameter sets.
    pub fn new(frame: &[u8], size: (u16, u16), sample_rate: u32, channels: u16) -> Option<Self> {
        let find = |kind| nals(frame).find(|nal| nal[0] & 0x1f == kind);
        find(NAL_IDR)?;
        Some(Self {
            sps: ParameterSet::new(find(NAL_SPS).filter(|sps| sps.len() >= 4)?)?,
            pps: ParameterSet::new(find(NAL_PPS)?)?,
            size,
            sample_rate,
            channels,
            sequence: 0,
            video_time: 0,
            audio_time: 0,
        })
    }

    /// Write the initialization segment to `buf`, and return its length.
    pub fn init_segment(&self, buf: &mut [u8; HEADER_LEN]) -> usize {
        let mut b = Boxes { buf, len: 0 };
        b.boxed(b"ftyp", |b| {
            b.bytes(b"iso6");
            b.u32(0);
            b.bytes(b"iso6mp41");
        });
        b.boxed(b"moov", |b| {
            b.full(b"mvhd", 0, 0, |b| {
                b.zeros(8);
                b.u32(1000); // timescale
                b.u32(0); // duration
                b.u32(0x1_0000); // rate
                b.u16(0x100); // volume
                b.zeros(10);
                b.matrix();
                b.zeros(24);
                b.u32(AUDIO_TRACK + 1); // next track ID
            });
            b.track(
                VIDEO_TRACK,
                VIDEO_TIMESCALE,
                self.size,
                b"vide",
                |b| b.full(b"vmhd", 0, 1, |b| b.zeros(8)),
                |b| self.avc1(b),
            );
            b.track(
                AUDIO_TRACK,
                self.sample_rate,
                (0, 0),
                b"soun",
                |b| b.full(b"smhd", 0, 0, |b| b.zeros(4)),
                |b| self.ipcm(b),
            );
            b.boxed(b"mvex", |b| {
                for track in [VIDEO_TRACK, AUDIO_TRACK] {
                    b.full(b"trex", 0, 0, |b| {
                        b.u32(track);
                        b.u32(1); // sample description
                        b.zeros(12); // the defaults are in the fragments
                    });
                }
            });
        });
        b.len
    }

    /// The sample entry of the video.
    fn avc1(&self, b: &mut Boxes) {
        b.boxed(b"avc1", |b| {
            b.zeros(6);
            b.u16(1); // data reference
            b.zeros(16);
            b.u16(self.size.0);
            b.u16(self.size.1);
            b.u32(0x48_0000); // 72 dpi
            b.u32(0x48_0000);
            b.zeros(4);
            b.u16(1); // frames per sample
            b.zeros(32); // compressor name
            b.u16(0x18); // depth
            b.u16(0xffff);
            b.boxed(b"avcC", |b| {
                let (sps, pps) = (self.sps.get(), self.pps.get());
                b.u8(1);
                b.bytes(&sps[1..4]); // profile, constraints, level
                b.u8(0xfc | 3); // lengths of 4 bytes
                b.u8(0xe0 | 1);
                b.u16(sps.len() as u16);
                b.bytes(sps);
                b.u8(1);
                b.u16(pps.len() as u16);
                b.bytes(pps);
                if matches!(sps[1], 100 | 110 | 122 | 144) {
                    b.u8(0xfc | 1); // 4:2:0
                    b.u8(0xf8); // 8 bits of luma
                    b.u8(0xf8); // and of chroma
                    b.u8(0); // no SPS extensions
                }
            });
        });
    }

    /// The sample entry of the audio.
    fn ipcm(&self, b: &mut Boxes) {
        b.boxed(b"ipcm", |b| {
            b.zeros(6);
            b.u16(1); // data reference
            b.zeros(8);
            b.u16(self.channels);
            b.u16(16); // bits
            b.zeros(4);
            b.u32(self.sample_rate << 16);
            b.full(b"pcmC", 0, 0, |b| {
                b.u8(1); // little-endian
                b.u8(16); // bits
            });
        });
    }

    /// Write the header of the fragment for the byte stream `frame`, captured `elapsed_us` after
    /// the first one, to `buf`. The next frame is due `interval_us` after it.
    ///
    /// After the header go the [`sample_nals`] of `frame`, each after its length in 4 bytes,
    /// big-endian, then `audio_frames` interleaved audio samples.
    pub fn fragment(
        &mut self,
        frame: &[u8],
        elapsed_us: u64,
        interval_us: u32,
        buf: &mut [u8; HEADER_LEN],
    ) -> Result<Fragment, Error> {
        let mut video_len = 0;
        let mut idr = false;
        for nal in nals(frame) {
            match nal[0] & 0x1f {
                NAL_SPS if nal != self.sps.get() => return Err(Error::ParameterSets),
                NAL_PPS if nal != self.pps.get() => return Err(Error::ParameterSets),
                NAL_SPS | NAL_PPS | NAL_AUD => {}
                kind => {
                    idr |= kind == NAL_IDR;
                    video_len += 4 + nal.len();
                }
            }
        }

        let due = (elapsed_us + interval_us as u64) * VIDEO_TIMESCALE as u64 / 1_000_000;
        let duration = due.saturating_sub(self.video_time).clamp(MIN_DURATION, MAX_DURATION);
        let video_end = self.video_time + duration;
        let audio_end = video_end * self.sample_rate as u64 / VIDEO_TIMESCALE as u64;
        let audio_frames = (audio_end - self.audio_time) as usize;
        let audio_frame_len = self.channels as usize * 2;

        self.sequence += 1;
        let mut b = Boxes { buf, len: 0 };
        let (mut video_offset, mut audio_offset) = (0, 0);
        b.boxed(b"moof", |b| {
            b.full(b"mfhd", 0, 0, |b| b.u32(self.sequence));
            b.boxed(b"traf", |b| {
                // The offsets are from the start of the moof box.
                b.full(b"tfhd", 0, 0x02_0000, |b| b.u32(VIDEO_TRACK));
                b.full(b"tfdt", 1, 0, |b| b.u64(self.video_time));
                // With an offset, and the duration, size and flags of the sample.
                b.full(b"trun", 0, 0x701, |b| {
                    b.u32(1);
                    video_offset = b.len;
                    b.u32(0);
                    b.u32(duration as u32);
                    b.u32(video_len as u32);
                    // Depends on no other sample, or on others and is no sync sample.
                    b.u32(if idr { 0x0200_0000 } else { 0x0101_0000 });
                });
            });
            b.boxed(b"traf", |b| {
                // The same duration, size and flags for all samples.
                b.full(b"tfhd", 0, 0x02_0038, |b| {
                    b.u32(AUDIO_TRACK);
                    b.u32(1);
                    b.u32(audio_frame_len as u32);
                    b.u32(0x0200_0000);
                });
                b.full(b"tfdt", 1, 0, |b| b.u64(self.audio_time));
                b.full(b"trun", 0, 1, |b| {
                    b.u32(audio_frames as u32);
                    audio_offset = b.len;
                    b.u32(0);
                });
            });
        });
        let data = b.len + 8;
        b.set_u32(video_offset, data as u32);
        b.set_u32(audio_offset, (data + video_len) as u32);
        b.u32((8 + video_len + audio_frames * audio_frame_len) as u32);
        b.bytes(b"mdat");

        self.video_time = video_end;
        self.audio_time = audio_end;
        Ok(Fragment {
            header_len: b.len,
            audio_frames,
        })
    }
}
