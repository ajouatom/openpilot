//! Single-track, low-latency video for the browser's media source, shared by the
//! route map and Carrot Vision. Each access unit is a complete picture in decode
//! order (no B-frame reordering) and gets its own moof/mdat.
mod avc;
mod colour;
#[cfg(test)]
pub(crate) mod samples;
#[cfg(test)]
mod tests;

type Result<T> = std::result::Result<T, &'static str>;
pub(crate) const TIMESCALE: u32 = 90_000;
const TRACK: u32 = 1;

pub(crate) use avc::Config;

/// Follows a source's own millisecond clock on a contiguous timeline.
#[derive(Default)]
pub(crate) struct Muxer {
    config: Option<Config>,
    clock: Clock,
}

#[derive(Default)]
struct Clock {
    sequence: u32,
    time: u64,
    last_ms: Option<u64>,
}

pub(crate) struct Fragment {
    pub init: Option<Vec<u8>>,
    pub mime: String,
    pub data: Vec<u8>,
    pub duration_ms: u32,
    pub keyframe: bool,
}

impl Muxer {
    pub(crate) fn initialized(&self) -> bool {
        self.clock.last_ms.is_some()
    }

    pub(crate) fn configure(&mut self, config: &[u8], width: u16, height: u16) -> Result<()> {
        let next = Config::parse(config, width, height).inspect_err(|_| {
            *self = Self::default();
        })?;
        if self.config.as_ref() != Some(&next) {
            self.clock = Clock::default();
            self.config = Some(next);
        }
        Ok(())
    }

    pub(crate) fn push(
        &mut self,
        payload: &[u8],
        source_ms: u64,
        keyframe: bool,
    ) -> Result<Option<Fragment>> {
        if self.clock.last_ms.is_none() && !keyframe {
            return Ok(None);
        }
        let config = self.config.as_ref().ok_or("missing AVC configuration")?;
        // Keep the MSE timeline contiguous even across source clock jumps.
        // As in the CNWB pipeline, the first or untimed frame gets 200 ms.
        let duration_ms = match self.clock.last_ms {
            Some(last) if last < source_ms => (source_ms - last).clamp(10, 250) as u32,
            _ => 200,
        };
        let duration = duration_ms * (TIMESCALE / 1000);
        let sequence = self.clock.sequence.wrapping_add(1);
        let time = self.clock.time;
        let data = match fragment(
            Vec::new(),
            config,
            sequence,
            time,
            duration,
            payload,
            keyframe,
        ) {
            Ok(data) => data,
            Err(error) => {
                self.clock = Clock::default();
                return Err(error);
            }
        };

        let init = self.clock.last_ms.is_none().then(|| initialization(config));
        self.clock = Clock {
            sequence,
            time: time + u64::from(duration),
            last_ms: Some(source_ms),
        };
        Ok(Some(Fragment {
            init,
            mime: config.mime.clone(),
            data,
            duration_ms,
            keyframe,
        }))
    }
}

/// One picture at an explicit place on the timeline, behind the caller's prefix.
pub(crate) fn fragment(
    mut out: Vec<u8>,
    config: &Config,
    sequence: u32,
    time: u64,
    duration: u32,
    payload: &[u8],
    keyframe: bool,
) -> Result<Vec<u8>> {
    if payload.len() > avc::MAX_FRAME {
        return Err("oversize AVC frame");
    }
    out.reserve(payload.len() + 256);
    let mut data = Mp4(out);
    let moof = data.begin(b"moof");
    data.fields(b"mfhd", &[0, sequence]);
    let traf = data.begin(b"traf");
    data.fields(b"tfhd", &[0x020000, TRACK]); // default-base-is-moof
    data.fields(b"tfdt", &[1 << 24, (time >> 32) as u32, time as u32]);
    let flags = if keyframe { 0x02000000 } else { 0x01010000 };
    let trun = data.0.len();
    // data offset, sample duration, sample size, sample flags
    data.fields(b"trun", &[0x701, 1, 0, duration, 0, flags]);
    data.end(traf);
    data.end(moof);
    let mdat = data.begin(b"mdat");
    let offset = data.0.len();
    config.append_sample(payload, keyframe, &mut data.0)?;
    data.end(mdat);
    data.patch(trun + 16, offset - moof);
    data.patch(trun + 24, data.0.len() - offset);
    Ok(data.0)
}

// All sizes are bounded by the input limits plus one prefix per NAL. Patch
// box lengths in place so even a large IDR is copied only once.
struct Mp4(Vec<u8>);

impl Mp4 {
    fn begin(&mut self, kind: &[u8; 4]) -> usize {
        let start = self.0.len();
        self.words(&[0]);
        self.0.extend_from_slice(kind);
        start
    }

    fn patch(&mut self, at: usize, value: usize) {
        self.0[at..at + 4].copy_from_slice(&(value as u32).to_be_bytes());
    }

    fn end(&mut self, start: usize) {
        self.patch(start, self.0.len() - start);
    }

    fn words(&mut self, values: &[u32]) {
        for value in values {
            self.0.extend_from_slice(&value.to_be_bytes());
        }
    }

    fn fields(&mut self, kind: &[u8; 4], values: &[u32]) {
        let start = self.begin(kind);
        self.words(values);
        self.end(start);
    }
}

pub(crate) fn initialization(config: &Config) -> Vec<u8> {
    const MATRIX: &[u32] = &[1 << 16, 0, 0, 0, 1 << 16, 0, 0, 0, 1 << 30];
    let width = u32::from(config.width);
    let height = u32::from(config.height);
    let mut out = Mp4(Vec::with_capacity(704 + config.record.len()));
    let ftyp = out.begin(b"ftyp");
    out.0.extend_from_slice(b"iso6\0\0\0\x01iso6isomavc1mp41");
    out.end(ftyp);
    let moov = out.begin(b"moov");
    let mvhd = out.begin(b"mvhd");
    out.words(&[0, 0, 0, TIMESCALE, 0, 1 << 16, 1 << 24, 0, 0]);
    out.words(MATRIX);
    out.words(&[0, 0, 0, 0, 0, 0, TRACK + 1]);
    out.end(mvhd);

    let trak = out.begin(b"trak");
    let tkhd = out.begin(b"tkhd");
    out.words(&[3, 0, 0, TRACK, 0, 0, 0, 0, 0, 0]);
    out.words(MATRIX);
    out.words(&[width << 16, height << 16]);
    out.end(tkhd);
    let mdia = out.begin(b"mdia");
    out.fields(b"mdhd", &[0, 0, 0, TIMESCALE, 0, 0x55c40000]); // und
    let hdlr = out.begin(b"hdlr");
    out.words(&[0, 0, u32::from_be_bytes(*b"vide"), 0, 0, 0]);
    out.0.extend_from_slice(b"VideoHandler\0");
    out.end(hdlr);
    let minf = out.begin(b"minf");
    out.fields(b"vmhd", &[1, 0, 0]);
    let dinf = out.begin(b"dinf");
    let dref = out.begin(b"dref");
    out.words(&[0, 1]);
    out.fields(b"url ", &[1]); // self-contained media
    out.end(dref);
    out.end(dinf);

    let stbl = out.begin(b"stbl");
    let stsd = out.begin(b"stsd");
    out.words(&[0, 1]);
    let avc1 = out.begin(b"avc1");
    out.words(&[0, 1, 0, 0, 0, 0, width << 16 | height]);
    out.words(&[72 << 16, 72 << 16, 0]);
    out.0.extend_from_slice(&1_u16.to_be_bytes()); // frame count
    out.0.extend_from_slice(&[0; 32]); // compressor name
    out.words(&[0x0018ffff]); // depth, pre-defined
    let avcc = out.begin(b"avcC");
    out.0.extend_from_slice(&config.record);
    out.end(avcc);
    if let Some(values) = config.colour {
        let colr = out.begin(b"colr");
        out.0.extend_from_slice(b"nclx");
        for value in values {
            out.0.extend_from_slice(&u16::from(value).to_be_bytes());
        }
        out.0.push(0x80); // full range
        out.end(colr);
    }
    out.end(avc1);
    out.end(stsd);
    out.fields(b"stts", &[0, 0]);
    out.fields(b"stsc", &[0, 0]);
    out.fields(b"stsz", &[0, 0, 0]);
    out.fields(b"stco", &[0, 0]);
    out.end(stbl);
    out.end(minf);
    out.end(mdia);
    out.end(trak);
    let mvex = out.begin(b"mvex");
    out.fields(b"trex", &[0, TRACK, 1, 0, 0, 0]);
    out.end(mvex);
    out.end(moov);
    out.0
}
