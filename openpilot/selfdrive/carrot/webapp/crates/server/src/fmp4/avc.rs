//! Normalize Annex B (CNV2) and length-prefixed AVC to avc1 samples.
use super::{Result, colour};

pub(super) const MAX_FRAME: usize = 8 * 1024 * 1024;
const MAX_CONFIG: usize = 64 * 1024;
const MAX_UNITS: usize = 4096;

#[derive(PartialEq)]
pub(crate) struct Config {
    pub width: u16,
    pub height: u16,
    pub record: Vec<u8>,
    pub mime: String,
    /// Primaries, transfer and matrix of a full range picture.
    pub(super) colour: Option<[u8; 3]>,
    framing: Framing,
}

#[derive(Clone, Copy, PartialEq)]
enum Framing {
    AnnexB,
    Length(usize),
}

impl Config {
    pub(crate) fn parse(bytes: &[u8], width: u16, height: u16) -> Result<Self> {
        Self::read(bytes, width, height, None)
    }

    /// For the car's cameras, whose full range the encoder does not mention.
    pub(crate) fn camera(bytes: &[u8], width: u16, height: u16) -> Result<Self> {
        Self::read(bytes, width, height, Some(colour::CAMERA))
    }

    fn read(bytes: &[u8], width: u16, height: u16, colour: Option<[u8; 3]>) -> Result<Self> {
        if bytes.is_empty() || bytes.len() > MAX_CONFIG || width == 0 || height == 0 {
            return Err("invalid AVC configuration");
        }
        let mut sps = Vec::new();
        let mut pps = Vec::new();
        let framing;
        let mut extension = &[][..];
        if bytes[0] == 1 {
            // AVCDecoderConfigurationRecord. Read samples with the declared
            // length width, but always write four-byte lengths to the browser.
            if bytes.len() < 7 || bytes[4] & 3 == 2 {
                return Err("invalid avcC header");
            }
            framing = Framing::Length(usize::from(bytes[4] & 3) + 1);
            let mut rest = &bytes[6..];
            for _ in 0..bytes[5] & 31 {
                sps.push(read_unit(&mut rest, 2)?);
            }
            let (&count, mut rest) = rest.split_first().ok_or("missing PPS count")?;
            for _ in 0..count {
                pps.push(read_unit(&mut rest, 2)?);
            }
            if !rest.is_empty() {
                extension = rest;
                let (&count, mut rest) = rest
                    .get(3..)
                    .and_then(|s| s.split_first())
                    .ok_or("invalid avcC extension")?;
                for _ in 0..count {
                    read_unit(&mut rest, 2)?;
                }
                if !rest.is_empty() {
                    return Err("trailing avcC data");
                }
            }
        } else {
            framing = if bytes.starts_with(&[0, 0, 1]) || bytes.starts_with(&[0, 0, 0, 1]) {
                Framing::AnnexB
            } else {
                Framing::Length(4)
            };
            framing.visit(bytes, |unit| {
                match unit[0] & 31 {
                    7 => sps.push(unit),
                    8 => pps.push(unit),
                    6 | 9 => (),
                    _ => return Err("unexpected AVC configuration unit"),
                }
                Ok(())
            })?;
        }
        if sps.is_empty()
            || sps.len() > 31
            || pps.is_empty()
            || pps.len() > 255
            || sps.iter().any(|u| u.len() < 5 || u[0] & 0x9f != 7)
            || pps.iter().any(|u| u.len() < 2 || u[0] & 0x9f != 8)
        {
            return Err("invalid AVC parameter sets");
        }
        let first = sps[0];
        let mime = format!(
            r#"video/mp4; codecs="avc1.{:02X}{:02X}{:02X}""#,
            first[1], first[2], first[3]
        );
        let mut record = vec![1, first[1], first[2], first[3], 0xff];
        for (prefix, sets) in [(0xe0, sps), (0, pps)] {
            record.push(prefix | sets.len() as u8);
            for unit in sets {
                let described = colour
                    .filter(|_| prefix != 0)
                    .and_then(|_| colour::describe(unit));
                let unit = described.as_deref().unwrap_or(unit);
                let len = u16::try_from(unit.len()).map_err(|_| "oversize AVC parameter set")?;
                record.extend_from_slice(&len.to_be_bytes());
                record.extend_from_slice(unit);
            }
        }
        record.extend_from_slice(extension);
        Ok(Self {
            width,
            height,
            record,
            mime,
            colour,
            framing,
        })
    }

    pub(super) fn append_sample(
        &self,
        payload: &[u8],
        keyframe: bool,
        out: &mut Vec<u8>,
    ) -> Result<()> {
        let mut picture = false;
        self.framing.visit(payload, |unit| {
            match unit[0] & 31 {
                7 | 8 => return Ok(()), // parameter sets live in avcC
                1 | 5 => {
                    if (unit[0] & 31 == 5) != keyframe || unit.len() < 2 {
                        return Err("invalid AVC slice or keyframe flag");
                    }
                    picture = true;
                }
                6 | 9..=12 => (),
                _ => return Err("unsupported AVC unit"),
            }
            out.extend_from_slice(&(unit.len() as u32).to_be_bytes());
            out.extend_from_slice(unit);
            Ok(())
        })?;
        if !picture {
            return Err("missing AVC picture");
        }
        Ok(())
    }
}

fn read_unit<'a>(bytes: &mut &'a [u8], width: usize) -> Result<&'a [u8]> {
    let (size, rest) = bytes.split_at_checked(width).ok_or("short AVC length")?;
    let size = size.iter().fold(0usize, |n, &b| (n << 8) | usize::from(b));
    let (unit, rest) = rest.split_at_checked(size).ok_or("short AVC unit")?;
    *bytes = rest;
    Ok(unit)
}

impl Framing {
    fn visit<'a>(
        self,
        mut bytes: &'a [u8],
        mut accept: impl FnMut(&'a [u8]) -> Result<()>,
    ) -> Result<()> {
        for _ in 0..MAX_UNITS {
            let unit = match self {
                Self::Length(width) => read_unit(&mut bytes, width)?,
                Self::AnnexB => {
                    let rest = bytes
                        .strip_prefix(&[0, 0, 0, 1])
                        .or_else(|| bytes.strip_prefix(&[0, 0, 1]))
                        .ok_or("missing Annex B start code")?;
                    // The fourth prefix byte and trailing_zero_8bits are
                    // outside the NAL. Escaped 00 00 03 01 stays intact.
                    let end = rest
                        .windows(3)
                        .position(|p| p == [0, 0, 1])
                        .unwrap_or(rest.len());
                    bytes = &rest[end..];
                    let mut unit = &rest[..end];
                    while let Some(trimmed) = unit.strip_suffix(&[0]) {
                        unit = trimmed;
                    }
                    unit
                }
            };
            if unit.is_empty() || unit[0] & 0x80 != 0 {
                return Err("invalid AVC NAL header");
            }
            accept(unit)?;
            if bytes.is_empty() {
                return Ok(());
            }
        }
        Err("too many AVC units")
    }
}
