//! Bounded ISO-BMFF reads for the screen recorder's unfragmented MP4 files.
use std::fs::File;
use std::os::unix::fs::FileExt;

#[derive(Debug, Default)]
pub struct Info {
    pub duration_ms: Option<u64>,
    pub width: Option<u32>,
    pub height: Option<u32>,
    pub codec: Option<String>,
    pub fps: Option<f64>,
}

#[derive(Clone, Copy)]
struct Span<'a> {
    file: &'a File,
    start: u64,
    end: u64,
}

impl Span<'_> {
    fn read<const N: usize>(self, offset: u64) -> Option<[u8; N]> {
        let pos = self.start.checked_add(offset)?;
        if pos.checked_add(N as u64)? > self.end {
            return None;
        }
        let mut bytes = [0; N];
        self.file.read_exact_at(&mut bytes, pos).ok()?;
        Some(bytes)
    }

    fn u32(self, offset: u64) -> Option<u32> {
        Some(u32::from_be_bytes(self.read(offset)?))
    }

    // Bound sibling scans even in files consisting entirely of empty boxes.
    fn children(mut self) -> impl Iterator<Item = ([u8; 4], Self)> {
        (0..64).map_while(move |_| {
            let header = self.read::<8>(0)?;
            let kind = header[4..].try_into().ok()?;
            let (size, prefix) = match u32::from_be_bytes(header[..4].try_into().ok()?) {
                0 => return None, // Open-ended mdat while ffmpeg is writing.
                1 => (u64::from_be_bytes(self.read(8)?), 16),
                size => (u64::from(size), 8),
            };
            if size < prefix || size > self.end - self.start {
                return None;
            }
            let child = Self {
                start: self.start + prefix,
                end: self.start + size,
                ..self
            };
            self.start = child.end;
            Some((kind, child))
        })
    }

    fn find(self, name: &[u8; 4]) -> Option<Self> {
        self.children()
            .find(|(kind, _)| kind == name)
            .map(|(_, span)| span)
    }

    // mvhd and mdhd use the same version-dependent time fields.
    fn seconds(self) -> Option<f64> {
        let (scale, ticks) = match self.read::<1>(0)?[0] {
            0 => (
                self.u32(12)?,
                u64::from(self.u32(16).filter(|&n| n != u32::MAX)?),
            ),
            1 => (self.u32(20)?, u64::from_be_bytes(self.read(24)?)),
            _ => return None,
        };
        (scale != 0 && ticks != 0 && ticks != u64::MAX).then(|| ticks as f64 / f64::from(scale))
    }

    fn sample_entry(mut self) -> Option<([u8; 4], Self)> {
        if self.u32(4)? == 0 {
            return None;
        }
        self.start += 8; // FullBox flags and entry count
        self.children().next()
    }

    fn track_size(self) -> Option<(u32, u32)> {
        let offset = match self.read::<1>(0)?[0] {
            0 => 76,
            1 => 88,
            _ => return None,
        };
        let (w, h) = (self.u32(offset)? >> 16, self.u32(offset + 4)? >> 16);
        (w > 0 && h > 0).then_some((w, h))
    }
}

fn movie(file: &File) -> Option<Span<'_>> {
    Span {
        file,
        start: 0,
        end: file.metadata().ok()?.len(),
    }
    .find(b"moov")
    .filter(|span| span.end - span.start >= 8)
}

/// The recorder appends moov at close. This only checks its outer bounds.
pub fn finalized(file: &File) -> bool {
    movie(file).is_some()
}

pub fn inspect(file: &File) -> Option<Info> {
    let movie = movie(file)?;
    let (track, media) = movie
        .children()
        .filter(|(kind, _)| kind == b"trak")
        .take(8)
        .find_map(|(_, track)| {
            let media = track.find(b"mdia")?;
            (media.find(b"hdlr")?.read::<4>(8)? == *b"vide").then_some((track, media))
        })?;
    let seconds = media
        .find(b"mdhd")
        .and_then(Span::seconds)
        .or_else(|| movie.find(b"mvhd")?.seconds());
    let table = media.find(b"minf").and_then(|minf| minf.find(b"stbl"));
    let frames = table
        .and_then(|stbl| stbl.find(b"stsz")?.u32(8))
        .filter(|&n| n > 0);
    let entry = table.and_then(|stbl| stbl.find(b"stsd")?.sample_entry());
    let size = entry
        .and_then(|(_, sample)| {
            let dims = sample.u32(24)?;
            let (w, h) = (dims >> 16, dims & 0xffff);
            (w > 0 && h > 0).then_some((w, h))
        })
        .or_else(|| track.find(b"tkhd")?.track_size());
    let codec = entry.and_then(|(kind, _)| match &kind {
        b"avc1" | b"avc3" => Some("H.264".to_owned()),
        b"hev1" | b"hvc1" => Some("H.265".to_owned()),
        b"mp4v" => Some("MPEG-4".to_owned()),
        _ => None,
    });
    Some(Info {
        duration_ms: seconds.map(|s| (s * 1000.0).round() as u64),
        width: size.map(|(w, _)| w),
        height: size.map(|(_, h)| h),
        codec,
        fps: frames
            .zip(seconds)
            .map(|(n, s)| (f64::from(n) * 100.0 / s).round() / 100.0),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{Seek, Write};

    fn fixture(bytes: &[u8]) -> File {
        let path = std::env::temp_dir().join(format!("mp4-{:016x}", getrandom::u64().unwrap()));
        let mut file = File::create_new(&path).unwrap();
        std::fs::remove_file(path).unwrap();
        file.write_all(bytes).unwrap();
        file
    }

    fn atom(kind: &[u8; 4], body: &[u8]) -> Vec<u8> {
        let size = (8 + body.len() as u32).to_be_bytes();
        [size.as_slice(), kind, body].concat()
    }

    fn track(handler: &[u8; 4], fields: &[u8]) -> Vec<u8> {
        let mut media = atom(b"hdlr", &[&[0; 8][..], handler].concat());
        media.extend(fields);
        atom(b"trak", &atom(b"mdia", &media))
    }

    #[test]
    fn reads_video_after_audio_without_moving_cursor() {
        let mut timing = vec![0; 32];
        timing[0] = 1;
        timing[20..24].copy_from_slice(&1000_u32.to_be_bytes());
        timing[24..].copy_from_slice(&2500_u64.to_be_bytes());
        let mut visual = vec![0; 24];
        visual.extend([0x07, 0x80, 0x04, 0x38]);
        let mut entries = vec![0, 0, 0, 0, 0, 0, 0, 1];
        entries.extend(atom(b"avc1", &visual));
        let mut table = atom(b"stsd", &entries);
        table.extend(atom(b"stsz", &[0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 50]));
        let mut fields = atom(b"mdhd", &timing);
        fields.extend(atom(b"minf", &atom(b"stbl", &table)));
        let mut movie = track(b"soun", &[]);
        movie.extend(track(b"vide", &fields));
        let mut bytes = atom(b"mdat", b"moov");
        bytes.extend(atom(b"moov", &movie));
        let mut file = fixture(&bytes);
        assert!(finalized(&file));
        let info = inspect(&file).unwrap();
        assert_eq!(file.stream_position().unwrap(), bytes.len() as u64);
        assert_eq!((info.width, info.height), (Some(1920), Some(1080)));
        assert_eq!(info.codec.as_deref(), Some("H.264"));
        assert_eq!(info.duration_ms, Some(2500));
        assert_eq!(info.fps, Some(20.0));
    }

    #[test]
    fn missing_track_time_falls_back_to_movie_without_crossing_boxes() {
        let mut timing = vec![0; 12];
        timing.extend(1000_u32.to_be_bytes());
        timing.extend(350_u32.to_be_bytes());
        let mut movie = atom(b"mvhd", &timing);
        movie.extend(track(b"vide", &atom(b"mdhd", &[0; 12])));
        let mut bytes = b"\0\0\0\x01moov".to_vec();
        bytes.extend((16 + movie.len() as u64).to_be_bytes());
        bytes.extend(movie);
        let info = inspect(&fixture(&bytes)).unwrap();
        assert_eq!(info.duration_ms, Some(350));
        assert_eq!(info.width, None);
        assert_eq!(info.fps, None);
    }

    #[test]
    fn incomplete_or_embedded_movie_is_not_finalized() {
        let movie = atom(b"moov", &track(b"vide", &[]));
        for bytes in [
            atom(b"mdat", &movie),
            [b"\0\0\0\0mdat".as_slice(), &movie].concat(),
            movie[..movie.len() - 1].to_vec(),
            [b"\0\0\0\x01moov".as_slice(), &u64::MAX.to_be_bytes()].concat(),
            [atom(b"free", &[]).repeat(64), movie].concat(),
        ] {
            let file = fixture(&bytes);
            assert!(!finalized(&file));
            assert!(inspect(&file).is_none());
        }
    }
}
