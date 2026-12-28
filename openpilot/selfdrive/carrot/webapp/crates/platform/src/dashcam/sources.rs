use super::{Catalog, Directory, Error};
use std::fs::{File, Metadata};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SourceKind {
    Video,
    Rlog,
    Qlog,
    Front,
    Wide,
    Driver,
}

#[derive(Debug)]
pub struct Source {
    pub file: File,
    pub name: &'static str,
    pub size: u64,
}

#[derive(Debug)]
pub struct Video {
    pub file: File,
    pub mp4: bool,
}

impl SourceKind {
    pub const ALL: [Self; 6] = [
        Self::Video,
        Self::Rlog,
        Self::Qlog,
        Self::Front,
        Self::Wide,
        Self::Driver,
    ];

    pub(super) fn names(self) -> &'static [&'static str] {
        match self {
            Self::Video => &["qcamera.mp4", "qcamera.ts"],
            Self::Rlog => &["rlog.zst", "rlog.bz2", "rlog"],
            Self::Qlog => &["qlog.zst", "qlog.bz2", "qlog"],
            Self::Front => &["fcamera.hevc", "fcamera.ts", "fcamera.mp4"],
            Self::Wide => &["ecamera.hevc", "ecamera.ts", "ecamera.mp4"],
            Self::Driver => &["dcamera.hevc"],
        }
    }

    pub(super) fn recording(self, dir: &Directory) -> Option<(&'static str, File, Metadata)> {
        self.names().iter().find_map(|&name| {
            let (file, metadata) = dir.open_regular(name).ok()?;
            (metadata.len() > 0).then_some((name, file, metadata))
        })
    }

    fn open(self, dir: &Directory) -> Option<Source> {
        let (name, file, metadata) = self.recording(dir)?;
        Some(Source {
            file,
            name,
            size: metadata.len(),
        })
    }
}

impl Catalog {
    pub fn source(&mut self, segment: &str, kind: SourceKind) -> Result<Source, Error> {
        let (dir, writers) = self.segment(segment)?;
        kind.open(&dir)
            .filter(|_| !writers.active(&dir))
            .ok_or(Error::Missing)
    }

    /// Pin the segment once and check for a live writer after opening the set.
    pub fn sources(&mut self, segment: &str) -> Result<Vec<(SourceKind, Source)>, Error> {
        let (dir, writers) = self.segment(segment)?;
        let sources = SourceKind::ALL
            .into_iter()
            .filter_map(|kind| kind.open(&dir).map(|source| (kind, source)))
            .collect();
        if writers.active(&dir) {
            return Err(Error::Missing);
        }
        Ok(sources)
    }

    pub fn video(&mut self, segment: &str) -> Result<Video, Error> {
        let source = self.source(segment, SourceKind::Video)?;
        Ok(Video {
            file: source.file,
            mp4: source.name == "qcamera.mp4",
        })
    }
}
