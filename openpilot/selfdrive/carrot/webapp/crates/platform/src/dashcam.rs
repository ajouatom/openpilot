//! Logger catalog and cleanup. Only validated single components are opened
//! relative to pinned directories, including when returning recording handles.
pub mod cleanup;
mod download;
mod index;
pub mod mp4;
pub mod recordings;
mod snapshot;
mod sources;
#[cfg(test)]
mod tests;
mod upload;

use crate::Directory;
pub use download::{DownloadFile, DownloadPlan};
use index::{Index, Name};
pub use index::{segment_index, valid_segment};
use rustix::fs::{AtFlags, Dir, FileType, statat};
pub use sources::{Source, SourceKind, Video};
use std::path::{Path, PathBuf};
pub use upload::{UploadFile, UploadPlan, UploadSegment};

const SEGMENT_SECONDS: u64 = 60;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    Invalid,
    Missing,
    Unavailable,
}

#[derive(Debug)]
pub struct Page<T> {
    pub items: Vec<T>,
    pub total: usize,
    pub revision: String,
}

#[derive(Debug)]
pub struct Route {
    pub route: String,
    pub count: usize,
    pub start: u64,
    pub end: u64,
    pub cover: String,
    pub video: bool,
}

#[derive(Debug)]
pub struct Segment {
    pub segment: String,
    pub index: u32,
    pub start: u64,
    pub end: u64,
    pub video: bool,
}

pub struct Catalog {
    root: PathBuf,
    index: Option<Index>,
}

impl Catalog {
    pub fn new(root: PathBuf) -> Self {
        Self { root, index: None }
    }

    pub fn routes(&mut self, offset: usize, limit: usize) -> Result<Page<Route>, Error> {
        // loggerd creates realdata on demand. Never create it from a web request.
        let view = match self.view() {
            Err(Error::Missing) => {
                return Ok(Page {
                    items: Vec::new(),
                    total: 0,
                    revision: index::EMPTY_REVISION.into(),
                });
            }
            other => other?,
        };
        let total = view.groups().len();
        let items = view
            .groups()
            .skip(offset)
            .take(limit)
            .map(|(route, names)| route_info(&view.root, route, names))
            .collect();
        Ok(Page {
            items,
            total,
            revision: view.revision(),
        })
    }

    pub fn segments(
        &mut self,
        route: &str,
        offset: usize,
        limit: usize,
        descending: bool,
    ) -> Result<Page<Segment>, Error> {
        if !index::valid_route(route) {
            return Err(Error::Invalid);
        }
        let view = self.view()?;
        let names = view.route(route)?;
        let total = names.len();
        let from = offset.min(total);
        let to = from.saturating_add(limit).min(total);
        let (from, to) = if descending {
            (total - to, total - from)
        } else {
            (from, to)
        };

        // Always hydrate oldest first. A preceding segment seeds the duration
        // even when the short final recording is alone on a descending page.
        let mut previous_end = if from > 0 && from < to {
            inspect(&view.root, &names[from - 1]).end
        } else {
            0
        };
        let mut items = Vec::with_capacity(to - from);
        for i in from..to {
            let name = &names[i];
            let info = inspect(&view.root, name);
            let contiguous = i > 0
                && names[i - 1].index.checked_add(1) == Some(name.index)
                && previous_end > 0
                && info.end > previous_end
                && info.end - previous_end <= SEGMENT_SECONDS;
            items.push(Segment {
                segment: name.segment.clone(),
                index: name.index,
                start: if contiguous {
                    previous_end
                } else {
                    info.end.saturating_sub(SEGMENT_SECONDS)
                },
                end: info.end,
                video: info.video,
            });
            previous_end = info.end;
        }
        if descending {
            items.reverse();
        }
        Ok(Page {
            items,
            total,
            revision: index::segment_revision(names),
        })
    }

    pub fn contains(&mut self, segment: &str) -> Result<bool, Error> {
        match self.segment(segment) {
            Ok(_) => Ok(true),
            Err(Error::Missing) => Ok(false),
            Err(error) => Err(error),
        }
    }
}

// Any marker counts, even a dangling symlink. Fail closed on scan errors.
fn locked(dir: &Directory) -> bool {
    let Ok(mut entries) = Dir::read_from(&dir.0) else {
        return true;
    };
    entries.any(|entry| match entry {
        Ok(entry) => entry.file_name().to_bytes().ends_with(b".lock"),
        Err(_) => true,
    })
}

// A nonempty source can still lack a usable timestamp.
fn source_time(dir: &Directory, name: &str) -> Option<u64> {
    let stat = statat(&dir.0, name, AtFlags::SYMLINK_NOFOLLOW).ok()?;
    (FileType::from_raw_mode(stat.st_mode) == FileType::RegularFile && stat.st_size > 0)
        .then(|| stat.st_mtime.try_into().unwrap_or(0))
}

#[derive(Default)]
struct Info {
    end: u64,
    video: bool,
}

fn inspect(root: &Directory, name: &Name) -> Info {
    let Ok(dir) = root.child(Path::new(&name.segment)) else {
        return Info::default();
    };
    let mut info = Info::default();
    // Prefer logger output for time, independently of the browser container.
    for name in ["qcamera.ts", "qcamera.mp4"] {
        if let Some(end) = source_time(&dir, name) {
            info.video = !locked(&dir);
            if end > 0 {
                info.end = end;
                return info;
            }
        }
    }
    info.end = [SourceKind::Rlog, SourceKind::Front, SourceKind::Wide]
        .into_iter()
        .flat_map(SourceKind::names)
        .filter_map(|name| source_time(&dir, name))
        .find(|&end| end > 0)
        .unwrap_or(0);
    info
}

fn route_info(root: &Directory, route: &str, names: &[Name]) -> Route {
    // Groups are nonempty. Look past untimed exports only at the boundaries.
    let mut sources = names.iter().map(|name| inspect(root, name));
    let first = sources.next().unwrap();
    let last = sources.next_back();
    let tail = last.as_ref().unwrap_or(&first);
    let first_end = if first.end > 0 {
        first.end
    } else {
        sources
            .find(|info| info.end > 0)
            .map_or(tail.end, |info| info.end)
    };
    let end = if tail.end > 0 {
        tail.end
    } else {
        sources
            .rfind(|info| info.end > 0)
            .map_or(first_end, |info| info.end)
    };
    let cover = if !tail.video && first.video {
        &names[0]
    } else {
        names.last().unwrap()
    };
    Route {
        route: route.to_owned(),
        count: names.len(),
        start: first_end.saturating_sub(SEGMENT_SECONDS),
        // A copied or re-encoded first file can be newer than the tail.
        end: end.max(first_end),
        cover: cover.segment.clone(),
        video: tail.video || first.video,
    }
}
