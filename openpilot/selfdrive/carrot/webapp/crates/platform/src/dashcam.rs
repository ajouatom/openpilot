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
use index::{Index, Name, View};
pub use index::{segment_index, valid_segment};
use recordings::Key;
use rustix::fs::{AtFlags, Dir, FileType, statat};
use rustix::io::Errno;
pub use sources::{Source, SourceKind, Video};
use std::cell::OnceCell;
use std::collections::HashSet;
use std::ffi::CString;
use std::path::{Path, PathBuf};
pub use upload::{UploadFile, UploadPlan, UploadSegment};

const SEGMENT_SECONDS: u64 = 60;
/// As the kernel shows it: the first 15 letters of openpilot-loggerd.
const LOGGER: &str = "openpilot-logge";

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

    pub fn routes(
        &mut self,
        offset: usize,
        limit: usize,
        descending: bool,
    ) -> Result<Page<Route>, Error> {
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
        let from = offset.min(total);
        let count = limit.min(total - from);
        // Groups iterate newest first. Only the requested page is inspected in either order.
        let skipped = if descending {
            from
        } else {
            total - from - count
        };
        let mut items: Vec<_> = view
            .groups()
            .skip(skipped)
            .take(count)
            .map(|(route, names)| route_info(&view, route, names))
            .collect();
        if !descending {
            items.reverse();
        }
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
            inspect(&view, &names[from - 1]).end
        } else {
            0
        };
        let mut items = Vec::with_capacity(to - from);
        for i in from..to {
            let name = &names[i];
            let info = inspect(&view, name);
            let contiguous = i > 0
                && names[i - 1].index.checked_add(1) == Some(name.index)
                && previous_end > 0
                && info.end > previous_end
                && info.end - previous_end <= SEGMENT_SECONDS;
            items.push(Segment {
                segment: name.segment.clone(),
                index: name.index,
                start: info.start.unwrap_or_else(|| {
                    if contiguous {
                        previous_end
                    } else {
                        info.end.saturating_sub(SEGMENT_SECONDS)
                    }
                }),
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

/// loggerd cannot remove its locks when power is cut. A marker, even a dangling
/// symlink, only counts while a file in the same folder is open for writing.
/// loggerd opens the log before a segment has anything to show and closes it
/// after removing the lock, so no clock is needed around a segment change.
#[derive(Default)]
struct Writers(OnceCell<Option<HashSet<Key>>>);

impl Writers {
    /// Call after opening the files to judge. The first locked folder of a request
    /// scans /proc and the rest share the answer. Fail closed on scan errors.
    fn active(&self, dir: &Directory) -> bool {
        let names = Dir::read_from(&dir.0).and_then(|entries| {
            entries
                .map(|entry| Ok(entry?.file_name().to_owned()))
                .collect::<Result<Vec<CString>, Errno>>()
        });
        let Ok(names) = names else {
            return true;
        };
        if !names.iter().any(|name| name.to_bytes().ends_with(b".lock")) {
            return false;
        }
        let writers = self
            .0
            .get_or_init(|| recordings::writers(Some(LOGGER)).ok());
        let Some(writers) = writers else {
            return true;
        };
        names.iter().any(
            |name| match statat(&dir.0, name, AtFlags::SYMLINK_NOFOLLOW) {
                Ok(st) => writers.contains(&(st.st_dev as _, st.st_ino as _)),
                Err(error) => error != Errno::NOENT,
            },
        )
    }
}

// A nonempty source can still lack a usable timestamp.
fn source_time(dir: &Directory, name: &str) -> Option<u64> {
    let stat = statat(&dir.0, name, AtFlags::SYMLINK_NOFOLLOW).ok()?;
    (FileType::from_raw_mode(stat.st_mode) == FileType::RegularFile && stat.st_size > 0)
        .then(|| stat.st_mtime.try_into().unwrap_or(0))
}

#[derive(Default)]
struct Info {
    start: Option<u64>,
    end: u64,
    video: bool,
}

// Directory metadata from loggerd is optional. Never follow a path outside
// the pinned segment, and never turn an empty folder into a recording.
fn corrected(dir: &Directory, mut info: Info) -> Info {
    if info.end == 0 {
        return info;
    }
    let mut buf = [0u8; 21];
    if rustix::fs::fgetxattr(&dir.0, "user.carrot.clock", &mut buf[..]) != Ok(buf.len())
        || buf[10] != b' '
        || !buf[..10].iter().chain(&buf[11..]).all(u8::is_ascii_digit)
    {
        return info;
    }
    let epoch = |digits: &[u8]| {
        digits
            .iter()
            .fold(0u64, |acc, b| acc * 10 + u64::from(b - b'0'))
    };
    let (start, end) = (epoch(&buf[..10]), epoch(&buf[11..]));
    if start >= 1_704_067_200 && end < 2_051_222_400 && start < end && end - start <= 86400 {
        info.start = Some(start);
        info.end = end;
    }
    info
}

fn inspect(view: &View<'_>, name: &Name) -> Info {
    let Ok(dir) = view.root.child(Path::new(&name.segment)) else {
        return Info::default();
    };
    let mut info = Info::default();
    // Prefer logger output for time, independently of the browser container.
    for name in ["qcamera.ts", "qcamera.mp4"] {
        if let Some(end) = source_time(&dir, name) {
            info.video = !view.writers.active(&dir);
            if end > 0 {
                info.end = end;
                return corrected(&dir, info);
            }
        }
    }
    info.end = [SourceKind::Rlog, SourceKind::Front, SourceKind::Wide]
        .into_iter()
        .flat_map(SourceKind::names)
        .filter_map(|name| source_time(&dir, name))
        .find(|&end| end > 0)
        .unwrap_or(0);
    corrected(&dir, info)
}

fn route_info(view: &View<'_>, route: &str, names: &[Name]) -> Route {
    // Groups are nonempty. Look past untimed exports only at the boundaries.
    let mut sources = names.iter().map(|name| inspect(view, name));
    let first = sources.next().unwrap();
    let last = sources.next_back();
    let tail = last.as_ref().unwrap_or(&first);
    let first_timed = if first.end > 0 {
        (first.start, first.end)
    } else {
        sources
            .find(|info| info.end > 0)
            .map_or((tail.start, tail.end), |info| (info.start, info.end))
    };
    let (first_start, first_end) = first_timed;
    let end = if tail.end > 0 {
        tail.end
    } else {
        sources
            .rfind(|info| info.end > 0)
            .map_or(first_end, |info| info.end)
    };
    // Usually the first folder. Scan only when a trip starts without its video.
    let cover = if first.video || !tail.video {
        &names[0]
    } else {
        names
            .iter()
            .find(|name| inspect(view, name).video)
            .unwrap_or(&names[0])
    };
    Route {
        route: route.to_owned(),
        count: names.len(),
        start: first_start.unwrap_or_else(|| first_end.saturating_sub(SEGMENT_SECONDS)),
        // A copied or re-encoded first file can be newer than the tail.
        end: end.max(first_end),
        cover: cover.segment.clone(),
        video: tail.video || first.video,
    }
}
