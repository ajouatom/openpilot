//! Upload the original logger output by default. Browser playback prefers MP4.
use super::snapshot::{SegmentDirectory, Snapshot, Stamp};
use super::{Catalog, Directory, Error, SourceKind, index::View};
use crate::transfer::Transfer;
use rustix::fs::{AtFlags, Dir, FileType, statat};
use std::fs::File;
use std::path::Path;
use std::sync::Arc;

#[derive(Clone, Debug)]
pub struct UploadPlan {
    pub segments: Vec<UploadSegment>,
    pub stamp: String,
}

#[derive(Clone, Debug)]
pub struct UploadSegment {
    pub segment: String,
    /// A selected segment without a finalized rlog has no uploadable files.
    pub files: Vec<UploadFile>,
}

#[derive(Clone, Debug)]
pub struct UploadFile {
    pub name: String,
    pub size: u64,
    snapshot: Snapshot,
}

impl UploadFile {
    pub fn transfer(&self) -> Result<Transfer<File>, Error> {
        self.snapshot.transfer(&self.name, self.size)
    }
}

// Match tools/carrot_route_vault/server.py::_validate_filename for arbitrary extras.
fn upload_name(name: &str) -> bool {
    const BLOCKED: [&str; 16] = [
        "apk", "bat", "cgi", "cmd", "com", "dll", "exe", "html", "htm", "jar", "js", "php", "ps1",
        "py", "sh", "so",
    ];
    name.len() <= 128
        && name
            .as_bytes()
            .first()
            .is_some_and(u8::is_ascii_alphanumeric)
        && name
            .bytes()
            .all(|ch| ch.is_ascii_alphanumeric() || b"_.-".contains(&ch))
        && name.rsplit_once('.').is_none_or(|(_, ext)| {
            !BLOCKED
                .iter()
                .any(|suffix| ext.eq_ignore_ascii_case(suffix))
        })
}

fn all_files(dir: &Directory, source: &Arc<SegmentDirectory>) -> Option<Vec<UploadFile>> {
    let mut files = Vec::new();
    for entry in Dir::read_from(&dir.0).ok()? {
        let entry = entry.ok()?;
        let Ok(name) = entry.file_name().to_str() else {
            continue;
        };
        // Markers left by a power cut are not recordings.
        if !upload_name(name) || name.ends_with(".lock") {
            continue;
        }
        let kind = match entry.file_type() {
            FileType::Unknown => {
                let stat = statat(&dir.0, name, AtFlags::SYMLINK_NOFOLLOW).ok()?;
                FileType::from_raw_mode(stat.st_mode)
            }
            kind => kind,
        };
        if kind != FileType::RegularFile {
            continue;
        }
        let (_, metadata) = dir.open_regular(name).ok()?;
        files.push(UploadFile {
            name: name.into(),
            size: metadata.len(),
            snapshot: source.snapshot(&metadata),
        });
    }
    files.sort_unstable_by(|a, b| a.name.cmp(&b.name));
    Some(files)
}

fn original_files(dir: &Directory, source: &Arc<SegmentDirectory>) -> Vec<UploadFile> {
    let Some((name, _, metadata)) = SourceKind::Rlog.recording(dir) else {
        return Vec::new();
    };
    let mut files = Vec::with_capacity(2);
    for camera in ["qcamera.ts", "qcamera.mp4"] {
        if let Ok((_, video)) = dir.open_regular(camera)
            && video.len() > 0
        {
            files.push(UploadFile {
                name: camera.into(),
                size: video.len(),
                snapshot: source.snapshot(&video),
            });
            break;
        }
    }
    files.push(UploadFile {
        name: name.into(),
        size: metadata.len(),
        snapshot: source.snapshot(&metadata),
    });
    files
}

impl UploadPlan {
    fn collect<'a>(
        root: &Arc<Path>,
        view: &View<'_>,
        names: impl Iterator<Item = &'a str>,
        include_all: bool,
        recent: Option<usize>,
    ) -> Result<Self, Error> {
        let mut segments = Vec::new();
        let mut stamp = Stamp::upload(include_all);
        for segment in names {
            let files = SegmentDirectory::files(root, view, segment, |dir, source| {
                if !include_all {
                    return original_files(dir, source);
                }
                all_files(dir, source)
                    .filter(|files| {
                        files.iter().any(|file| {
                            file.size > 0 && SourceKind::Rlog.names().contains(&file.name.as_str())
                        })
                    })
                    .unwrap_or_default()
            });
            if recent.is_some() && files.is_empty() {
                continue;
            }
            stamp.segment(segment);
            for file in &files {
                stamp.file(&file.name, file.size, &file.snapshot)?;
            }
            segments.push(UploadSegment {
                segment: segment.to_owned(),
                files,
            });
            if recent == Some(segments.len()) {
                break;
            }
        }
        Ok(Self {
            segments,
            stamp: stamp.finish(),
        })
    }
}

impl Catalog {
    pub fn upload(
        &mut self,
        route: &str,
        revision: &str,
        all: bool,
        ids: &[String],
        include_all: bool,
    ) -> Result<UploadPlan, Error> {
        let root: Arc<Path> = self.root.as_path().into();
        let view = self.view()?;
        // Only "all except" depends on the membership of the whole route.
        // Resolve explicit IDs afresh on preview, retry and submit. The plan
        // stamp still binds the exact files and directories shown to the user.
        let names = view.selected(route, all.then_some(revision), all, ids)?;
        UploadPlan::collect(
            &root,
            &view,
            names.into_iter().map(|name| name.segment.as_str()),
            include_all,
            None,
        )
    }

    pub fn recent_upload(&mut self, limit: usize, include_all: bool) -> Result<UploadPlan, Error> {
        if !matches!(limit, 2 | 5 | 10) {
            return Err(Error::Invalid);
        }
        let root: Arc<Path> = self.root.as_path().into();
        let view = self.view()?;
        let names = view.groups().flat_map(|(_, names)| names.iter().rev());
        UploadPlan::collect(
            &root,
            &view,
            names.map(|name| name.segment.as_str()),
            include_all,
            Some(limit),
        )
    }
}
