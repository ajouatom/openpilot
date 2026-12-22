//! A download preview retains identities, never the recording handles or bytes.
use super::{Catalog, Directory, Error, SourceKind, index, locked};
use crate::transfer::{FileIdentity, Transfer};
use sha2::{Digest, Sha256};
use std::collections::HashSet;
use std::fmt;
use std::fs::File;
use std::os::unix::fs::MetadataExt;
use std::path::Path;
use std::sync::Arc;

const MAX_SAFE_BYTES: u64 = (1 << 53) - 1;

#[derive(Debug)]
pub struct DownloadPlan {
    /// In catalog order, including segments for which every source is missing.
    pub segments: Vec<String>,
    pub indices: Vec<u32>,
    pub files: Vec<DownloadFile>,
    pub stamp: String,
}

#[derive(Clone)]
pub struct DownloadFile {
    pub segment: String,
    pub kind: SourceKind,
    pub name: &'static str,
    pub size: u64,
    root: Arc<Path>,
    directory: (u64, u64),
    identity: FileIdentity,
}

impl fmt::Debug for DownloadFile {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("DownloadFile")
            .field("segment", &self.segment)
            .field("kind", &self.kind)
            .field("name", &self.name)
            .field("size", &self.size)
            .finish_non_exhaustive()
    }
}

fn directory_id(dir: &Directory) -> Option<(u64, u64)> {
    let metadata = dir.0.metadata().ok()?;
    Some((metadata.dev(), metadata.ino()))
}

impl DownloadFile {
    pub fn transfer(&self) -> Result<Transfer<File>, Error> {
        let root = self.root.clone();
        let segment = self.segment.clone();
        let expected = Some(self.directory);
        let reopen = move || Directory::open(&root)?.child(Path::new(&segment));
        let dir = reopen().map_err(|_| Error::Missing)?;
        // A pinned file alone cannot detect a renamed segment or a new writer.
        Transfer::open_snapshot(dir, self.name, self.size, self.identity, move |dir| {
            directory_id(dir) == expected
                && reopen().is_ok_and(|current| directory_id(&current) == expected)
                && !locked(dir)
        })
        .map_err(|_| Error::Missing)
    }
}

fn collect_files(
    root: &Arc<Path>,
    parent: &Directory,
    segment: &str,
    files: &mut Vec<DownloadFile>,
) {
    let Ok(dir) = parent.child(Path::new(segment)) else {
        return;
    };
    let Some(directory) = directory_id(&dir) else {
        return;
    };
    let start = files.len();
    for kind in SourceKind::ALL {
        if let Some((name, _, metadata)) = kind.recording(&dir) {
            files.push(DownloadFile {
                segment: segment.into(),
                kind,
                name,
                size: metadata.len(),
                root: root.clone(),
                directory,
                identity: FileIdentity::from(&metadata),
            });
        }
    }
    if locked(&dir) {
        files.truncate(start);
    }
}

impl Catalog {
    /// IDs are exact segment suffixes. In all mode they describe exclusions.
    pub fn download(
        &mut self,
        route: &str,
        revision: &str,
        all: bool,
        ids: &[String],
    ) -> Result<DownloadPlan, Error> {
        if !index::valid_route(route) {
            return Err(Error::Invalid);
        }
        let root: Arc<Path> = self.root.as_path().into();
        let view = self.view()?;
        let names = view.route(route)?;
        if revision != index::segment_revision(names) {
            return Err(Error::Missing);
        }
        if ids.len() > names.len() {
            return Err(Error::Invalid);
        }
        let mut requested: HashSet<_> = ids.iter().map(String::as_str).collect();
        if requested.len() != ids.len() {
            return Err(Error::Invalid);
        }
        let mut segments = Vec::new();
        let mut indices = Vec::new();
        for name in names {
            // Every name in this group has already passed the decimal parser.
            let suffix = &name.segment[route.len() + 2..];
            if requested.remove(suffix) != all {
                segments.push(name.segment.clone());
                indices.push(name.index);
            }
        }
        if !requested.is_empty() || segments.is_empty() {
            return Err(Error::Invalid);
        }

        // Zero delimiters are unambiguous in validated segment and source names.
        let mut digest = Sha256::new();
        let mut files = Vec::new();
        let mut remaining = MAX_SAFE_BYTES;
        for segment in &segments {
            digest.update(segment);
            digest.update([0]);
            let start = files.len();
            collect_files(&root, &view.root, segment, &mut files);
            for file in &files[start..] {
                remaining = remaining.checked_sub(file.size).ok_or(Error::Unavailable)?;
                digest.update(file.name);
                digest.update([0]);
                digest.update(file.directory.0.to_le_bytes());
                digest.update(file.directory.1.to_le_bytes());
                for value in file.identity.0 {
                    digest.update(value.to_le_bytes());
                }
            }
        }
        Ok(DownloadPlan {
            segments,
            indices,
            files,
            stamp: format!("{:x}", digest.finalize()),
        })
    }
}
