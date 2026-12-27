//! Shared selection and file identity checks for catalog transfers.
use super::{Directory, Error, Name, Writers, index};
use crate::transfer::{FileIdentity, Transfer};
use sha2::{Digest, Sha256};
use std::collections::HashSet;
use std::fmt;
use std::fs::{File, Metadata};
use std::os::unix::fs::MetadataExt;
use std::path::Path;
use std::sync::Arc;

impl index::View<'_> {
    /// IDs are exact segment suffixes. In all mode they describe exclusions.
    pub(super) fn selected(
        &self,
        route: &str,
        revision: Option<&str>,
        all: bool,
        ids: &[String],
    ) -> Result<Vec<&Name>, Error> {
        if !index::valid_route(route) {
            return Err(Error::Invalid);
        }
        let names = self.route(route)?;
        if revision.is_some_and(|expected| expected != index::segment_revision(names)) {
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
        for name in names {
            // Every name in this group has already passed the decimal parser.
            let suffix = &name.segment[route.len() + 2..];
            if requested.remove(suffix) != all {
                segments.push(name);
            }
        }
        if !requested.is_empty() || segments.is_empty() {
            return Err(Error::Invalid);
        }
        Ok(segments)
    }
}

fn directory_id(dir: &Directory) -> Option<(u64, u64)> {
    let metadata = dir.0.metadata().ok()?;
    Some((metadata.dev(), metadata.ino()))
}

pub(super) struct SegmentDirectory {
    root: Arc<Path>,
    segment: String,
    id: (u64, u64),
}

impl SegmentDirectory {
    /// Discard the entire set when the writer is still active after inspection.
    pub(super) fn files<T>(
        root: &Arc<Path>,
        view: &index::View<'_>,
        segment: &str,
        inspect: impl FnOnce(&Directory, &Arc<Self>) -> Vec<T>,
    ) -> Vec<T> {
        let Ok(dir) = view.root.child(Path::new(segment)) else {
            return Vec::new();
        };
        let Some(id) = directory_id(&dir) else {
            return Vec::new();
        };
        let source = Arc::new(Self {
            root: root.clone(),
            segment: segment.to_owned(),
            id,
        });
        let files = inspect(&dir, &source);
        if view.writers.active(&dir) {
            Vec::new()
        } else {
            files
        }
    }

    pub(super) fn snapshot(self: &Arc<Self>, metadata: &Metadata) -> Snapshot {
        Snapshot {
            directory: self.clone(),
            identity: FileIdentity::from(metadata),
        }
    }

    fn reopen(&self) -> Result<Directory, crate::ReadError> {
        Directory::open(&self.root)?.child(Path::new(&self.segment))
    }
}

#[derive(Clone)]
pub(super) struct Snapshot {
    directory: Arc<SegmentDirectory>,
    identity: FileIdentity,
}

impl fmt::Debug for Snapshot {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Snapshot").finish_non_exhaustive()
    }
}

impl Snapshot {
    pub(super) fn transfer(&self, name: &str, size: u64) -> Result<Transfer<File>, Error> {
        let source = self.directory.clone();
        let dir = source.reopen().map_err(|_| Error::Missing)?;
        // A pinned file alone cannot detect a renamed segment or a new writer.
        Transfer::open_snapshot(dir, name, size, self.identity, move |dir| {
            directory_id(dir) == Some(source.id)
                && source
                    .reopen()
                    .is_ok_and(|current| directory_id(&current) == Some(source.id))
                && !Writers::default().active(dir)
        })
        .map_err(|_| Error::Missing)
    }
}

#[derive(Default)]
pub(super) struct Stamp {
    digest: Sha256,
    bytes: u64,
}

impl Stamp {
    pub(super) fn upload(include_all: bool) -> Self {
        let mut stamp = Self::default();
        stamp.digest.update(b"upload");
        stamp.digest.update([u8::from(include_all)]);
        stamp
    }

    pub(super) fn segment(&mut self, segment: &str) {
        self.digest.update([0]);
        self.digest.update(segment);
        self.digest.update([0]);
    }

    pub(super) fn file(&mut self, name: &str, size: u64, snapshot: &Snapshot) -> Result<(), Error> {
        const MAX_SAFE_BYTES: u64 = (1 << 53) - 1;
        if size > MAX_SAFE_BYTES - self.bytes {
            return Err(Error::Unavailable);
        }
        self.bytes += size;
        self.digest.update([1]);
        self.digest.update(name);
        self.digest.update([0]);
        self.digest.update(snapshot.directory.id.0.to_le_bytes());
        self.digest.update(snapshot.directory.id.1.to_le_bytes());
        for value in snapshot.identity.0 {
            self.digest.update(value.to_le_bytes());
        }
        Ok(())
    }

    pub(super) fn finish(self) -> String {
        format!("{:x}", self.digest.finalize())
    }
}
