//! One private staging area on the destination filesystem, protected by
//! the same lock as boot. A retry can finish an interrupted publication.
use super::{contract::Release, verify};
use rustix::fs::{CWD, RenameFlags, renameat_with, statvfs};
use std::{
    fs::{self, File},
    io::{self, Read, Write},
    os::unix::fs::{DirBuilderExt, OpenOptionsExt},
    path::{Path, PathBuf},
};

const MAX_PACKAGE: u64 = 128 * 1024 * 1024;

fn sync(path: &Path) -> io::Result<()> {
    File::open(path)?.sync_all()
}

fn directory(path: &Path) -> io::Result<()> {
    match fs::DirBuilder::new().mode(0o700).create(path) {
        Ok(()) => sync(path.parent().unwrap()),
        Err(e) if e.kind() == io::ErrorKind::AlreadyExists && path.symlink_metadata()?.is_dir() => {
            Ok(())
        }
        Err(e) => Err(e),
    }
}

fn write(path: &Path, bytes: &[u8]) -> io::Result<()> {
    let mut file = File::options()
        .write(true)
        .create_new(true)
        .mode(0o600)
        .open(path)?;
    file.write_all(bytes)?;
    file.sync_all()
}

fn publish(source: &Path, target: &Path) -> io::Result<()> {
    renameat_with(CWD, source, CWD, target, RenameFlags::NOREPLACE)?;
    sync(target.parent().unwrap())
}

pub(super) struct Stage<'a> {
    root: &'a Path,
    source: &'a Path,
    release: &'a Release,
    temp: PathBuf,
    paths: Vec<PathBuf>,
    bytes: u64,
}

impl<'a> Stage<'a> {
    pub fn open(root: &'a Path, source: &'a Path, release: &'a Release) -> io::Result<Self> {
        let temp = root.join(".install-7000");
        if temp.try_exists()? {
            if !temp.symlink_metadata()?.is_dir() {
                return Err(io::Error::other("unexpected web staging path"));
            }
            fs::remove_dir_all(&temp)?;
        }
        let manifest = verify::manifest(&release.manifest, &release.build)?;
        let paths = verify::inventory(source, &manifest["files_sha256"])?;
        let mut bytes = release.manifest.len() as u64 + release.catalog.len() as u64;
        for path in &paths {
            bytes = bytes.saturating_add(source.join(path).symlink_metadata()?.len());
        }
        if bytes > MAX_PACKAGE {
            return Err(io::Error::other("oversized web package"));
        }
        directory(&temp)?;
        Ok(Self {
            root,
            source,
            release,
            temp,
            paths,
            bytes,
        })
    }

    pub fn reserve(&self, copies: u64) -> io::Result<()> {
        let space = statvfs(self.root)?;
        let available = space.f_bavail.saturating_mul(space.f_frsize);
        if self.bytes * copies > available / 3 {
            return Err(io::Error::other("insufficient space for web staging"));
        }
        Ok(())
    }

    // A previous run may have stopped after publishing one of these files.
    // Reuse only an identical, complete record and never overwrite a version.
    pub fn record(&mut self, path: &Path, bytes: &[u8]) -> io::Result<()> {
        if path.try_exists()? {
            if path.symlink_metadata()?.is_file() && fs::read(path)? == bytes {
                return Ok(());
            }
            return Err(io::Error::other("conflicting web admission record"));
        }
        let temp = self.temp.join("record");
        write(&temp, bytes)?;
        publish(&temp, path)
    }

    // Unlike immutable receipts, an unconsumed proposal can become obsolete
    // while waiting for DHCP. Replace it only after the new release is durable.
    pub fn queue(&self, path: &Path, bytes: &[u8]) -> io::Result<()> {
        let temp = self.temp.join("next");
        write(&temp, bytes)?;
        fs::rename(temp, path)?;
        sync(self.root)
    }

    pub fn publish(&mut self, bootstrap: bool) -> io::Result<()> {
        let build = &self.release.build;
        let packages = self
            .root
            .join(if bootstrap { "bootstrap" } else { "releases" });
        directory(&packages)?;
        let web = packages.join("7000");
        let (dest, receipts) = if bootstrap {
            (web, packages.join("admitted"))
        } else {
            directory(&web)?;
            (web.join(build), self.root.join("admitted"))
        };
        directory(&receipts)?;
        let hash = verify::digest(&self.release.manifest);
        for (suffix, data) in [
            ("", hash.as_bytes()),
            (".json", self.release.catalog.as_slice()),
            (".release", self.release.approval.as_slice()),
            (".sig", self.release.signature.as_slice()),
        ] {
            self.record(&receipts.join(format!("{build}{suffix}")), data)?;
        }

        if dest.try_exists()? {
            verify::verify(self.root, build, None, bootstrap)?;
            return Ok(());
        }
        let dir = self.temp.join("package");
        directory(&dir)?;
        write(&dir.join("manifest.json"), &self.release.manifest)?;
        let mut remaining = self.bytes;
        for path in &self.paths {
            let mut parent = dir.clone();
            for part in path.parent().unwrap().components() {
                parent.push(part);
                directory(&parent)?;
            }
            let executable = matches!(path.to_str(), Some("carrot-web" | "carrot-collector"));
            let source = File::open(self.source.join(path))?;
            let mut target = File::options()
                .create_new(true)
                .write(true)
                .mode(if executable { 0o700 } else { 0o600 })
                .open(dir.join(path))?;
            let copied = io::copy(&mut source.take(remaining + 1), &mut target)?;
            remaining = remaining
                .checked_sub(copied)
                .ok_or_else(|| io::Error::other("web package changed"))?;
            target.sync_all()?;
            sync(&parent)?;
        }
        sync(&dir)?;
        let manifest: serde_json::Value = serde_json::from_slice(&self.release.manifest)?;
        verify::inventory(&dir, &manifest["files_sha256"])?;
        publish(&dir, &dest)
    }
}

impl Drop for Stage<'_> {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.temp);
    }
}
