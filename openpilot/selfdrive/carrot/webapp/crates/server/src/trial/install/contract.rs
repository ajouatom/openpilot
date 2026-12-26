//! Offline admission. Whoever may push to the branch may deliver a web, like any
//! other file of it. This only refuses a damaged, incomplete or foreign package.
use super::verify::digest;
use rustix::fs::{Mode, OFlags, open, openat};
use serde::Deserialize;
use serde_json::Value;
use std::{
    env::consts::ARCH,
    fs::File,
    io::{self, Read},
    path::Path,
};

const PREBUILT: &str = "openpilot/selfdrive/carrot/web_prebuilt/";
// The settings that this program and its package were built with.
const CATALOG: &[u8] = include_bytes!("../../../../../../../carrot_settings.json");
pub(super) const MAX_APPROVAL: usize = 4096;
const MAX_MANIFEST: usize = 1024 * 1024;

pub(super) struct Release {
    pub build: String,
    pub manifest: Vec<u8>,
    pub approval: Vec<u8>,
    pub catalog: &'static [u8],
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Approval {
    format: u8,
    arch: String,
    source: String,
    manifest_sha256: String,
    // Where the package was built. The checkout that carries it may have moved on.
    tree_sha256: String,
    archive_sha256: String,
}

fn hex(value: &str, size: usize) -> bool {
    value.len() == size
        && value
            .bytes()
            .all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f'))
}

// All names are constants or constructed from the compiled architecture.
pub(super) fn read(base: &Path, name: &str, max: usize) -> io::Result<Vec<u8>> {
    let flags = OFlags::RDONLY | OFlags::CLOEXEC | OFlags::NOFOLLOW | OFlags::NONBLOCK;
    let dirs = flags | OFlags::DIRECTORY;
    let mut dir = open(base, dirs, Mode::empty())?;
    let mut names = name.split('/');
    let leaf = names.next_back().unwrap();
    for parent in names {
        dir = openat(&dir, parent, dirs, Mode::empty())?;
    }
    let file = File::from(openat(dir, leaf, flags | OFlags::NOCTTY, Mode::empty())?);
    let meta = file.metadata()?;
    if !meta.is_file() || meta.len() > max as u64 {
        return Err(io::Error::other("invalid release file"));
    }
    let mut bytes = Vec::new();
    file.take(max as u64 + 1).read_to_end(&mut bytes)?;
    if bytes.len() as u64 != meta.len() {
        return Err(io::Error::other("release file changed while reading"));
    }
    Ok(bytes)
}

// This program already runs on the image, so an unknown one is only worth a line.
fn note_image(manifest: &Value) {
    let version = read(Path::new("/"), "VERSION", 128).unwrap_or_default();
    let version = String::from_utf8_lossy(&version);
    if !manifest["abi"]["targets"][version.trim()].is_string() {
        eprintln!("this web was not checked on AGNOS {}", version.trim());
    }
}

// The approval names the manifest, and that every file of the package.
// Only format 2 grants live features.
pub(super) fn verify_approval(approval: &[u8], manifest: &[u8], device: bool) -> io::Result<u8> {
    if approval.len() > MAX_APPROVAL || manifest.len() > MAX_MANIFEST {
        return Err(io::Error::other("invalid release metadata size"));
    }
    let a: Approval = serde_json::from_slice(approval)?;
    if !matches!(a.format, 1 | 2)
        || a.arch != ARCH
        || !hex(&a.source, 40)
        || !hex(&a.tree_sha256, 64)
        || !hex(&a.archive_sha256, 64)
        || a.manifest_sha256 != digest(manifest)
    {
        return Err(io::Error::other("invalid release approval"));
    }
    let m: Value = serde_json::from_slice(manifest)?;
    let build = format!("{}-{ARCH}-candidate", a.source);
    if m["kind"] != "native-read-only"
        || m["arch"] != ARCH
        || m["openpilot_commit"] != a.source
        || m["build_id"] != build
        || m["server_build_id"] != build
    {
        return Err(io::Error::other("release identity mismatch"));
    }
    if device {
        note_image(&m);
    }
    Ok(a.format)
}

pub(super) fn check(repo: &Path, device: bool) -> io::Result<Release> {
    let prefix = format!("{PREBUILT}{ARCH}/");
    let approval = read(repo, &format!("{prefix}release.json"), MAX_APPROVAL)?;
    let manifest = read(
        repo,
        &format!("{prefix}package/manifest.json"),
        MAX_MANIFEST,
    )?;
    verify_approval(&approval, &manifest, device)?;
    let a: Approval = serde_json::from_slice(&approval)?;
    let m: Value = serde_json::from_slice(&manifest)?;
    if m["inputs_sha256"]["carrot_settings.json"] != digest(CATALOG) {
        return Err(io::Error::other("the package belongs to another program"));
    }
    Ok(Release {
        build: format!("{}-{ARCH}-candidate", a.source),
        manifest,
        approval,
        catalog: CATALOG,
    })
}
