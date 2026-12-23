//! Offline admission. Only the two provisioned slots can authorize a manifest.
use super::verify::digest;
use ring::signature::{ED25519, UnparsedPublicKey};
use rustix::fs::{Mode, OFlags, open, openat};
use serde::Deserialize;
use serde_json::Value;
use sha2::{Digest, Sha256};
use std::{
    collections::HashSet,
    env::consts::ARCH,
    fs::File,
    io::{self, Read},
    path::Path,
};

const PREBUILT: &str = "openpilot/selfdrive/carrot/web_prebuilt/";
const CATALOG: &str = "openpilot/selfdrive/carrot_settings.json";
const HANDOFF: &str = "openpilot/selfdrive/carrot/web/index.html";
const ASSETS: &str = "openpilot/selfdrive/carrot/web/generated/asset-manifest.json";
const ATTRIBUTES: &str = "openpilot/selfdrive/carrot/web/.gitattributes";
pub(super) const MAX_APPROVAL: usize = 4096;
const MAX_MANIFEST: usize = 1024 * 1024;

pub(super) struct Release {
    pub build: String,
    pub manifest: Vec<u8>,
    pub approval: Vec<u8>,
    pub signature: Vec<u8>,
    pub catalog: Vec<u8>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Approval {
    format: u8,
    arch: String,
    source: String,
    manifest_sha256: String,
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

fn check_device(manifest: &Value) -> io::Result<()> {
    let lock = include_bytes!("../../../../../schemas/agnos.lock.json");
    let images: Value = serde_json::from_slice(lock)?;
    let bytes = read(Path::new("/"), "VERSION", 128)?;
    let version = std::str::from_utf8(&bytes).unwrap_or_default().trim();
    let abi = &manifest["abi"];
    if ARCH != "aarch64"
        || manifest["inputs_sha256"]["schemas/agnos.lock.json"] != digest(lock)
        || !["agnos-tici", "agnos"].iter().any(|name| {
            let image = &images[*name];
            image["version"] == version
                && image["interpreter"] == abi["interpreter"]
                && image["system_sha256"] == abi["targets"][version]
        })
    {
        return Err(io::Error::other("incompatible AGNOS release"));
    }
    Ok(())
}

// Both formats bind the same delivery tree. Only a signed format 2 grants live features.
pub(super) fn verify_approval(
    root: &Path,
    approval: &[u8],
    signature: &[u8],
    manifest: &[u8],
    device: bool,
) -> io::Result<u8> {
    if approval.len() > MAX_APPROVAL || signature.len() != 64 || manifest.len() > MAX_MANIFEST {
        return Err(io::Error::other("invalid release metadata size"));
    }
    let trusted = ["trust/7000/current.pub", "trust/7000/next.pub"]
        .iter()
        .any(|slot| {
            read(root, slot, 32).is_ok_and(|key| {
                key.len() == 32
                    && UnparsedPublicKey::new(&ED25519, key)
                        .verify(approval, signature)
                        .is_ok()
            })
        });
    if !trusted {
        return Err(io::Error::other("untrusted release signature"));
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
        check_device(&m)?;
    }
    Ok(a.format)
}

fn tree(entries: &[u8]) -> io::Result<(String, HashSet<&[u8]>)> {
    let mut hash = Sha256::new();
    let mut tracked = HashSet::new();
    for record in entries.split_inclusive(|&b| b == 0) {
        let path = record
            .strip_suffix(&[0])
            .and_then(|r| r.splitn(2, |&b| b == b'\t').nth(1))
            .ok_or_else(|| io::Error::other("invalid Git tree record"))?;
        if record.starts_with(b"100644 blob ") || record.starts_with(b"100755 blob ") {
            tracked.insert(path);
        }
        if !path.starts_with(PREBUILT.as_bytes())
            && ![HANDOFF, ATTRIBUTES, ASSETS]
                .iter()
                .any(|name| path == name.as_bytes())
        {
            hash.update(record);
        }
    }
    Ok((format!("{:x}", hash.finalize()), tracked))
}

// Publishing adds the delivery files to the source commit. A shallow clone
// only needs the resulting tree, never the source commit or its ancestry.
fn checkout(repo: &Path, approval: &[u8], manifest: &[u8]) -> io::Result<(String, Vec<u8>)> {
    let a: Approval = serde_json::from_slice(approval)?;
    let entries = carrot_web::delivery_tree(repo)?;
    let (sum, tracked) = tree(&entries)?;
    let prefix = format!("{PREBUILT}{ARCH}/");
    let contains = |name: &str| tracked.contains(format!("{prefix}{name}").as_bytes());
    if sum != a.tree_sha256
        || ![CATALOG, HANDOFF, ASSETS]
            .iter()
            .all(|name| tracked.contains(name.as_bytes()))
        || !["release.json", "release.sig", "package/manifest.json"]
            .iter()
            .all(|name| contains(name))
        || read(repo, &format!("{prefix}release.json"), MAX_APPROVAL)? != approval
        || read(repo, ASSETS, 128)? != b"{\"schemaVersion\":1,\"assets\":[]}\n"
    {
        return Err(io::Error::other("release tree mismatch"));
    }
    let m: Value = serde_json::from_slice(manifest)?;
    let catalog = read(repo, CATALOG, 4 * 1024 * 1024)?;
    if digest(manifest) != a.manifest_sha256
        || !m["files_sha256"].as_object().is_some_and(|files| {
            files
                .keys()
                .all(|name| contains(&format!("package/{name}")))
        })
        || m["files_sha256"]["handoff.html"] != digest(&read(repo, HANDOFF, 1024 * 1024)?)
        || m["inputs_sha256"]["carrot_settings.json"] != digest(&catalog)
    {
        return Err(io::Error::other("inconsistent delivery files"));
    }
    Ok((format!("{}-{ARCH}-candidate", a.source), catalog))
}

pub(super) fn check_tree(repo: &Path, approval: &[u8]) -> io::Result<()> {
    let manifest = read(
        repo,
        &format!("{PREBUILT}{ARCH}/package/manifest.json"),
        MAX_MANIFEST,
    )?;
    checkout(repo, approval, &manifest).map(|_| ())
}

pub(super) fn check(root: &Path, repo: &Path, device: bool) -> io::Result<Release> {
    let prefix = format!("{PREBUILT}{ARCH}/");
    let approval = read(repo, &format!("{prefix}release.json"), MAX_APPROVAL)?;
    let signature = read(repo, &format!("{prefix}release.sig"), 64)?;
    let manifest = read(
        repo,
        &format!("{prefix}package/manifest.json"),
        MAX_MANIFEST,
    )?;
    verify_approval(root, &approval, &signature, &manifest, device)?;
    let (build, catalog) = checkout(repo, &approval, &manifest)?;
    Ok(Release {
        build,
        manifest,
        approval,
        signature,
        catalog,
    })
}

#[test]
fn tree_preserves_git_bytes_and_excludes_only_delivery_paths() {
    let source = b"100644 blob foo\topenpilot/selfdrive/carrot/web/index.html.bak\0\
                   100755 blob bar\topenpilot/selfdrive/carrot/web_prebuilt-old/\xff\t\n\0";
    let mut entries = source.to_vec();
    for name in [
        HANDOFF,
        ASSETS,
        ATTRIBUTES,
        &format!("{PREBUILT}aarch64/release.sig"),
    ] {
        entries.extend_from_slice(format!("100644 blob foo\t{name}\0").as_bytes());
    }
    let (sum, tracked) = tree(&entries).unwrap();
    assert_eq!(sum, digest(source));
    assert!(tracked.contains(HANDOFF.as_bytes()));
    entries.pop();
    assert!(tree(&entries).is_err());
}
