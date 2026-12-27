//! Recheck the regular or recovery package. Admission (including
//! provenance verification) happens outside the release and the launcher.
use serde_json::Value;
use sha2::{Digest, Sha256};
use std::{
    env::consts::ARCH,
    fs, io,
    os::unix::fs::MetadataExt,
    path::{Path, PathBuf},
};

pub(super) struct Verified {
    pub(super) dir: PathBuf,
    pub(super) catalog: PathBuf,
    pub(super) preview: bool,
}

pub(super) fn valid_id(id: &str) -> bool {
    let Some((commit, target)) = id.split_once('-') else {
        return false;
    };
    commit.len() == 40
        && commit
            .bytes()
            .all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f'))
        && matches!(target.strip_prefix(ARCH), Some("-candidate" | "-baseline"))
}

pub(super) fn digest(data: &[u8]) -> String {
    format!("{:x}", Sha256::digest(data))
}

fn regular(path: &Path, executable: bool) -> io::Result<()> {
    let meta = path.symlink_metadata()?;
    let mode = meta.mode();
    let valid_mode = if executable {
        mode & 0o100 != 0
    } else {
        mode & 0o111 == 0
    };
    if !meta.is_file() || mode & 0o6000 != 0 || !valid_mode {
        return Err(io::Error::other("invalid trial file or permissions"));
    }
    Ok(())
}

fn check_file(path: &Path, executable: bool, expected: &Value) -> io::Result<()> {
    regular(path, executable)?;
    check_bytes(path, expected)
}

fn check_bytes(path: &Path, expected: &Value) -> io::Result<()> {
    let expected = expected
        .as_str()
        .ok_or_else(|| io::Error::other("missing trial digest"))?;
    let mut hash = Sha256::new();
    io::copy(&mut fs::File::open(path)?, &mut hash)?;
    if expected != format!("{:x}", hash.finalize()) {
        return Err(io::Error::other("trial file digest mismatch"));
    }
    Ok(())
}

pub(super) fn executable(name: &Path) -> bool {
    ["carrot-web", "carrot-collector", "carrot-vision"]
        .iter()
        .any(|program| name == Path::new(program))
}

/// The modes of a package in a checkout do not count, its copy gets its own.
pub(super) fn inventory(dir: &Path, files: &Value, installed: bool) -> io::Result<Vec<PathBuf>> {
    let required = [
        "carrot-web",
        "carrot-collector",
        "tokens.css",
        "tokens.manifest.json",
        "static/index.html",
        "static/intro.html",
        "static/licenses/Pretendard-OFL.txt",
        "static/licenses/backup.txt",
        "static/licenses/replay.txt",
        "static/licenses/terminal.txt",
    ];
    // Previously admitted rollback releases have no guest bundle.
    let mut folders = vec!["", "static", "static/assets", "static/licenses"];
    let guest = "static/support/guest.html";
    if files[guest].is_string() {
        folders.extend(["static/support", "static/support/assets"]);
    }
    // Earlier rollback packages predate the standalone pre-reboot page, Carrot
    // Vision's own program and the recovery page.
    let optional = ["handoff.html", "carrot-vision", "static/recovery.html"];
    let mut paths = Vec::new();
    // Walk only stageStatic's directories, in parent-first order. Never open
    // a path supplied by the manifest.
    for &folder in &folders {
        for entry in fs::read_dir(dir.join(folder))? {
            let entry = entry?;
            let path = entry.path();
            let name = path
                .strip_prefix(dir)
                .ok()
                .and_then(Path::to_str)
                .ok_or_else(|| io::Error::other("invalid trial path"))?;
            match name {
                "manifest.json" => continue,
                _ if optional.contains(&name) && files[name].is_string() => {}
                _ if folders.contains(&name) && entry.file_type()?.is_dir() => continue,
                _ if required.contains(&name)
                    || name == guest
                    || matches!(folder, "static/assets" | "static/support/assets") => {}
                _ => return Err(io::Error::other("unexpected trial entry")),
            }
            if installed {
                check_file(&path, executable(Path::new(name)), &files[name])?;
            } else if entry.file_type()?.is_file() {
                check_bytes(&path, &files[name])?;
            } else {
                return Err(io::Error::other("invalid package file"));
            }
            paths.push(PathBuf::from(name));
        }
    }
    if required.iter().any(|name| !files[*name].is_string())
        || files
            .as_object()
            .is_none_or(|entries| entries.len() != paths.len())
    {
        return Err(io::Error::other("incomplete trial inventory"));
    }
    Ok(paths)
}

/// The package around a program that its caller has already checked.
pub(super) fn complete(dir: &Path) -> io::Result<()> {
    let data = fs::read(dir.join("manifest.json"))?;
    let named: Value = serde_json::from_slice(&data)?;
    let manifest = manifest(&data, named["build_id"].as_str().unwrap_or_default())?;
    inventory(dir, &manifest["files_sha256"], false).map(|_| ())
}

pub(super) fn manifest(data: &[u8], build: &str) -> io::Result<Value> {
    if !valid_id(build) {
        return Err(io::Error::other("invalid web build"));
    }
    let m: Value = serde_json::from_slice(data)?;
    let loader = match ARCH {
        "x86_64" => "/lib64/ld-linux-x86-64.so.2",
        "aarch64" => "/lib/ld-linux-aarch64.so.1",
        _ => return Err(io::Error::other("unsupported trial platform")),
    };
    if m["kind"] != "native-read-only"
        || m["arch"] != ARCH
        || m["abi"]["interpreter"] != loader
        || m["openpilot_commit"] != build[..40]
        || m["build_id"] != build
        || m["server_build_id"] != build
    {
        return Err(io::Error::other("invalid trial manifest"));
    }
    Ok(m)
}

/// Only an incoming package has to match the contracts of this program. A
/// retained one was built from its own, and checks them again when it starts.
pub(super) fn compatible(m: &Value) -> io::Result<()> {
    let inputs = &m["inputs_sha256"];
    let cereal = include_bytes!("../../../../schemas/cereal.lock.json");
    let agnos = include_bytes!("../../../../schemas/agnos.lock.json");
    let openapi = include_bytes!("../../../../schemas/openapi.json");
    if m["api_version"] != carrot_protocol::API_VERSION
        || m["protocol_version"] != carrot_protocol::PROTOCOL_VERSION
        || m["cereal"] != serde_json::from_slice::<Value>(cereal)?
        || inputs["schemas/cereal.lock.json"] != digest(cereal)
        || inputs["schemas/agnos.lock.json"] != digest(agnos)
        || inputs["schemas/openapi.json"] != digest(openapi)
    {
        return Err(io::Error::other("incompatible trial manifest"));
    }
    Ok(())
}

pub(super) fn verify(
    root: &Path,
    build: &str,
    checkout: Option<&str>,
    bootstrap: bool,
) -> io::Result<Verified> {
    if !valid_id(build) || checkout.is_some_and(|sha| sha != &build[..40]) {
        return Err(io::Error::other("invalid trial build or checkout"));
    }
    let packages = root.join(if bootstrap { "bootstrap" } else { "releases" });
    let admitted = if bootstrap { &packages } else { root }.join("admitted");
    let web = packages.join("7000");
    let dir = if bootstrap {
        web.clone()
    } else {
        web.join(build)
    };
    for path in [root, &packages, &admitted, &web, &dir] {
        if !path.symlink_metadata()?.is_dir() {
            return Err(io::Error::other("invalid trial directory"));
        }
    }
    let receipt = admitted.join(build);
    let manifest = dir.join("manifest.json");
    regular(&receipt, false)?;
    regular(&manifest, false)?;
    let data = fs::read(manifest)?;
    if fs::read_to_string(receipt)?.trim() != digest(&data) {
        return Err(io::Error::other("trial manifest not admitted"));
    }
    let m = self::manifest(&data, build)?;
    if checkout.is_some() {
        compatible(&m)?;
    }
    let inputs = &m["inputs_sha256"];
    // Retain the admitted catalog across a checkout change or failed update.
    let catalog = admitted.join(format!("{build}.json"));
    let settings = "carrot_settings.json";
    check_file(&catalog, false, &inputs[settings])?;
    if checkout.is_some() {
        check_file(&root.join(settings), false, &inputs[settings])?;
    }
    inventory(&dir, &m["files_sha256"], true)?;
    Ok(Verified {
        dir,
        catalog,
        preview: false,
    })
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    use std::os::unix::fs::PermissionsExt;

    pub const CATALOG: &[u8] = include_bytes!("../../../../../../carrot_settings.json");

    pub fn build(commit: char) -> String {
        format!("{}-{ARCH}-candidate", commit.to_string().repeat(40))
    }

    pub fn put(path: &Path, bytes: impl AsRef<[u8]>, mode: u32) {
        fs::create_dir_all(path.parent().unwrap()).unwrap();
        fs::write(path, bytes).unwrap();
        fs::set_permissions(path, fs::Permissions::from_mode(mode)).unwrap();
    }

    /// A complete package without a real program, for this checkout's schemas.
    pub fn package(dir: &Path, build: &str) -> Value {
        let mut files = serde_json::Map::new();
        for name in [
            "carrot-web",
            "carrot-collector",
            "carrot-vision",
            "handoff.html",
            "tokens.css",
            "tokens.manifest.json",
            "static/index.html",
            "static/intro.html",
            "static/assets/index.js",
            "static/licenses/Pretendard-OFL.txt",
            "static/licenses/backup.txt",
            "static/licenses/replay.txt",
            "static/licenses/terminal.txt",
        ] {
            let program = name.starts_with("carrot-");
            put(&dir.join(name), name, if program { 0o700 } else { 0o600 });
            files.insert(name.into(), digest(name.as_bytes()).into());
        }
        let cereal = include_bytes!("../../../../schemas/cereal.lock.json");
        serde_json::json!({
            "kind": "native-read-only",
            "arch": ARCH,
            "abi": { "interpreter": match ARCH {
                "aarch64" => "/lib/ld-linux-aarch64.so.1",
                _ => "/lib64/ld-linux-x86-64.so.2",
            } },
            "openpilot_commit": &build[..40],
            "build_id": build,
            "server_build_id": build,
            "api_version": carrot_protocol::API_VERSION,
            "protocol_version": carrot_protocol::PROTOCOL_VERSION,
            "cereal": serde_json::from_slice::<Value>(cereal).unwrap(),
            "inputs_sha256": {
                "schemas/cereal.lock.json": digest(cereal),
                "schemas/agnos.lock.json":
                    digest(include_bytes!("../../../../schemas/agnos.lock.json")),
                "schemas/openapi.json":
                    digest(include_bytes!("../../../../schemas/openapi.json")),
                "carrot_settings.json": digest(CATALOG),
            },
            "files_sha256": files,
        })
    }

    #[test]
    fn a_retained_release_outlives_the_schemas_of_a_newer_program() {
        let id = getrandom::u64().unwrap();
        let root = std::env::temp_dir().join(format!("carrot-retained-{id:016x}"));
        let build = build('a');
        let dir = root.join("bootstrap/7000");
        let mut manifest = package(&dir, &build);
        manifest["api_version"] = "0.0.1".into();
        manifest["cereal"] = Value::Null;
        for name in ["cereal.lock", "agnos.lock", "openapi"] {
            manifest["inputs_sha256"][format!("schemas/{name}.json")] = digest(b"old").into();
        }
        let manifest = serde_json::to_vec(&manifest).unwrap();
        let admitted = root.join("bootstrap/admitted");
        put(&dir.join("manifest.json"), &manifest, 0o600);
        put(&admitted.join(&build), digest(&manifest), 0o600);
        put(&admitted.join(format!("{build}.json")), CATALOG, 0o600);
        put(&root.join("carrot_settings.json"), CATALOG, 0o600);

        verify(&root, &build, None, true).unwrap();
        // The same package as a new proposal needs the contracts of this program.
        let error = verify(&root, &build, Some(&build[..40]), true)
            .err()
            .unwrap();
        assert_eq!(error.to_string(), "incompatible trial manifest");
        fs::remove_dir_all(root).unwrap();
    }
}
