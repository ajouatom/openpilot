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
    let expected = expected
        .as_str()
        .ok_or_else(|| io::Error::other("missing trial digest"))?;
    regular(path, executable)?;
    let mut hash = Sha256::new();
    io::copy(&mut fs::File::open(path)?, &mut hash)?;
    if expected != format!("{:x}", hash.finalize()) {
        return Err(io::Error::other("trial file digest mismatch"));
    }
    Ok(())
}

pub(super) fn inventory(dir: &Path, files: &Value) -> io::Result<Vec<PathBuf>> {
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
    // Earlier rollback packages predate the standalone pre-reboot page.
    let handoff = "handoff.html";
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
                _ if name == handoff && files[handoff].is_string() => {}
                _ if folders.contains(&name) && entry.file_type()?.is_dir() => continue,
                _ if required.contains(&name)
                    || name == guest
                    || matches!(folder, "static/assets" | "static/support/assets") => {}
                _ => return Err(io::Error::other("unexpected trial entry")),
            }
            let executable = matches!(name, "carrot-web" | "carrot-collector");
            check_file(&path, executable, &files[name])?;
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

pub(super) fn manifest(data: &[u8], build: &str) -> io::Result<Value> {
    if !valid_id(build) {
        return Err(io::Error::other("invalid web build"));
    }
    let m: Value = serde_json::from_slice(data)?;
    let inputs = &m["inputs_sha256"];
    let cereal = include_bytes!("../../../../schemas/cereal.lock.json");
    let agnos = include_bytes!("../../../../schemas/agnos.lock.json");
    let openapi = include_bytes!("../../../../schemas/openapi.json");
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
        || m["api_version"] != carrot_protocol::API_VERSION
        || m["protocol_version"] != carrot_protocol::PROTOCOL_VERSION
        || m["cereal"] != serde_json::from_slice::<Value>(cereal)?
        || inputs["schemas/cereal.lock.json"] != digest(cereal)
        || inputs["schemas/agnos.lock.json"] != digest(agnos)
        || inputs["schemas/openapi.json"] != digest(openapi)
    {
        return Err(io::Error::other("incompatible trial manifest"));
    }
    Ok(m)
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
    let inputs = &m["inputs_sha256"];
    // Retain the admitted catalog across a checkout change or failed update.
    let catalog = admitted.join(format!("{build}.json"));
    let settings = "carrot_settings.json";
    check_file(&catalog, false, &inputs[settings])?;
    if checkout.is_some() {
        check_file(&root.join(settings), false, &inputs[settings])?;
    }
    inventory(&dir, &m["files_sha256"])?;
    Ok(Verified {
        dir,
        catalog,
        preview: false,
    })
}
