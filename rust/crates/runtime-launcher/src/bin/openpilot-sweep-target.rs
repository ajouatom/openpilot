//! Keep the outputs of the current offline device build, including host build
//! scripts and the hashed hard links behind Cargo's top-level executables.
//! Invoked only after a successful local build, while device_build.sh holds its lock.
use serde::Deserialize;
use std::{
    collections::{BTreeSet, HashSet},
    env, fs,
    io::{self, BufRead, BufReader},
    os::unix::fs::{DirEntryExt, MetadataExt},
    path::{Component, Path, PathBuf},
};

#[derive(Deserialize)]
struct Message<'a> {
    reason: &'a str,
    #[serde(default)]
    filenames: Vec<PathBuf>,
    executable: Option<PathBuf>,
    out_dir: Option<PathBuf>,
    success: Option<bool>,
}

fn unit(name: &str) -> Option<&str> {
    let tail = name.rsplit_once('-')?.1;
    let hash = tail.split('.').next()?;
    (hash.len() == 16
        && hash
            .bytes()
            .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b)))
    .then_some(hash)
}

fn invalid() -> io::Error {
    io::Error::new(
        io::ErrorKind::InvalidData,
        "incomplete or unexpected Cargo artifacts",
    )
}

#[derive(Default)]
struct Build {
    hashes: HashSet<String>,
    profiles: BTreeSet<PathBuf>,
    outputs: HashSet<PathBuf>,
    units: usize,
}

impl Build {
    fn record(&mut self, target: &Path, output: &Path) -> io::Result<()> {
        let relative = output.strip_prefix(target).map_err(|_| invalid())?;
        if relative
            .components()
            .any(|c| !matches!(c, Component::Normal(_)))
        {
            return Err(invalid());
        }
        // The device compiler emits host tools and ARM64 executables.
        let (profile, rest) = ["release", "aarch64-unknown-linux-gnu/release"]
            .into_iter()
            .find_map(|p| relative.strip_prefix(p).ok().map(|r| (target.join(p), r)))
            .ok_or_else(invalid)?;
        self.profiles.insert(profile);
        if rest.components().count() == 1 {
            self.outputs.insert(output.to_owned());
        } else {
            let hash = rest
                .iter()
                .find_map(|v| unit(v.to_str()?))
                .ok_or_else(invalid)?;
            self.hashes.insert(hash.to_owned());
        }
        Ok(())
    }

    fn read(store: &Path, target: &Path) -> io::Result<Self> {
        let mut build = Self::default();
        let file = fs::File::open(store.join("artifacts.jsonl"))?;
        let mut finished = false;
        for line in BufReader::new(file).lines() {
            let line = line?;
            let line = line.trim();
            if !line.starts_with('{') {
                continue;
            }
            if finished {
                return Err(invalid());
            }
            let msg: Message<'_> = serde_json::from_str(line)?;
            match msg.reason {
                "compiler-artifact" => {
                    if msg.filenames.is_empty() && msg.executable.is_none() {
                        return Err(invalid());
                    }
                    build.units += 1;
                    for path in msg.filenames.iter().chain(msg.executable.iter()) {
                        build.record(target, path)?;
                    }
                }
                "build-script-executed" => {
                    build.record(target, &msg.out_dir.ok_or_else(invalid)?)?;
                }
                "build-finished" if msg.success == Some(true) => finished = true,
                "build-finished" => return Err(invalid()),
                _ => {}
            }
        }
        if !finished || build.units == 0 || build.profiles.is_empty() {
            return Err(invalid());
        }
        // Resolve all links before deleting anything. Never descend via a symlink.
        for profile in &build.profiles {
            if profile.canonicalize()? != *profile {
                return Err(invalid());
            }
            for sub in ["deps", ".fingerprint", "build"] {
                let dir = profile.join(sub);
                if dir.is_symlink() {
                    return Err(invalid());
                }
            }
            let mut links = HashSet::new();
            for path in build.outputs.iter().filter(|p| p.parent() == Some(profile)) {
                let meta = path.symlink_metadata()?;
                if !meta.is_file() {
                    return Err(invalid());
                }
                links.insert(meta.ino());
            }
            if links.is_empty() {
                continue;
            }
            let device = profile.metadata()?.dev();
            let mut missing = links.clone();
            for entry in fs::read_dir(profile.join("deps"))? {
                let entry = entry?;
                if !links.contains(&entry.ino()) {
                    continue;
                }
                let name = entry.file_name();
                if let Some(hash) = name.to_str().and_then(unit) {
                    let meta = entry.metadata()?;
                    if meta.is_file() && meta.dev() == device && links.contains(&meta.ino()) {
                        missing.remove(&meta.ino());
                        build.hashes.insert(hash.to_owned());
                    }
                }
            }
            if !missing.is_empty() {
                return Err(invalid());
            }
        }
        if build.hashes.is_empty() {
            return Err(invalid());
        }
        Ok(build)
    }

    fn sweep(&self, target: &Path, stats: &mut Stats) -> io::Result<()> {
        for profile in &self.profiles {
            for sub in ["deps", ".fingerprint", "build"] {
                let path = profile.join(sub);
                if !path.is_dir() {
                    continue;
                }
                for item in fs::read_dir(path)? {
                    let entry = item?;
                    if entry
                        .file_name()
                        .to_str()
                        .and_then(unit)
                        .is_some_and(|h| !self.hashes.contains(h))
                    {
                        stats.remove(&entry.path())?;
                    }
                }
            }
            for sub in ["incremental", "examples"] {
                let path = profile.join(sub);
                if path.is_dir() {
                    stats.remove(&path)?;
                }
            }
            for item in fs::read_dir(profile)? {
                let entry = item?;
                let path = entry.path();
                if entry.file_type()?.is_file()
                    && !entry.file_name().as_encoded_bytes().starts_with(b".")
                    && !self.outputs.contains(&path)
                    && !(path.extension().is_some_and(|ext| ext == "d")
                        && self.outputs.contains(&path.with_extension("")))
                {
                    stats.remove(&path)?;
                }
            }
        }
        let parents: BTreeSet<_> = self
            .profiles
            .iter()
            .flat_map(|p| p.ancestors().skip(1).take_while(|p| p.starts_with(target)))
            .collect();
        for parent in &parents {
            for item in fs::read_dir(parent)? {
                let entry = item?;
                if entry.file_type()?.is_dir()
                    && !parents.contains(entry.path().as_path())
                    && !self.profiles.contains(&entry.path())
                {
                    stats.remove(&entry.path())?;
                }
            }
        }
        Ok(())
    }
}

#[derive(Default)]
struct Stats {
    removed: u64,
    bytes: u64,
}

impl Stats {
    fn remove(&mut self, path: &Path) -> io::Result<()> {
        self.remove_tree(path)?;
        self.removed += 1;
        Ok(())
    }

    fn remove_tree(&mut self, path: &Path) -> io::Result<()> {
        let meta = path.symlink_metadata()?;
        if meta.is_dir() {
            for entry in fs::read_dir(path)? {
                self.remove_tree(&entry?.path())?;
            }
            fs::remove_dir(path)
        } else {
            fs::remove_file(path)?;
            self.bytes += meta.len();
            Ok(())
        }
    }
}

fn main() -> io::Result<()> {
    let mut args = env::args_os().skip(1);
    let store = PathBuf::from(args.next().ok_or_else(invalid)?).canonicalize()?;
    let target = store.join("target");
    if args.next().is_some() || !target.is_dir() || target.is_symlink() {
        return Err(invalid());
    }
    let build = Build::read(&store, &target)?;
    let mut stats = Stats::default();
    build.sweep(&target, &mut stats)?;
    println!(
        "target sweep: kept {} units of {} outputs, removed {} entries, {:.0} MB",
        build.hashes.len(),
        build.units,
        stats.removed,
        stats.bytes as f64 / 1048576.
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn keeps_both_ends_of_the_executable_link_and_build_script_output() -> io::Result<()> {
        let store = tempfile::tempdir()?;
        let root = store.path().canonicalize()?;
        let target = root.join("target");
        let profile = target.join("aarch64-unknown-linux-gnu/release");
        let bin = profile.join("openpilot-launch");
        let linked = profile.join("deps/openpilot_launch-0123456789abcdef");
        let old = profile.join("deps/openpilot_launch-abcdef0123456789");
        let out = target.join("release/build/tool-1234567890abcdef/out");
        fs::create_dir_all(profile.join("deps"))?;
        fs::create_dir_all(&out)?;
        fs::write(&bin, b"exe")?;
        fs::hard_link(&bin, &linked)?;
        fs::write(bin.with_extension("d"), b"dep")?;
        fs::write(&old, b"old")?;
        let log = format!(
            "{}\n{}\n{}\n",
            json!({"reason":"compiler-artifact","filenames":[bin],"executable":bin}),
            json!({"reason":"build-script-executed","out_dir":out}),
            json!({"reason":"build-finished","success":true})
        );
        fs::write(root.join("artifacts.jsonl"), log)?;
        let build = Build::read(&root, &target)?;
        build.sweep(&target, &mut Stats::default())?;
        assert!(bin.exists() && linked.exists() && bin.with_extension("d").exists());
        assert!(out.is_dir() && !old.exists());
        Ok(())
    }

    #[test]
    fn incomplete_or_outside_records_cannot_authorize_a_sweep() -> io::Result<()> {
        let store = tempfile::tempdir()?;
        let root = store.path().canonicalize()?;
        let target = root.join("target");
        let deps = target.join("release/deps");
        fs::create_dir_all(&deps)?;
        let log = root.join("artifacts.jsonl");
        let artifact = |path: &Path| json!({"reason":"compiler-artifact","filenames":[path]});
        let good = artifact(&deps.join("liba-0123456789abcdef.rlib"));
        let end = json!({"reason":"build-finished","success":true});
        fs::write(&log, good.to_string())?;
        assert!(Build::read(&root, &target).is_err());
        for bad in [root.join("elsewhere"), deps.join("../bad-0000000000000000")] {
            fs::write(&log, format!("{good}\n{}\n{end}\n", artifact(&bad)))?;
            assert!(Build::read(&root, &target).is_err());
        }
        Ok(())
    }
}
