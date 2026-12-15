use sha2::{Digest, Sha256};
use std::{fs, io, path::Path};

fn hash_source(dir: &Path, state: &mut Sha256) -> io::Result<()> {
    println!("cargo:rerun-if-changed={}", dir.display());
    let mut entries = fs::read_dir(dir)?.collect::<Result<Vec<_>, _>>()?;
    entries.sort_by_key(|entry| entry.file_name());
    for entry in entries {
        let path = entry.path();
        if entry.file_type()?.is_dir() {
            hash_source(&path, state)?;
        } else if path.extension().is_some_and(|extension| extension == "rs") {
            state.update(entry.file_name().as_encoded_bytes());
            state.update(fs::read(path)?);
        }
    }
    Ok(())
}

fn main() -> io::Result<()> {
    // One SCHED_FIFO step below plannerd and radard (Priority.CTRL_LOW) on their core 4: the display-only map
    // never delays the control loops, and still runs ahead of the normal threads there.
    let realtime = "../../../openpilot/common/realtime.py";
    println!("cargo:rerun-if-changed={realtime}");
    let source = fs::read_to_string(realtime)?;
    let priority = source
        .lines()
        .find_map(|line| line.trim().strip_prefix("CTRL_LOW ="))
        .and_then(|value| value.split_whitespace().next())
        .and_then(|value| value.parse::<i32>().ok())
        .ok_or_else(|| io::Error::other("Priority.CTRL_LOW missing from realtime.py"))?;
    println!("cargo:rustc-env=MAPD_RT_PRIORITY={}", priority - 1);
    let mut source = Sha256::new();
    hash_source(Path::new("../ccnc-map/src"), &mut source)?;
    println!(
        "cargo:rustc-env=CCNC_CORE_SOURCE_HASH={:x}",
        source.finalize()
    );
    Ok(())
}
