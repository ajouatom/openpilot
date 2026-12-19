//! AGNOS 20.8 runs `touch /data/etc/localtime` from boot.service. Following
//! a symlink onto the read-only system partition makes that unit fail.
use std::{
    fs, io,
    path::{Component, Path},
    process::Command,
};

/// None leaves the existing timezone policy in charge. On the C4 trial image
/// return whether the regular TZif file had to be replaced.
pub fn sync_agnos_localtime(
    localtime: &Path,
    zoneinfo: &Path,
    zone: &str,
) -> io::Result<Option<bool>> {
    if localtime != Path::new("/data/etc/localtime")
        || zoneinfo != Path::new("/usr/share/zoneinfo")
        || !Path::new("/AGNOS").is_file()
        || fs::read_to_string("/VERSION")?.trim() != "20.8-carrot-bt1"
    {
        return Ok(None);
    }
    sync_file(localtime, zoneinfo, zone, Command::new("sudo").arg("-n")).map(Some)
}

fn sync_file(
    localtime: &Path,
    zoneinfo: &Path,
    zone: &str,
    command: &mut Command,
) -> io::Result<bool> {
    let invalid = || io::Error::new(io::ErrorKind::InvalidInput, "invalid timezone");
    let name = Path::new(zone);
    if zone.is_empty() || !name.components().all(|c| matches!(c, Component::Normal(_))) {
        return Err(invalid());
    }
    // Accept IANA aliases but never copy an arbitrary caller-supplied file as root.
    let root = zoneinfo.canonicalize()?;
    let source = root.join(name).canonicalize()?;
    if !source.starts_with(&root) || !source.is_file() {
        return Err(invalid());
    }
    let bytes = fs::read(&source)?;
    if !bytes.starts_with(b"TZif") {
        return Err(invalid());
    }
    if fs::symlink_metadata(localtime).is_ok_and(|m| m.is_file())
        && fs::read(localtime).is_ok_and(|current| current == bytes)
    {
        return Ok(false);
    }
    // /data/etc is owned by root. Pass paths as positional arguments and
    // rename in the same directory, leaving the old file intact on failure.
    let status = command
        .args([
            "/bin/sh",
            "-eu",
            "-c",
            r#"
        tmp=$(mktemp -- "$2.XXXXXX")
        trap 'rm -f -- "$tmp"' EXIT
        install -m 0644 -- "$1" "$tmp"
        mv -fT -- "$tmp" "$2"
    "#,
            "install-timezone",
        ])
        .arg(source)
        .arg(localtime)
        .status()?;
    if !status.success() {
        return Err(io::Error::other(format!("install timezone: {status}")));
    }
    Ok(true)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::unix::fs::{symlink, MetadataExt};

    #[test]
    fn migrate_link_once_and_keep_the_source_intact() -> io::Result<()> {
        let dir = tempfile::tempdir()?;
        let db = dir.path().join("zoneinfo");
        let dst = dir.path().join("localtime");
        fs::create_dir_all(db.join("Asia"))?;
        let seoul = db.join("Asia/Seoul");
        fs::write(&seoul, b"TZif-seoul")?;
        fs::write(db.join("UTC"), b"TZif-utc")?;
        symlink("Asia/Seoul", db.join("ROK"))?;
        symlink(&seoul, &dst)?;
        let sync = |zone| sync_file(&dst, &db, zone, &mut Command::new("env"));
        assert!(sync("Asia/Seoul")?);
        assert!(!dst.is_symlink());
        assert_eq!(fs::read(&dst)?, b"TZif-seoul");
        let inode = dst.metadata()?.ino();
        assert!(!sync("ROK")?);
        assert_eq!(dst.metadata()?.ino(), inode);
        assert!(sync("UTC")?);
        assert_eq!(fs::read(&dst)?, b"TZif-utc");
        assert_eq!(fs::read(seoul)?, b"TZif-seoul");
        Ok(())
    }

    #[test]
    fn errors_keep_the_previous_file() -> io::Result<()> {
        let dir = tempfile::tempdir()?;
        let db = dir.path().join("zoneinfo");
        let dst = dir.path().join("localtime");
        fs::create_dir(&db)?;
        fs::write(&dst, b"TZif-old")?;
        fs::write(db.join("UTC"), b"TZif-utc")?;
        fs::write(db.join("zone.tab"), b"metadata")?;
        symlink(&dst, db.join("outside"))?;
        for bad in [
            "",
            "/etc/passwd",
            "../localtime",
            "missing",
            "zone.tab",
            "outside",
        ] {
            assert!(sync_file(&dst, &db, bad, &mut Command::new("env")).is_err());
        }
        assert!(sync_file(&dst, &db, "UTC", &mut Command::new("false")).is_err());
        assert_eq!(fs::read(&dst)?, b"TZif-old");
        assert_eq!(sync_agnos_localtime(&dst, &db, "UTC")?, None);
        Ok(())
    }
}
