use crate::Error;
use chrono::{Datelike, TimeZone, Utc};
use openpilot_params::Params;
use std::{fs, path::Path, process::Command};

const LOCALTIME: &str = "/data/etc/localtime";
const ZONES: &str = "/usr/share/zoneinfo";

fn sudo(args: &[&str]) -> std::io::Result<bool> {
    Ok(Command::new("sudo").args(args).status()?.success())
}

pub fn set_timezone(zone: &str, params: &Params) -> Result<(), Error> {
    apply_timezone(zone, params, Path::new(LOCALTIME), Path::new(ZONES), sudo)
}

/// The app's zone is applied even while the clock is right: crossing a border
/// changes only the zone (carrot-wip 7c5bf0861).
fn apply_timezone(
    zone: &str,
    params: &Params,
    localtime: &Path,
    zones: &Path,
    mut run: impl FnMut(&[&str]) -> std::io::Result<bool>,
) -> Result<(), Error> {
    // An IANA name only: the text comes from the network and names a file.
    let named = !zone.starts_with('/')
        && zone
            .split('/')
            .all(|part| !part.is_empty() && !part.starts_with('.'))
        && zone
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || matches!(c, '/' | '_' | '-' | '+'));
    if !named {
        return Ok(());
    }
    let source = zones.join(zone);
    let Ok(wanted) = fs::read(&source) else {
        return Ok(());
    };
    if !wanted.starts_with(b"TZif") {
        return Ok(());
    }
    // A link into the read-only zoneinfo is rewritten as a file: AGNOS 20.8
    // boot.sh touches localtime on every boot and fails on such a link.
    let current = !localtime.is_symlink() && fs::read(localtime).is_ok_and(|now| now == wanted);
    if !current {
        let target = localtime.to_string_lossy();
        if fs::symlink_metadata(localtime).is_ok() && !run(&["rm", "-f", &target])? {
            return Ok(());
        }
        if !run(&["install", "-m", "0644", &source.to_string_lossy(), &target])? {
            return Ok(());
        }
    }
    for (key, value) in [("TimezoneName", zone), ("TimezoneSource", "app")] {
        if params.get(key)?.as_deref() != Some(value.as_bytes()) {
            params.put(key, value.as_bytes())?;
        }
    }
    Ok(())
}

pub fn set_time(epoch: i64) -> Result<(), Error> {
    let new_time = Utc
        .timestamp_opt(epoch, 0)
        .single()
        .filter(|t| (1..=9999).contains(&t.year()))
        .ok_or(Error::Contract("epoch datetime range"))?;
    if Utc::now()
        .timestamp_millis()
        .abs_diff(new_time.timestamp_millis())
        >= 10_000
    {
        let _ = Command::new("date")
            .args(["-s", &format!("@{epoch}")])
            .status()?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::apply_timezone;
    use openpilot_params::Params;
    use std::path::Path;

    struct Setup {
        dir: tempfile::TempDir,
        params: Params,
    }
    impl Setup {
        fn new() -> Self {
            let dir = tempfile::tempdir().unwrap();
            for (zone, data) in [("Asia/Seoul", "TZif-seoul"), ("Europe/Paris", "TZif-paris")] {
                let path = dir.path().join("zones").join(zone);
                std::fs::create_dir_all(path.parent().unwrap()).unwrap();
                std::fs::write(path, data).unwrap();
            }
            let params = Params::open(&dir.path().join("params"), "d").unwrap();
            Self { dir, params }
        }
        fn localtime(&self) -> std::path::PathBuf {
            self.dir.path().join("localtime")
        }
        fn apply(&self, zone: &str) -> usize {
            let mut calls = 0;
            apply_timezone(
                zone,
                &self.params,
                &self.localtime(),
                &self.dir.path().join("zones"),
                |args| {
                    calls += 1;
                    match args {
                        ["rm", "-f", path] => std::fs::remove_file(path)?,
                        ["install", "-m", "0644", from, to] => {
                            std::fs::copy(Path::new(from), Path::new(to))?;
                        }
                        _ => panic!("{args:?}"),
                    }
                    Ok(true)
                },
            )
            .unwrap();
            calls
        }
    }

    #[test]
    fn a_new_zone_replaces_the_file_and_the_same_one_does_nothing() {
        let s = Setup::new();
        assert_eq!(s.apply("Asia/Seoul"), 1);
        assert_eq!(s.apply("Asia/Seoul"), 0);
        assert_eq!(s.apply("Europe/Paris"), 2);
        assert_eq!(std::fs::read(s.localtime()).unwrap(), b"TZif-paris");
        assert!(!s.localtime().is_symlink());
        assert_eq!(
            s.params.get("TimezoneName").unwrap().unwrap(),
            b"Europe/Paris"
        );
    }

    #[test]
    fn a_link_is_replaced_by_a_file() {
        let s = Setup::new();
        let zone = s.dir.path().join("zones/Asia/Seoul");
        std::os::unix::fs::symlink(&zone, s.localtime()).unwrap();
        assert_eq!(s.apply("Asia/Seoul"), 2);
        assert!(!s.localtime().is_symlink());
    }

    #[test]
    fn names_outside_the_zone_directory_are_ignored() {
        let s = Setup::new();
        for zone in [
            "../zones/Asia/Seoul",
            "/etc/passwd",
            "Asia/Nowhere",
            "Asia//Seoul",
            "",
        ] {
            assert_eq!(s.apply(zone), 0, "{zone}");
        }
        assert!(!s.localtime().exists());
    }
}
