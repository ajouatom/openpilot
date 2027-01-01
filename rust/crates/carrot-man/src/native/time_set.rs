use crate::Error;
use chrono::Utc;
use openpilot_params::Params;
use openpilot_runtime_core::timezone::sync_agnos_localtime;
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
    if !fs::read(&source).is_ok_and(|data| data.starts_with(b"TZif")) {
        return Ok(());
    }
    // Our AGNOS 20.8 image needs a regular file (bfe8ffce1); elsewhere the link of before.
    match sync_agnos_localtime(localtime, zones, zone) {
        Ok(Some(_)) => {}
        Ok(None) => {
            if fs::read_link(localtime).ok().as_ref() != Some(&source) {
                let target = localtime.to_string_lossy();
                if fs::symlink_metadata(localtime).is_ok() && !run(&["rm", "-f", &target])? {
                    return Ok(());
                }
                if !run(&["ln", "-s", &source.to_string_lossy(), &target])? {
                    return Ok(());
                }
            }
        }
        // As the original: a zone that cannot be written does not stop the phone link.
        Err(error) => {
            eprintln!("timezone: failed to set {zone}: {error}");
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

/// carrot-wip set_time: only a date that can be, and only when 10 s or more off.
fn needs_setting(epoch: i64, now_millis: i64) -> bool {
    (1_740_096_000..2_051_222_400).contains(&epoch) && now_millis.abs_diff(epoch * 1000) >= 10_000
}

pub fn set_time(epoch: i64) -> Result<(), Error> {
    if needs_setting(epoch, Utc::now().timestamp_millis()) {
        let _ = Command::new("date")
            .args(["-s", &format!("@{epoch}")])
            .status()?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::{apply_timezone, needs_setting};
    use openpilot_params::Params;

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
                        ["ln", "-s", from, to] => std::os::unix::fs::symlink(from, to)?,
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
        assert_eq!(
            s.params.get("TimezoneName").unwrap().unwrap(),
            b"Europe/Paris"
        );
    }

    #[test]
    fn only_a_possible_date_ten_seconds_off_is_set() {
        let now = 1_800_000_000;
        assert!(!needs_setting(now, now * 1000 + 9_999));
        assert!(needs_setting(now, now * 1000 + 10_000));
        assert!(!needs_setting(0, now * 1000));
        assert!(!needs_setting(i64::MAX, now * 1000));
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
