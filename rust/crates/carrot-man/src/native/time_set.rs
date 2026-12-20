use crate::Error;
use chrono::{Datelike, TimeZone, Utc};
use openpilot_params::Params;
use std::{fs, path::Path, process::Command};

pub fn set_time(epoch: i64, timezone: &str, params: &Params) -> Result<(), Error> {
    apply(
        epoch,
        timezone,
        params,
        Path::new("/data/etc/localtime"),
        Utc::now().timestamp_millis(),
        |name, args| Ok(Command::new(name).args(args).status()?.success()),
    )
}
pub fn apply(
    epoch: i64,
    timezone: &str,
    params: &Params,
    localtime: &Path,
    now_millis: i64,
    mut run: impl FnMut(&str, &[String]) -> std::io::Result<bool>,
) -> Result<(), Error> {
    let new_time = Utc
        .timestamp_opt(epoch, 0)
        .single()
        .filter(|t| (1..=9999).contains(&t.year()))
        .ok_or(Error::Contract("epoch datetime range"))?;
    // A link into the read-only zoneinfo is rewritten as a file: AGNOS 20.8
    // boot.sh touches localtime on every boot and fails on such a link.
    let no_timezone = localtime.is_symlink()
        || localtime
            .metadata()
            .map_or(true, |metadata| metadata.len() == 0);
    if now_millis.abs_diff(new_time.timestamp_millis()) < 10_000 && !no_timezone {
        return Ok(());
    }
    if fs::symlink_metadata(localtime).is_ok()
        && !run(
            "sudo",
            &[
                "rm".into(),
                "-f".into(),
                localtime.to_string_lossy().into_owned(),
            ],
        )?
    {
        return Ok(());
    }
    if run(
        "sudo",
        &[
            "install".into(),
            "-m".into(),
            "0644".into(),
            format!("/usr/share/zoneinfo/{timezone}"),
            localtime.to_string_lossy().into_owned(),
        ],
    )? {
        params.put("TimezoneName", timezone.as_bytes())?;
        params.put("TimezoneSource", b"app")?;
    }
    let _ = run(
        "sh",
        &[
            "-c".into(),
            format!("TZ=UTC date -s '{}'", new_time.format("%Y-%m-%d %H:%M:%S")),
        ],
    )?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::apply;
    use openpilot_params::Params;

    fn run_apply(localtime: &std::path::Path, now_millis: i64) -> Vec<Vec<String>> {
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "d").unwrap();
        let mut calls = Vec::new();
        apply(
            1_700_000_000,
            "Asia/Seoul",
            &params,
            localtime,
            now_millis,
            |name, args| {
                calls.push([vec![name.to_owned()], args.to_vec()].concat());
                Ok(true)
            },
        )
        .unwrap();
        calls
    }

    #[test]
    fn zone_is_copied_as_a_file_not_linked() {
        let dir = tempfile::tempdir().unwrap();
        let localtime = dir.path().join("localtime");
        let calls = run_apply(&localtime, 0);
        let install = calls.iter().find(|call| call[1] == "install").unwrap();
        assert_eq!(
            install[1..],
            [
                "install",
                "-m",
                "0644",
                "/usr/share/zoneinfo/Asia/Seoul",
                &*localtime.to_string_lossy()
            ]
        );
        assert!(calls.iter().all(|call| call[1] != "ln"));
    }

    #[test]
    fn a_link_is_replaced_even_when_the_clock_matches() {
        let dir = tempfile::tempdir().unwrap();
        let zone = dir.path().join("zone");
        std::fs::write(&zone, b"TZif").unwrap();
        let localtime = dir.path().join("localtime");
        std::os::unix::fs::symlink(&zone, &localtime).unwrap();
        let calls = run_apply(&localtime, 1_700_000_000_000);
        assert!(calls.iter().any(|call| call[1] == "rm"));
        assert!(calls.iter().any(|call| call[1] == "install"));

        std::fs::remove_file(&localtime).unwrap();
        std::fs::copy(&zone, &localtime).unwrap();
        assert!(run_apply(&localtime, 1_700_000_000_000).is_empty());
    }
}
