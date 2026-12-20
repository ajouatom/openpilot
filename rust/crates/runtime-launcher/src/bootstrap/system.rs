use super::{pause, wait, Paths};
use crate::{watchdog::Server, Error};
use std::{
    env, fs,
    os::unix::fs::PermissionsExt,
    process::Command,
    sync::atomic::{AtomicBool, Ordering},
    time::Duration,
};

fn available(name: &str) -> bool {
    env::split_paths(&env::var_os("PATH").unwrap_or_default()).any(|path| {
        fs::metadata(path.join(name))
            .is_ok_and(|metadata| metadata.is_file() && metadata.permissions().mode() & 0o111 != 0)
    })
}

pub(super) fn cleanup_lfs(paths: &Paths) -> Result<(), Error> {
    if available("git-lfs") {
        return Ok(());
    }
    let output = Command::new("git")
        .arg("-C")
        .arg(&paths.repository)
        .args(["rev-parse", "--absolute-git-dir"])
        .output()?;
    if !output.status.success() {
        return Ok(());
    }
    let directory =
        std::path::PathBuf::from(String::from_utf8_lossy(&output.stdout).trim_end_matches('\n'));
    for hook in ["post-checkout", "post-commit", "post-merge", "pre-push"] {
        let path = directory.join("hooks").join(hook);
        if fs::read_to_string(&path).is_ok_and(|text| {
            text.contains("command -v git-lfs") && text.contains(&format!("git lfs {hook}"))
        }) {
            println!("Removing stale git-lfs hook: {}", path.display());
            fs::remove_file(path)?;
        }
    }
    Ok(())
}

pub(super) fn enable_recovery_ssh(paths: &Paths) -> Result<(), Error> {
    let params = paths.data.join("params/d");
    fs::create_dir_all(&params)?;
    if !params.join("GithubSshKeys").is_file() {
        fs::write(params.join("GithubUsername"), "openpilot")?;
        match fs::read(paths.system.join("usr/comma/setup_keys")) {
            Ok(keys) => fs::write(params.join("GithubSshKeys"), keys)?,
            Err(error) => eprintln!("recovery SSH setup keys: {error}"),
        }
    }
    if fs::read(params.join("SshEnabled")).ok().as_deref() != Some(b"1") {
        fs::write(params.join("SshEnabled"), "1")?;
    }
    Ok(())
}

/// The OS each device runs, and its manifest. Must match launch_env.sh, which
/// the background updater sources. C3 and its clones keep 19.8: AGNOS 20 drops
/// the ModemManager/QMI stack their modem path needs. Unknown models: None.
pub(super) fn agnos_target(model: &str) -> Option<(&'static str, &'static str)> {
    let model = model.replace(['\0', '\r', '\n'], "").to_lowercase();
    match model.strip_prefix("comma ").unwrap_or(&model) {
        "tici" | "c3" => Some(("19.8-carrot-bt1", "agnos-tici.json")),
        "tizi" | "c3x" | "mici" | "c4" => Some(("20.8-carrot-bt1", "agnos.json")),
        _ => None,
    }
}

/// Replace a /data/etc/localtime link with a copy of the zone it names (a
/// dangling or foreign link becomes an empty file, which reads as UTC).
fn migrate_localtime(paths: &Paths) {
    let localtime = paths.data.join("etc/localtime");
    let Ok(link) = fs::read_link(&localtime) else {
        return;
    };
    let source = localtime_source(paths, &link);
    let temporary = paths.data.join("etc/.localtime.carrot-migrate");
    let copied = match &source {
        Some(zone) => Command::new("sudo")
            .args(["-n", "install", "-m", "0644"])
            .arg(zone)
            .arg(&temporary)
            .status(),
        None => Command::new("sudo")
            .args(["-n", "install", "-m", "0644", "/dev/null"])
            .arg(&temporary)
            .status(),
    };
    let moved = copied.is_ok_and(|status| status.success())
        && Command::new("sudo")
            .args(["-n", "mv", "-T"])
            .arg(&temporary)
            .arg(&localtime)
            .status()
            .is_ok_and(|status| status.success());
    if moved {
        println!("localtime: replaced link {} with a file", link.display());
    } else {
        let _ = Command::new("sudo")
            .args(["-n", "rm", "-f"])
            .arg(&temporary)
            .status();
        eprintln!("localtime: could not replace link {}", link.display());
    }
}

/// The zone file a localtime link points at, if it is a real zone under
/// /usr/share/zoneinfo of this system root.
fn localtime_source(paths: &Paths, link: &std::path::Path) -> Option<std::path::PathBuf> {
    let name = link.strip_prefix("/usr/share/zoneinfo").ok()?;
    if name.as_os_str().is_empty()
        || name
            .components()
            .any(|part| !matches!(part, std::path::Component::Normal(_)))
    {
        return None;
    }
    let zone = paths.system.join("usr/share/zoneinfo").join(name);
    let mut magic = [0; 4];
    use std::io::Read;
    fs::File::open(&zone).ok()?.read_exact(&mut magic).ok()?;
    (magic == *b"TZif").then_some(zone)
}

pub(super) fn agnos(paths: &Paths, stopped: &AtomicBool) -> Result<(), Error> {
    if !paths.system.join("AGNOS").is_file() {
        return Ok(());
    }
    if let Ok(entries) = fs::read_dir(paths.data.join("etc/NetworkManager/system-connections")) {
        for entry in entries.flatten() {
            if entry.file_name().to_string_lossy().ends_with(".nmmeta") {
                let _ = fs::remove_file(entry.path());
            }
        }
    }
    let _ = fs::remove_file(paths.data.join("scons_cache/config.lock"));
    let _ = Command::new("sudo")
        .args(["abctl", "--set_success"])
        .status();
    let devices = [
        paths.system.join("dev/adsprpc-smd"),
        paths.system.join("dev/ion"),
        paths.system.join("dev/kgsl-3d0"),
    ];
    let _ = Command::new("sudo")
        .args(["chgrp", "gpu"])
        .args(&devices)
        .status();
    let _ = Command::new("sudo")
        .args(["chmod", "660"])
        .args(&devices)
        .status();
    // Before any flash: the next OS may be AGNOS 20.8, whose boot.sh fails on a
    // localtime link into the read-only zoneinfo.
    migrate_localtime(paths);
    let confirmation = env::var_os("AGNOS_UPDATE_CONFIRMATION_FILE")
        .map_or_else(|| paths.data.join("agnos-update-confirmed"), Into::into);
    let model =
        fs::read(paths.system.join("sys/firmware/devicetree/base/model")).unwrap_or_default();
    let Some((wanted, filename)) = agnos_target(&String::from_utf8_lossy(&model)) else {
        println!("AGNOS: unknown device model, keeping the installed OS");
        let _ = fs::remove_file(confirmation);
        return Ok(());
    };
    if fs::read_to_string(paths.system.join("VERSION"))
        .unwrap_or_default()
        .trim_end_matches('\n')
        == wanted
    {
        let _ = fs::remove_file(confirmation);
        return Ok(());
    }
    println!("AGNOS: installing {wanted} from {filename}");
    let manifest = paths
        .repository
        .join("openpilot/system/hardware/tici")
        .join(filename);
    let updater = paths.binary("openpilot-agnos");
    let verify = Command::new(&updater)
        .arg("--verify")
        .arg(&manifest)
        .spawn()?;
    if Server(verify).finish(stopped)?.success() {
        if stopped.load(Ordering::Relaxed) {
            return Ok(());
        }
        if Command::new("sudo").arg("reboot").status()?.success() {
            wait(stopped);
            return Ok(());
        }
        return Err(Error::Configuration(
            "verified AGNOS update is ready, but reboot failed".into(),
        ));
    }
    let log = paths.data.join("agnos-updater-ui.log");
    fs::write(&log, "")?;
    for attempt in 1..=3 {
        if stopped.load(Ordering::Relaxed) {
            return Ok(());
        }
        println!(
            "Starting AGNOS updater UI ({attempt}/3); log {}",
            log.display()
        );
        let output = fs::OpenOptions::new().append(true).open(&log)?;
        let child = Command::new(paths.binary("openpilot-agnos-updater"))
            .arg(&updater)
            .arg(&manifest)
            .current_dir(&paths.repository)
            .stdout(output.try_clone()?)
            .stderr(output)
            .spawn()?;
        let status = Server(child).finish(stopped)?;
        println!("AGNOS updater UI exited: {status}");
        pause(Duration::from_secs(2), stopped);
    }
    Err(Error::Configuration("AGNOS automatic updater stopped three times; inspect agnos-updater-ui.log and use recovery port 6999".into()))
}

#[cfg(test)]
mod tests {
    use super::{agnos_target, localtime_source, Paths};

    #[test]
    fn each_device_gets_its_os() {
        for model in ["comma tici\0", "C3", "comma c3\n"] {
            assert_eq!(
                agnos_target(model),
                Some(("19.8-carrot-bt1", "agnos-tici.json"))
            );
        }
        for model in ["comma tizi\0", "C3X", "comma mici\0", "c4"] {
            assert_eq!(agnos_target(model), Some(("20.8-carrot-bt1", "agnos.json")));
        }
        for model in ["", "other", "comma pc"] {
            assert_eq!(agnos_target(model), None);
        }
    }

    #[test]
    fn launch_env_declares_the_same_versions() {
        let launch_env = std::fs::read_to_string(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../launch_env.sh"),
        )
        .unwrap();
        assert!(launch_env.contains(r#"tici|c3) export AGNOS_VERSION="19.8-carrot-bt1" ;;"#));
        assert!(
            launch_env.contains(r#"tizi|c3x|mici|c4) export AGNOS_VERSION="20.8-carrot-bt1" ;;"#)
        );
    }

    #[test]
    fn only_real_zone_files_are_copied() {
        let root = std::env::temp_dir().join(format!("launcher-localtime-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let zoneinfo = root.join("usr/share/zoneinfo");
        std::fs::create_dir_all(zoneinfo.join("Asia")).unwrap();
        std::fs::write(zoneinfo.join("Asia/Seoul"), b"TZif2 seoul").unwrap();
        std::fs::write(zoneinfo.join("Asia/Fake"), b"not a zone").unwrap();
        let paths = Paths {
            system: root.clone(),
            ..Paths::default()
        };
        let source = |link: &str| localtime_source(&paths, std::path::Path::new(link));

        assert_eq!(
            source("/usr/share/zoneinfo/Asia/Seoul"),
            Some(zoneinfo.join("Asia/Seoul"))
        );
        assert_eq!(source("/usr/share/zoneinfo/Asia/Fake"), None);
        assert_eq!(source("/usr/share/zoneinfo/Asia/Missing"), None);
        assert_eq!(source("/usr/share/zoneinfo/../zoneinfo/Asia/Seoul"), None);
        assert_eq!(source("/etc/somewhere"), None);
        assert_eq!(source("/usr/share/zoneinfo"), None);
        let _ = std::fs::remove_dir_all(&root);
    }
}
