//! The comma's own updater can change between this branch and a Python one.
use openpilot_runtime_launcher::overlay::{activate, Outcome};
use std::{
    fs,
    os::unix::fs::PermissionsExt,
    path::{Path, PathBuf},
    process::{Command, Output},
};

/// Fails when the lock is still held, like the 300 s wait of a real start.
const TAKE_LOCK: &str = "exec 9>\"$CARROT_REPO_LOCK_PATH\"; flock -n 9 || exit 3\n";

fn script(path: &Path, text: &str) {
    fs::create_dir_all(path.parent().unwrap()).unwrap();
    fs::write(path, format!("#!/usr/bin/env bash\n{text}")).unwrap();
    fs::set_permissions(path, fs::Permissions::from_mode(0o755)).unwrap();
}

/// A comma running this branch with a downloaded version; returns both folders.
fn downloaded(root: &Path) -> (PathBuf, PathBuf) {
    let repository = root.join("data/openpilot");
    let finalized = root.join("data/safe_staging/finalized");
    for directory in [&repository.join(".git"), &finalized, &root.join("tmp")] {
        fs::create_dir_all(directory).unwrap();
    }
    fs::write(repository.join("old"), "").unwrap();
    fs::write(repository.join(".overlay_init"), "").unwrap();
    fs::write(finalized.join(".overlay_consistent"), "").unwrap();
    (repository, finalized)
}

fn launch(root: &Path) -> Output {
    fs::create_dir_all(root.join("system")).unwrap();
    fs::write(root.join("system/AGNOS"), "").unwrap();
    let paths = root.join("paths.json");
    let text = serde_json::json!({
        "repository": root.join("data/openpilot"),
        "data": root.join("data"),
        "temporary": root.join("tmp"),
        "system": root.join("system"),
    });
    fs::write(&paths, text.to_string()).unwrap();
    Command::new("timeout")
        .args(["20", env!("CARGO_BIN_EXE_openpilot-launch"), "--paths"])
        .arg(&paths)
        .env("AGNOS_VERSION", "of the old version")
        .env_remove("CARROT_REPO_LOCK_PATH")
        .output()
        .unwrap()
}

#[test]
fn a_python_branch_starts_from_its_own_script() {
    let root = tempfile::tempdir().unwrap();
    let (repository, finalized) = downloaded(root.path());
    // Both as in carrot-wip, where the first finds the second by the current folder.
    script(
        &finalized.join("launch_openpilot.sh"),
        "exec ./launch_chffrplus.sh\n",
    );
    script(
        &finalized.join("launch_chffrplus.sh"),
        &format!(
            "{TAKE_LOCK}echo \"$PWD ${{AGNOS_VERSION-}}${{CARROT_WEB_PID_FILE-}}\" > started\n"
        ),
    );
    let output = launch(root.path());
    assert!(output.status.success(), "{output:?}");
    assert_eq!(
        fs::read_to_string(repository.join("started")).unwrap(),
        format!("{} \n", repository.canonicalize().unwrap().display())
    );
    assert!(root
        .path()
        .join("data/safe_staging/old_openpilot/old")
        .is_file());
}

#[test]
fn a_native_branch_is_built_and_started_natively() {
    let root = tempfile::tempdir().unwrap();
    let (repository, finalized) = downloaded(root.path());
    script(
        &finalized.join("launch_openpilot.sh"),
        "echo shell >> started\n",
    );
    script(&finalized.join("native"), "echo \"native $1\" >> started\n");
    script(
        &finalized.join("rust/tools/device_build.sh"),
        "echo build >> started; mkdir rust/bin && mv native rust/bin/openpilot-launch\n",
    );
    let output = launch(root.path());
    assert_eq!(
        fs::read_to_string(repository.join("started")).unwrap(),
        "build\nnative --paths\n",
        "{output:?}"
    );
}

#[test]
fn a_version_that_cannot_start_is_not_installed() {
    let root = tempfile::tempdir().unwrap();
    let (repository, finalized) = downloaded(root.path());
    let staging = finalized.parent().unwrap();
    assert_eq!(activate(&repository, staging).unwrap(), Outcome::Unchanged);
    assert!(repository.join("old").is_file());
}

#[test]
fn carrot_wips_updater_starts_this_branch_natively() {
    let root = tempfile::tempdir().unwrap();
    let repository = root.path().join("openpilot");
    let source = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../launch_chffrplus.sh");
    script(&repository.join("rust/tools/device_build.sh"), "");
    script(
        &repository.join("launch_openpilot.sh"),
        &format!("{TAKE_LOCK}echo \"$PWD ${{CARROT_BOOT_LOCK_FD-}}\" > started\n"),
    );
    // Ends a start as a Python version before it touches this PC.
    script(&repository.join("launch_env.sh"), "exit 7\n");
    fs::copy(source, repository.join("launch_chffrplus.sh")).unwrap();
    // The state in which launch_chffrplus.sh of carrot-wip starts the new one.
    let output = Command::new("bash")
        .arg("-c")
        .arg("exec 9>\"$CARROT_REPO_LOCK_PATH\"; flock 9; export CARROT_BOOT_LOCK_FD=9; exec ./launch_chffrplus.sh")
        .env("CARROT_REPO_LOCK_PATH", root.path().join("lock"))
        .current_dir(&repository)
        .output()
        .unwrap();
    assert!(output.status.success(), "{output:?}");
    assert_eq!(
        fs::read_to_string(repository.join("started")).unwrap(),
        format!("{} \n", repository.canonicalize().unwrap().display())
    );
}
