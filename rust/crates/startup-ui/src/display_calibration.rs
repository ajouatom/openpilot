//! carrot 04c3bc808 `display_calibration.py`: on AGNOS 20.8 `magic` puts the C3X panel's color
//! gains into the display hardware. Raylib reads the same gains into a shader when the window
//! opens, so every color was corrected twice.
use std::{
    process::{Command, Stdio},
    time::Duration,
};

/// Raylib looks at both when the window opens.
pub const DISABLE: &str = "DISABLE_COLOR_CORRECTION";
const PATH: &str = "COLOR_CORRECTION_PATH";
const DONE: &str = "Successfully setup color correction";

pub fn by_system() -> bool {
    let hardware = openpilot_hardware_info::for_runtime();
    std::env::var_os(DISABLE).is_none()
        && std::env::var_os(PATH).is_none()
        && matches!(hardware.get_device_type().as_deref(), Ok("tizi" | "c3x"))
        && matches!(hardware.get_os_version(), Ok(Some(version)) if version == "20.8-carrot-bt1")
        && magic_calibrated(output)
}

/// Only the current `magic` counts: an earlier one may have been followed by a display reset.
fn magic_calibrated(run: impl Fn(&str, &[&str]) -> Option<String>) -> bool {
    let show = [
        "show",
        "magic.service",
        "--property=InvocationID",
        "--value",
    ];
    let Some(id) = run("systemctl", &show) else {
        return false;
    };
    let id = id.trim();
    if id.len() != 32 || !id.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f')) {
        return false;
    }
    let mut journal: Vec<_> = "-b --quiet --no-pager -o cat -n 1".split(' ').collect();
    let (text, unit) = (
        format!("--grep={DONE}"),
        format!("_SYSTEMD_INVOCATION_ID={id}"),
    );
    journal.extend([text.as_str(), &unit]);
    run("journalctl", &journal).is_some_and(|log| log.contains(DONE))
}

fn output(program: &str, arguments: &[&str]) -> Option<String> {
    let mut child = Command::new(program)
        .args(arguments)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .ok()?;
    let timeout = Duration::from_millis(400);
    let output = openpilot_process_supervision::capture_output(&mut child, timeout).ok()?;
    let text = output.status.success().then_some(output.stdout)?;
    String::from_utf8(text).ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_the_log_of_the_magic_that_runs_now_counts() {
        let id = "0123456789abcdef0123456789abcdef";
        let unit = format!("_SYSTEMD_INVOCATION_ID={id}");
        for (now, log, expected) in [
            (Some(id), Some(DONE), true),
            (Some(id), Some(""), false),
            (Some(id), None, false),
            (Some(""), Some(DONE), false),
            (None, Some(DONE), false),
        ] {
            let calibrated = magic_calibrated(|program, arguments| match program {
                "systemctl" => now.map(|id| format!("{id}\n")),
                // What an earlier one wrote is there too.
                _ if arguments.contains(&unit.as_str()) => log.map(Into::into),
                _ => Some(DONE.into()),
            });
            assert_eq!(calibrated, expected, "{now:?} {log:?}");
        }
    }

    #[test]
    fn a_command_that_fails_or_hangs_tells_nothing() {
        assert_eq!(output("echo", &["ok"]).as_deref(), Some("ok\n"));
        assert_eq!(output("false", &[]), None);
        assert_eq!(output("no-such-command", &[]), None);
        let started = std::time::Instant::now();
        assert_eq!(output("sleep", &["5"]), None);
        assert!(started.elapsed() < Duration::from_secs(2));
    }
}
