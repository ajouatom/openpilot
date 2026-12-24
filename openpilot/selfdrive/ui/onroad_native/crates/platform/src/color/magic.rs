//! `magic`이 이번에 켜진 뒤 화면 하드웨어에 색 보정을 걸었는지 기록에서 찾는다.
//! `display_calibration.py`의 `_magic_calibrated`와 같다.

use std::io::Read;
use std::process::{Command, Stdio};
use std::thread;
use std::time::{Duration, Instant};

const DONE: &str = "Successfully setup color correction";
const TIMEOUT: Duration = Duration::from_millis(400);

pub fn calibrated() -> bool {
    // 앞서 켜졌던 magic 이 보정한 뒤 화면이 초기화됐을 수 있어 지금 것의 기록만 믿는다.
    let show = ["show", "magic.service", "--property=InvocationID", "--value"];
    let Some(invocation) = output(Command::new("systemctl").args(show)) else { return false };
    let invocation = invocation.trim();
    if !is_invocation(invocation) {
        return false;
    }
    let mut journal = Command::new("journalctl");
    journal.args(["-b", "--quiet", "--no-pager", "-o", "cat", "-n", "1"]);
    journal.arg(format!("--grep={DONE}")).arg(format!("_SYSTEMD_INVOCATION_ID={invocation}"));
    output(&mut journal).is_some_and(|text| text.contains(DONE))
}

fn is_invocation(text: &str) -> bool {
    text.len() == 32 && text.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f'))
}

/// 짧은 글 하나를 내는 명령. 늦거나 실패하면 `None`.
fn output(command: &mut Command) -> Option<String> {
    let deadline = Instant::now() + TIMEOUT;
    let quiet = command.stdin(Stdio::null()).stderr(Stdio::null()).stdout(Stdio::piped());
    let mut child = quiet.spawn().ok()?;
    let status = loop {
        match child.try_wait() {
            Ok(Some(status)) => break status,
            Ok(None) if Instant::now() < deadline => thread::sleep(Duration::from_millis(5)),
            _ => {
                let _ = child.kill();
                let _ = child.wait();
                return None;
            }
        }
    };
    let mut text = String::new();
    child.stdout.take()?.read_to_string(&mut text).ok()?;
    status.success().then_some(text)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_a_whole_id_is_trusted() {
        assert!(is_invocation("0123456789abcdef0123456789abcdef"));
        assert!(!is_invocation(""));
        assert!(!is_invocation("0123456789ABCDEF0123456789abcdef"));
    }

    #[test]
    fn slow_failed_and_missing_commands_give_nothing() {
        assert_eq!(output(Command::new("echo").arg("ok")).as_deref(), Some("ok\n"));
        assert_eq!(output(&mut Command::new("false")), None);
        assert_eq!(output(&mut Command::new("no-such-command")), None);
        let start = Instant::now();
        assert_eq!(output(Command::new("sleep").arg("5")), None);
        assert!(start.elapsed() < Duration::from_secs(2));
    }
}
