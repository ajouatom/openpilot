use super::*;
use serde_json::json;
use std::sync::Mutex;

fn folder() -> PathBuf {
    let id = getrandom::u64().unwrap();
    let dir = env::temp_dir().join(format!("carrot-remote-{id:016x}"));
    fs::create_dir(&dir).unwrap();
    dir
}

/// A stand-in for the tunnel program.
fn script(path: &Path, body: &str) {
    fs::create_dir_all(path.parent().unwrap()).unwrap();
    fs::write(path, format!("#!/bin/sh\n{body}\n")).unwrap();
    fs::set_permissions(path, fs::Permissions::from_mode(0o755)).unwrap();
}

fn remote(dir: &Path) -> Remote {
    Remote(Arc::new(Host {
        stored: dir.join("bin/cloudflared"),
        fixed: Some(dir.join("cloudflared")),
        webhook: None,
        params: dir.join("params"),
        title: "Test",
    }))
}

#[test]
fn only_a_session_address_counts() {
    let banner = "2026 INF |  https://some-words-here.trycloudflare.com       |";
    assert_eq!(address(banner), Some("some-words-here.trycloudflare.com"));
    for line in [
        r#"failed to request quick Tunnel: Post "https://api.trycloudflare.com/tunnel": EOF"#,
        "https://.trycloudflare.com",
        "https://a.b.trycloudflare.com",
        "https://example.com/x.trycloudflare.com",
        "Thank you for trying Cloudflare Tunnel. https://developers.cloudflare.com/",
    ] {
        assert_eq!(address(line), None, "{line}");
    }
}

#[test]
fn the_previous_channel_is_still_a_usable_address() {
    assert!(webhook::unmask(CHANNEL, MASK).is_some_and(|url| webhook::is_discord(&url)));
}

#[test]
fn the_message_keeps_the_known_layout() {
    let device = json!({"carName": "TEST CAR", "serial": "TESTDEVICE01", "branch": "trial",
        "commit": "0123456789abcdef", "commitDate": "2026-01-01 09:00:00"});
    let share = Share {
        id: "0",
        url: "https://a-b.trycloudflare.com/support/terminal/0",
        pin: "012345",
        minutes: 30,
        mode: SupportMode::ApproveEach,
        timeout: 60,
        note: "won't build",
    };
    let time = "2026-01-02 10:00:00";
    let text = message("Carrot Remote Terminal", &share, &device, time);
    assert_eq!(
        text.lines().collect::<Vec<_>>(),
        [
            "# Carrot Remote Terminal",
            "### Session",
            "- Time: 2026-01-02 10:00:00",
            "- Session ID: 0",
            "### Access",
            "- Link: https://a-b.trycloudflare.com/support/terminal/0",
            "- PIN: **__012345__**",
            "- Expires: 30 min",
            "- Permission: 항상 확인",
            "- Approval timeout: 60 sec",
            "### Issue",
            "- Note: won't build",
            "### Device",
            "- Car name: TEST CAR",
            "- DongleId: unknown",
            "- Serial: TESTDEVICE01",
            "- Branch: trial",
            "- Commit: [012345678](https://github.com/ajouatom/openpilot/commit/0123456789abcdef) (2026-01-01 09:00:00)",
        ]
    );
    let share = Share {
        mode: SupportMode::AllowAll,
        note: "",
        ..share
    };
    let text = message("T", &share, &Value::Null, time);
    assert!(text.contains("- Permission: 전체 허용\n### Device\n- Car name: none\n"));
    assert!(text.ends_with("- Commit: unknown (unknown)"));
}

#[test]
fn only_the_published_program_is_kept() {
    let dir = folder();
    let path = dir.join("bin/cloudflared");
    let release = Release {
        url: "",
        bytes: 7,
        sha256: "1310ca2c8932dbd118668bd97442558a3e1f546b5e15c69699dfbd6024f548d8",
    };
    let run = AtomicBool::new(false);
    let mut seen = vec![];
    for body in ["changed", "short", "too long a body"] {
        assert!(store(&release, body.as_bytes(), &path, &run, |_| ()).is_err());
    }
    assert!(
        store(
            &release,
            &b"program"[..],
            &path,
            &AtomicBool::new(true),
            |_| ()
        )
        .is_err()
    );
    assert_eq!(fs::read_dir(dir.join("bin")).unwrap().count(), 0);
    store(&release, &b"program"[..], &path, &run, |value| {
        seen.push(value)
    })
    .unwrap();
    assert_eq!(seen, [100]);
    assert!(program(&path));
    assert_eq!(fs::read_dir(dir.join("bin")).unwrap().count(), 1);
    fs::remove_dir_all(dir).unwrap();
}

#[tokio::test]
async fn a_tunnel_reports_its_address_and_its_end() {
    let dir = folder();
    let program = dir.join("cloudflared");
    script(
        &program,
        r#"echo "$@" > "$(dirname "$0")/args"
echo 'ERR Post "https://api.trycloudflare.com/tunnel"' >&2
echo 'INF |  https://one-two.trycloudflare.com  |' >&2
echo 'INF Registered tunnel connection connIndex=0' >&2
sleep 0.2"#,
    );
    let steps = Mutex::new(vec![]);
    let step = |step, _| steps.lock().unwrap().push(step);
    let mut tunnel = remote(&dir).open(4321, step).await.ok().unwrap();
    assert_eq!(tunnel.host, "one-two.trycloudflare.com");
    assert_eq!(*steps.lock().unwrap(), [SupportStep::Tunnel]);
    assert_eq!(
        fs::read_to_string(dir.join("args")).unwrap().trim(),
        "tunnel --no-autoupdate --url http://127.0.0.1:4321"
    );
    timeout(Duration::from_secs(5), tunnel.ended())
        .await
        .unwrap();

    script(&program, "echo no network >&2; exit 1");
    let failed = remote(&dir).open(4321, |_, _| ()).await.err();
    assert_eq!(failed, Some(SupportStep::Tunnel));
    fs::remove_dir_all(dir).unwrap();
}
