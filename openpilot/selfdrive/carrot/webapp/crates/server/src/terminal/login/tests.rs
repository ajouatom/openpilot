use super::*;
use crate::terminal::{Attachment, Event, Terminal};
use rustix::process::{Pid, test_kill_process};
use std::time::Duration;
use tokio::time::{sleep, timeout};

// The distribution prints its login message first, which can pass 15 s on a busy PC.
const WAIT: Duration = Duration::from_secs(60);

fn origin() -> SocketAddr {
    "127.0.0.1:7000".parse().unwrap()
}

/// Read until the marker follows a line break, so the echoed input never matches.
async fn answer(tab: &mut Attachment, input: &str, marker: &str) -> String {
    tab.input(format!("{input}\r").into_bytes()).await.unwrap();
    let mut seen = Vec::new();
    let marker = format!("\n{marker}=");
    timeout(WAIT, async {
        loop {
            if let Some(Event::Output(bytes)) = tab.read().await.unwrap() {
                seen.extend_from_slice(&bytes);
            }
            let text = String::from_utf8_lossy(&seen);
            let line = text
                .split_once(&marker)
                .and_then(|(_, rest)| rest.split_once('\r'));
            if let Some((value, _)) = line {
                return value.to_owned();
            }
        }
    })
    .await
    .unwrap_or_else(|_| panic!("no {marker:?} in {:?}", String::from_utf8_lossy(&seen)))
}

#[tokio::test]
async fn login_shell_starts_on_attach_and_takes_its_jobs_with_it() {
    let home = env::temp_dir().join(format!("cw-login-{}", getrandom::u64().unwrap()));
    let folder = home.join("open pilot");
    std::fs::create_dir_all(folder.join("next")).unwrap();
    let folder = folder.canonicalize().unwrap();
    let vars = [
        ("HOME", home.as_os_str()),
        ("PATH", OsStr::new("/usr/bin:/bin")),
        ("TMUX", OsStr::new("/tmp/outer")),
        ("CARROT_WEB_WATCHDOG_PID", OsStr::new("1")),
    ]
    .map(|(name, value)| (OsString::from(name), value.to_owned()));
    let terminal = Terminal::new({
        let folder = folder.clone();
        move || command(&folder, origin(), vars.clone().into_iter(), false)
    });
    assert!(
        !terminal.status().await.alive,
        "status must not start a shell"
    );

    let mut tab = terminal.attach(90, 24).await.unwrap();
    let ask = r#"shopt -q login_shell && printf '\nlogin=%s|%s|%s|%s|%s\n' "$PWD" "$-" "${TMUX-none}" "${CARROT_WEB_WATCHDOG_PID-none}" "$CARROT_WEB_ORIGIN""#;
    let login = answer(&mut tab, ask, "login").await;
    let parts: Vec<_> = login.split('|').collect();
    assert_eq!(parts[0], folder.to_str().unwrap());
    // Interactive with job control, so a foreground job owns Ctrl+C.
    assert!(parts[1].contains('i') && parts[1].contains('m'), "{login}");
    assert_eq!(parts[2..], ["none", "none", "http://127.0.0.1:7000"]);
    assert_eq!(
        answer(&mut tab, r"printf '\nkind=%s\n' $(type -t carrot)", "kind").await,
        "function"
    );

    // Each keyboard step of a syllable replaces the one before it.
    let hangul = "printf '\\nword=%s\\n' ㅎ\x7f하\x7f한글ㄱ\x7f";
    assert_eq!(answer(&mut tab, hangul, "word").await, "한글");
    // Also where the terminal itself edits the line.
    let ask = r#"printf '\nask=1\n'; read -r word; printf '\nplain=%s\n' "$word""#;
    answer(&mut tab, ask, "ask").await;
    assert_eq!(answer(&mut tab, "ㅎ\x7f하\x7f한", "plain").await, "한");

    tab.input(b"cd next\r".to_vec()).await.unwrap();
    let next = folder.join("next");
    timeout(WAIT, async {
        while !matches!(tab.read().await.unwrap(), Some(Event::Path(path)) if *path == *next.to_string_lossy()) {}
    })
    .await
    .unwrap();
    // A later tab learns the folder right away.
    let peer = terminal.attach(90, 24).await.unwrap();
    assert_eq!(peer.path.as_deref(), next.to_str());

    let job = answer(&mut tab, r#"sleep 300 & printf '\njob=%s\n' "$!""#, "job").await;
    let job = Pid::from_raw(job.parse().unwrap()).unwrap();
    test_kill_process(job).unwrap();
    terminal.shutdown().await.unwrap();
    timeout(WAIT, async {
        while test_kill_process(job).is_ok() {
            sleep(Duration::from_millis(20)).await;
        }
    })
    .await
    .expect("a background job outlived the web host");
    std::fs::remove_dir_all(home).unwrap();
}

#[test]
fn a_root_host_switches_to_the_device_user() {
    let cmd = command(
        Path::new("/data/openpilot"),
        origin(),
        std::iter::empty(),
        true,
    );
    let args: Vec<_> = cmd.get_args().map(|arg| arg.to_str().unwrap()).collect();
    assert_eq!(args[2..5], ["/bin/su", "--login", "--session-command"]);
    assert_eq!(args[6..9], ["comma", "carrot-terminal", "/data/openpilot"]);
    assert_eq!(args.last(), Some(&"http://127.0.0.1:7000"));
}
