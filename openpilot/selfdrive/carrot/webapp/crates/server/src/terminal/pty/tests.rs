use super::*;
use rustix::process::test_kill_process;

fn fixture(source: &str) -> Pty {
    let mut cmd = command(Path::new("/usr/bin/python3"));
    cmd.args(["-I", "-S", "-u", "-c", source]);
    Pty::spawn(cmd, 90, 24).unwrap()
}

async fn expect(pty: &Pty, suffix: &[u8]) {
    let mut data = Vec::new();
    timeout(Duration::from_secs(3), async {
        let mut buf = [0; 128];
        while !data.ends_with(suffix) {
            let n = pty.read(&mut buf).await.unwrap();
            assert!(
                n > 0 && data.len() < 4096,
                "{}",
                String::from_utf8_lossy(&data)
            );
            data.extend_from_slice(&buf[..n]);
        }
    })
    .await
    .unwrap_or_else(|_| panic!("PTY timed out waiting for {suffix:?}, received {data:?}"));
}

#[tokio::test]
async fn controlling_tty_resizes_interrupts_and_drains_after_exit() {
    let pty = fixture(
        r#"
import os, signal
assert os.tcgetpgrp(0) == os.getpid()
assert os.get_terminal_size() == (90, 24)
# Queue Ctrl+C even if it arrives between ready and sigwait. Do not run
# a Python signal handler concurrently with the blocking input below.
interrupt = {signal.SIGINT}
signal.pthread_sigmask(signal.SIG_BLOCK, interrupt)
print("ready")
assert signal.sigwait(interrupt) == signal.SIGINT
print("interrupted")
assert input() == "resize"
assert os.get_terminal_size() == (112, 36)
os.write(1, b"\xffdone")
"#,
    );
    expect(&pty, b"ready\r\n").await;
    // Simulate another owner holding the slave open after the leader exits.
    let _slave = peer(pty.master.get_ref()).unwrap();
    pty.write_all(b"\x03").await.unwrap();
    expect(&pty, b"interrupted\r\n").await;
    pty.resize(112, 36).unwrap();
    pty.write_all(b"resize\r").await.unwrap();
    expect(&pty, b"\xffdone").await;
    let n = timeout(Duration::from_secs(3), pty.read(&mut [0; 16]))
        .await
        .unwrap()
        .unwrap();
    assert_eq!(n, 0);
    pty.shutdown().await.unwrap();
}

#[tokio::test]
async fn shutdown_reaps_even_if_hangup_is_ignored() {
    let pty = fixture(
        r#"
import signal
signal.signal(signal.SIGHUP, signal.SIG_IGN)
print("ready")
signal.pause()
"#,
    );
    expect(&pty, b"ready\r\n").await;
    let pid = pty.pid;
    pty.shutdown().await.unwrap();
    let result = waitid(
        WaitId::Pid(pid),
        WaitIdOptions::EXITED | WaitIdOptions::NOHANG,
    );
    assert!(matches!(result, Err(Errno::CHILD)));
}

#[tokio::test]
async fn shutdown_ends_the_jobs_of_a_shell_that_did_not() {
    let pty = fixture(
        r#"
import os, signal, subprocess
signal.signal(signal.SIGHUP, lambda *_: None)
job = subprocess.Popen(["/bin/sleep", "300"], preexec_fn=os.setpgrp)
print(f"{job.pid:07}")
while True: signal.pause()
"#,
    );
    let mut line = [0; 9];
    let mut read = 0;
    while read < line.len() {
        read += timeout(Duration::from_secs(3), pty.read(&mut line[read..]))
            .await
            .unwrap()
            .unwrap();
    }
    let job = std::str::from_utf8(&line[..7]).unwrap().parse().unwrap();
    let job = Pid::from_raw(job).unwrap();
    test_kill_process(job).unwrap();
    pty.shutdown().await.unwrap();
    timeout(Duration::from_secs(3), async {
        while test_kill_process(job).is_ok() {
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
    })
    .await
    .unwrap();
}
