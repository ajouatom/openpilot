use super::*;
use crate::terminal::Terminal;
use rustix::process::{Pid, Signal, WaitOptions, kill_process, waitpid};
use std::path::Path;
use tokio::time::timeout;

#[test]
fn replay_keeps_the_exact_tail_and_only_the_slow_reader_lags() {
    let mut output = Output::new(42, 100, 30);
    let mut slow = output.events.subscribe();
    let mut fast = output.events.subscribe();
    let mut stream = Vec::new();
    for byte in 0..=130 {
        let chunk = [byte; READ_SIZE - 1];
        stream.extend_from_slice(&chunk);
        output.publish(&chunk);
        let Event::Output(received) = fast.try_recv().unwrap() else {
            panic!("expected terminal output");
        };
        assert_eq!(&*received, &chunk);
    }
    assert!(matches!(
        slow.try_recv(),
        Err(broadcast::error::TryRecvError::Lagged(_))
    ));
    assert_eq!(output.status().history_bytes, HISTORY_LIMIT);
    assert_eq!(
        output.history.make_contiguous(),
        &stream[stream.len() - HISTORY_LIMIT..]
    );
}

#[tokio::test]
async fn detach_replay_exit_and_stale_tab_are_scoped_to_one_child() {
    timeout(Duration::from_secs(8), async {
        let terminal = Terminal::new(|| Terminal::command(Path::new("/bin/cat")));
        let initial = terminal.status().await;
        assert!(!initial.alive);
        assert_eq!(initial.pid, None);
        assert_eq!((initial.cols, initial.rows), (100, 30));
        let mut first = terminal.attach(80, 24).await.unwrap();
        assert!(first.created);
        let pid = first.status.pid.unwrap();
        assert!(pid > 0);
        first.input(b"marker\n".to_vec()).await.unwrap();
        let mut observed = Vec::new();
        while !observed.windows(6).any(|part| part == b"marker") {
            match first
                .read()
                .await
                .unwrap()
                .expect("missing terminal output")
            {
                Event::Output(bytes) => observed.extend_from_slice(&bytes),
                event => assert!(matches!(event, Event::Path(_))),
            }
        }
        drop(first);
        let detached = terminal.status().await;
        assert!(detached.alive);
        assert_eq!(detached.pid, Some(pid));
        assert_eq!(detached.clients, 0);

        let stale = terminal.attach(40, 10).await.unwrap();
        assert!(!stale.created);
        assert_eq!((stale.status.cols, stale.status.rows), (80, 24));
        assert!(stale.history.starts_with(&observed));
        let mut peer = terminal.attach(80, 24).await.unwrap();
        assert_eq!(peer.status.clients, 2);
        stale.resize(1, u16::MAX).await.unwrap();
        assert!(matches!(
            stale.input(vec![0; INPUT_LIMIT + 1]).await,
            Err(error) if error.kind() == io::ErrorKind::InvalidInput
        ));
        stale.input(vec![4]).await.unwrap(); // VEOF at the start of a line
        let mut resized = false;
        while let Some(event) = peer.read().await.unwrap() {
            resized |= matches!(
                event,
                Event::Resize {
                    cols: 20,
                    rows: 200
                }
            );
        }
        assert!(resized);
        let ended = terminal.status().await;
        assert!(!ended.alive);
        assert_eq!(ended.pid, None);
        assert_eq!((ended.cols, ended.rows), (20, 200));
        assert_eq!((ended.clients, ended.history_bytes), (0, 0));

        let new = terminal.attach(90, 30).await.unwrap();
        assert!(new.created && new.history.is_empty());
        assert!(stale.input(b"old".to_vec()).await.is_err());
        assert!(stale.resize(60, 20).await.is_err());
        stale.end().await.unwrap();
        assert!(terminal.status().await.alive);
        new.end().await.unwrap();
        assert!(!terminal.status().await.alive);
        let attached = terminal.attach(100, 30).await.unwrap();
        terminal.shutdown().await.unwrap();
        assert!(attached.input(vec![1]).await.is_err());
        assert!(terminal.attach(100, 30).await.is_err());
    })
    .await
    .unwrap();
}

#[tokio::test]
async fn a_failed_teardown_does_not_block_the_next_session() {
    timeout(Duration::from_secs(8), async {
        let terminal = Terminal::new(|| Terminal::command(Path::new("/bin/cat")));
        let mut tab = terminal.attach(80, 24).await.unwrap();
        // The session cannot run before this thread yields, so its own wait finds no child.
        let pid = Pid::from_raw(tab.status.pid.unwrap() as i32).unwrap();
        kill_process(pid, Signal::KILL).unwrap();
        waitpid(Some(pid), WaitOptions::empty()).unwrap();
        while tab.read().await.unwrap().is_some() {}
        assert!(tab.end().await.is_err());
        let next = terminal.attach(80, 24).await.unwrap();
        assert!(next.created && next.status.pid.is_some());
        terminal.shutdown().await.unwrap();
    })
    .await
    .unwrap();
}

#[tokio::test]
async fn a_flood_waits_for_a_reading_tab() {
    timeout(Duration::from_secs(20), async {
        let terminal = Terminal::new(|| {
            let mut cmd = Terminal::command(Path::new("/usr/bin/yes"));
            cmd.arg("x".repeat(64));
            cmd
        });
        let mut tab = terminal.attach(80, 24).await.unwrap();
        let mut seen = 0;
        while seen < 4 * HISTORY_LIMIT {
            // A phone on a slow link: far behind what the program can write.
            sleep(Duration::from_millis(2)).await;
            if let Some(Event::Output(bytes)) = tab.read().await.unwrap() {
                seen += bytes.len();
            }
        }
        // Ctrl+C still reaches the program behind the flood.
        tab.input(vec![3]).await.unwrap();
        while tab.read().await.unwrap().is_some() {}
        // Nobody is attached, so nothing holds the output back.
        let detached = terminal.attach(80, 24).await.unwrap();
        drop(detached);
        while terminal.status().await.history_bytes < HISTORY_LIMIT {
            sleep(Duration::from_millis(5)).await;
        }
        terminal.shutdown().await.unwrap();
    })
    .await
    .unwrap();
}
