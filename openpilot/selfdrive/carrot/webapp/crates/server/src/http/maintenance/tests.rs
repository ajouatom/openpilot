use super::*;

fn idle() -> Maintenance {
    Maintenance {
        source: SettingsSource::new(None, None),
        telemetry: Telemetry::default(),
        automatic: None,
        popular_startup: false,
    }
}

#[tokio::test]
async fn one_owner_until_shutdown_or_last_handle_drop() {
    // Dropping Running requests shutdown. A scheduler yield does not guarantee
    // the worker has released its lease. Only retry contention after shutdown.
    async fn restart(path: &Path) -> Running {
        tokio::time::timeout(Duration::from_secs(2), async {
            loop {
                match idle().start(path) {
                    Ok(owner) => return owner,
                    Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                        sleep(Duration::from_millis(5)).await;
                    }
                    Err(e) => panic!("maintenance restart failed: {e}"),
                }
            }
        })
        .await
        .expect("maintenance lease was not released")
    }

    let path = std::env::temp_dir().join(format!("cw-owner-{}", getrandom::u64().unwrap()));
    let owner = idle().start(&path).unwrap();
    task::yield_now().await;
    assert!(matches!(idle().start(&path), Err(e) if e.kind() == io::ErrorKind::WouldBlock));
    owner.shutdown().await.unwrap();
    drop(restart(&path).await);
    restart(&path).await.shutdown().await.unwrap();
    std::fs::remove_file(path).unwrap();
}

#[tokio::test(start_paused = true)]
async fn slow_ticks_never_overlap_and_shutdown_drains_the_running_tick() {
    use tokio::sync::{Notify, mpsc};
    let (stop, signal) = watch::channel(false);
    let (send, mut recv) = mpsc::unbounded_channel();
    let gate = Arc::new(Notify::new());
    let worker = gate.clone();
    let task = task::spawn(periodic(signal, REFRESH, move || {
        let gate = worker.clone();
        send.send(()).unwrap();
        async move {
            gate.notified().await;
            false
        }
    }));
    recv.recv().await.unwrap();
    tokio::time::advance(REFRESH * 10).await;
    gate.notify_one();
    task::yield_now().await;
    assert!(recv.is_empty());
    tokio::time::advance(REFRESH).await;
    recv.recv().await.unwrap();
    stop.send_replace(true);
    task::yield_now().await;
    assert!(!task.is_finished());
    gate.notify_one();
    task.await.unwrap();
    assert!(recv.recv().await.is_none());
}
