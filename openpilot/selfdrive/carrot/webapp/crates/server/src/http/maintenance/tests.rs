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
    let path = std::env::temp_dir().join(format!("cw-owner-{}", getrandom::u64().unwrap()));
    let owner = idle().start(&path).unwrap();
    task::yield_now().await;
    assert!(matches!(idle().start(&path), Err(e) if e.kind() == io::ErrorKind::WouldBlock));
    owner.shutdown().await.unwrap();
    drop(idle().start(&path).unwrap());
    task::yield_now().await;
    idle().start(&path).unwrap().shutdown().await.unwrap();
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
