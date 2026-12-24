use super::*;
use carrot_platform::Params;
use std::{
    fs,
    os::{fd::AsFd, unix::fs::DirBuilderExt},
    path::PathBuf,
};
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt},
    net::{UnixListener, UnixSocket, UnixStream},
};

struct Fixture(PathBuf);

impl Fixture {
    fn new() -> Self {
        let root = std::env::temp_dir().join(format!("navi-{:016x}", getrandom::u64().unwrap()));
        fs::DirBuilder::new().mode(0o700).create(&root).unwrap();
        fs::create_dir(root.join("d")).unwrap();
        Self(root)
    }

    fn profile(&self) -> PathBuf {
        self.0.join("d/CarrotNaviHudMapProfile")
    }

    fn start(
        &self,
        stop: watch::Receiver<bool>,
    ) -> (NaviHub, tokio::task::JoinHandle<std::io::Result<()>>) {
        let listener = UnixListener::bind(self.0.join("navi.sock")).unwrap();
        let params = Params::open(&self.0, "d").unwrap();
        let (hub, run) = NaviHub::supervised(listener, params, stop);
        (hub, tokio::spawn(run))
    }

    async fn connect(&self, hub: &NaviHub) -> UnixStream {
        let stream = UnixStream::connect(self.0.join("navi.sock")).await.unwrap();
        while !hub.available() {
            tokio::task::yield_now().await;
        }
        stream
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

#[tokio::test]
async fn demand_tracks_the_last_viewer_and_shutdown_drains_an_active_profile() {
    timeout(Duration::from_secs(5), async {
        let fixture = Fixture::new();
        let (stop, rx) = watch::channel(false);
        let (hub, run) = fixture.start(rx);
        let mut peer = fixture.connect(&hub).await;
        assert!(!fixture.0.join(".lock").exists());
        assert!(!fixture.profile().exists());

        let owner = hub.claim(state("cavdy-navdy", false)).unwrap();
        assert_eq!(peer.read_u8().await.unwrap(), 1);
        let video = hub.claim(media("cavdy-navdy")).unwrap();
        assert_eq!(peer.read_u8().await.unwrap(), 2);
        assert_eq!(fs::read(fixture.profile()).unwrap(), b"1");
        drop(video);
        assert_eq!(peer.read_u8().await.unwrap(), 1);
        assert_eq!(fs::read(fixture.profile()).unwrap(), b"0");
        drop(owner);
        assert_eq!(peer.read_u8().await.unwrap(), 0);

        let owner = hub.claim(state("cavdy-navdy", false)).unwrap();
        assert_eq!(peer.read_u8().await.unwrap(), 1);
        let video = hub.claim(media("cavdy-navdy")).unwrap();
        assert_eq!(peer.read_u8().await.unwrap(), 2);
        // A partial collector frame must not hold the host shutdown open.
        peer.write_all(&[0, 0]).await.unwrap();
        stop.send_replace(true);
        run.await.unwrap().unwrap();
        assert!(!hub.available());
        assert!(!hub.allowed());
        assert_eq!(*owner.closed.borrow(), 1013);
        assert_eq!(*video.closed.borrow(), 1013);
        assert_eq!(fs::read(fixture.profile()).unwrap(), b"0");
        assert!(!fixture.0.join("d/CarrotNaviWebBootstrapRequest").exists());
        assert!(peer.read_u8().await.is_err());
    })
    .await
    .unwrap();
}

#[tokio::test]
async fn collector_loss_revokes_the_viewer_before_reconnect_and_sender_loss_stops_accept() {
    timeout(Duration::from_secs(5), async {
        let fixture = Fixture::new();
        fs::write(fixture.profile(), "1").unwrap();
        let (stop, rx) = watch::channel(false);
        let (hub, run) = fixture.start(rx);
        let mut peer = fixture.connect(&hub).await;
        assert_eq!(fs::read(fixture.profile()).unwrap(), b"0");
        let owner = hub.claim(state("cavdy-navdy", false)).unwrap();
        assert_eq!(peer.read_u8().await.unwrap(), 1);
        let video = hub.claim(media("cavdy-navdy")).unwrap();
        assert_eq!(peer.read_u8().await.unwrap(), 2);
        drop(peer);
        while hub.available() {
            tokio::task::yield_now().await;
        }
        assert_eq!(*owner.closed.borrow(), 1013);
        assert_eq!(*video.closed.borrow(), 1013);
        let peer = fixture.connect(&hub).await;
        assert_eq!(fs::read(fixture.profile()).unwrap(), b"0");
        assert_eq!(hub.status()["readerActive"], false);
        drop(peer);
        while hub.available() {
            tokio::task::yield_now().await;
        }
        drop(stop);
        run.await.unwrap().unwrap();
    })
    .await
    .unwrap();
}

#[tokio::test]
async fn a_failed_accept_does_not_end_live_navigation() {
    let fixture = Fixture::new();
    // Bound but not listening yet, so every accept fails.
    let socket = UnixSocket::new_stream().unwrap();
    socket.bind(fixture.0.join("navi.sock")).unwrap();
    let listener =
        std::os::unix::net::UnixListener::from(socket.as_fd().try_clone_to_owned().unwrap());
    let listener = UnixListener::from_std(listener).unwrap();
    let params = Params::open(&fixture.0, "d").unwrap();
    let (stop, rx) = watch::channel(false);
    let (hub, run) = NaviHub::supervised(listener, params, rx);
    let mut run = tokio::spawn(run);
    assert!(timeout(Duration::from_millis(300), &mut run).await.is_err());
    let _listening = socket.listen(1).unwrap();
    let _peer = timeout(Duration::from_secs(5), fixture.connect(&hub))
        .await
        .unwrap();
    stop.send_replace(true);
    timeout(Duration::from_secs(1), run)
        .await
        .unwrap()
        .unwrap()
        .unwrap();
}
