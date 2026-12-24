//! Loopback fixture. The ordinary server has no sensor socket or native reader.
//!
//!   stream_host <port>          the WebRTC service listens there
//!   stream_host road [port]     the server sends the road video and the driver
//!                               camera itself, on this port
#[cfg(target_os = "linux")]
#[tokio::main(flavor = "current_thread")]
async fn main() -> std::io::Result<()> {
    use carrot_web::{
        RoadHub,
        http::{Access, DriveRelay, HostSources, NaviHub, SettingsRoot, router_with_sources},
        jobs::JobStore,
        telemetry::Telemetry,
    };
    use tokio::net::{TcpListener, UnixDatagram, UnixListener};

    let mut args = std::env::args().skip(1);
    let video = args.next().expect("road, or the port of a WebRTC fixture");
    let port = args.next().map_or(0, |port| port.parse().unwrap());
    let listener = TcpListener::bind(("127.0.0.1", port)).await?;
    let addr = listener.local_addr()?;
    let socket = UnixDatagram::bind("capture.sock")?;
    let (readings, receive) = Telemetry::from_collector(socket);
    let root = std::env::current_dir()?;
    let params = || carrot_platform::Params::open(&root.join("params"), "d").unwrap();
    let (stop, signal) = tokio::sync::watch::channel(false);
    let (navi, collect_navi) =
        NaviHub::supervised(UnixListener::bind("navi.sock")?, params(), signal.clone());
    tokio::pin!(collect_navi);
    let mut cameras = tokio::task::JoinSet::new();
    let (mut road, mut cabin) = (None, None);
    if video == "road" {
        let listener = UnixListener::bind("road.sock")?;
        let (hub, run) = RoadHub::supervised(listener, params(), None, signal.clone());
        road = Some(hub);
        cameras.spawn(run);
        let listener = UnixListener::bind("cabin.sock")?;
        let (hub, run) = RoadHub::cabin(listener, params(), None, signal);
        cabin = Some(hub);
        cameras.spawn(run);
    }
    let drive = road
        .is_none()
        .then(|| DriveRelay::loopback(video.parse().unwrap()));
    let mut term = tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())?;
    let app = router_with_sources(
        Access::new(addr),
        JobStore::memory(),
        Some(root.join("data")),
        SettingsRoot::read_only(root.join("params"), "d".into()),
        readings,
        HostSources {
            navi: Some(navi),
            drive,
            road,
            cabin,
            ..HostSources::default()
        },
    )
    .into_make_service_with_connect_info::<std::net::SocketAddr>();
    println!("http://{addr}");
    let result = tokio::select! {
        result = receive => result,
        result = &mut collect_navi => return result,
        result = axum::serve(listener, app) => result,
        _ = term.recv() => Ok(()),
    };
    stop.send_replace(true);
    collect_navi.await?;
    while let Some(run) = cameras.join_next().await {
        run??;
    }
    result
}

#[cfg(not(target_os = "linux"))]
fn main() {
    panic!("stream_host requires a Linux PC");
}
