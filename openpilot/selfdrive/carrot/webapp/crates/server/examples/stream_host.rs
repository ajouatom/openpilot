//! Loopback fixture. The ordinary server has no sensor socket or native reader.
//!
//!   stream_host [port]
//!
//! It works in the current folder, and starts the `carrot-vision` beside itself for
//! the road and the driver camera. On a PC that is the example `sample_vision`.
#[cfg(target_os = "linux")]
#[tokio::main(flavor = "current_thread")]
async fn main() -> std::io::Result<()> {
    use carrot_web::{
        RoadHub, Source,
        http::{Access, FeedHub, HostSources, NaviHub, SettingsRoot, router_with_sources},
        jobs::JobStore,
        telemetry::Telemetry,
    };
    use tokio::net::{TcpListener, UnixDatagram, UnixListener};

    let port = std::env::args()
        .nth(1)
        .map_or(0, |port| port.parse().expect("a port"));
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
    let program = std::env::current_exe()?.with_file_name("carrot-vision");
    let vision = |socket: &str| Source {
        socket: root.join(socket),
        program: program.clone(),
    };
    let mut cameras = tokio::task::JoinSet::new();
    let (feeds, run) = FeedHub::supervised(UnixListener::bind("feeds.sock")?, signal.clone());
    cameras.spawn(run);
    let (road, run) = RoadHub::road(vision("road.sock"), params(), signal.clone())?;
    cameras.spawn(run);
    let (cabin, run) = RoadHub::cabin(vision("cabin.sock"), params(), signal)?;
    cameras.spawn(run);
    let mut term = tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())?;
    let app = router_with_sources(
        Access::new(addr),
        JobStore::memory(),
        Some(root.join("data")),
        SettingsRoot::read_only(root.join("params"), "d".into()),
        readings,
        HostSources {
            navi: Some(navi),
            feeds: Some(feeds),
            road: Some(road),
            cabin: Some(cabin),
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
