//! Loopback fixture. The ordinary server has no sensor socket or native reader.
#[cfg(target_os = "linux")]
#[tokio::main(flavor = "current_thread")]
async fn main() -> std::io::Result<()> {
    use carrot_web::{
        http::{Access, DriveRelay, HostSources, NaviHub, SettingsRoot, router_with_sources},
        jobs::JobStore,
        telemetry::Telemetry,
    };
    use tokio::net::{TcpListener, UnixDatagram};

    let listener = TcpListener::bind(("127.0.0.1", 0)).await?;
    let addr = listener.local_addr()?;
    let socket = UnixDatagram::bind("capture.sock")?;
    let (readings, receive) = Telemetry::from_collector(socket);
    let port = std::env::args().nth(1).expect("WebRTC fixture port");
    let root = std::env::current_dir()?;
    let params = carrot_platform::Params::open(&root.join("params"), "d").unwrap();
    let (navi, collect_navi) =
        NaviHub::from_collector(tokio::net::UnixListener::bind("navi.sock")?, params);
    let app = router_with_sources(
        Access::new(addr),
        JobStore::memory(),
        Some(root.join("data")),
        SettingsRoot::read_only(root.join("params"), "d".into()),
        readings,
        HostSources {
            navi: Some(navi),
            drive: Some(DriveRelay::loopback(port.parse().unwrap())),
            ..HostSources::default()
        },
    );
    println!("http://{addr}");
    tokio::select! {
        result = receive => result,
        result = collect_navi => result,
        result = axum::serve(listener, app) => result,
    }
}

#[cfg(not(target_os = "linux"))]
fn main() {
    panic!("stream_host requires a Linux PC");
}
