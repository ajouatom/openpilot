//! Loopback fixture. The ordinary server has no sensor socket or native reader.
#[cfg(target_os = "linux")]
#[tokio::main(flavor = "current_thread")]
async fn main() -> std::io::Result<()> {
    use carrot_web::{
        http::{Access, SettingsRoot, router_with_services},
        jobs::JobStore,
        telemetry::Telemetry,
    };
    use tokio::net::{TcpListener, UnixDatagram};

    let listener = TcpListener::bind(("127.0.0.1", 0)).await?;
    let addr = listener.local_addr()?;
    let socket = UnixDatagram::bind("capture.sock")?;
    let (readings, receive) = Telemetry::from_collector(socket);
    let app = router_with_services(
        Access::new(addr),
        JobStore::memory(),
        None,
        Some(SettingsRoot::read_only(
            std::env::current_dir()?.join("params"),
            "d".into(),
        )),
        readings,
    );
    println!("http://{addr}");
    tokio::select! {
        result = receive => result,
        result = axum::serve(listener, app) => result,
    }
}

#[cfg(not(target_os = "linux"))]
fn main() {
    panic!("stream_host requires a Linux PC");
}
