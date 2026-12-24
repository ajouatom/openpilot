//! V05 runs the packaged server against a private synthetic publisher and fixture.
//! Only the sibling collector links native msgq and owns its signal handlers.
use carrot_web::{
    http::{Access, SettingsRoot, router_with_services},
    jobs::JobStore,
    telemetry::Telemetry,
};
use std::{
    env, fs, io,
    net::{Ipv4Addr, SocketAddr},
    os::unix::fs::MetadataExt,
    path::{Path, PathBuf},
    process::Stdio,
    time::Duration,
};
use tokio::{
    io::AsyncReadExt,
    net::{TcpListener, UnixDatagram},
    process::{Child, Command},
    time::timeout,
};

pub(super) const SOCKET: &str = "capture.sock";

pub(super) fn fixture() -> io::Result<PathBuf> {
    let root = env::current_dir()?;
    let meta = root.metadata()?;
    let prefix = env::var("OPENPILOT_PREFIX").map_err(io::Error::other)?;
    if !prefix.starts_with("cw-test-")
        || root.parent() != Some(Path::new("/tmp"))
        || root.file_name() != Some(prefix.as_ref())
        || meta.uid() != rustix::process::getuid().as_raw()
        || meta.mode() & 0o077 != 0
        || env::var("SIMULATION").as_deref() != Ok("1")
        || Path::new("/TICI").try_exists()?
        || Path::new("/AGNOS").try_exists()?
    {
        return Err(io::Error::other("expected a private simulation fixture"));
    }
    for dir in ["params", "params/d", "data", "data/state", "jobs"] {
        if !root.join(dir).symlink_metadata()?.is_dir() {
            return Err(io::Error::other("invalid fixture directory"));
        }
    }
    Ok(root)
}

async fn connect() -> io::Result<Child> {
    let mut child = Command::new(env::current_exe()?.with_file_name("carrot-collector"))
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .process_group(0)
        .kill_on_drop(true)
        .spawn()?;
    let mut output = child.stdout.take().unwrap();
    let mut reply = [0; 6];
    timeout(Duration::from_secs(5), output.read_exact(&mut reply)).await??;
    if &reply != b"ready\n" {
        return Err(io::Error::other("collector did not attach"));
    }
    Ok(child)
}

pub(super) async fn run(
    settings: Option<PathBuf>,
    stop: impl Future<Output = ()>,
) -> io::Result<()> {
    let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).await?;
    if matches!(listener.local_addr()?.port(), 6999 | 7000) {
        return Err(io::Error::other("reserved service port"));
    }
    serve(listener, settings, false, stop).await
}

pub(super) async fn serve(
    listener: TcpListener,
    settings: Option<PathBuf>,
    brightness: bool,
    stop: impl Future<Output = ()>,
) -> io::Result<()> {
    let root = fixture()?;
    if let Some(path) = settings {
        carrot_web::load_catalog(&[&path])?;
    }
    let jobs = JobStore::read_only(&root.join("jobs"))
        .map_err(|_| io::Error::other("cannot read job ledger"))?;
    let params = SettingsRoot::read_only(root.join("params"), "d".into());
    let params = if brightness {
        params.with_brightness()
    } else {
        params
    };
    let addr: SocketAddr = listener.local_addr()?;
    let socket = UnixDatagram::bind(SOCKET)?;
    let connected = connect().await;
    // A connected datagram peer no longer needs the name. Never unlink before bind.
    fs::remove_file(SOCKET)?;
    let mut child = connected?;
    // Child::wait would otherwise close the shutdown pipe before serving.
    let mut control = child.stdin.take();
    let (telemetry, receive) = Telemetry::from_collector(socket);
    let app = router_with_services(
        Access::new(addr),
        jobs,
        Some(root.join("data")),
        Some(params),
        telemetry,
    );
    println!("listening http://{addr}");
    let server = axum::serve(listener, app).into_future();
    tokio::pin!(server, stop, receive);
    // Loss of telemetry should let readings expire without taking HTTP down.
    let result = loop {
        tokio::select! {
            result = &mut server => break result,
            () = &mut stop => break Ok(()),
            status = child.wait(), if control.is_some() => {
                eprintln!("collector exited: {status:?}");
                drop(control.take());
            }
            result = &mut receive, if control.is_some() => {
                eprintln!("collector socket closed: {result:?}");
                drop(control.take());
            }
        }
    };
    // Closing stdin lets the native reader release its slots before we exit.
    drop(control);
    match timeout(Duration::from_secs(3), child.wait()).await {
        Ok(status) => {
            status?;
        }
        Err(_) => {
            child.kill().await?;
            return Err(io::Error::other("collector shutdown timed out"));
        }
    }
    result
}
