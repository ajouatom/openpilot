use carrot_web::http;
use std::{env, io, net::Ipv4Addr};
use tokio::{net::TcpListener, signal};

// The candidate must never claim the live listener during comparison.
fn port(mut args: impl Iterator<Item = String>) -> Result<u16, &'static str> {
    match (args.next().as_deref(), args.next(), args.next()) {
        (None, None, None) => Ok(0),
        (Some("--port"), Some(value), None) => match value.parse() {
            Ok(6999 | 7000) => Err("reserved service port"),
            Ok(port) => Ok(port),
            Err(_) => Err("invalid port"),
        },
        _ => Err("usage: carrot-web [--port PORT]"),
    }
}

#[cfg(unix)]
fn shutdown() -> io::Result<impl Future<Output = ()>> {
    use signal::unix::{SignalKind, signal};
    let mut terminate = signal(SignalKind::terminate())?;
    let mut interrupt = signal(SignalKind::interrupt())?;
    Ok(async move {
        tokio::select! {
            _ = terminate.recv() => (),
            _ = interrupt.recv() => (),
        }
    })
}

#[cfg(windows)]
fn shutdown() -> io::Result<impl Future<Output = ()>> {
    let mut interrupt = signal::windows::ctrl_c()?;
    Ok(async move {
        interrupt.recv().await;
    })
}

#[tokio::main(flavor = "current_thread")]
async fn main() -> io::Result<()> {
    let port = port(env::args().skip(1)).map_err(io::Error::other)?;
    let stop = shutdown()?;
    let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, port)).await?;
    let bound = listener.local_addr()?;
    println!("listening http://{bound}");
    axum::serve(listener, http::router(http::Access::new(bound)))
        .with_graceful_shutdown(stop)
        .await
}

#[cfg(test)]
mod tests {
    use super::port;

    #[test]
    fn preflight_reserves_both_service_ports_even_if_the_services_are_down() {
        assert_eq!(port(std::iter::empty()), Ok(0));
        for value in ["6999", "7000", "07000"] {
            let args = ["--port".to_string(), value.to_string()];
            assert_eq!(port(args.into_iter()), Err("reserved service port"));
        }
    }
}
