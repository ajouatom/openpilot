use carrot_web::http;
use std::{env, io, net::Ipv4Addr, path::PathBuf};
use tokio::{net::TcpListener, signal};

// The comparison build must never take over a device listener.
fn options(mut args: impl Iterator<Item = String>) -> Result<(u16, Option<PathBuf>), &'static str> {
    let (mut host, mut port, mut settings) = (false, None, None);
    while let Some(flag) = args.next() {
        let value = args.next().ok_or("missing option value")?;
        match flag.as_str() {
            "--host" if !host && value == "127.0.0.1" => host = true,
            "--port" if port.is_none() => {
                port = Some(match value.parse() {
                    Ok(6999 | 7000) => return Err("reserved service port"),
                    Ok(port) => port,
                    Err(_) => return Err("invalid port"),
                });
            }
            "--settings" if settings.is_none() && !value.is_empty() => {
                settings = Some(value.into())
            }
            _ => {
                return Err("usage: carrot-web [--host 127.0.0.1] [--port PORT] [--settings PATH]");
            }
        }
    }
    Ok((port.unwrap_or(0), settings))
}

#[cfg(all(target_os = "linux", feature = "candidate"))]
mod candidate;
#[cfg(target_os = "linux")]
mod startup;
#[cfg(all(target_os = "linux", feature = "candidate"))]
mod trial;
#[cfg(unix)]
mod vision_cli;
#[cfg(target_os = "linux")]
mod watchdog;

fn terminal_message(name: &str, mut args: impl Iterator<Item = String>) -> io::Result<String> {
    const HELP: &str = "carrot-web help [command]";
    const INTRO: &str = "carrot-web web-intro";
    let topic = args.next();
    match (name, topic.as_deref(), args.next()) {
        ("web-intro", None, None) => Ok("/intro?preview=1".into()),
        ("web-intro", _, _) => Err(io::Error::new(io::ErrorKind::InvalidInput, INTRO)),
        ("help", None, None) => {
            let commands = [
                HELP,
                #[cfg(unix)]
                vision_cli::USAGE,
                INTRO,
            ];
            Ok(commands.join("\n"))
        }
        ("help", Some("help"), None) => Ok(HELP.into()),
        ("help", Some("web-intro"), None) => Ok(INTRO.into()),
        #[cfg(unix)]
        ("help", Some("vision" | "vision_on" | "vision_off"), None) => Ok(vision_cli::USAGE.into()),
        _ => Err(io::Error::new(io::ErrorKind::InvalidInput, HELP)),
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
    #[cfg(target_os = "linux")]
    startup::prepare()?;
    let mut args = env::args().skip(1).peekable();
    if let Some(name) = args.next_if(|arg| matches!(arg.as_str(), "help" | "web-intro")) {
        println!("{}", terminal_message(&name, args)?);
        return Ok(());
    }
    #[cfg(unix)]
    if let Some(name) =
        args.next_if(|a| matches!(a.as_str(), "vision" | "vision_on" | "vision_off"))
    {
        return vision_cli::run(&name, args);
    }
    #[cfg(target_os = "linux")]
    let (args, supervise) = {
        #[cfg(feature = "candidate")]
        if let Some(entry) =
            args.next_if(|arg| matches!(arg.as_str(), "trial" | "device-trial" | "device"))
        {
            return trial::run(&entry, args).await;
        }
        #[cfg(feature = "candidate")]
        if args.next_if(|arg| arg == "candidate").is_some() {
            let (port, settings) = options(args).map_err(io::Error::other)?;
            if port != 0 {
                return Err(io::Error::other("candidate requires port 0"));
            }
            return candidate::run(settings, shutdown()?).await;
        }
        let supervise = args.next_if(|arg| arg == "supervise").is_some();
        (args, supervise)
    };
    let (port, settings) = options(args).map_err(io::Error::other)?;
    let stop = shutdown()?;
    #[cfg(target_os = "linux")]
    if supervise {
        return watchdog::run(stop).await;
    }
    if let Some(path) = settings.or_else(|| env::var_os("CARROT_SETTINGS_PATH").map(PathBuf::from))
    {
        carrot_web::load_catalog(&[&path])?;
    }
    let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, port)).await?;
    let bound = listener.local_addr()?;
    println!("listening http://{bound}");
    axum::serve(listener, http::router(http::Access::new(bound)))
        .with_graceful_shutdown(stop)
        .await
}

#[cfg(test)]
mod tests {
    use super::{options, terminal_message};

    #[test]
    fn terminal_help_lists_public_commands_and_preview_has_no_options() {
        let help = terminal_message("help", std::iter::empty()).unwrap();
        assert!(help.contains("carrot-web web-intro"));
        #[cfg(unix)]
        assert!(help.contains(super::vision_cli::USAGE));
        assert!(!help.contains("vision_on") && !help.contains("vision_off"));
        assert_eq!(
            terminal_message("web-intro", std::iter::empty()).unwrap(),
            "/intro?preview=1"
        );
        assert!(terminal_message("web-intro", ["--save".into()].into_iter()).is_err());
        assert!(terminal_message("help", ["unknown".into()].into_iter()).is_err());
    }

    #[test]
    fn preflight_reserves_both_service_ports_even_if_the_services_are_down() {
        assert_eq!(options(std::iter::empty()), Ok((0, None)));
        for value in ["6999", "7000", "07000"] {
            let args = ["--port".to_string(), value.to_string()];
            assert_eq!(options(args.into_iter()), Err("reserved service port"));
        }
    }
}
