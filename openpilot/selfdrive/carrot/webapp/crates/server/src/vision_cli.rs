//! Terminal adapter. Observations and timers belong to the running web host.
use carrot_protocol::camera::{CameraControl, CameraRequest, CameraStatus};
use carrot_web::http::CAMERA_TEST;
use std::{env, io, net::SocketAddr, time::Duration};

pub(super) const USAGE: &str = "carrot-web vision <start|status|logs|stop> --port PORT [--lines N]";
/// Set only by the web terminal's login shell, so its `carrot` command needs no port.
const ORIGIN: &str = "CARROT_WEB_ORIGIN";

fn shell_origin() -> Option<String> {
    let origin = env::var(ORIGIN).ok()?;
    origin.strip_prefix("http://")?.parse::<SocketAddr>().ok()?;
    Some(origin)
}

fn usage() -> io::Error {
    io::Error::new(io::ErrorKind::InvalidInput, USAGE)
}

pub fn run(name: &str, mut args: impl Iterator<Item = String>) -> io::Result<()> {
    let action = match name {
        "vision_on" => "start".to_owned(),
        "vision_off" => "stop".to_owned(),
        _ => args.next().unwrap_or_default().to_ascii_lowercase(),
    };
    let command = match action.as_str() {
        "start" | "on" => Some(CameraControl::Start),
        "stop" | "off" => Some(CameraControl::Stop),
        "status" | "logs" | "log" => None,
        "" | "help" | "-h" | "--help" => {
            println!("{USAGE}");
            return Ok(());
        }
        _ => return Err(usage()),
    };
    let logs = matches!(action.as_str(), "logs" | "log");
    let (mut port, mut lines) = (None, None);
    while let Some(flag) = args.next() {
        let value = args.next().ok_or_else(usage)?;
        match flag.as_str() {
            "--port" if port.is_none() => {
                let n = value.parse::<u16>().map_err(|_| usage())?;
                if matches!(n, 0 | 6999 | 7000) {
                    return Err(usage());
                }
                port = Some(n);
            }
            "--lines" if logs && lines.is_none() => {
                let n = value.parse::<usize>().map_err(|_| usage())?;
                if n == 0 {
                    return Err(usage());
                }
                lines = Some(n);
            }
            _ => return Err(usage()),
        }
    }

    // The PC comparison host has an ephemeral loopback port.
    let origin = match port {
        Some(port) => format!("http://127.0.0.1:{port}"),
        None => shell_origin().ok_or_else(usage)?,
    };
    let url = format!("{origin}{CAMERA_TEST}");
    let agent: ureq::Agent = ureq::Agent::config_builder()
        .proxy(None)
        .max_redirects(0)
        .timeout_global(Some(Duration::from_secs(3)))
        .build()
        .into();
    let mut response = match command {
        Some(action) => agent
            .post(&url)
            .header("Origin", &origin)
            .header("Content-Type", "application/json")
            .send(serde_json::to_vec(&CameraRequest { action })?.as_slice()),
        None => agent.get(&url).call(),
    }
    .map_err(io::Error::other)?;
    if response.status() != 200 {
        return Err(io::Error::other("unexpected vision status"));
    }
    let bytes = response
        .body_mut()
        .with_config()
        .limit(64 * 1024)
        .read_to_vec()
        .map_err(io::Error::other)?;
    let state: CameraStatus = serde_json::from_slice(&bytes)?;
    if logs {
        let start = state
            .events
            .len()
            .saturating_sub(lines.unwrap_or(usize::MAX));
        for event in &state.events[start..] {
            println!("{}", serde_json::to_string(event)?);
        }
    } else {
        println!("{}", serde_json::to_string(&state)?);
    }
    Ok(())
}
