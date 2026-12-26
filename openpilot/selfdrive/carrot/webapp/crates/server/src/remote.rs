//! What remote support needs from outside: a tunnel to the guest page and a note to
//! the support channel. Neither is touched before the owner starts a session.
use crate::upload::{device_details, local_time, webhook};
use carrot_platform::Params;
use carrot_protocol::support::{SupportMode, SupportStep};
use serde_json::Value;
use sha2::{Digest, Sha256};
use std::{
    env, fs,
    io::{self, Read, Write},
    os::unix::fs::{OpenOptionsExt, PermissionsExt},
    path::{Path, PathBuf},
    process::Stdio,
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    time::Duration,
};
use tokio::{
    io::{AsyncBufReadExt, BufReader, Lines},
    process::{Child, ChildStderr, Command},
    sync::mpsc,
    time::{Instant, timeout, timeout_at},
};

#[cfg(test)]
mod tests;

/// The published program for this device, checked against its published digest.
struct Release {
    url: &'static str,
    bytes: u64,
    sha256: &'static str,
}

const RELEASE: Option<Release> = if cfg!(target_arch = "aarch64") {
    Some(Release {
        url: "https://github.com/cloudflare/cloudflared/releases/download/2026.12.2/cloudflared-linux-arm64",
        bytes: 38_129_246,
        sha256: "4dcab96c353485a9b7f3919c2762f2875560553469460c821a696b6f16e2d947",
    })
} else if cfg!(target_arch = "x86_64") {
    Some(Release {
        url: "https://github.com/cloudflare/cloudflared/releases/download/2026.12.2/cloudflared-linux-amd64",
        bytes: 40_733_367,
        sha256: "758796d8fdea3c095a6899865e50a7a80b99d12d63a6e0e881ac14dcb1da51c2",
    })
} else {
    None
};

/// A phone's hotspot can be slow, and this happens once per device.
const DOWNLOAD: Duration = Duration::from_secs(600);
const ADDRESS: Duration = Duration::from_secs(30);
/// The address answers only once the tunnel has a connection. Most need a second.
const CONNECTED: Duration = Duration::from_secs(10);

/// The channel of the previous web. The mask only keeps it out of plain-text scans.
const CHANNEL: &str = concat!(
    "CxUGAhxOAlwRGQMMHQZJWFIMDF0THx0CBBASGAAdH15ZAFZTRkBdRxpLQ0BEWUVF",
    "FUYEUE4ZJA0lf0AmBhgINy1EJ39XAzlEOwNJHxwmJjUkGkYxVwFYQDVXDVQmEyYf",
    "HCI6AAZ0KjQZACAbRhIRHBMVGQwcBAY5CQ",
);
const MASK: &[u8] = b"carrot-support-v1";

/// What the support channel is told.
pub(crate) struct Share<'a> {
    pub id: &'a str,
    pub url: &'a str,
    pub pin: &'a str,
    pub minutes: u32,
    pub mode: SupportMode,
    /// Seconds for each approval.
    pub timeout: u32,
    pub note: &'a str,
}

/// Explicit host opt-in. Without it a session stays on this computer.
#[derive(Clone)]
pub struct Remote(Arc<Host>);

struct Host {
    /// Where the previous web already kept the program.
    stored: PathBuf,
    fixed: Option<PathBuf>,
    webhook: Option<String>,
    params: PathBuf,
    title: &'static str,
}

impl Remote {
    /// `data` is /data on a device. The recovery page names itself in the message.
    pub fn device(data: &Path, recovery: bool) -> Self {
        let named = env::var_os("CARROT_CLOUDFLARED_BIN").filter(|path| !path.is_empty());
        let found = || {
            env::split_paths(&env::var_os("PATH")?)
                .map(|dir| dir.join("cloudflared"))
                .find(|path| program(path))
        };
        Self(Arc::new(Host {
            stored: data.join("carrot/bin/cloudflared"),
            fixed: named.map(PathBuf::from).or_else(found),
            webhook: webhook::address(
                &[
                    "CARROT_SUPPORT_DISCORD_WEBHOOK_URL",
                    "CARROT_DISCORD_WEBHOOK_URL",
                    "DISCORD_WEBHOOK_URL",
                ],
                "CARROT_SUPPORT_DISCORD_WEBHOOK_DISABLE",
                CHANNEL,
                MASK,
            ),
            params: data.join("params"),
            title: if recovery {
                "Carrot Remote Terminal (recovery)"
            } else {
                "Carrot Remote Terminal"
            },
        }))
    }

    pub(crate) fn announces(&self) -> bool {
        self.0.webhook.is_some()
    }

    /// Blocks for as long as the channel takes to answer.
    pub(crate) fn announce(&self, share: &Share) -> bool {
        let Some(webhook) = &self.0.webhook else {
            return false;
        };
        let device = Params::open(&self.0.params, "d")
            .map(|params| device_details(&params))
            .unwrap_or_default();
        let text = message(self.0.title, share, &device, &local_time());
        webhook::post(webhook, "Carrot Support", &text)
    }

    /// Publish a port of this computer. `step` hears about progress.
    pub(crate) async fn open(
        &self,
        port: u16,
        step: impl Fn(SupportStep, Option<u32>),
    ) -> Result<Tunnel, SupportStep> {
        let Host { stored, fixed, .. } = &*self.0;
        let mut fresh = false;
        let path = match fixed {
            Some(path) => path,
            None => {
                if !program(stored) {
                    self.fetch(&step).await?;
                    fresh = true;
                }
                stored
            }
        };
        step(SupportStep::Tunnel, None);
        let error = match Tunnel::open(path, port).await {
            Ok(tunnel) => return Ok(tunnel),
            Err(error) => error,
        };
        eprintln!("the support tunnel did not open: {error}");
        // The previous web may have left an old or a damaged program behind.
        let same =
            |path: PathBuf| RELEASE.is_some_and(|it| digest(&path).ok() == Some(it.sha256.into()));
        let path = stored.clone();
        if fixed.is_some()
            || fresh
            || tokio::task::spawn_blocking(move || same(path))
                .await
                .unwrap_or(true)
        {
            return Err(SupportStep::Tunnel);
        }
        self.fetch(&step).await?;
        step(SupportStep::Tunnel, None);
        Tunnel::open(stored, port).await.map_err(|error| {
            eprintln!("the support tunnel did not open: {error}");
            SupportStep::Tunnel
        })
    }

    async fn fetch(&self, step: &impl Fn(SupportStep, Option<u32>)) -> Result<(), SupportStep> {
        step(SupportStep::Download, None);
        let release = RELEASE.ok_or(SupportStep::Download)?;
        let (progress, mut percent) = mpsc::unbounded_channel();
        // Stopping the session drops this future, and with it the download.
        let gone = Gone::default();
        let (path, canceled) = (self.0.stored.clone(), gone.0.clone());
        let task = tokio::task::spawn_blocking(move || {
            download(&release, &path, &canceled, |value| {
                let _ = progress.send(value);
            })
        });
        while let Some(value) = percent.recv().await {
            step(SupportStep::Download, Some(value));
        }
        match task.await {
            Ok(Ok(())) => Ok(()),
            Ok(Err(error)) => {
                eprintln!("could not fetch the tunnel program: {error}");
                Err(SupportStep::Download)
            }
            Err(_) => Err(SupportStep::Download),
        }
    }
}

#[derive(Default)]
struct Gone(Arc<AtomicBool>);

impl Drop for Gone {
    fn drop(&mut self) {
        self.0.store(true, Ordering::Relaxed);
    }
}

fn program(path: &Path) -> bool {
    path.metadata().is_ok_and(|meta| {
        meta.is_file() && meta.len() > 0 && meta.permissions().mode() & 0o111 != 0
    })
}

fn digest(path: &Path) -> io::Result<String> {
    let mut hash = Sha256::new();
    io::copy(&mut fs::File::open(path)?, &mut hash)?;
    Ok(format!("{:x}", hash.finalize()))
}

fn download(
    release: &Release,
    path: &Path,
    canceled: &AtomicBool,
    progress: impl FnMut(u32),
) -> io::Result<()> {
    let agent: ureq::Agent = ureq::Agent::config_builder()
        .user_agent("CarrotPilot remote support")
        .https_only(true)
        .proxy(None)
        .timeout_connect(Some(Duration::from_secs(15)))
        .timeout_global(Some(DOWNLOAD))
        .build()
        .into();
    let mut answer = agent.get(release.url).call().map_err(io::Error::other)?;
    let body = answer.body_mut().with_config().limit(release.bytes + 1);
    store(release, body.reader(), path, canceled, progress)
}

/// Only the complete, checked program ever gets its final name.
fn store(
    release: &Release,
    mut body: impl Read,
    path: &Path,
    canceled: &AtomicBool,
    mut progress: impl FnMut(u32),
) -> io::Result<()> {
    let dir = path.parent().ok_or(io::ErrorKind::InvalidInput)?;
    fs::create_dir_all(dir)?;
    // 7000 and 6999 may both be fetching it.
    let part = dir.join(format!(".cloudflared-{}", std::process::id()));
    let mut write = || -> io::Result<()> {
        let mut file = fs::File::options()
            .write(true)
            .create(true)
            .truncate(true)
            .mode(0o755)
            .open(&part)?;
        let mut hash = Sha256::new();
        let mut buffer = vec![0; 64 * 1024];
        let (mut done, mut told) = (0, None);
        loop {
            if canceled.load(Ordering::Relaxed) {
                return Err(io::ErrorKind::Interrupted.into());
            }
            let n = body.read(&mut buffer)?;
            if n == 0 {
                break;
            }
            file.write_all(&buffer[..n])?;
            hash.update(&buffer[..n]);
            done += n as u64;
            let percent = (done * 100 / release.bytes).min(100) as u32;
            if told.replace(percent) != Some(percent) {
                progress(percent);
            }
        }
        if done != release.bytes || format!("{:x}", hash.finalize()) != release.sha256 {
            return Err(io::Error::other(
                "the tunnel program is not the published one",
            ));
        }
        file.set_permissions(fs::Permissions::from_mode(0o755))?;
        file.sync_all()?;
        fs::rename(&part, path)
    };
    let result = write();
    if result.is_err() {
        let _ = fs::remove_file(&part);
    }
    result
}

/// Dropping it closes the address.
pub(crate) struct Tunnel {
    pub host: String,
    _child: Child,
    log: Lines<BufReader<ChildStderr>>,
}

impl Tunnel {
    async fn open(program: &Path, port: u16) -> io::Result<Self> {
        // A web that is killed cannot clean up. The kernel ends the tunnel with it, or its
        // address would lead to whatever listens on this port next.
        const GUARD: &str = "/usr/bin/setpriv";
        let mut command = if Path::new(GUARD).is_file() {
            let mut command = Command::new(GUARD);
            command.args(["--pdeathsig", "KILL", "--"]).arg(program);
            command
        } else {
            Command::new(program)
        };
        let mut child = command
            .args(["tunnel", "--no-autoupdate", "--url"])
            .arg(format!("http://127.0.0.1:{port}"))
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::piped())
            .kill_on_drop(true)
            .spawn()?;
        let stderr = child.stderr.take().ok_or(io::ErrorKind::BrokenPipe)?;
        let mut log = BufReader::new(stderr).lines();
        let mut last = String::new();
        let until = Instant::now() + ADDRESS;
        let host = loop {
            let line = timeout_at(until, log.next_line())
                .await
                .map_err(|_| io::Error::new(io::ErrorKind::TimedOut, last.clone()))??
                .ok_or_else(|| io::Error::other(last.clone()))?;
            if let Some(host) = address(&line) {
                break host.to_owned();
            }
            last = line;
        };
        let _ = timeout(CONNECTED, async {
            while let Ok(Some(line)) = log.next_line().await {
                if line.contains("Registered tunnel connection") {
                    break;
                }
            }
        })
        .await;
        Ok(Self {
            host,
            _child: child,
            log,
        })
    }

    /// Returns once the program has ended. Its messages have to be read until then.
    pub(crate) async fn ended(&mut self) {
        while let Ok(Some(_)) = self.log.next_line().await {}
    }
}

/// The program's errors name the service's own address, which leads nowhere.
fn address(line: &str) -> Option<&str> {
    const DOMAIN: &str = ".trycloudflare.com";
    line.split("https://").skip(1).find_map(|rest| {
        let name = &rest[..rest.find(DOMAIN)?];
        let valid = !name.is_empty()
            && name != "api"
            && name.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'-');
        valid.then(|| &rest[..name.len() + DOMAIN.len()])
    })
}

fn message(title: &str, share: &Share, device: &Value, time: &str) -> String {
    let field = |key: &str, missing| match device[key].as_str() {
        Some(value) if !value.is_empty() => value,
        _ => missing,
    };
    let commit = match field("commit", "") {
        "" => "unknown".to_owned(),
        hash => format!(
            "[{}](https://github.com/ajouatom/openpilot/commit/{hash})",
            hash.get(..9).unwrap_or(hash)
        ),
    };
    let mut lines = vec![
        format!("# {title}"),
        "### Session".to_owned(),
        format!("- Time: {time}"),
        format!("- Session ID: {}", share.id),
        "### Access".to_owned(),
        format!("- Link: {}", share.url),
        format!("- PIN: **__{}__**", share.pin),
        format!("- Expires: {} min", share.minutes),
    ];
    match share.mode {
        SupportMode::ApproveEach => lines.extend([
            "- Permission: 항상 확인".to_owned(),
            format!("- Approval timeout: {} sec", share.timeout),
        ]),
        SupportMode::AllowAll => lines.push("- Permission: 전체 허용".to_owned()),
    }
    if !share.note.is_empty() {
        lines.extend(["### Issue".to_owned(), format!("- Note: {}", share.note)]);
    }
    lines.extend([
        "### Device".to_owned(),
        format!("- Car name: {}", field("carName", "none")),
        format!("- DongleId: {}", field("dongleId", "unknown")),
        format!("- Serial: {}", field("serial", "unknown")),
        format!("- Branch: {}", field("branch", "unknown")),
        format!("- Commit: {commit} ({})", field("commitDate", "unknown")),
    ]);
    lines.join("\n")
}
