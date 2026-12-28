//! One local PTY per host. A browser owns a subscription, never the child.
mod login;
mod pty;
mod session;

use session::Session;
pub use session::{Attachment, Event, Status};
use std::{
    env, io,
    net::SocketAddr,
    path::{Path, PathBuf},
    process::Command,
    sync::Arc,
};
use tokio::sync::Mutex;

#[derive(Clone)]
pub struct Terminal {
    make: Arc<dyn Fn() -> Command + Send + Sync>,
    host: Arc<Mutex<Host>>,
}

#[derive(Default)]
struct Host {
    session: Option<Session>,
    closed: bool,
}

impl Terminal {
    /// The host chooses the executable and arguments, independent of client input.
    pub fn new(make: impl Fn() -> Command + Send + Sync + 'static) -> Self {
        Self {
            make: Arc::new(make),
            host: Default::default(),
        }
    }

    /// The device's own login shell, opened in `folder`. `addr` is where this host listens,
    /// so the `carrot` command in the shell reaches it. The shell starts with the first tab
    /// and ends with `shutdown`, which the maintenance owner calls when the server stops.
    pub fn login_shell(folder: impl Into<PathBuf>, addr: SocketAddr) -> Self {
        let folder = folder.into();
        let root = rustix::process::geteuid().is_root();
        Self::new(move || login::command(&folder, addr, env::vars_os(), root))
    }

    pub fn command(program: &Path) -> Command {
        pty::command(program)
    }

    pub async fn attach(&self, cols: u16, rows: u16) -> io::Result<Attachment> {
        let mut host = self.host.lock().await;
        if host.closed {
            return Err(io::ErrorKind::NotConnected.into());
        }
        if let Some(session) = &host.session {
            if let Some(attachment) = session.attach() {
                return Ok(attachment);
            }
            // Never overlap a new generation with the old child's teardown. Its error
            // belongs to the tabs of that generation and must not refuse this one.
            let _ = session.end().await;
        }
        let (session, attachment) = Session::start((self.make)(), cols, rows)?;
        host.session = Some(session);
        Ok(attachment)
    }

    /// Type for someone who has no tab of their own.
    pub async fn input(&self, bytes: Vec<u8>) -> io::Result<()> {
        self.attach(100, 30).await?.input(bytes).await
    }

    pub async fn forget(&self) {
        if let Some(session) = &self.host.lock().await.session {
            session.forget();
        }
    }

    pub async fn status(&self) -> Status {
        let host = self.host.lock().await;
        host.session
            .as_ref()
            .map(Session::status)
            // The old status endpoint advertises its initial geometry before attach.
            .unwrap_or(Status {
                cols: 100,
                rows: 30,
                ..Status::default()
            })
    }

    pub async fn shutdown(&self) -> io::Result<()> {
        let mut host = self.host.lock().await;
        host.closed = true;
        if let Some(session) = &host.session {
            session.end().await?;
            host.session = None;
        }
        Ok(())
    }
}
