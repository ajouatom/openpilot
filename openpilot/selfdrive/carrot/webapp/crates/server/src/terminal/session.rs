use super::pty::Pty;
use std::{
    collections::VecDeque,
    io,
    process::Command,
    sync::{Arc, Mutex, Weak},
    time::Duration,
};
use tokio::{
    sync::{Notify, broadcast, mpsc, oneshot, watch},
    time::{Instant, sleep, timeout_at},
};

const HISTORY_LIMIT: usize = 512 * 1024;
const READ_SIZE: usize = 4096;
const INPUT_LIMIT: usize = 16 * 1024;
const WRITE_TIMEOUT: Duration = Duration::from_secs(2);
/// Longer than one stream write may take, so a tab that stopped reading is gone by then.
const CATCH_UP: Duration = Duration::from_secs(1);
/// Busy output asks for the folder at most this often.
const FOLDER_INTERVAL: Duration = Duration::from_millis(200);

#[derive(Clone, Copy, Debug, Default)]
pub struct Status {
    pub alive: bool,
    pub pid: Option<u32>,
    pub clients: usize,
    pub cols: u16,
    pub rows: u16,
    pub history_bytes: usize,
}

#[derive(Clone, Debug)]
pub enum Event {
    Output(Arc<[u8]>),
    Resize { cols: u16, rows: u16 },
    Path(Arc<str>),
}

/// Subscribing and copying history share the same critical section as publishing.
/// A byte belongs to either replay or the live stream, even during busy output.
struct Output {
    pid: u32,
    history: VecDeque<u8>,
    events: broadcast::Sender<Event>,
    cols: u16,
    rows: u16,
    path: Option<Arc<str>>,
}

impl Output {
    fn new(pid: u32, cols: u16, rows: u16) -> Self {
        Self {
            pid,
            history: VecDeque::new(),
            events: broadcast::channel(HISTORY_LIMIT / READ_SIZE).0,
            cols,
            rows,
            path: None,
        }
    }

    fn status(&self) -> Status {
        Status {
            alive: true,
            pid: Some(self.pid),
            clients: self.events.receiver_count(),
            cols: self.cols,
            rows: self.rows,
            history_bytes: self.history.len(),
        }
    }

    fn subscribe(&self, control: &Control, created: bool) -> Attachment {
        Attachment {
            events: self.events.subscribe(),
            control: control.clone(),
            history: self.history.iter().copied().collect(),
            status: self.status(),
            path: self.path.clone(),
            created,
        }
    }

    /// Half of the stream is waiting for the slowest attached tab.
    fn crowded(&self) -> bool {
        self.events.len() >= HISTORY_LIMIT / READ_SIZE / 2
    }

    fn publish(&mut self, bytes: &[u8]) {
        let excess = (self.history.len() + bytes.len()).saturating_sub(HISTORY_LIMIT);
        self.history.drain(..excess);
        self.history.extend(bytes);
        let _ = self.events.send(Event::Output(Arc::from(bytes)));
    }

    fn enter(&mut self, path: &str) {
        if self.path.as_deref() != Some(path) {
            let path: Arc<str> = path.into();
            self.path = Some(path.clone());
            let _ = self.events.send(Event::Path(path));
        }
    }

    fn resize(&mut self, pty: &Pty, cols: u16, rows: u16) -> io::Result<()> {
        let (cols, rows) = geometry(cols, rows);
        if (cols, rows) != (self.cols, self.rows) {
            pty.resize(cols, rows)?;
            self.cols = cols;
            self.rows = rows;
            let _ = self.events.send(Event::Resize { cols, rows });
        }
        Ok(())
    }
}

enum Phase {
    Running,
    Stopping,
    Ended {
        result: io::Result<()>,
        cols: u16,
        rows: u16,
    },
}

/// Each generation has distinct channels. Stale handles cannot target a new PTY.
#[derive(Clone)]
struct Control {
    phase: watch::Sender<Phase>,
    requests: mpsc::Sender<Request>,
}

impl Control {
    fn running(&self) -> bool {
        !self.phase.is_closed() && matches!(*self.phase.borrow(), Phase::Running)
    }

    fn stop(&self) {
        self.phase.send_if_modified(|phase| {
            if matches!(phase, Phase::Running) {
                *phase = Phase::Stopping;
                return true;
            }
            false
        });
    }

    async fn end(&self) -> io::Result<()> {
        self.stop();
        // Only the PTY task owns a receiver, held until the child is reaped.
        self.phase.closed().await;
        match &*self.phase.borrow() {
            Phase::Ended { result: Ok(()), .. } => Ok(()),
            Phase::Ended {
                result: Err(error), ..
            } => Err(error.kind().into()),
            _ => Err(io::ErrorKind::BrokenPipe.into()),
        }
    }

    async fn request(&self, action: Action) -> io::Result<()> {
        if !self.running() {
            return Err(io::ErrorKind::NotConnected.into());
        }
        let (reply, done) = oneshot::channel();
        let request = Request {
            action,
            reply,
            deadline: Instant::now() + WRITE_TIMEOUT,
        };
        self.requests
            .try_send(request)
            .map_err(|error| match error {
                mpsc::error::TrySendError::Full(_) => io::ErrorKind::WouldBlock,
                mpsc::error::TrySendError::Closed(_) => io::ErrorKind::NotConnected,
            })?;
        done.await.map_err(|_| io::ErrorKind::BrokenPipe)?
    }
}

pub struct Attachment {
    pub history: Vec<u8>,
    pub created: bool,
    pub status: Status,
    /// Folder of the foreground program, once the host could read it.
    pub path: Option<Arc<str>>,
    control: Control,
    events: broadcast::Receiver<Event>,
}

impl Attachment {
    pub async fn read(&mut self) -> io::Result<Option<Event>> {
        match self.events.recv().await {
            Ok(event) => Ok(Some(event)),
            Err(broadcast::error::RecvError::Closed) => Ok(None),
            Err(broadcast::error::RecvError::Lagged(_)) => Err(io::ErrorKind::InvalidData.into()),
        }
    }

    pub async fn input(&self, bytes: Vec<u8>) -> io::Result<()> {
        if bytes.len() > INPUT_LIMIT {
            return Err(io::ErrorKind::InvalidInput.into());
        }
        self.control.request(Action::Input(bytes)).await
    }

    pub async fn resize(&self, cols: u16, rows: u16) -> io::Result<()> {
        self.control.request(Action::Resize(cols, rows)).await
    }

    pub async fn end(&self) -> io::Result<()> {
        self.control.end().await
    }
}

enum Action {
    Input(Vec<u8>),
    Resize(u16, u16),
}

struct Request {
    action: Action,
    reply: oneshot::Sender<io::Result<()>>,
    deadline: Instant,
}

fn geometry(cols: u16, rows: u16) -> (u16, u16) {
    (cols.clamp(20, 400), rows.clamp(8, 200))
}

pub(super) struct Session {
    output: Weak<Mutex<Output>>,
    control: Control,
}

impl Session {
    pub(super) fn start(command: Command, cols: u16, rows: u16) -> io::Result<(Self, Attachment)> {
        let (cols, rows) = geometry(cols, rows);
        let pty = Pty::spawn(command, cols, rows)?;
        let (phase, mut stop) = watch::channel(Phase::Running);
        let (requests, rx) = mpsc::channel(8);
        let control = Control { phase, requests };
        let output = Output::new(pty.pid(), cols, rows);
        let attachment = output.subscribe(&control, true);
        let output = Arc::new(Mutex::new(output));
        let session = Self {
            output: Arc::downgrade(&output),
            control: control.clone(),
        };
        tokio::spawn(async move {
            let active = Notify::new();
            tokio::select! {
                biased;
                _ = stop.changed() => {}
                _ = read_output(&pty, &output, &active) => {}
                _ = follow_folder(&pty, &output, &active) => {}
                _ = process_requests(&pty, &output, rx) => {}
            }
            control.stop();
            let result = pty.shutdown().await;
            // Keep only the final geometry once the transcript and child are gone.
            let (cols, rows) = {
                let output = output.lock().unwrap();
                (output.cols, output.rows)
            };
            control
                .phase
                .send_replace(Phase::Ended { result, cols, rows });
            drop(output);
            drop(stop);
        });
        Ok((session, attachment))
    }

    pub(super) fn attach(&self) -> Option<Attachment> {
        let output = self.output.upgrade()?;
        let output = output.lock().unwrap();
        if !self.control.running() {
            return None;
        }
        Some(output.subscribe(&self.control, false))
    }

    /// Tabs that open later start without the earlier output.
    pub(super) fn forget(&self) {
        if let Some(output) = self.output.upgrade() {
            output.lock().unwrap().history.clear();
        }
    }

    pub(super) fn status(&self) -> Status {
        if let Some(output) = self.output.upgrade() {
            let output = output.lock().unwrap();
            if self.control.running() {
                return output.status();
            }
            return Status {
                cols: output.cols,
                rows: output.rows,
                ..Status::default()
            };
        }
        match &*self.control.phase.borrow() {
            Phase::Ended { cols, rows, .. } => Status {
                cols: *cols,
                rows: *rows,
                ..Status::default()
            },
            _ => Status::default(),
        }
    }

    pub(super) async fn end(&self) -> io::Result<()> {
        self.control.end().await
    }
}

impl Drop for Session {
    fn drop(&mut self) {
        self.control.stop();
    }
}

async fn read_output(pty: &Pty, output: &Mutex<Output>, active: &Notify) {
    let mut buffer = [0; READ_SIZE];
    while let Ok(n) = pty.read(&mut buffer).await {
        if n == 0 {
            break;
        }
        output.lock().unwrap().publish(&buffer[..n]);
        active.notify_one();
        // A continuously writable terminal must not starve input or shutdown.
        tokio::task::yield_now().await;
        // Let the program wait for a slow link instead of cutting the tab off.
        let deadline = Instant::now() + CATCH_UP;
        while output.lock().unwrap().crowded() && Instant::now() < deadline {
            sleep(Duration::from_millis(5)).await;
        }
    }
}

/// A changed folder is always followed by a new prompt, so an idle shell costs nothing.
async fn follow_folder(pty: &Pty, output: &Mutex<Output>, active: &Notify) {
    loop {
        active.notified().await;
        sleep(FOLDER_INTERVAL).await;
        if let Some(path) = pty.folder() {
            output.lock().unwrap().enter(&path.to_string_lossy());
        }
    }
}

async fn process_requests(pty: &Pty, output: &Mutex<Output>, mut rx: mpsc::Receiver<Request>) {
    while let Some(request) = rx.recv().await {
        if request.reply.is_closed() {
            continue;
        }
        let result = if Instant::now() >= request.deadline {
            Err(io::ErrorKind::TimedOut.into())
        } else {
            match request.action {
                Action::Input(bytes) => timeout_at(request.deadline, pty.write_all(&bytes))
                    .await
                    .unwrap_or_else(|_| Err(io::ErrorKind::TimedOut.into())),
                Action::Resize(cols, rows) => output.lock().unwrap().resize(pty, cols, rows),
            }
        };
        let _ = request.reply.send(result);
    }
}

#[cfg(test)]
mod tests;
