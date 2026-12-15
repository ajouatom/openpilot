//! Receive process exits and store diagnostics on the device.
use super::store::{self, Prepared, Store};
use openpilot_logging::Fields;
use std::{
    fs, io,
    os::unix::{
        fs::{MetadataExt, PermissionsExt},
        net::UnixDatagram,
    },
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    thread::{self, JoinHandle},
    time::{Duration, SystemTime, UNIX_EPOCH},
};

pub trait Provider: Send + Sync + 'static {
    fn capture(&self, event: &Fields) -> io::Result<String>;
    fn payload(&self, event: &Fields) -> io::Result<Fields>;
}
pub struct Collector {
    stop: Arc<AtomicBool>,
    task: Option<JoinHandle<()>>,
    socket: PathBuf,
    identity: (u64, u64),
}
impl Collector {
    pub fn start(root: PathBuf, address: PathBuf, provider: Arc<dyn Provider>) -> io::Result<Self> {
        fs::create_dir_all(&root)?;
        match fs::remove_file(&address) {
            Ok(()) => {}
            Err(e) if e.kind() == io::ErrorKind::NotFound => {}
            Err(e) => return Err(e),
        }
        let socket = UnixDatagram::bind(&address)?;
        fs::set_permissions(&address, fs::Permissions::from_mode(0o600))?;
        socket.set_read_timeout(Some(Duration::from_millis(500)))?;
        let metadata = fs::metadata(&address)?;
        let mut owner = Self {
            stop: Arc::new(AtomicBool::new(false)),
            task: None,
            socket: address,
            identity: (metadata.dev(), metadata.ino()),
        };
        let store = Store::new(root);
        let stop = Arc::clone(&owner.stop);
        owner.task = Some(thread::Builder::new().name("crash-capture".into()).spawn(
            move || {
                let mut bytes = [0; 8192];
                while !stop.load(Ordering::Relaxed) {
                    let count = match socket.recv(&mut bytes) {
                        Ok(n) => n,
                        Err(e)
                            if matches!(
                                e.kind(),
                                io::ErrorKind::WouldBlock
                                    | io::ErrorKind::TimedOut
                                    | io::ErrorKind::Interrupted
                            ) =>
                        {
                            continue
                        }
                        Err(e) => {
                            if !stop.load(Ordering::Relaxed) {
                                eprintln!("[process_crash] receive: {e}");
                            }
                            continue;
                        }
                    };
                    let result = (|| {
                        let event = store::fields(&bytes[..count])?;
                        let now = SystemTime::now()
                            .duration_since(UNIX_EPOCH)
                            .map_err(io::Error::other)?
                            .as_secs_f64();
                        let prepared = Prepared::capture(
                            event,
                            now,
                            |event| provider.capture(event),
                            |event| provider.payload(event),
                        )?;
                        store.record(prepared)
                    })();
                    if let Err(error) = result {
                        eprintln!("[process_crash] capture failed: {error}");
                    }
                }
            },
        )?);
        Ok(owner)
    }
    pub fn close(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(task) = self.task.take() {
            if task.join().is_err() {
                eprintln!("[process_crash] worker panicked");
            }
        }
    }
}
impl Drop for Collector {
    fn drop(&mut self) {
        self.close();
        if fs::metadata(&self.socket).is_ok_and(|m| (m.dev(), m.ino()) == self.identity) {
            let _ = fs::remove_file(&self.socket);
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_logging::Value;
    use std::time::Instant;

    struct Capture;
    impl Provider for Capture {
        fn capture(&self, _: &Fields) -> io::Result<String> {
            Ok("original traceback".into())
        }
        fn payload(&self, _: &Fields) -> io::Result<Fields> {
            Ok([("tmux_why".into(), Value::Text("process_crash".into()))]
                .into_iter()
                .collect())
        }
    }
    fn until(mut test: impl FnMut() -> bool) {
        let deadline = Instant::now() + Duration::from_secs(5);
        while !test() {
            assert!(Instant::now() < deadline, "collector deadline");
            thread::sleep(Duration::from_millis(10));
        }
    }
    #[test]
    fn real_socket_keeps_local_reports_and_preserves_old_pending_data() {
        let directory = tempfile::tempdir().unwrap();
        let root = directory.path().join("reports");
        let socket = directory.path().join("socket");
        fs::create_dir(&root).unwrap();
        let pending = root.join("1-100-0.json");
        let old_report = br#"{"payload":{"tmux_why":"process_crash"},"sent":[]}"#;
        fs::write(&pending, old_report).unwrap();
        let mut collector =
            Collector::start(root.clone(), socket.clone(), Arc::new(Capture)).unwrap();
        assert_eq!(
            fs::metadata(&socket).unwrap().permissions().mode() & 0o777,
            0o600
        );
        let sender = UnixDatagram::unbound().unwrap();
        sender.set_nonblocking(true).unwrap();
        sender
            .send_to(
                br#"{"id":"1-101-1","name":"worker","pid":101,"exitcode":-6}"#,
                &socket,
            )
            .unwrap();
        sender
            .send_to(
                br#"{"id":"1-102-2","name":"worker","pid":102,"exitcode":-9}"#,
                &socket,
            )
            .unwrap();
        until(|| root.join("1-102-2.json").is_file());
        for (name, signal) in [("1-101-1", "SIGABRT"), ("1-102-2", "SIGKILL")] {
            let report =
                store::fields(&fs::read(root.join(format!("{name}.json"))).unwrap()).unwrap();
            let Value::Object(event) = &report["event"] else {
                panic!("event")
            };
            assert_eq!(store::text(event, "signal"), Some(signal));
        }
        let started = Instant::now();
        collector.close();
        assert_eq!(fs::read(pending).unwrap(), old_report);
        assert!(started.elapsed() < Duration::from_secs(2));
        drop(collector);
        assert!(!socket.exists());
    }
}
