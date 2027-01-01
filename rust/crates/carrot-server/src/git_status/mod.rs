mod commands;
mod read;
mod status;

pub use status::{State, Status};
use std::{
    fs::OpenOptions,
    os::unix::fs::OpenOptionsExt,
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, AtomicUsize, Ordering},
        Arc, Mutex,
    },
    time::{Duration, SystemTime, UNIX_EPOCH},
};
use tokio::sync::{watch, Mutex as AsyncMutex, OwnedMutexGuard};

pub const CACHE_TTL: f64 = 600.0;
pub const POLL_INTERVAL: Duration = Duration::from_secs(60);
pub const INITIAL_DELAY: Duration = Duration::from_secs(8);
pub const GIT_TIMEOUT: Duration = Duration::from_secs(8);
pub const FETCH_TIMEOUT: Duration = Duration::from_secs(25);

#[derive(Debug, thiserror::Error)]
pub enum Failure {
    #[error("Git status request cancelled")]
    Cancelled,
    #[error("Git status wall clock out of range")]
    Clock,
    #[error("Git status cache lock poisoned")]
    Cache,
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Launch(#[from] openpilot_process_supervision::Error),
    #[error(transparent)]
    Task(#[from] tokio::task::JoinError),
}

pub struct Repository {
    pub directory: PathBuf,
    pub lock: PathBuf,
    pub launcher: PathBuf,
}

struct ActiveRefresh {
    stop: Arc<watch::Sender<bool>>,
    preempted: Arc<AtomicBool>,
}

pub struct Service {
    repository: Repository,
    now: Arc<dyn Fn() -> f64 + Send + Sync>,
    cache: Mutex<Option<Status>>,
    refresh: Arc<AsyncMutex<()>>,
    active: Mutex<Option<ActiveRefresh>>,
    preempting: Arc<AtomicUsize>,
}

pub(crate) struct LockedCommands<'a>(read::Context<'a>);

impl LockedCommands<'_> {
    pub(crate) async fn stage_update(
        &self,
        target: &str,
        timeout: Duration,
    ) -> Result<(i32, String), Failure> {
        match commands::stage_update(&self.0, target, timeout).await {
            Err(Failure::Launch(openpilot_process_supervision::Error::Io(error))) => {
                Ok((1, format!("Native package installer unavailable: {error}")))
            }
            Err(Failure::Launch(openpilot_process_supervision::Error::Nul(_))) => {
                Ok((1, "embedded null byte".into()))
            }
            result => result,
        }
    }

    pub(crate) async fn run(
        &self,
        args: &[&str],
        timeout: Duration,
    ) -> Result<(i32, String), Failure> {
        match commands::run(&self.0, args, timeout).await {
            Ok(output) => Ok(output),
            Err(Failure::Cancelled) => Err(Failure::Cancelled),
            Err(Failure::Launch(openpilot_process_supervision::Error::Io(error))) => {
                let repository = &self.0.service.repository.directory;
                let path: &std::path::Path = if repository.is_dir()
                    && rustix::fs::accessat(
                        rustix::fs::CWD,
                        repository,
                        rustix::fs::Access::EXEC_OK,
                        rustix::fs::AtFlags::EACCESS,
                    )
                    .is_ok()
                {
                    std::path::Path::new("git")
                } else {
                    repository
                };
                Ok((1, crate::state::io_error(error, path).to_string()))
            }
            Err(Failure::Launch(openpilot_process_supervision::Error::Nul(_))) => {
                Ok((1, "embedded null byte".into()))
            }
            Err(error) => Ok((1, error.to_string())),
        }
    }
}

struct Cancellation(Arc<watch::Sender<bool>>);
impl Drop for Cancellation {
    fn drop(&mut self) {
        self.0.send_replace(true);
    }
}

struct Completion(watch::Sender<bool>);
impl Drop for Completion {
    fn drop(&mut self) {
        self.0.send_replace(true);
    }
}

struct ClearActive(Arc<Service>);
impl Drop for ClearActive {
    fn drop(&mut self) {
        if let Ok(mut active) = self.0.active.lock() {
            *active = None;
        }
    }
}

struct PreemptCounter(Arc<AtomicUsize>);
impl Drop for PreemptCounter {
    fn drop(&mut self) {
        self.0.fetch_sub(1, Ordering::Release);
    }
}

pub struct PreemptGuard {
    _counter: PreemptCounter,
    _refresh: OwnedMutexGuard<()>,
}

impl Service {
    pub(crate) fn repository(&self) -> &Repository {
        &self.repository
    }

    pub(crate) fn locked_commands(
        &self,
        lock: Arc<std::fs::File>,
        stopped: watch::Receiver<bool>,
    ) -> LockedCommands<'_> {
        LockedCommands(read::Context {
            service: self,
            lock,
            stopped,
        })
    }

    pub fn original(launcher: PathBuf) -> Arc<Self> {
        Self::with_clock(
            Repository {
                directory: "/data/openpilot".into(),
                lock: std::env::var_os("CARROT_REPO_LOCK_PATH")
                    .map(PathBuf::from)
                    .unwrap_or_else(|| "/tmp/carrot_repo_update.lock".into()),
                launcher,
            },
            || {
                SystemTime::now()
                    .duration_since(UNIX_EPOCH)
                    .map(|t| t.as_secs_f64())
                    .unwrap_or_default()
            },
        )
    }

    pub fn with_clock(
        repository: Repository,
        now: impl Fn() -> f64 + Send + Sync + 'static,
    ) -> Arc<Self> {
        Arc::new(Self {
            repository,
            now: Arc::new(now),
            cache: Mutex::new(None),
            refresh: Arc::new(AsyncMutex::new(())),
            active: Mutex::new(None),
            preempting: Arc::new(AtomicUsize::new(0)),
        })
    }

    fn busy_status(&self) -> Result<Status, Failure> {
        let mut state = Status::error("Build or another Git operation is running", (self.now)())?;
        state.state = State::Busy;
        Ok(state)
    }

    /// Cancel an in-flight background status fetch and hold the refresh mutex
    /// until the caller acquires (or rejects) the repository flock.
    pub async fn preempt_and_hold(&self) -> PreemptGuard {
        self.preempting.fetch_add(1, Ordering::AcqRel);
        let counter = PreemptCounter(Arc::clone(&self.preempting));
        if let Ok(active) = self.active.lock() {
            if let Some(refresh) = active.as_ref() {
                refresh.preempted.store(true, Ordering::Release);
                refresh.stop.send_replace(true);
            }
        }
        let refresh = self.refresh.clone().lock_owned().await;
        PreemptGuard {
            _counter: counter,
            _refresh: refresh,
        }
    }

    fn fresh(&self) -> Result<Option<Status>, Failure> {
        Ok(self
            .cache
            .lock()
            .map_err(|_| Failure::Cache)?
            .as_ref()
            .filter(|status| {
                (self.now)()
                    - num_traits::ToPrimitive::to_f64(&status.checked_at).unwrap_or(f64::INFINITY)
                    < CACHE_TTL
            })
            .cloned())
    }

    pub fn clear_cache(&self) -> Result<(), Failure> {
        *self.cache.lock().map_err(|_| Failure::Cache)? = None;
        Ok(())
    }

    pub async fn wait_idle(&self) {
        let _transaction = self.refresh.lock().await;
    }

    pub async fn get(self: &Arc<Self>, force: bool) -> Result<Status, Failure> {
        self.get_with_completion(force, None).await
    }

    async fn get_with_completion(
        self: &Arc<Self>,
        force: bool,
        completion: Option<Completion>,
    ) -> Result<Status, Failure> {
        if !force {
            if let Some(status) = self.fresh()? {
                return Ok(status);
            }
        }
        let transaction = self.refresh.clone().lock_owned().await;
        if self.preempting.load(Ordering::Acquire) > 0 {
            return self.busy_status();
        }
        if !force {
            if let Some(status) = self.fresh()? {
                return Ok(status);
            }
        }
        let file = Arc::new(
            OpenOptions::new()
                .create(true)
                .truncate(false)
                .read(true)
                .write(true)
                .mode(0o600)
                .open(&self.repository.lock)?,
        );
        if rustix::fs::flock(&*file, rustix::fs::FlockOperation::NonBlockingLockExclusive).is_err()
        {
            return self.busy_status();
        }
        let (sender, stopped) = watch::channel(false);
        let sender = Arc::new(sender);
        let preempted = Arc::new(AtomicBool::new(false));
        {
            let mut active = self.active.lock().map_err(|_| Failure::Cache)?;
            *active = Some(ActiveRefresh {
                stop: Arc::clone(&sender),
                preempted: Arc::clone(&preempted),
            });
        }
        let clear_active = ClearActive(Arc::clone(self));
        if self.preempting.load(Ordering::Acquire) > 0 {
            return self.busy_status();
        }
        let cancellation = Cancellation(sender);
        let service = Arc::clone(self);
        let task = tokio::spawn(async move {
            let _completion = completion;
            let _transaction = transaction;
            let _clear_active = clear_active;
            let context = read::Context {
                service: &service,
                lock: file,
                stopped,
            };
            let result = context.read().await;
            // A stopped git's own children may keep the inherited lock a moment longer.
            let _ = rustix::fs::flock(&*context.lock, rustix::fs::FlockOperation::Unlock);
            match result {
                Ok(status) => {
                    *service.cache.lock().map_err(|_| Failure::Cache)? = Some(status.clone());
                    Ok::<_, Failure>(status)
                }
                Err(Failure::Cancelled) if preempted.load(Ordering::Acquire) => {
                    service.busy_status()
                }
                Err(error) => Err(error),
            }
        });
        let result = task.await?;
        drop(cancellation);
        result
    }

    pub async fn run_loop(
        self: &Arc<Self>,
        mut stopped: watch::Receiver<bool>,
    ) -> Result<(), Failure> {
        self.run_loop_with_timing(&mut stopped, POLL_INTERVAL, INITIAL_DELAY)
            .await
    }

    pub async fn run_loop_with_timing(
        self: &Arc<Self>,
        stopped: &mut watch::Receiver<bool>,
        interval: Duration,
        initial: Duration,
    ) -> Result<(), Failure> {
        if initial > Duration::ZERO {
            tokio::select! { _ = tokio::time::sleep(initial) => {}, _ = stopped.changed() => return Ok(()) }
        }
        loop {
            let (completion, mut completed) = watch::channel(false);
            tokio::select! {
                result = self.get_with_completion(true, Some(Completion(completion))) => {
                    if let Err(error) = result { eprintln!("[git_status] periodic check failed: {error}"); }
                }
                _ = stopped.changed() => {
                    completed.wait_for(|done| *done).await.map_err(std::io::Error::other)?;
                    return Ok(());
                }
            }
            tokio::select! { _ = tokio::time::sleep(interval) => {}, _ = stopped.changed() => return Ok(()) }
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use std::process::Command;

    pub(crate) fn run_git(dir: &std::path::Path, args: &[&str]) {
        let output = Command::new("git")
            .current_dir(dir)
            .args(args)
            .output()
            .expect("spawn git");
        assert!(
            output.status.success(),
            "git {:?} failed: {}",
            args,
            String::from_utf8_lossy(&output.stderr)
        );
    }

    pub(crate) fn process_child_binary() -> PathBuf {
        std::env::current_exe()
            .unwrap()
            .parent()
            .unwrap()
            .parent()
            .unwrap()
            .join("openpilot-process-child")
    }

    #[tokio::test]
    async fn queued_refresh_yields_to_preempt_and_hold() {
        let dir = tempfile::tempdir().unwrap();
        let service = Service::with_clock(
            Repository {
                directory: dir.path().to_path_buf(),
                lock: dir.path().join("repo.lock"),
                launcher: process_child_binary(),
            },
            || 1.0,
        );

        let held = service.refresh.clone().lock_owned().await;
        let queued = {
            let service = Arc::clone(&service);
            tokio::spawn(async move { service.get(true).await })
        };
        tokio::task::yield_now().await;

        let preempt = {
            let service = Arc::clone(&service);
            tokio::spawn(async move { service.preempt_and_hold().await })
        };
        tokio::task::yield_now().await;

        drop(held);

        let guard = tokio::time::timeout(Duration::from_secs(2), preempt)
            .await
            .expect("preempt_and_hold timed out")
            .unwrap();
        let status = tokio::time::timeout(Duration::from_secs(2), queued)
            .await
            .expect("queued git_status timed out")
            .unwrap()
            .unwrap();
        assert!(matches!(status.state, State::Busy));
        drop(guard);
    }

    #[tokio::test]
    async fn preempt_cancels_inflight_git_fetch_and_releases_flock() {
        let launcher = process_child_binary();
        if !launcher.is_file() {
            return;
        }
        let root = tempfile::tempdir().unwrap();
        let remote = root.path().join("remote.git");
        let work = root.path().join("work");
        let marker = root.path().join("fetch.started");
        let upload_pack = root.path().join("slow-upload-pack.sh");
        let lock_path = root.path().join("repo.lock");

        std::fs::create_dir_all(&remote).unwrap();
        run_git(&remote, &["init", "--bare"]);
        run_git(
            root.path(),
            &["clone", remote.to_str().unwrap(), work.to_str().unwrap()],
        );
        run_git(&work, &["config", "user.email", "test@example.com"]);
        run_git(&work, &["config", "user.name", "Test"]);
        std::fs::write(work.join("README"), "hi\n").unwrap();
        run_git(&work, &["add", "README"]);
        run_git(&work, &["commit", "-m", "init"]);
        let branch = String::from_utf8(
            Command::new("git")
                .current_dir(&work)
                .args(["branch", "--show-current"])
                .output()
                .unwrap()
                .stdout,
        )
        .unwrap();
        let branch = branch.trim();
        run_git(&work, &["push", "-u", "origin", branch]);

        use std::os::unix::fs::PermissionsExt;
        std::fs::write(
            &upload_pack,
            format!(
                "#!/bin/sh\ntouch '{}'\nsleep 15\nexec git-upload-pack \"$@\"\n",
                marker.display()
            ),
        )
        .unwrap();
        std::fs::set_permissions(&upload_pack, std::fs::Permissions::from_mode(0o755)).unwrap();
        run_git(
            &work,
            &[
                "config",
                "remote.origin.uploadpack",
                upload_pack.to_str().unwrap(),
            ],
        );

        let service = Service::with_clock(
            Repository {
                directory: work.clone(),
                lock: lock_path.clone(),
                launcher,
            },
            || 1.0,
        );

        let status_task = {
            let service = Arc::clone(&service);
            tokio::spawn(async move { service.get(true).await })
        };

        let deadline = tokio::time::Instant::now() + Duration::from_secs(5);
        while !marker.exists() {
            assert!(
                tokio::time::Instant::now() < deadline,
                "git_status fetch did not reach uploadpack"
            );
            tokio::time::sleep(Duration::from_millis(25)).await;
        }

        let guard = tokio::time::timeout(Duration::from_secs(5), service.preempt_and_hold())
            .await
            .expect("preempt_and_hold timed out while cancelling fetch");
        let tool_lock = OpenOptions::new()
            .create(true)
            .truncate(false)
            .read(true)
            .write(true)
            .mode(0o600)
            .open(&lock_path)
            .unwrap();
        rustix::fs::flock(
            &tool_lock,
            rustix::fs::FlockOperation::NonBlockingLockExclusive,
        )
        .expect("tool should acquire flock immediately after preempting git_status");
        drop(guard);

        let status = tokio::time::timeout(Duration::from_secs(5), status_task)
            .await
            .expect("preempted git_status did not finish")
            .unwrap()
            .expect("preempted git_status should return Ok(Busy), not Err");
        assert!(matches!(status.state, State::Busy));
        drop(tool_lock);
    }

    /// A repository with one commit on main, and its clone as a comma has it.
    pub(crate) fn server_and_device(root: &std::path::Path) -> (PathBuf, PathBuf) {
        let (server, device) = (root.join("server"), root.join("device"));
        run_git(root, &["init", "-b", "main", server.to_str().unwrap()]);
        commit(&server, "one");
        run_git(
            root,
            &[
                "clone",
                "--depth=1",
                &format!("file://{}", server.display()),
                device.to_str().unwrap(),
            ],
        );
        (server, device)
    }

    pub(crate) fn commit(repository: &std::path::Path, text: &str) {
        std::fs::write(repository.join("file"), text).unwrap();
        run_git(repository, &["add", "file"]);
        run_git(
            repository,
            &[
                "-c",
                "user.name=test",
                "-c",
                "user.email=test@example.invalid",
                "commit",
                "-m",
                text,
            ],
        );
    }

    #[tokio::test]
    async fn a_poll_without_news_leaves_git_as_the_comma_updater_saw_it() {
        let launcher = process_child_binary();
        if !launcher.is_file() {
            return;
        }
        let root = tempfile::tempdir().unwrap();
        let (server, device) = server_and_device(root.path());
        let service = Service::with_clock(
            Repository {
                directory: device.clone(),
                lock: root.path().join("repo.lock"),
                launcher,
            },
            || 1.0,
        );
        // updated's marker; runtime-launcher's overlay.rs compares .git with it.
        let marker = device.join(".overlay_init");
        std::thread::sleep(Duration::from_millis(20));
        std::fs::write(&marker, "").unwrap();
        std::thread::sleep(Duration::from_millis(20));
        let newer = || {
            let output = Command::new("find")
                .arg(device.join(".git"))
                .arg("-newer")
                .arg(&marker)
                .output()
                .unwrap();
            String::from_utf8(output.stdout).unwrap()
        };

        let status = service.get(true).await.unwrap();
        assert!(matches!(status.state, State::Ok), "{status:?}");
        assert_eq!((status.available, status.behind), (true, 0));
        assert_eq!(newer(), "");

        commit(&server, "two");
        let status = service.get(true).await.unwrap();
        assert!(matches!(status.state, State::Ok), "{status:?}");
        assert_eq!(status.behind, 1);
        assert_ne!(status.target_head, status.head);

        std::fs::rename(&server, root.path().join("gone")).unwrap();
        let status = service.get(true).await.unwrap();
        assert!(matches!(status.state, State::FetchError), "{status:?}");
        assert!(!status.available);
    }
}
