//! Conservative index.lock (and shallow.lock) recovery from common/repo_update.py and async_process.py.
mod lookup;
mod processes;

use crate::{git_status::Repository, Error};
use num_traits::ToPrimitive;
use std::{
    fs::{self, File, Metadata},
    os::unix::fs::MetadataExt,
    path::{Path, PathBuf},
    sync::Arc,
    time::{Duration, SystemTime, UNIX_EPOCH},
};
use tokio::sync::watch;

pub struct Inspection {
    pub proc_root: PathBuf,
    pub now: Arc<dyn Fn() -> f64 + Send + Sync>,
    pub pause: Arc<dyn Fn(Duration) -> Result<(), Error> + Send + Sync>,
}

impl Default for Inspection {
    fn default() -> Self {
        Self {
            proc_root: "/proc".into(),
            now: Arc::new(|| match SystemTime::now().duration_since(UNIX_EPOCH) {
                Ok(time) => time.as_secs_f64(),
                Err(time) => -time.duration().as_secs_f64(),
            }),
            pause: Arc::new(|duration| {
                std::thread::sleep(duration);
                Ok(())
            }),
        }
    }
}

pub struct Recovery {
    repository: Repository,
    inspection: Inspection,
}

#[derive(Debug, thiserror::Error)]
pub enum Failure {
    #[error("{0}")]
    Busy(String),
    #[error(transparent)]
    Runtime(#[from] Error),
    #[error(transparent)]
    Decode(Error),
    #[error("{0}")]
    Timeout(String),
    #[error("repository inspection cancelled")]
    Cancelled,
    #[error(transparent)]
    Task(#[from] tokio::task::JoinError),
}

fn identity(metadata: &Metadata) -> (u64, u64, i64, i64, u64) {
    (
        metadata.dev(),
        metadata.ino(),
        metadata.mtime(),
        metadata.mtime_nsec(),
        metadata.size(),
    )
}

impl Recovery {
    pub fn new(repository: Repository) -> Arc<Self> {
        Self::with_inspection(repository, Inspection::default())
    }

    pub fn with_inspection(repository: Repository, inspection: Inspection) -> Arc<Self> {
        Arc::new(Self {
            repository,
            inspection,
        })
    }

    /// The blocking inspection retains the already-held lock until completion, including cancellation.
    pub async fn prepare(
        self: &Arc<Self>,
        lock: Arc<File>,
        mut stopped: watch::Receiver<bool>,
    ) -> Result<bool, Failure> {
        let recovery = Arc::clone(self);
        let mut task = tokio::task::spawn_blocking(move || recovery.recover(&lock));
        tokio::select! {
            result = &mut task => result?,
            () = async {
                while !*stopped.borrow_and_update() {
                    if stopped.changed().await.is_err() {
                        break;
                    }
                }
            } => {
                task.await??;
                Err(Failure::Cancelled)
            }
        }
    }

    fn recover(&self, lock: &File) -> Result<bool, Failure> {
        let mut removed = false;
        // A depth-1 fetch killed at its timeout leaves shallow.lock behind, and every later depth-1 fetch then fails.
        for name in ["index.lock", "shallow.lock"] {
            let path = lookup::git_path(&self.repository, lock, name)?;
            removed |= self.remove_abandoned(&path, name)?;
        }
        Ok(removed)
    }

    fn remove_abandoned(&self, path: &Path, name: &str) -> Result<bool, Failure> {
        let label = name.trim_end_matches(".lock");
        let inspect = || match fs::symlink_metadata(path) {
            Ok(metadata) => Ok(Some(metadata)),
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => Ok(None),
            Err(error) => Err(crate::state::io_error(error, path)),
        };
        let Some(before) = inspect()? else {
            return Ok(false);
        };
        if !before.file_type().is_file() {
            return Err(Failure::Busy(format!(
                "Git {label} lock is not a regular file; manual inspection required."
            )));
        }
        let mtime = before.mtime().to_f64().unwrap_or(f64::INFINITY)
            + before.mtime_nsec().to_f64().unwrap_or(0.) / 1_000_000_000.;
        if (self.inspection.now)() - mtime < 60.
            || processes::git_running(&self.inspection.proc_root)?
        {
            return Err(Failure::Busy(format!(
                "Git {label} is in use; waiting before retrying."
            )));
        }
        (self.inspection.pause)(Duration::from_millis(100))?;
        let Some(after) = inspect()? else {
            return Ok(false);
        };
        if identity(&before) != identity(&after)
            || processes::git_running(&self.inspection.proc_root)?
        {
            return Err(Failure::Busy(format!(
                "Git {label} lock changed or Git is running; retry later."
            )));
        }
        fs::remove_file(path).map_err(|error| crate::state::io_error(error, path))?;
        println!("[repo_update] removed abandoned {name} after checking Git processes");
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_abandoned_shallow_lock_is_removed_and_a_fresh_one_is_kept() {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let dir = std::env::temp_dir().join(format!("shallow-lock-{}-{nanos}", std::process::id()));
        let proc_root = dir.join("proc");
        fs::create_dir_all(&proc_root).unwrap();
        let path = dir.join("shallow.lock");
        fs::write(&path, b"").unwrap();
        let mtime = fs::metadata(&path)
            .unwrap()
            .modified()
            .unwrap()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_secs_f64();
        let recovery = |age: f64| {
            Recovery::with_inspection(
                Repository {
                    directory: dir.clone(),
                    lock: dir.join("lock"),
                    launcher: dir.join("launcher"),
                },
                Inspection {
                    proc_root: proc_root.clone(),
                    now: Arc::new(move || mtime + age),
                    pause: Arc::new(|_| Ok(())),
                },
            )
        };
        assert!(matches!(
            recovery(10.).remove_abandoned(&path, "shallow.lock"),
            Err(Failure::Busy(_))
        ));
        assert!(
            path.exists(),
            "a lock younger than 60 s may belong to a running fetch"
        );
        assert!(recovery(120.)
            .remove_abandoned(&path, "shallow.lock")
            .unwrap());
        assert!(!path.exists());
        assert!(
            !recovery(120.)
                .remove_abandoned(&path, "shallow.lock")
                .unwrap(),
            "nothing left to remove"
        );
        fs::remove_dir_all(&dir).unwrap();
    }
}
