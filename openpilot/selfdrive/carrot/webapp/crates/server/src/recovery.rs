//! What only the recovery page does. It has to work while openpilot does not run,
//! so it never waits for the manager.
mod push;

use crate::confirmation_ticket;
use carrot_protocol::{
    ErrorCode::{self, Conflict, Unavailable},
    power::{PowerAction as Action, PowerConfirmation, PowerPreview, PowerReceipt},
};
use push::Push;
use std::{
    fs::File,
    io,
    net::Ipv4Addr,
    path::{Path, PathBuf},
    process::{Command, Stdio},
    sync::Mutex,
    time::{Duration, Instant},
};

/// Read by launch_chffrplus.sh before the next build.
const REBUILD: &str = "rebuild_all.request";
const CONFIRM: Duration = Duration::from_secs(300);

type Restart = Box<dyn Fn() -> io::Result<()> + Send + Sync>;

pub struct Recovery {
    data: PathBuf,
    restart: Restart,
    pending: Mutex<Option<(String, Action, Instant)>>,
    pub(crate) push: Push,
}

fn reboot() -> io::Result<()> {
    let status = Command::new("sudo")
        .args(["-n", "reboot"])
        .stdin(Stdio::null())
        .status()?;
    if !status.success() {
        return Err(io::Error::other(format!("reboot: {status}")));
    }
    Ok(())
}

fn count(action: Action) -> Result<u32, ErrorCode> {
    match action {
        Action::Reboot => Ok(1),
        Action::RebuildAll => Ok(2),
        _ => Err(Unavailable),
    }
}

impl Recovery {
    /// `data` is /data on a device, and `address` where its page is.
    pub fn device(data: &Path, address: (Ipv4Addr, u16)) -> Self {
        Self::new(data, reboot, Push::device(address))
    }

    /// Never restarts the machine that runs a rehearsal, nor contacts anyone.
    pub fn rehearsal(
        data: &Path,
        restart: impl Fn() -> io::Result<()> + Send + Sync + 'static,
    ) -> Self {
        Self::new(data, restart, Push::default())
    }

    fn new(
        data: &Path,
        restart: impl Fn() -> io::Result<()> + Send + Sync + 'static,
        push: Push,
    ) -> Self {
        Self {
            data: data.into(),
            restart: Box::new(restart),
            pending: Mutex::default(),
            push,
        }
    }

    pub(crate) fn preview(&self, action: Action) -> Result<PowerPreview, ErrorCode> {
        let count = count(action)?;
        let ticket = confirmation_ticket()?;
        *self.pending.try_lock().map_err(|_| Conflict)? =
            Some((ticket.clone(), action, Instant::now()));
        Ok(PowerPreview {
            action,
            ticket,
            count,
            skipped: 0,
        })
    }

    pub(crate) fn apply(&self, input: &PowerConfirmation) -> Result<PowerReceipt, ErrorCode> {
        let mut pending = self.pending.try_lock().map_err(|_| Conflict)?;
        let (_, action, created) = pending
            .take_if(|(ticket, action, _)| *ticket == input.ticket && *action == input.action)
            .ok_or(Conflict)?;
        if created.elapsed() >= CONFIRM {
            return Err(Conflict);
        }
        if action == Action::RebuildAll {
            // On the disk before the power goes.
            File::create(self.data.join(REBUILD))
                .and_then(|file| file.sync_all())
                .and_then(|()| File::open(&self.data)?.sync_all())
                .map_err(|_| Unavailable)?;
        }
        (self.restart)().map_err(|error| {
            eprintln!("the device did not restart: {error}");
            Unavailable
        })?;
        let count = count(action)?;
        Ok(PowerReceipt {
            action,
            count,
            skipped: 0,
            applied: count,
            requested: true,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{
        fs,
        sync::{
            Arc,
            atomic::{AtomicU32, Ordering},
        },
    };

    #[test]
    fn only_a_confirmed_restart_runs_and_a_rebuild_is_left_for_the_launcher() {
        let data = std::env::temp_dir().join(format!("cw-recovery-{}", getrandom::u64().unwrap()));
        fs::create_dir(&data).unwrap();
        let restarts = Arc::new(AtomicU32::new(0));
        let counter = restarts.clone();
        let recovery = Recovery::rehearsal(&data, move || {
            counter.fetch_add(1, Ordering::Relaxed);
            Ok(())
        });
        let confirm = |action, ticket: &str| PowerConfirmation {
            action,
            ticket: ticket.into(),
        };
        assert!(recovery.preview(Action::DeleteLogs).is_err());
        let ticket = recovery.preview(Action::Reboot).unwrap().ticket;
        assert!(
            recovery
                .apply(&confirm(Action::RebuildAll, &ticket))
                .is_err()
        );
        assert!(recovery.apply(&confirm(Action::Reboot, "other")).is_err());
        assert!(
            recovery
                .apply(&confirm(Action::Reboot, &ticket))
                .unwrap()
                .requested
        );
        assert!(recovery.apply(&confirm(Action::Reboot, &ticket)).is_err());
        assert_eq!(restarts.load(Ordering::Relaxed), 1);
        assert!(!data.join(REBUILD).exists());

        let ticket = recovery.preview(Action::RebuildAll).unwrap().ticket;
        recovery
            .apply(&confirm(Action::RebuildAll, &ticket))
            .unwrap();
        assert!(data.join(REBUILD).is_file());
        assert_eq!(restarts.load(Ordering::Relaxed), 2);
        fs::remove_dir_all(data).unwrap();
    }
}
