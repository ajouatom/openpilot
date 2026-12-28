//! JetLink's service, which talks to an external computer. Manager starts it again
//! as soon as it ends, and an interrupt lets it release the cable first.
use rustix::process::{Pid, PidfdFlags, Signal, pidfd_open, pidfd_send_signal};
use std::{ffi::OsStr, fs, os::unix::ffi::OsStrExt, path::Path};

/// The file that manager starts, by its full path.
const NAME: &str = "jetlinkd-rs";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Service {
    pid: u32,
    /// Tells this process from a later one with the same number.
    started: u64,
}

struct Entry {
    service: Service,
    parent: u32,
}

fn entry(pid: u32, name: &str) -> Option<Entry> {
    let line = fs::read(format!("/proc/{pid}/cmdline")).ok()?;
    let program = Path::new(OsStr::from_bytes(line.split(|&byte| byte == 0).next()?));
    if program.file_name() != Some(OsStr::new(name)) {
        return None;
    }
    let stat = fs::read_to_string(format!("/proc/{pid}/stat")).ok()?;
    // The second field is the command in parentheses and may contain spaces.
    let mut fields = stat.rsplit_once(") ")?.1.split(' ');
    let parent = fields.nth(1)?.parse().ok()?;
    let started = fields.nth(17)?.parse().ok()?;
    Some(Entry {
        service: Service { pid, started },
        parent,
    })
}

/// None unless exactly one service runs. Its own helpers carry the same name.
fn find(name: &str) -> Option<Service> {
    let found: Vec<_> = fs::read_dir("/proc")
        .ok()?
        .flatten()
        .filter_map(|item| entry(item.file_name().to_str()?.parse().ok()?, name))
        .collect();
    let mut services = found
        .iter()
        .filter(|item| !found.iter().any(|other| other.service.pid == item.parent));
    let service = services.next()?.service;
    services.next().is_none().then_some(service)
}

impl Service {
    pub fn running() -> Option<Self> {
        find(NAME)
    }

    pub fn revision(self) -> String {
        format!("{}-{}", self.pid, self.started)
    }

    /// False when it is gone already.
    pub fn restart(self) -> bool {
        let interrupt = || {
            let handle = pidfd_open(
                Pid::from_raw(i32::try_from(self.pid).ok()?)?,
                PidfdFlags::empty(),
            )
            .ok()?;
            // The handle keeps the number, so this check holds until the signal.
            let line = fs::read_to_string(format!("/proc/{}/stat", self.pid)).ok()?;
            let started = line.rsplit_once(") ")?.1.split(' ').nth(19)?;
            (started == self.started.to_string())
                .then(|| pidfd_send_signal(handle, Signal::INT).ok())?
        };
        interrupt().is_some()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{
        os::unix::process::{CommandExt, ExitStatusExt},
        process::Command,
        thread::sleep,
        time::Duration,
    };

    #[test]
    fn only_the_service_itself_is_interrupted() {
        let name = format!("carrot.test.link.{:016x}", getrandom::u64().unwrap());
        assert_eq!(find(&name), None);
        // A helper under the service has the same name.
        let script = format!("trap 'exit 7' INT; (exec -a {name} sleep 30) & wait");
        let mut service = Command::new("bash")
            .arg0(format!("/data/openpilot/rust/bin/{name}"))
            .args(["-c", &script])
            .spawn()
            .unwrap();
        sleep(Duration::from_millis(300));
        let found = find(&name).unwrap();
        assert_eq!(found.pid, service.id());
        let other = Service {
            started: found.started + 1,
            ..found
        };
        assert!(!other.restart());
        assert!(service.try_wait().unwrap().is_none());
        assert!(found.restart());
        let status = service.wait().unwrap();
        assert!(
            status.code() == Some(7) || status.signal() == Some(2),
            "{status}"
        );
        assert!(!found.restart());
        // The orphaned helper is now alone.
        if let Some(helper) = find(&name) {
            helper.restart();
        }
    }
}
