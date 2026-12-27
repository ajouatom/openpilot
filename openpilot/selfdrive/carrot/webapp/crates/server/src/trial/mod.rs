//! A single owner verifies, launches and confirms a release. The device
//! entry never enters the simulation collector or invokes a checkout script.
mod entry;
mod install;
mod live;
mod preview;
mod readiness;
pub(super) mod recovery;
mod service;
mod state;
mod verify;

use entry::Entry;
use rustix::{
    fs::{FlockOperation, flock},
    io::{FdFlags, fcntl_setfd},
};
use state::{Slot, Store};
use std::{
    env,
    fs::{self, File},
    io,
    os::{fd::AsFd, unix::process::CommandExt},
    process::{self, Stdio},
};
use verify::Verified;

fn isolated() -> io::Result<std::path::PathBuf> {
    let root = crate::candidate::fixture()?;
    let netns = fs::read_link("/proc/self/ns/net")?;
    let original = env::var_os("CARROT_WEB_ORIGINAL_NETNS")
        .ok_or_else(|| io::Error::other("missing original network namespace"))?;
    let devices = fs::read_to_string("/proc/net/dev")?;
    let links = devices
        .lines()
        .skip(2)
        .filter_map(|line| line.split_once(':').map(|(name, _)| name.trim()));
    if netns.as_os_str() == original || !links.eq(["lo"]) {
        return Err(io::Error::other("expected a loopback-only trial namespace"));
    }
    Ok(root)
}

fn require_running(package: &Verified) -> io::Result<()> {
    if env::current_exe()? != package.dir.join("carrot-web") {
        return Err(io::Error::other("unexpected trial executable"));
    }
    Ok(())
}

// Pass the single open lock description across exec using the dedicated
// owner's otherwise unused stdin. It is closed on exec of every child.
fn acquire(store: &Store, handoff: bool) -> io::Result<Option<File>> {
    let path = store.watch.with_extension("lock");
    let lock = if handoff {
        if fs::read_link("/proc/self/fd/0")? != path {
            return Err(io::Error::other("invalid trial lock handoff"));
        }
        let input = io::stdin();
        fcntl_setfd(&input, FdFlags::CLOEXEC)?;
        File::from(input.as_fd().try_clone_to_owned()?)
    } else {
        File::options().create(true).append(true).open(path)?
    };
    match flock(&lock, FlockOperation::NonBlockingLockExclusive) {
        Ok(()) => Ok(Some(lock)),
        Err(rustix::io::Errno::WOULDBLOCK) => Ok(None),
        Err(e) => Err(e.into()),
    }
}

fn launch(store: &Store, lock: &File, mode: &str, mut slot: Slot) -> io::Result<()> {
    loop {
        let attempt = || -> io::Result<()> {
            let Some(selected) = store.target(slot)? else {
                return Ok(());
            };
            let dir = store.check(&selected, slot)?.dir;
            store.point(slot, &dir)?;
            let mut command = store.entry.command(&dir.join("carrot-web"));
            command
                .stdin(Stdio::from(lock.try_clone()?))
                .arg0(env::args_os().next().unwrap())
                .args([mode, slot.name()]);
            Err(command.exec())
        };
        match attempt() {
            Err(error) if slot == Slot::Bootstrap => return Err(error),
            Err(error) => eprintln!("trial {slot:?} rejected: {error}"),
            Ok(()) => (),
        }
        slot = slot.fallback();
    }
}

/// This device still has the address it was started for.
fn leased(store: &Store) -> io::Result<()> {
    if let Entry::Device(Some(ip)) | Entry::Rehearsal(Some(ip)) = store.entry {
        std::net::UdpSocket::bind((ip, 0))?;
    }
    Ok(())
}

async fn run_selected(store: &Store, mode: &str, slot: Slot) -> io::Result<()> {
    let selected = store
        .target(slot)?
        .ok_or_else(|| io::Error::other("missing trial selection"))?;
    let package = store.check(&selected, slot)?;
    require_running(&package)?;
    if mode == "external" {
        service::supervise(store, selected, slot).await
    } else {
        service::serve(store, &selected, package, || store.accept(&selected, slot)).await
    }
}

pub(super) async fn run(kind: &str, args: impl Iterator<Item = String>) -> io::Result<()> {
    let mut args = args.peekable();
    let store = Entry::open(kind, &mut args)?;
    let args: Vec<_> = args.collect();
    let mode = args.first().map(String::as_str).unwrap_or_default();
    if mode == "install" && args.len() <= 2 && !matches!(store.entry, Entry::Trial) {
        let _lock =
            acquire(&store, false)?.ok_or_else(|| io::Error::other("web owner already running"))?;
        return install::run(&store, args.get(1).map(String::as_str));
    }
    if mode == "child" && args.len() == 3 {
        return service::child(&store, Slot::parse(&args[1])?, &args[2]).await;
    }
    if !matches!(mode, "external" | "manager") || args.len() > 2 {
        return Err(io::Error::other("invalid trial entry"));
    }
    let Some(lock) = acquire(&store, args.len() == 2)? else {
        return Ok(());
    };
    if args.len() == 1 {
        // A stale DHCP address is not a failed release. Preserve the proposal
        // for a launch with a current lease, before changing any boot record.
        leased(&store)?;
        return launch(&store, &lock, mode, store.begin()?);
    }
    let slot = Slot::parse(&args[1])?;
    let pid = store.watch.with_extension("pid");
    let owner = format!("{}\n", process::id());
    if mode == "external" {
        fs::write(&pid, &owner)?;
    }
    let result = run_selected(&store, mode, slot).await;
    // restart.sh may have removed the diagnostic file during shutdown.
    if mode == "external" && fs::read_to_string(&pid).is_ok_and(|value| value == owner) {
        let _ = fs::remove_file(pid);
    }
    if let Err(error) = result {
        eprintln!("trial {slot:?} failed: {error}");
        if slot == Slot::Bootstrap {
            return Err(error);
        }
        // The address left during the start. No release could answer now.
        leased(&store)?;
        return launch(&store, &lock, mode, store.fallback(slot)?);
    }
    Ok(())
}
