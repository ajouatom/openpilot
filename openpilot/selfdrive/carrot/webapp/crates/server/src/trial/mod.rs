//! Boot rehearsal only. Both launcher adapters enter here under a private
//! PID/network namespace. No checkout changes, downloads or device paths.
mod readiness;
mod service;
mod state;
mod verify;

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
    process::{self, Command, Stdio},
};
use verify::Verified;

fn isolated() -> io::Result<Store> {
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
    Store::open(root)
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
    let path = store.root.join("watch.lock");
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
            let dir = if slot == Slot::Legacy {
                store.legacy()?;
                store.root.join("legacy")
            } else {
                let Some(selected) = store.target(slot)? else {
                    return Ok(());
                };
                selected.check(&store.root, slot == Slot::Proposed)?.dir
            };
            store.point(&dir)?;
            let mut command = Command::new(dir.join("carrot-web"));
            command.stdin(Stdio::from(lock.try_clone()?));
            if slot != Slot::Legacy {
                command
                    .arg0(env::args_os().next().unwrap())
                    .args(["trial", mode, slot.name()]);
            }
            Err(command.exec())
        };
        match attempt() {
            Err(error) if slot == Slot::Legacy => return Err(error),
            Err(error) => eprintln!("trial {slot:?} rejected: {error}"),
            Ok(()) => (),
        }
        slot = slot.fallback();
    }
}

async fn run_selected(store: &Store, mode: &str, slot: Slot) -> io::Result<()> {
    let selected = store
        .target(slot)?
        .ok_or_else(|| io::Error::other("missing trial selection"))?;
    let package = selected.check(&store.root, slot == Slot::Proposed)?;
    require_running(&package)?;
    if mode == "external" {
        service::supervise(store, &selected, slot).await
    } else {
        service::serve(&selected, package, || store.accept(&selected, slot)).await
    }
}

pub(super) async fn run(args: impl Iterator<Item = String>) -> io::Result<()> {
    let store = isolated()?;
    let args: Vec<_> = args.collect();
    let mode = args.first().map(String::as_str).unwrap_or_default();
    if mode == "child" && args.len() == 2 {
        return service::child(&store, &args[1]).await;
    }
    if !matches!(mode, "external" | "manager") || args.len() > 2 {
        return Err(io::Error::other("invalid trial entry"));
    }
    let Some(lock) = acquire(&store, args.len() == 2)? else {
        return Ok(());
    };
    if args.len() == 1 {
        return launch(&store, &lock, mode, store.begin()?);
    }
    let slot = match args[1].as_str() {
        "proposed" => Slot::Proposed,
        "good" => Slot::Good,
        "previous" => Slot::Previous,
        _ => return Err(io::Error::other("invalid trial slot")),
    };
    let pid = store.root.join("watch.pid");
    if mode == "external" {
        fs::write(&pid, format!("{}\n", process::id()))?;
    }
    let result = run_selected(&store, mode, slot).await;
    if mode == "external" {
        fs::remove_file(pid)?;
    }
    if let Err(error) = result {
        eprintln!("trial {slot:?} failed: {error}");
        return launch(&store, &lock, mode, store.fallback(slot)?);
    }
    Ok(())
}
