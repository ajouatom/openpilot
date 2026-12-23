//! Copy from a local delivery checkout. Never run a program from the incoming
//! tree. The selector and its public keys must already be trusted by the host.
mod contract;
mod stage;

use super::{
    Entry,
    state::{ATTEMPTED, NEXT, Selection, Slot, Store},
    verify::{self, Verified},
};
use std::{env::consts::ARCH, fs, io, path::PathBuf};

fn repo(store: &Store) -> PathBuf {
    store.root.with_file_name("openpilot")
}

fn device(store: &Store) -> bool {
    matches!(store.entry, Entry::Device(_))
}

// A confirmed release and the recovery copy must remain verifiable without
// the checkout. Only a freshly proposed version depends on current inputs.
pub(super) fn retained(store: &Store, build: &str, slot: Slot) -> io::Result<Verified> {
    let recovery = slot == Slot::Bootstrap;
    let mut package = verify::verify(&store.root, build, None, recovery)?;
    let receipts = if recovery {
        store.root.join("bootstrap/admitted")
    } else {
        store.root.join("admitted")
    };
    let approval = contract::read(
        &receipts,
        &format!("{build}.release"),
        contract::MAX_APPROVAL,
    )?;
    let signature = contract::read(&receipts, &format!("{build}.sig"), 64)?;
    let format = contract::verify_approval(
        &store.root,
        &approval,
        &signature,
        &fs::read(package.dir.join("manifest.json"))?,
        device(store),
    )?;
    if slot == Slot::Proposed {
        contract::check_tree(&repo(store), &approval)?;
    }
    package.preview = format == 2 && !recovery;
    Ok(package)
}

pub(super) fn run(store: &Store, source: Option<&str>) -> io::Result<()> {
    // A launch hint only avoids staging work. Boot always verifies its selection.
    let hint = source.map(|id| format!("{id}-{ARCH}-candidate"));
    if let Some(build) = &hint {
        if !verify::valid_id(build) {
            return Err(io::Error::other("invalid delivery build"));
        }
        if store.handled(&Selection {
            build: build.clone(),
            address: None,
            brightness: false,
        })? {
            return Ok(());
        }
    }
    let root = &store.root;
    let repo = repo(store);
    let release = contract::check(root, &repo, device(store))?;
    let selection = Selection {
        build: release.build.clone(),
        address: None,
        brightness: false,
    };
    let request = serde_json::to_vec(&selection)?;
    let next = root.join(NEXT);
    if hint.is_some_and(|build| build != release.build) {
        return Err(io::Error::other("delivery changed during launch"));
    }

    // Only initialize an absent recovery slot. Never rotate or supersede
    // an existing rescue package while installing an ordinary update.
    let bootstrap = root.join("bootstrap/selection.json");
    let first = !bootstrap.try_exists()?;
    if !first {
        recovery(store)?;
    }
    let target = root.join("releases/7000").join(&release.build);
    let source = repo
        .join("openpilot/selfdrive/carrot/web_prebuilt")
        .join(ARCH)
        .join("package");
    let mut stage = stage::Stage::open(root, &source, &release)?;
    let install = !target.try_exists()?;
    stage.reserve(u64::from(first) + u64::from(install))?;
    if first {
        stage.publish(true)?;
        stage.record(&bootstrap, &request)?;
    }
    if install {
        stage.publish(false)?;
    } else {
        let package = retained(store, &release.build, Slot::Good)?;
        // An identical binary can carry different signed feature grants.
        // Never queue a delivery against another approval for the same build.
        if fs::read(package.dir.join("manifest.json"))? != release.manifest
            || contract::read(
                &root.join("admitted"),
                &format!("{}.release", release.build),
                contract::MAX_APPROVAL,
            )? != release.approval
        {
            return Err(io::Error::other("conflicting installed web build"));
        }
    }

    // After rollback, the confirmed build and the last attempt differ.
    // Replaying the confirmed build would erase the failed attempt on boot.
    let attempted = root.join(ATTEMPTED);
    if (next.try_exists()? && fs::read(&next)? == request)
        || (attempted.try_exists()? && fs::read(attempted)? == request)
        || store.target(Slot::Good)? == Some(selection)
    {
        return Ok(());
    }
    contract::check_tree(&repo, &release.approval)?;
    stage.queue(&next, &request)
}

fn recovery(store: &Store) -> io::Result<()> {
    let selection = store
        .target(Slot::Bootstrap)?
        .ok_or_else(|| io::Error::other("missing recovery build"))?;
    if selection.address.is_some() || selection.brightness {
        return Err(io::Error::other("unexpected recovery setting"));
    }
    retained(store, &selection.build, Slot::Bootstrap)?;
    Ok(())
}
