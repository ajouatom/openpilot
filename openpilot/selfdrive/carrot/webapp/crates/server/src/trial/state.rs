//! Only a verified listener advances the durable good/previous pair. A boot
//! always starts from that pair unless it can consume a fresh proposal.
use super::{
    Entry, install,
    verify::{self, Verified},
};
use serde::{Deserialize, Serialize};
use std::{
    fs::{self, File},
    io::{self, Write},
    net::Ipv4Addr,
    os::unix::fs::symlink,
    path::{Path, PathBuf},
};

pub(super) const NEXT: &str = "next-7000.json";
const ATTEMPTED: &str = "attempted-7000.json";
const PENDING: &str = "trying-7000.json";
/// Starts of the pending release that ended without a verdict.
const INTERRUPTED: &str = "interrupted-7000";
const MAX_INTERRUPTED: usize = 2;
const STABLE: &str = "stable-7000.json";
const CURRENT: &str = "current-7000";

#[derive(Clone, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Selection {
    pub build: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub address: Option<Ipv4Addr>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub brightness: bool,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(super) enum Slot {
    Proposed,
    Good,
    Previous,
    Bootstrap,
}

impl Slot {
    pub fn parse(name: &str) -> io::Result<Self> {
        [Self::Proposed, Self::Good, Self::Previous, Self::Bootstrap]
            .into_iter()
            .find(|slot| slot.name() == name)
            .ok_or_else(|| io::Error::other("invalid boot slot"))
    }

    pub fn fallback(self) -> Self {
        match self {
            Self::Proposed => Self::Good,
            Self::Good => Self::Previous,
            Self::Previous | Self::Bootstrap => Self::Bootstrap,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Proposed => "proposed",
            Self::Good => "good",
            Self::Previous => "previous",
            Self::Bootstrap => "bootstrap",
        }
    }
}

#[derive(Default, Deserialize, Serialize)]
struct Stable {
    good: Option<Selection>,
    previous: Option<Selection>,
}

pub(super) struct Store {
    pub root: PathBuf,
    pub watch: PathBuf,
    pub entry: Entry,
    directory: File,
}

impl Store {
    pub fn open(entry: Entry, root: PathBuf, watch: PathBuf) -> io::Result<Self> {
        if !root.symlink_metadata()?.is_dir() {
            return Err(io::Error::other("invalid boot root"));
        }
        Ok(Self {
            entry,
            watch,
            directory: File::open(&root)?,
            root,
        })
    }

    fn replace(&self, temp: &Path, dest: &str) -> io::Result<()> {
        fs::rename(temp, self.root.join(dest))?;
        self.directory.sync_all()
    }

    // Move intent out of the queue before touching the active link. A verdict
    // removes the pending record. One that is still here was cut short by a power
    // loss or a new address, which says nothing about the release: try it again,
    // but not without end, because the release itself may be what ends the device.
    pub fn begin(&self) -> io::Result<Slot> {
        let next = self.root.join(NEXT);
        let interrupted = self.root.join(INTERRUPTED);
        if next.try_exists()? {
            remove(&interrupted)?;
            self.replace(&next, PENDING)?;
            return Ok(Slot::Proposed);
        }
        if !self.root.join(PENDING).try_exists()? {
            return Ok(Slot::Good);
        }
        let mut file = File::options()
            .create(true)
            .append(true)
            .open(interrupted)?;
        if file.metadata()?.len() >= MAX_INTERRUPTED as u64 {
            return Ok(Slot::Good);
        }
        file.write_all(b".")?;
        file.sync_all()?;
        self.directory.sync_all()?;
        Ok(Slot::Proposed)
    }

    fn stable(&self) -> io::Result<Stable> {
        match fs::read(self.root.join(STABLE)) {
            Ok(bytes) => Ok(serde_json::from_slice(&bytes)?),
            Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(Stable::default()),
            Err(e) => Err(e),
        }
    }

    pub fn target(&self, slot: Slot) -> io::Result<Option<Selection>> {
        Ok(match slot {
            Slot::Proposed => Some(serde_json::from_slice(&fs::read(self.root.join(PENDING))?)?),
            Slot::Good => self.stable()?.good,
            Slot::Previous => self.stable()?.previous,
            Slot::Bootstrap => Some(serde_json::from_slice(&fs::read(
                self.root.join("bootstrap/selection.json"),
            )?)?),
        })
    }

    /// The release was started and rejected. Without any release to fall back on,
    /// another try is better than staying on the read-only recovery web.
    pub fn rejected(&self, selection: &Selection) -> io::Result<bool> {
        Ok(self.stable()?.good.is_some() && self.recorded(ATTEMPTED, selection)?)
    }

    fn recorded(&self, name: &str, selection: &Selection) -> io::Result<bool> {
        let record = self.root.join(name);
        Ok(record.try_exists()?
            && serde_json::from_slice::<Selection>(&fs::read(record)?)? == *selection)
    }

    // A previous release may have been deliberately selected again via Git.
    // Only the active release and an already queued or attempted boot count.
    pub fn handled(&self, selection: &Selection) -> io::Result<bool> {
        for name in [NEXT, PENDING] {
            if self.recorded(name, selection)? {
                return Ok(true);
            }
        }
        Ok(self.rejected(selection)? || self.stable()?.good.as_ref() == Some(selection))
    }

    fn requires_approval(&self) -> io::Result<bool> {
        Ok(match self.entry {
            Entry::Device(_) => true,
            // V06/V10 fixtures name their checkout and have receipts without an approval.
            Entry::Rehearsal(_) => !self.root.join("checkout").try_exists()?,
            Entry::Trial => false,
        })
    }

    pub fn check(&self, selected: &Selection, slot: Slot) -> io::Result<Verified> {
        self.entry.address(selected.address)?;
        if selected.brightness && !(matches!(self.entry, Entry::Trial) && slot == Slot::Proposed) {
            return Err(io::Error::other("unexpected display grant"));
        }
        if self.requires_approval()? {
            return install::retained(self, &selected.build, slot);
        }
        let checkout = (slot == Slot::Proposed)
            .then(|| fs::read_to_string(self.root.join("checkout")))
            .transpose()?;
        verify::verify(
            &self.root,
            &selected.build,
            checkout.as_deref().map(str::trim),
            slot == Slot::Bootstrap,
        )
    }

    pub fn point(&self, slot: Slot, dir: &Path) -> io::Result<()> {
        let temp = self.root.join(".current-7000.tmp");
        remove(&temp)?;
        symlink(dir, &temp)?;
        // Only a verified proposal reaches activation. A checkout mismatch
        // consumes the queue entry but must not block a later installation.
        if slot == Slot::Proposed && self.requires_approval()? {
            let record = self.root.join(".attempted-7000.tmp");
            remove(&record)?;
            fs::hard_link(self.root.join(PENDING), &record)?;
            self.replace(&record, ATTEMPTED)?;
        }
        self.replace(&temp, CURRENT)
    }

    pub fn accept(&self, selection: &Selection, slot: Slot) -> io::Result<()> {
        if slot == Slot::Bootstrap {
            // Only retire broken history once the independent server is ready.
            // Never promote the rescue copy into the ordinary release list.
            remove(&self.root.join(STABLE))?;
            return self.finish();
        }
        // The display-write grant belongs to this launch, not the release.
        // Neither a reboot nor rollback can silently re-enable it.
        let mut restored = selection.clone();
        restored.brightness = false;
        let old = self.stable()?;
        if old.good.as_ref() != Some(&restored) {
            let stable = Stable {
                good: Some(restored),
                previous: if slot == Slot::Previous {
                    None
                } else {
                    old.good
                },
            };
            let temp = self.root.join(".stable-7000.tmp");
            remove(&temp)?;
            let mut file = File::create_new(&temp)?;
            file.write_all(&serde_json::to_vec(&stable)?)?;
            file.sync_all()?;
            self.replace(&temp, STABLE)?;
        }
        self.finish()
    }

    pub fn fallback(&self, slot: Slot) -> io::Result<Slot> {
        // Once committed, the failed proposal itself occupies the good slot.
        Ok(
            if slot == Slot::Proposed && !self.root.join(PENDING).try_exists()? {
                Slot::Previous
            } else {
                slot.fallback()
            },
        )
    }

    fn finish(&self) -> io::Result<()> {
        remove(&self.root.join(PENDING))?;
        remove(&self.root.join(INTERRUPTED))?;
        self.directory.sync_all()
    }
}

fn remove(path: &Path) -> io::Result<()> {
    match fs::remove_file(path) {
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(()),
        result => result,
    }
}
