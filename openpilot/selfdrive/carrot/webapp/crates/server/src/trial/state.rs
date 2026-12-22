//! Only a verified listener advances the durable good/previous pair. A boot
//! always starts from that pair unless it can consume a fresh proposal.
use super::verify::{self, Verified};
use serde::{Deserialize, Serialize};
use std::{
    fs::{self, File},
    io::{self, Write},
    net::{Ipv4Addr, SocketAddr},
    os::unix::fs::symlink,
    path::{Path, PathBuf},
};

const NEXT: &str = "next-7000.json";
const PENDING: &str = "trying-7000.json";
const STABLE: &str = "stable-7000.json";
const CURRENT: &str = "current-7000";

#[derive(Clone, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Selection {
    pub build: String,
    pub address: Ipv4Addr,
    pub brightness: bool,
}

impl Selection {
    pub fn addr(&self) -> SocketAddr {
        SocketAddr::from((self.address, 7000))
    }

    pub fn check(&self, root: &Path, proposed: bool) -> io::Result<Verified> {
        // Only the isolated namespace's documentation subnet is used in this trial.
        if self.address.octets()[..3] != [192, 0, 2] {
            return Err(io::Error::other("invalid trial address"));
        }
        let checkout = proposed
            .then(|| fs::read_to_string(root.join("checkout")))
            .transpose()?;
        verify::verify(root, &self.build, checkout.as_deref().map(str::trim))
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(super) enum Slot {
    Proposed,
    Good,
    Previous,
    Legacy,
}

impl Slot {
    pub fn fallback(self) -> Self {
        match self {
            Self::Proposed => Self::Good,
            Self::Good => Self::Previous,
            Self::Previous | Self::Legacy => Self::Legacy,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Proposed => "proposed",
            Self::Good => "good",
            Self::Previous => "previous",
            Self::Legacy => "legacy",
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
    directory: File,
}

impl Store {
    pub fn open(root: PathBuf) -> io::Result<Self> {
        Ok(Self {
            directory: File::open(&root)?,
            root,
        })
    }

    fn replace(&self, temp: &Path, dest: &str) -> io::Result<()> {
        fs::rename(temp, self.root.join(dest))?;
        self.directory.sync_all()
    }

    // Move intent out of the queue before touching the active link. An
    // interrupted attempt must never be replayed by the next launcher.
    pub fn begin(&self) -> io::Result<Slot> {
        let next = self.root.join(NEXT);
        if next.try_exists()? {
            self.replace(&next, PENDING)?;
            Ok(Slot::Proposed)
        } else {
            Ok(Slot::Good)
        }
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
            Slot::Legacy => None,
        })
    }

    pub fn point(&self, dir: &Path) -> io::Result<()> {
        let temp = self.root.join(".current-7000.tmp");
        remove(&temp)?;
        symlink(dir, &temp)?;
        self.replace(&temp, CURRENT)
    }

    pub fn accept(&self, selection: &Selection, slot: Slot) -> io::Result<()> {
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

    pub fn legacy(&self) -> io::Result<()> {
        remove(&self.root.join(STABLE))?;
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
        self.directory.sync_all()
    }
}

fn remove(path: &Path) -> io::Result<()> {
    match fs::remove_file(path) {
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(()),
        result => result,
    }
}
