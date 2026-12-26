use super::{Params, valid_setting_text};
use crate::transfer::{Transfer, TransferError};
use crate::{Directory, ReadError};
use std::{collections::BTreeMap, io::Read, path::Path};

impl Params {
    /// Only expose identity and version fields to the read-only support snapshot.
    pub fn system_text(&self, key: &str) -> Result<Option<String>, ReadError> {
        if !matches!(
            key,
            "DongleId"
                | "HardwareSerial"
                | "DevicePosition"
                | "Version"
                | "GitBranch"
                | "GitCommit"
                | "GitCommitDate"
        ) {
            return Err(ReadError::InvalidPath);
        }
        let raw = String::from_utf8(self.value(key, 512)?).map_err(|_| ReadError::Malformed)?;
        let text = raw.trim();
        if text.is_empty() {
            return Ok(None);
        }
        valid_setting_text(text)
            .then(|| Some(text.to_owned()))
            .ok_or(ReadError::Malformed)
    }

    fn stock_fields(&self, keys: &[&str]) -> BTreeMap<String, String> {
        keys.iter()
            .filter_map(|&key| {
                let raw = String::from_utf8(self.value(key, 512).ok()?).ok()?;
                let text = raw.trim();
                valid_setting_text(text).then(|| (key.to_owned(), text.to_owned()))
            })
            .collect()
    }

    pub fn stock_identity(&self) -> BTreeMap<String, String> {
        self.stock_fields(&["DeviceType", "DongleId", "HardwareSerial", "DevicePosition"])
    }

    /// HotspotOnBoot holds a mode. Any value above zero starts the hotspot.
    pub fn stock_hotspot(&self) -> Option<bool> {
        self.setting_int("HotspotOnBoot").ok().map(|mode| mode > 0)
    }

    pub fn stock_roaming(&self) -> Option<bool> {
        self.stock_flag("GsmRoaming").ok()
    }

    pub fn stock_metered(&self) -> Option<bool> {
        self.stock_flag("GsmMetered").ok()
    }

    /// The stock menu treats an unset APN as automatic. An unreadable one is unknown.
    pub fn stock_apn(&self) -> Option<String> {
        let raw = match self.value("GsmApn", 512) {
            Ok(raw) => String::from_utf8(raw).ok()?,
            Err(ReadError::MissingKey | ReadError::MissingFile) => return Some(String::new()),
            Err(_) => return None,
        };
        let text = raw.trim();
        (text.is_empty() || valid_setting_text(text)).then(|| text.to_owned())
    }

    pub fn stock_software(&self) -> BTreeMap<String, String> {
        self.stock_fields(&[
            "Version",
            "GitBranch",
            "GitCommit",
            "UpdaterCurrentDescription",
            "UpdaterState",
            "UpdaterTargetBranch",
            "LastUpdateTime",
        ])
    }

    pub fn calibration_message(&self) -> Result<Vec<u8>, ReadError> {
        self.value("CalibrationParams", 512 * 1024)
    }
}

/// Keep the checkout's original training artwork outside the in-memory UI bundle.
/// Page numbers on the wire are one-based. Native filenames start at zero.
pub struct TrainingGuide {
    directory: Directory,
    pub pages: u8,
}

const MAX_IMAGE: u64 = 4 * 1024 * 1024;
const PNG: &[u8; 8] = b"\x89PNG\r\n\x1a\n";

impl TrainingGuide {
    pub fn open(root: &Path) -> Result<Self, ReadError> {
        let directory = Directory::open(root)?;
        let mut pages = 0;
        loop {
            match directory.open_regular(&format!("step{pages}.png")) {
                Ok((mut file, meta)) => {
                    let mut header = [0; 8];
                    file.read_exact(&mut header)?;
                    if &header != PNG || meta.len() > MAX_IMAGE {
                        return Err(ReadError::Malformed);
                    }
                    pages = u8::checked_add(pages, 1).ok_or(ReadError::TooLarge)?;
                }
                Err(ReadError::MissingFile) if pages > 0 => break,
                Err(error) => return Err(error),
            }
        }
        Ok(Self { directory, pages })
    }

    pub fn page(&self, page: u8, proceed: impl Fn() -> bool) -> Result<Vec<u8>, TransferError> {
        if !(1..=self.pages).contains(&page) {
            return Err(TransferError::Source(ReadError::MissingFile));
        }
        let directory = Directory(self.directory.0.try_clone()?);
        let image = Transfer::open_at(directory, &format!("step{}.png", page - 1), MAX_IMAGE)?;
        let mut bytes = Vec::new();
        image.copy_to(&mut bytes, |_| proceed())?;
        if !bytes.starts_with(PNG) {
            return Err(TransferError::Source(ReadError::Malformed));
        }
        Ok(bytes)
    }
}
