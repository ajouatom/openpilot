use crate::{Directory, ReadError, car_capnp::car_params};
use capnp::{message::ReaderOptions, serialize::read_message_from_flat_slice};
use rustix::fs::readlinkat;
use rustix::io::Errno;
use std::ffi::OsStr;
use std::os::unix::ffi::OsStrExt;
use std::path::Path;

mod backup;
mod brightness;
mod destination;
mod internal_model;
mod mapbox;
mod navi;
mod obd;
mod popular;
pub mod power;
mod push;
mod recording;
mod road;
mod ssh;
mod stock_info;
pub use stock_info::TrainingGuide;
mod stock;
mod storage;
mod vehicle;
mod writer;
pub use backup::{BACKUP_EXCLUDED, BACKUP_FIELDS, BackupField, BackupKind, RESEARCH_MODE};
pub use brightness::{BRIGHTNESS_KEY, Brightness};
pub use destination::{Destination, DestinationSnapshot};
pub use mapbox::{MapboxKey, MapboxStatus};
pub use ssh::SshKeys;
pub use stock::StockControl;
pub use storage::WriteError;
pub use vehicle::VehicleSelection;
pub use writer::{SettingsBatch, SettingsWriter};

const MAX_CAR_PARAMS: usize = 512 * 1024;
const MAX_SETTING_INT: u64 = 32;
const MAX_SETTING_TEXT: u64 = 64;
const LANGUAGE_KEY: &str = "SoundLanguageSetting";
// HyundaiFlags in opendbc/car/hyundai/values.py (not HyundaiSafetyFlags).
const CC_ONLY_CAR: u32 = 1 << 31;
const PEDAL_INTERCEPTOR: u32 = 1 << 29;
const CANFD: u32 = 1 << 13;

fn valid_key(key: &str) -> bool {
    !key.is_empty()
        && key.len() <= 255
        && key.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_')
}

fn valid_setting_text(text: &str) -> bool {
    !text.trim().is_empty() && !text.contains(char::is_control)
}

#[derive(Debug, PartialEq, Eq)]
pub struct VehicleContext {
    pub brand: String,
    pub ray_pedal_control: bool,
    pub max_gap_levels: u8,
}

fn with_car_params<T>(
    mut bytes: &[u8],
    read: impl FnOnce(car_params::Reader<'_>) -> Option<T>,
) -> Option<T> {
    let options = ReaderOptions {
        traversal_limit_in_words: Some(2 * MAX_CAR_PARAMS / 8),
        nesting_limit: 16,
    };
    let message = read_message_from_flat_slice(&mut bytes, options).ok()?;
    if !bytes.is_empty() {
        return None;
    }
    let cp = message.get_root::<car_params::Reader>().ok()?;
    cp.total_size().ok()?;
    read(cp)
}

fn vehicle_from_cp(bytes: &[u8]) -> Option<(String, bool, String)> {
    with_car_params(bytes, |cp| {
        let brand = cp.get_brand().ok()?.to_str().ok()?;
        if brand.trim().is_empty() {
            return None;
        }
        let required = CC_ONLY_CAR | PEDAL_INTERCEPTOR;
        let model = cp.get_car_fingerprint().ok()?.to_str().ok()?;
        let ray = brand == "hyundai"
            && cp.get_openpilot_longitudinal_control()
            && model == "KIA_RAY_EV"
            && cp.get_flags() & required == required;
        Some((brand.trim().to_lowercase(), ray, model.trim().to_owned()))
    })
}

/// What the catalog's `cars` conditions ask about, as carrot-server's `facts`:
/// brand, model, `canfd` (Hyundai), `angle` steering, `long`, `pcm`,
/// `min_steer` and `plan`: SpeedFromPCM (0 or 3) lets the planner's speed press
/// the buttons of the car's own cruise. None for a car that is not known or only watched.
fn facts_from_cp(bytes: &[u8], speed_from_pcm: i64) -> Option<Vec<String>> {
    with_car_params(bytes, |cp| {
        let brand = cp.get_brand().ok()?.to_str().ok()?.trim().to_lowercase();
        if matches!(brand.as_str(), "" | "mock") || cp.get_dashcam_only() || cp.get_passive() {
            return None;
        }
        let angle = cp.get_steer_control_type().ok()? == car_params::SteerControlType::Angle;
        let (long, pcm) = (cp.get_openpilot_longitudinal_control(), cp.get_pcm_cruise());
        // controlsd hud.rs picks the speed, only these two brands press for it.
        let plan = pcm
            && !long
            && matches!(brand.as_str(), "hyundai" | "mazda")
            && !matches!(speed_from_pcm, 1 | 2);
        let mut facts: Vec<String> = [
            ("canfd", brand == "hyundai" && cp.get_flags() & CANFD != 0),
            ("angle", angle),
            ("long", long),
            ("pcm", pcm),
            ("min_steer", cp.get_min_steer_speed() > 0.),
            ("plan", plan),
        ]
        .into_iter()
        .filter(|(_, holds)| *holds)
        .map(|(name, _)| name.to_owned())
        .collect();
        facts.push(cp.get_car_fingerprint().ok()?.to_string().ok()?);
        facts.push(brand);
        Some(facts)
    })
}

/// A pinned Params namespace and its root (for native locking and staging).
/// Reopen if the prefix is switched to a new directory.
// Keep the configured prefix distinct from its resolved directory. A legacy
// sibling of the default namespace must never be used by a different prefix.
pub struct Params(Directory, Directory, Box<str>);

impl Params {
    /// Supply the Params root and OPENPILOT_PREFIX (normally "d").
    /// params.cc creates an absolute link to a sibling .tmp_XXXXXX directory.
    /// Resolve only that one hop ourselves, then open the child without following links.
    pub fn open(root: &Path, prefix: &str) -> Result<Self, ReadError> {
        Self::namespace(&Directory::open(root)?, root, prefix)
    }

    fn namespace(directory: &Directory, root: &Path, prefix: &str) -> Result<Self, ReadError> {
        if prefix.contains('\0') || Path::new(prefix).file_name() != Some(OsStr::new(prefix)) {
            return Err(ReadError::InvalidPath);
        }
        let namespace = match readlinkat(&directory.0, prefix, Vec::new()) {
            Ok(link) => {
                let target = Path::new(OsStr::from_bytes(link.as_bytes()));
                directory.child(target.strip_prefix(root).unwrap_or(target))?
            }
            Err(Errno::INVAL) => directory.child(Path::new(prefix))?,
            Err(error) => return Err(error.into()),
        };
        Ok(Self(
            namespace,
            Directory(directory.0.try_clone()?),
            prefix.into(),
        ))
    }

    fn value_with_metadata(
        &self,
        key: &str,
        limit: u64,
    ) -> Result<(Vec<u8>, std::fs::Metadata), ReadError> {
        if !valid_key(key) {
            return Err(ReadError::InvalidPath);
        }
        self.0
            .read_with_metadata(key, limit)
            .map_err(|error| match error {
                ReadError::MissingFile => ReadError::MissingKey,
                other => other,
            })
    }

    fn value(&self, key: &str, limit: u64) -> Result<Vec<u8>, ReadError> {
        self.value_with_metadata(key, limit).map(|(bytes, _)| bytes)
    }

    /// Bind the version to exactly the bytes that were displayed, even when the
    /// UI normalizes an automatic value (e.g. CruiseGapLevels).
    pub fn setting_with_version(&self, name: &str) -> Result<(String, String), ReadError> {
        let limit = if name == LANGUAGE_KEY {
            MAX_SETTING_TEXT
        } else {
            MAX_SETTING_INT
        };
        let (bytes, meta) = self.value_with_metadata(name, limit)?;
        if !matches!(bytes.as_slice(), b"0" | b"1")
            && BACKUP_FIELDS
                .binary_search_by_key(&name, |f| f.name)
                .is_ok_and(|i| BACKUP_FIELDS[i].kind == BackupKind::Bool)
        {
            return Err(ReadError::Malformed);
        }
        let tag = storage::version(&meta, &bytes);
        let text = String::from_utf8(bytes).map_err(|_| ReadError::Malformed)?;
        if !valid_setting_text(&text) {
            return Err(ReadError::Malformed);
        }
        Ok((text, tag))
    }

    /// The manager says that the car is off. Unknown is not off.
    pub fn offroad(&self) -> bool {
        let is = |name, value| {
            self.setting_with_version(name)
                .is_ok_and(|(v, _)| v == value)
        };
        is("IsOffroad", "1") && is("IsOnroad", "0")
    }

    /// Callers select keys from the settings catalog. Never substitute a catalog default.
    pub fn setting_int(&self, name: &str) -> Result<i64, ReadError> {
        let bytes = self.value(name, MAX_SETTING_INT)?;
        std::str::from_utf8(&bytes)
            .ok()
            .and_then(|text| text.trim().parse().ok())
            .ok_or(ReadError::Malformed)
    }

    pub fn setting_text(&self, name: &str) -> Result<String, ReadError> {
        if name != LANGUAGE_KEY {
            return Err(ReadError::InvalidPath);
        }
        let text = String::from_utf8(self.value(name, MAX_SETTING_TEXT)?)
            .map_err(|_| ReadError::Malformed)?;
        if !valid_setting_text(&text) {
            return Err(ReadError::Malformed);
        }
        Ok(text)
    }

    pub fn vehicle_context(&self) -> VehicleContext {
        self.vehicle_profile().0
    }

    /// None while the car is unknown: every setting for a car stays in the menu.
    pub fn vehicle_facts(&self) -> Option<Vec<String>> {
        let bytes = self.value("CarParamsPersistent", MAX_CAR_PARAMS as u64);
        facts_from_cp(&bytes.ok()?, self.setting_int("SpeedFromPCM").unwrap_or(2))
    }

    /// Keep the selected car and the detected model together, even within one brand.
    pub fn vehicle_profile(&self) -> (VehicleContext, Option<(String, String)>) {
        let name = self
            .value("CarName", 256)
            .ok()
            .and_then(|bytes| String::from_utf8(bytes).ok())
            .map(|s| s.trim().to_ascii_uppercase())
            .unwrap_or_default();
        let (brand, ray_pedal_control, model) = self
            .value("CarParamsPersistent", MAX_CAR_PARAMS as u64)
            .ok()
            .and_then(|bytes| vehicle_from_cp(&bytes))
            .unwrap_or_else(|| {
                // CarName alone can identify the family, never the pedal capability.
                let hyundai = ["HYUNDAI", "KIA", "GENESIS"]
                    .iter()
                    .any(|prefix| name.starts_with(prefix));
                (
                    if hyundai { "hyundai" } else { "" }.to_owned(),
                    false,
                    String::new(),
                )
            });
        let identity = (!model.is_empty() || !name.is_empty()).then_some((model, name));
        (
            VehicleContext {
                brand,
                ray_pedal_control,
                max_gap_levels: if self.setting_int("LongitudinalPersonalityMax") == Ok(4) {
                    4
                } else {
                    3
                },
            },
            identity,
        )
    }

    /// Read the registration name without opening any SSH key material.
    pub fn github_username(&self) -> Result<Option<String>, ReadError> {
        let bytes = match self.value("GithubUsername", MAX_SETTING_TEXT) {
            Err(ReadError::MissingKey) => return Ok(None),
            other => other?,
        };
        let name = std::str::from_utf8(&bytes)
            .map_err(|_| ReadError::Malformed)?
            .trim();
        if name.is_empty() {
            return Ok(None);
        }
        Self::valid_github_username(name)
            .then(|| Some(name.to_owned()))
            .ok_or(ReadError::Malformed)
    }

    /// The ID that comma's service gave this device.
    pub fn registered(&self) -> Option<String> {
        let id = String::from_utf8(self.value("DongleId", MAX_SETTING_INT).ok()?).ok()?;
        let id = id.trim();
        let plain = !id.is_empty() && id.bytes().all(|byte| byte.is_ascii_alphanumeric());
        (plain && id != "UnregisteredDevice").then(|| id.to_owned())
    }

    pub fn is_metric(&self) -> Result<bool, ReadError> {
        match self.value("IsMetric", 32)?.as_slice() {
            b"0" => Ok(false),
            b"1" => Ok(true),
            _ => Err(ReadError::Malformed),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use capnp::{message::Builder, serialize::write_message_to_words};

    fn car(brand: &str, model: &str, longitudinal: bool, flags: u32) -> Vec<u8> {
        let mut message = Builder::new_default();
        let mut cp = message.init_root::<car_params::Builder>();
        cp.set_brand(brand);
        cp.set_car_fingerprint(model);
        cp.set_openpilot_longitudinal_control(longitudinal);
        cp.set_flags(flags);
        write_message_to_words(&message)
    }

    #[test]
    fn facts_name_the_known_car_only() {
        let mut message = Builder::new_default();
        let mut cp = message.init_root::<car_params::Builder>();
        cp.set_brand("hyundai");
        cp.set_car_fingerprint("HYUNDAI_IONIQ_5_PE");
        cp.set_flags(CANFD);
        cp.set_steer_control_type(car_params::SteerControlType::Angle);
        cp.set_openpilot_longitudinal_control(true);
        assert_eq!(
            facts_from_cp(&write_message_to_words(&message), 0).unwrap(),
            ["canfd", "angle", "long", "HYUNDAI_IONIQ_5_PE", "hyundai"]
        );
        // Its own cruise: the planner's speed counts with SpeedFromPCM 0 and 3.
        let mut cp = message.get_root::<car_params::Builder>().unwrap();
        cp.set_openpilot_longitudinal_control(false);
        cp.set_pcm_cruise(true);
        for (mode, plan) in [(0, true), (1, false), (2, false), (3, true)] {
            let facts = facts_from_cp(&write_message_to_words(&message), mode).unwrap();
            assert_eq!(facts.iter().any(|fact| fact == "plan"), plan, "{mode}");
        }
        let mut cp = message.get_root::<car_params::Builder>().unwrap();
        cp.set_dashcam_only(true);
        assert_eq!(facts_from_cp(&write_message_to_words(&message), 0), None);
        assert_eq!(facts_from_cp(&car("mock", "MOCK", false, 0), 0), None);
        assert_eq!(facts_from_cp(b"broken", 0), None);
    }

    #[test]
    fn ray_requires_the_fingerprinted_brand_model_control_and_both_flags() {
        let ray = "KIA_RAY_EV";
        let flags = CC_ONLY_CAR | PEDAL_INTERCEPTOR;
        let mut bytes = car("hyundai", ray, true, flags | 1);
        assert_eq!(
            vehicle_from_cp(&bytes),
            Some(("hyundai".into(), true, ray.into()))
        );
        bytes.push(0);
        assert_eq!(vehicle_from_cp(&bytes), None);
        assert_eq!(vehicle_from_cp(&bytes[..bytes.len() - 2]), None);
        assert_eq!(vehicle_from_cp(&car("", ray, true, flags)), None);
        for (brand, model, long, bits) in [
            (" Toyota ", ray, true, flags),
            ("hyundai", "KIA_EV6", true, flags),
            ("hyundai", ray, false, flags),
            ("hyundai", ray, true, CC_ONLY_CAR),
            ("hyundai", ray, true, PEDAL_INTERCEPTOR),
        ] {
            assert_eq!(
                vehicle_from_cp(&car(brand, model, long, bits)),
                Some((brand.trim().to_lowercase(), false, model.into()))
            );
        }
    }
}
