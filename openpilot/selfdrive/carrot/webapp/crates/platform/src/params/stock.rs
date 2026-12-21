use super::{
    MAX_CAR_PARAMS, MAX_SETTING_TEXT, Params, WriteError,
    brightness::{lock, replace, version},
    with_car_params,
};
use crate::{Directory, ReadError};
use std::{collections::BTreeMap, path::Path, sync::LazyLock};

// Device language, Toggles and Developer, in the device tab's display order.
// Confirmation receipts and SSH credentials are never writable controls.
const CONTROLS: &[&str] = &[
    "LanguageSetting",
    "OpenpilotEnabledToggle",
    "ExperimentalMode",
    "DisengageOnAccelerator",
    "IsLdwEnabled",
    "AlwaysOnDM",
    "RecordFront",
    "RecordAudio",
    "IsMetric",
    "LongitudinalPersonality",
    "AdbEnabled",
    "SshEnabled",
    "JoystickDebugMode",
    "LongitudinalManeuverMode",
    "AlphaLongitudinalEnabled",
];

static LANGUAGES: LazyLock<Result<BTreeMap<String, String>, serde_json::Error>> =
    LazyLock::new(|| {
        serde_json::from_str(include_str!(
            "../../../../../../ui/translations/languages.json"
        ))
    });

#[derive(Debug, PartialEq, Eq)]
pub struct StockControl {
    pub key: &'static str,
    pub value: Option<String>,
    pub version: Option<String>,
    pub writable: bool,
    /// Enabling this switch requires explicit confirmation.
    pub confirm: bool,
}

fn valid_value(key: &str, value: &str) -> bool {
    match key {
        "LanguageSetting" => LANGUAGES
            .as_ref()
            .is_ok_and(|languages| languages.values().any(|code| code == value)),
        "LongitudinalPersonality" => matches!(value, "0" | "1" | "2" | "3"),
        _ => matches!(value, "0" | "1"),
    }
}

#[derive(Clone, Copy)]
struct Longitudinal {
    alpha_available: bool,
    controlled: bool,
}

impl Params {
    fn stock_flag(&self, key: &str) -> Result<bool, ReadError> {
        match self.value(key, 1)?.as_slice() {
            b"0" => Ok(false),
            b"1" => Ok(true),
            _ => Err(ReadError::Malformed),
        }
    }

    fn stock_longitudinal(&self) -> Result<Longitudinal, ReadError> {
        let bytes = self.value("CarParamsPersistent", MAX_CAR_PARAMS as u64)?;
        with_car_params(&bytes, |cp| {
            let alpha_available = cp.get_alpha_longitudinal_available();
            Some(Longitudinal {
                alpha_available,
                controlled: if alpha_available {
                    self.stock_flag("AlphaLongitudinalEnabled") == Ok(true)
                } else {
                    cp.get_openpilot_longitudinal_control()
                },
            })
        })
        .ok_or(ReadError::Malformed)
    }

    fn stock_writable(&self, key: &str, car: Result<Longitudinal, ReadError>) -> bool {
        // A missing optional lock is normal. An unreadable or malformed lock is not.
        let unlocked = |flag: &str| {
            matches!(
                self.stock_flag(flag),
                Ok(false) | Err(ReadError::MissingKey)
            )
        };
        if !unlocked(&format!("{key}Lock")) {
            return false;
        }
        let offroad = || {
            self.stock_flag("IsOffroad") == Ok(true)
                && unlocked("IsOnroad")
                && unlocked("IsEngaged")
        };
        match key {
            "JoystickDebugMode" => false,
            "OpenpilotEnabledToggle" | "RecordFront" | "RecordAudio" => {
                self.stock_flag("IsEngaged") == Ok(false)
            }
            "AdbEnabled" => offroad(),
            // Native Toggles permits Experimental Mode before the first fingerprint.
            "ExperimentalMode" => {
                matches!(car, Err(ReadError::MissingKey)) || car.is_ok_and(|c| c.controlled)
            }
            "LongitudinalManeuverMode" => {
                car.is_ok_and(|c| c.controlled)
                    && self.stock_flag("IsReleaseBranch") == Ok(false)
                    && offroad()
                    && self.stock_flag("JoystickDebugMode") == Ok(false)
            }
            "AlphaLongitudinalEnabled" => {
                car.is_ok_and(|c| c.alpha_available)
                    && self.stock_flag("IsReleaseBranch") == Ok(false)
                    && self.stock_flag("IsEngaged") == Ok(false)
            }
            _ => true,
        }
    }

    fn stock_value(&self, key: &str) -> Result<(String, String), ReadError> {
        let (bytes, meta) = self.value_with_metadata(key, MAX_SETTING_TEXT)?;
        let raw = std::str::from_utf8(&bytes).map_err(|_| ReadError::Malformed)?;
        // multilang.py also accepts the legacy prefix on reads only.
        let value = if key == "LanguageSetting" {
            raw.strip_prefix("main_").unwrap_or(raw)
        } else {
            raw
        };
        if !valid_value(key, value) {
            return Err(ReadError::Malformed);
        }
        Ok((value.to_owned(), version(&meta, &bytes)))
    }

    fn stock_control(
        &self,
        key: &'static str,
        car: Result<Longitudinal, ReadError>,
    ) -> StockControl {
        let (value, version) = self.stock_value(key).ok().unzip();
        let writable = value.is_some() && self.stock_writable(key, car);
        let confirm = value.as_deref() == Some("0")
            && match key {
                "AdbEnabled" | "AlphaLongitudinalEnabled" => true,
                "ExperimentalMode" => self.stock_flag("ExperimentalModeConfirmed") != Ok(true),
                _ => false,
            };
        StockControl {
            key,
            value,
            version,
            writable,
            confirm,
        }
    }

    pub fn stock_controls(&self) -> Vec<StockControl> {
        let car = self.stock_longitudinal();
        CONTROLS
            .iter()
            .map(|key| self.stock_control(key, car))
            .collect()
    }

    /// Re-evaluate native guards under the same lock as CAS and readback.
    /// Only the requested control changes, never a companion flag or service.
    pub fn update_stock(
        root: &Path,
        prefix: &str,
        key: &str,
        expected_version: &str,
        value: &str,
        confirmed: bool,
        can_write: impl Fn() -> bool,
    ) -> Result<StockControl, WriteError> {
        let key = CONTROLS
            .iter()
            .copied()
            .find(|&k| k == key)
            .ok_or(WriteError::Forbidden)?;
        if !valid_value(key, value) || !can_write() {
            return Err(WriteError::Forbidden);
        }
        let directory = Directory::open(root)?;
        let _lock = lock(&directory)?;
        let params = Self::namespace(&directory, root, prefix)?;
        let car = params.stock_longitudinal();
        let current = params.stock_control(key, car);
        if current.version.as_deref().ok_or(WriteError::Unavailable)? != expected_version {
            return Err(WriteError::Conflict);
        }
        if !current.writable || (current.confirm && value == "1" && !confirmed) {
            return Err(WriteError::Forbidden);
        }
        if !replace(&directory, &params.0, key, value, can_write)? {
            return Err(WriteError::Forbidden);
        }
        let saved = params.stock_control(key, car);
        if saved.value.as_deref() != Some(value) {
            return Err(WriteError::Unavailable);
        }
        Ok(saved)
    }
}

#[cfg(test)]
mod tests;
