//! Read-only eligibility. Only an explicit setup operation may change intro.json.
use crate::settings::{audit, catalog};
use carrot_platform::{BACKUP_FIELDS, Params, ReadError, StateFile, StateFiles};
use carrot_protocol::{
    ErrorCode::{self, Unavailable},
    intro::IntroState,
};
use serde::Deserialize;
use serde_json::value::{RawValue, to_raw_value};
use std::{
    collections::BTreeMap,
    time::{SystemTime, UNIX_EPOCH},
};

const IN_PROGRESS: &str = "in_progress";
type Fields = BTreeMap<String, Box<RawValue>>;

#[derive(Default, Deserialize)]
struct Marker {
    #[serde(default = "version")]
    version: u64,
    completed: bool,
    #[serde(default, rename = "completedAt")]
    completed_at: u64,
    #[serde(default)]
    reason: String,
}

fn version() -> u64 {
    1
}

fn valid_reason(reason: &str) -> bool {
    reason.chars().count() <= 64 && !reason.contains(char::is_control)
}

fn load(files: &StateFiles) -> Result<(Marker, Fields), ErrorCode> {
    let Some(bytes) = files.read(StateFile::Intro).map_err(|_| Unavailable)? else {
        return Ok((Marker::default(), Fields::new()));
    };
    let fields = StateFiles::decode_fields(&bytes).map_err(|_| Unavailable)?;
    let marker: Marker = serde_json::from_slice(&bytes).map_err(|_| Unavailable)?;
    if marker.version != version()
        || !valid_reason(&marker.reason)
        || (!marker.completed && marker.completed_at != 0)
    {
        return Err(Unavailable);
    }
    Ok((marker, fields))
}

fn real_car(name: Option<&str>) -> bool {
    name.map(str::trim)
        .is_some_and(|s| !s.is_empty() && !s.to_ascii_lowercase().contains("mock"))
}

pub(crate) fn state(files: &StateFiles, params: &Params) -> Result<IntroState, ErrorCode> {
    let (marker, fields) = load(files)?;
    let web = files.has_web_settings().map_err(|_| Unavailable)?;
    let profiles = files.exists(StateFile::Profiles).map_err(|_| Unavailable)?;
    let favorites = files
        .exists(StateFile::Favorites)
        .map_err(|_| Unavailable)?;
    let car = params.vehicle_selection().map_err(|_| Unavailable)?;
    let name = params.intro_car_name().map_err(|_| Unavailable)?;

    // Inspect the unfiltered catalog, including all preset and HDA targets. The
    // manager initializes Params from params_keys.h, not the UI's defaults.
    let catalog = catalog().ok_or(Unavailable)?;
    let mut tuning = Vec::with_capacity(catalog.params.len());
    let mut changed = false;
    for item in &catalog.params {
        let key = item.name.as_str();
        let default = BACKUP_FIELDS
            .binary_search_by_key(&key, |field| field.name)
            .ok()
            .map(|index| BACKUP_FIELDS[index].default);
        let value = match params.setting_with_version(key) {
            Ok((text, tag)) => {
                changed |= default.is_some_and(|expected| expected != text.trim());
                Some((text, tag))
            }
            Err(ReadError::MissingKey) => None,
            Err(_) => return Err(Unavailable),
        };
        tuning.push((key, default, value));
    }
    let revision = audit::digest((
        "intro-v1",
        fields,
        (web, profiles, favorites),
        (&car.selected, car.version, &car.fingerprint, &name),
        tuning,
    ));

    let (should_show, reason) = if marker.completed {
        let reason = match marker.reason.as_str() {
            "" => "already_completed",
            reason => reason,
        };
        (false, reason)
    } else if marker.reason == IN_PROGRESS {
        // Earlier steps may already have written the car, language or tuning.
        (true, IN_PROGRESS)
    } else if web {
        (false, "web_settings_exists")
    } else if profiles {
        (false, "setting_profiles_exists")
    } else if favorites {
        (false, "setting_favorites_exists")
    } else if real_car(car.selected.as_deref()) {
        (false, "car_already_selected")
    } else if changed {
        (false, "setting_changed")
    } else if real_car(name.as_deref()) {
        (false, "car_fingerprinted")
    } else {
        (true, "fresh_install")
    };
    Ok(IntroState {
        completed: marker.completed,
        completed_at: marker.completed_at,
        should_show,
        reason: reason.to_owned(),
        revision,
    })
}

pub(super) fn record(files: &StateFiles, reason: &str, completed: bool) -> Result<(), ErrorCode> {
    if !valid_reason(reason) || reason.is_empty() || completed == (reason == IN_PROGRESS) {
        return Err(ErrorCode::InvalidRequest);
    }
    let (_, mut fields) = load(files)?;
    let timestamp = if completed {
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_err(|_| Unavailable)?
            .as_secs()
    } else {
        0
    };
    fields.insert(
        "version".into(),
        to_raw_value(&version()).map_err(|_| Unavailable)?,
    );
    fields.insert(
        "completed".into(),
        to_raw_value(&completed).map_err(|_| Unavailable)?,
    );
    fields.insert(
        "completedAt".into(),
        to_raw_value(&timestamp).map_err(|_| Unavailable)?,
    );
    fields.insert(
        "reason".into(),
        to_raw_value(reason).map_err(|_| Unavailable)?,
    );
    let bytes = serde_json::to_vec(&fields).map_err(|_| Unavailable)?;
    files
        .write(StateFile::Intro, &bytes)
        .map_err(|_| Unavailable)?;
    if files
        .read(StateFile::Intro)
        .map_err(|_| Unavailable)?
        .as_ref()
        != Some(&bytes)
    {
        return Err(Unavailable);
    }
    Ok(())
}

#[cfg(test)]
mod tests;
