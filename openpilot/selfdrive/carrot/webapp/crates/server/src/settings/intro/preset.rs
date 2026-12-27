//! First setup changes only the selected document and these fixed controls.
//! A pending setup may be retried with fresh revisions. Recheck every target,
//! but leave already matching values and the device-owned fingerprint alone.
use crate::settings::{audit, edit, read, valid_setting, vehicle};
use carrot_platform::{Params, SettingsBatch, StateFiles};
use carrot_protocol::{
    ApplyResult,
    ErrorCode::{self, Conflict, InvalidRequest, Unavailable},
    intro::IntroPreset,
    settings::{SettingValue, SettingsSnapshot},
    vehicle::VehiclePatch,
};
use std::path::Path;

pub(crate) struct Selection {
    pub vehicle: VehiclePatch,
    pub preset: IntroPreset,
    pub hda: Option<bool>,
    pub expected_revision: String,
}

fn targets(preset: IntroPreset, hda: Option<bool>) -> Vec<(&'static str, i64)> {
    let (camera, speed, corner, cruise) = match preset {
        IntroPreset::RadarLong => (1, 0, 1, 1),
        IntroPreset::CameraLong => (1, 0, 0, 1),
        IntroPreset::Stock => (0, 2, 0, 0),
    };
    let mut values = vec![
        ("HyundaiCameraSCC", camera),
        ("SpeedFromPCM", speed),
        ("DriverMonitoringMode", 0),
        ("EnableRadarTracks", 0),
        ("EnableCornerRadar", corner),
        ("AutoCruiseControl", cruise),
        ("AutoEngage", 2),
    ];
    // Kia and Genesis use the same native maker as Hyundai. Other makers
    // keep their existing CanfdHDA2, including an absent key.
    if let Some(hda2) = hda {
        values.push(("CanfdHDA2", i64::from(hda2)));
    }
    values
}

fn changes(
    data: &SettingsSnapshot,
    targets: &[(&str, i64)],
) -> Result<Vec<(String, String)>, ErrorCode> {
    let mut changed = Vec::new();
    for &(key, value) in targets {
        // A version requires a visible, editable item with a valid native value.
        // Never substitute a catalog default when a previous value is missing.
        let item = data.items.get(key).ok_or(Unavailable)?;
        let target = SettingValue::Number(value);
        if !data.versions.contains_key(key) || !valid_setting(&item.spec, &target) {
            return Err(Unavailable);
        }
        if data.values.get(key).ok_or(Unavailable)? != &target {
            changed.push((key.to_owned(), value.to_string()));
        }
    }
    Ok(changed)
}

pub(crate) fn apply(
    files: &StateFiles,
    root: &Path,
    prefix: &str,
    selection: Selection,
    observer: Option<&audit::Observer>,
) -> Result<ApplyResult, ErrorCode> {
    let Selection {
        vehicle,
        preset,
        hda,
        expected_revision,
    } = selection;
    let (maker, _) = vehicle::models()?
        .get(&vehicle.name)
        .ok_or(InvalidRequest)?;
    if expected_revision.is_empty()
        || vehicle.version.is_empty()
        || (maker == "hyundai") != hda.is_some()
    {
        return Err(InvalidRequest);
    }

    let targets = targets(preset, hda);
    let params = Params::open(root, prefix).map_err(|_| Unavailable)?;
    let staged = changes(&read(&params, true).ok_or(Unavailable)?.0, &targets)?;
    let batch = SettingsBatch::open(root, prefix).map_err(|_| Unavailable)?;
    let (writer, prepared) = batch.prepare(&staged).map_err(|_| Unavailable)?;
    let params = writer.params();
    let current = params.vehicle_selection().map_err(|_| Unavailable)?;
    if current.version != vehicle.version
        || super::state(files, params)?.revision != expected_revision
    {
        return Err(Conflict);
    }
    let (before, scope) = read(params, true).ok_or(Unavailable)?;
    if changes(&before, &targets)? != staged {
        return Err(Conflict);
    }
    super::begin(files)?;
    let mut result = ApplyResult {
        applied: Vec::new(),
        failed: Vec::new(),
        incomplete: false,
        history_failed: observer.is_some_and(|o| {
            o.observe(files, scope.as_deref(), &before.values, "device")
                .is_err()
        }),
    };
    result.incomplete = prepared.publish(&writer).is_err();
    let after = read(params, true);
    if let Some((snapshot, next_scope)) = &after {
        result.incomplete |= edit::context(snapshot, next_scope.as_deref())
            != edit::context(&before, scope.as_deref());
        if let Some(observer) = observer {
            result.history_failed |= observer
                .observe(files, next_scope.as_deref(), &snapshot.values, "intro")
                .is_err();
        }
    } else {
        result.incomplete = true;
    }
    for (key, value) in targets {
        if after.as_ref().is_some_and(|(snapshot, _)| {
            snapshot.values.get(key) == Some(&SettingValue::Number(value))
        }) {
            result.applied.push(key.into());
        } else {
            result.incomplete |= after
                .as_ref()
                .is_none_or(|(snapshot, _)| snapshot.versions.get(key) != before.versions.get(key));
            result.failed.push(key.into());
        }
    }

    // Select the car only once its controls are verified. Even an error after
    // rename can leave the new selection visible, so always read it back.
    if result.failed.is_empty()
        && !result.incomplete
        && current.selected.as_ref() != Some(&vehicle.name)
    {
        result.incomplete = writer
            .select_vehicle(&vehicle.version, &vehicle.name)
            .is_err();
    }
    match params.vehicle_selection() {
        Ok(saved) if saved.selected.as_ref() == Some(&vehicle.name) => {
            result.applied.push("CarSelected3".into());
        }
        saved => {
            result.incomplete |= !saved.is_ok_and(|saved| saved.version == current.version);
            result.failed.push("CarSelected3".into());
        }
    }
    if result.failed.is_empty() && !result.incomplete {
        result.incomplete = super::finish(files, "user_finished").is_err();
    }
    Ok(result)
}
