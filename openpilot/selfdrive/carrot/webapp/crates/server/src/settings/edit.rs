//! Rules shared by snapshot visibility, conditional saves and step preferences.
use super::{audit, catalog, observed, observed_value, valid_setting};
use carrot_platform::{BRIGHTNESS_KEY, Params};
use carrot_protocol::settings::{SettingPatch, SettingSpec, SettingValue, SettingsSnapshot};

fn allowed(name: &str, spec: &SettingSpec) -> bool {
    match spec.default {
        SettingValue::Text(_) => name == "SoundLanguageSetting",
        SettingValue::Number(_) => {
            name != "DriverMonitoringEnabled"
                && matches!((spec.min, spec.max), (Some(lo), Some(hi)) if lo < hi)
                && spec.unit.is_some_and(|step| step > 0)
        }
    }
}

pub(super) fn supported(name: &str, spec: &SettingSpec, metric: Option<bool>) -> bool {
    let needs_units = matches!(
        spec.display_unit.as_deref(),
        Some("speedSelected" | "speedKph" | "distanceM" | "distanceCm")
    );
    allowed(name, spec) && (!needs_units || metric.is_some())
}

// Reject invalid requests before opening a writable directory. Vehicle-specific
// visibility, limits and the exact version are checked again inside the lock.
pub(crate) fn valid_patch(patch: &SettingPatch, general: bool) -> bool {
    !patch.expected_version.is_empty()
        && (general || patch.name == BRIGHTNESS_KEY)
        && catalog()
            .and_then(|c| c.params.iter().find(|def| def.name == patch.name))
            .is_some_and(|def| {
                allowed(&patch.name, &def.spec) && valid_setting(&def.spec, &patch.value)
            })
}

fn numeric_control(spec: &SettingSpec) -> bool {
    matches!(spec.default, SettingValue::Number(_))
        && spec.options.is_none()
        && !matches!(spec.control.as_deref(), Some("toggle" | "select"))
        && (spec.min, spec.max) != (Some(0), Some(1))
}

pub(crate) fn unit_enabled(data: &SettingsSnapshot, name: &str) -> bool {
    data.versions.contains_key(name)
        && data
            .items
            .get(name)
            .is_some_and(|item| numeric_control(&item.spec))
}

// Cycling the step size needs only a single setting, not a device-wide audit snapshot.
pub(crate) fn can_change_unit(params: &Params, name: &str) -> bool {
    let Some(def) = catalog().and_then(|c| c.params.iter().find(|def| def.name == name)) else {
        return false;
    };
    let car = params.vehicle_context();
    let spec = def.spec(car.max_gap_levels);
    def.visible(&car.brand, car.ray_pedal_control)
        && numeric_control(&spec)
        && supported(name, &spec, params.is_metric().ok())
        && observed_value(params, name, &spec, car.max_gap_levels).is_some()
}

// An unidentified car still has a unit mode and variable gap limits. Use those
// for concurrency, without inventing an identity for recording history.
pub(crate) fn context(data: &SettingsSnapshot, scope: Option<&str>) -> String {
    scope
        .map(str::to_owned)
        .unwrap_or_else(|| audit::scope(data, Default::default()))
}

pub(crate) fn versioned(
    params: &Params,
    name: &str,
    spec: &SettingSpec,
    levels: u8,
    context: &str,
) -> Option<(SettingValue, String)> {
    let (raw, tag) = params.setting_with_version(name).ok()?;
    let value = observed(name, spec, levels, raw)?;
    Some((value, audit::digest((name, tag, context))))
}
