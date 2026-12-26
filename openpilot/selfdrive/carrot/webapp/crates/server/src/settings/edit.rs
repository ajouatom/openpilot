//! Rules shared by snapshot visibility, conditional saves and step preferences.
use super::{audit, catalog, observed, valid_setting};
use carrot_platform::{BRIGHTNESS_KEY, Params, RESEARCH_MODE};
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

/// Turning driving research on takes a person changing that one setting here.
/// Undo, defaults and shared values may only turn it off.
fn deliberate(patch: &SettingPatch) -> bool {
    !enables_research(patch) || patch.source.is_none()
}

pub(crate) fn enables_research(patch: &SettingPatch) -> bool {
    patch.name == RESEARCH_MODE && patch.value != SettingValue::Number(0)
}

// Reject invalid requests before opening a writable directory. Vehicle-specific
// visibility, limits and the exact version are checked again inside the lock.
pub(crate) fn valid_patch(patch: &SettingPatch, general: bool) -> bool {
    !patch.expected_version.is_empty()
        && (general || patch.name == BRIGHTNESS_KEY)
        && deliberate(patch)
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

// Read one key. A step preference needs no version, so defer the scope digest.
pub(crate) fn current_numeric(
    params: &Params,
    name: &str,
) -> Option<(SettingSpec, i64, impl FnOnce() -> String)> {
    let definitions = &catalog()?.params;
    let def = definitions.iter().find(|def| def.name == name)?;
    let (car, identity) = params.vehicle_profile();
    let metric = params.is_metric().ok();
    let spec = def.spec(car.max_gap_levels);
    if !def.visible(&car.brand, car.ray_pedal_control) || !supported(name, &spec, metric) {
        return None;
    }
    // Preserve raw sentinel values for relative changes (e.g. automatic gap levels).
    let (raw, tag) = params.setting_with_version(name).ok()?;
    let current = raw.trim().parse().ok()?;
    let SettingValue::Number(_) = observed(name, &spec, car.max_gap_levels, raw)? else {
        return None;
    };
    let version = move || {
        // Match the snapshot's BTreeMap without cloning all localized items and menus.
        let mut keys: Vec<_> = definitions
            .iter()
            .filter(|item| item.visible(&car.brand, car.ray_pedal_control))
            .map(|item| item.name.as_str())
            .collect();
        keys.sort_unstable();
        keys.dedup();
        let context = audit::scope_for(
            identity.unwrap_or_default(),
            (!car.brand.is_empty()).then_some(car.brand.as_str()),
            car.ray_pedal_control,
            car.max_gap_levels,
            metric,
            keys,
        );
        setting_version(name, tag, &context)
    };
    Some((spec, current, version))
}

pub(crate) fn can_change_unit(params: &Params, name: &str) -> bool {
    current_numeric(params, name).is_some_and(|(spec, ..)| numeric_control(&spec))
}

// An unidentified car still has a unit mode and variable gap limits. Use those
// for concurrency, without inventing an identity for recording history.
pub(crate) fn context(data: &SettingsSnapshot, scope: Option<&str>) -> String {
    scope
        .map(str::to_owned)
        .unwrap_or_else(|| audit::scope(data, Default::default()))
}

fn setting_version(name: &str, tag: String, context: &str) -> String {
    audit::digest((name, tag, context))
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
    Some((value, setting_version(name, tag, context)))
}

#[test]
fn research_can_only_be_turned_on_directly() {
    use carrot_protocol::settings::EditSource;
    let patch = |name: &str, value, source| SettingPatch {
        name: name.into(),
        expected_version: "v".into(),
        value: SettingValue::Number(value),
        source,
    };
    assert!(deliberate(&patch(RESEARCH_MODE, 1, None)));
    for source in [
        EditSource::Undo,
        EditSource::ResetDefaults,
        EditSource::Popular,
    ] {
        assert!(!deliberate(&patch(RESEARCH_MODE, 1, Some(source))));
        assert!(deliberate(&patch(RESEARCH_MODE, 0, Some(source))));
        assert!(deliberate(&patch(BRIGHTNESS_KEY, 1, Some(source))));
    }
}
