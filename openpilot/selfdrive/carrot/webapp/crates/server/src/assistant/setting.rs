//! A proposal uses the raw Params value and the web editor's conditional write version.
use crate::settings::{edit::current_numeric, valid_setting};
use carrot_platform::Params;
use carrot_protocol::{
    assistant::permission::{AssistantBlock, AssistantMode},
    settings::SettingValue::Number,
};

#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Reading {
    pub(crate) name: String,
    pub(crate) current: i64,
    pub(crate) min: i64,
    pub(crate) max: i64,
    pub(crate) step: i64,
    pub(crate) proposed: Option<i64>,
    pub(crate) version: String,
}

pub(crate) fn inspect(
    params: &Params,
    name: &str,
    change: Option<(AssistantMode, f64)>,
) -> Result<Reading, AssistantBlock> {
    use AssistantBlock::SettingUnavailable;
    if matches!(
        name,
        "DriverMonitoringEnabled"
            | "DriverMonitoringSessionDisabled"
            | "JetsonLegacyUpdatePending"
            | carrot_platform::RESEARCH_MODE
    ) {
        return Err(SettingUnavailable);
    }
    let (spec, current, version) = current_numeric(params, name).ok_or(SettingUnavailable)?;
    let (Some(min), Some(max), Some(step)) = (spec.min, spec.max, spec.unit) else {
        return Err(SettingUnavailable);
    };
    let proposed = if let Some((mode, amount)) = change {
        // Step is the web button increment, not a constraint on explicit integers.
        let value = target(current, min, max, mode, amount)
            .filter(|&value| value != current && valid_setting(&spec, &Number(value)))
            .ok_or(SettingUnavailable)?;
        Some(value)
    } else {
        None
    };
    Ok(Reading {
        name: name.to_owned(),
        current,
        min,
        max,
        step,
        proposed,
        version: version(),
    })
}

fn target(current: i64, min: i64, max: i64, mode: AssistantMode, amount: f64) -> Option<i64> {
    if !amount.is_finite() || amount.abs() > 1_000_000.0 {
        return None;
    }
    if matches!(mode, AssistantMode::Absolute) {
        let value = amount as i64;
        return (amount.fract() == 0.0 && (min..=max).contains(&value)).then_some(value);
    }
    if !(min..=max).contains(&current) {
        return None;
    }

    // Match Decimal(str(amount)) and ROUND_HALF_UP, including ties on negative
    // results. Check the unrounded target before accepting an integer change.
    let text = amount.to_string();
    let digits = text.split_once('.').map_or(0, |(_, tail)| tail.len());
    let mut scale = 10_i128.checked_pow(digits as u32)?;
    let mut delta: i128 = text.replace('.', "").parse().ok()?;
    let base = i128::from(current);
    if matches!(mode, AssistantMode::Percent) {
        scale = scale.checked_mul(100)?;
        delta = base.abs().checked_mul(delta)?;
    }
    let value = base.checked_mul(scale)?.checked_add(delta)?;
    let low = i128::from(min).saturating_mul(scale);
    let high = i128::from(max).saturating_mul(scale);
    if !(low..=high).contains(&value) {
        return None;
    }
    let remainder = (value % scale).abs();
    let round = if remainder >= scale - remainder {
        value.signum()
    } else {
        0
    };
    i64::try_from(value / scale + round).ok()
}

#[cfg(test)]
mod tests {
    use super::*;
    use AssistantMode::*;
    use std::fs;

    #[test]
    fn decimal_targets_check_bounds_before_rounding() {
        let change = |base, mode, amount| target(base, -250, 250, mode, amount);
        assert_eq!(change(125, Percent, -64.4), Some(45));
        assert_eq!(change(-125, Percent, 64.4), Some(-45));
        assert_eq!(change(-50, Percent, 10.0), Some(-45));
        assert_eq!(change(250, Delta, -10.5), Some(240));
        assert_eq!(change(249, Delta, 1.01), None);
        assert_eq!(change(250, Absolute, 239.0), Some(239));
        assert_eq!(change(250, Absolute, 239.5), None);
    }

    #[test]
    fn raw_gap_and_vehicle_changes_use_the_web_version() {
        let root = std::env::temp_dir().join(format!("cw-voice-{}", getrandom::u64().unwrap()));
        let dir = root.join("d");
        fs::create_dir_all(&dir).unwrap();
        let params = Params::open(&root, "d").unwrap();
        let name = "CruiseGapLevels";
        let read = |change| inspect(&params, name, change);
        let blocked = Err(AssistantBlock::SettingUnavailable);
        assert_eq!(read(None), blocked);
        fs::write(dir.join(name), "0").unwrap();
        assert_eq!(read(Some((Delta, -1.0))), blocked);
        let initial = read(Some((Absolute, 2.0))).unwrap();
        assert_eq!((initial.current, initial.proposed), (0, Some(2)));
        let mut previous = initial.version;
        for (key, value) in [
            ("CarName", "KIA A"),
            ("CarName", "KIA B"),
            ("IsMetric", "1"),
            ("LongitudinalPersonalityMax", "4"),
            (name, "4"),
        ] {
            fs::write(dir.join(key), value).unwrap();
            let reading = read(None).unwrap();
            let (data, _) = crate::settings::read(&params, true).unwrap();
            assert_eq!(reading.version, data.versions[name]);
            assert_ne!(reading.version, previous);
            previous = reading.version;
        }
        assert_eq!(read(Some((Absolute, 4.0))), blocked);
        fs::remove_dir_all(root).unwrap();
    }
}
