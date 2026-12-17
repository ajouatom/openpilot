use crate::Error;
use openpilot_params::{KeyInfo, Params, KEYS};
use std::path::Path;

pub trait Parameters {
    fn get(&self, key: &str) -> Result<Option<Vec<u8>>, Error>;
    fn put(&self, key: &str, value: &[u8]) -> Result<(), Error>;
    fn put_if_absent(&self, key: &str, value: &[u8]) -> Result<(), Error> {
        if self.get(key)?.is_none() {
            self.put(key, value)?;
        }
        Ok(())
    }
    fn remove(&self, key: &str) -> Result<(), Error>;
    fn clear(&self, flags: u32) -> Result<(), Error>;
    fn cast_failed(&self, info: &KeyInfo, value: &[u8]) -> Result<(), Error> {
        crate::diagnostics::cast_failed(
            &mut openpilot_logging::producer::Factory::for_runtime()?.logger(),
            info,
            value,
        )
    }
    fn boolean(&self, key: &str) -> Result<bool, Error> {
        Ok(self.get(key)?.as_deref() == Some(b"1"))
    }
    fn put_bool(&self, key: &str, value: bool) -> Result<(), Error> {
        self.put(key, if value { b"1" } else { b"0" })
    }
}
impl Parameters for Params {
    fn get(&self, key: &str) -> Result<Option<Vec<u8>>, Error> {
        match Params::get(self, key) {
            Ok(value) => Ok(value.filter(|value| !value.is_empty())),
            Err(openpilot_params::Error::Io(_)) => Ok(None),
            Err(error) => Err(error.into()),
        }
    }
    fn put(&self, key: &str, value: &[u8]) -> Result<(), Error> {
        match Params::put(self, key, value) {
            Ok(()) | Err(openpilot_params::Error::Io(_)) => Ok(()),
            Err(error) => Err(error.into()),
        }
    }
    fn put_if_absent(&self, key: &str, value: &[u8]) -> Result<(), Error> {
        // Manager reads hide empty files. Check the raw key under the writer lock.
        match self.put_if_unchanged(key, None, value) {
            Ok(_) | Err(openpilot_params::Error::Io(_)) => Ok(()),
            Err(error) => Err(error.into()),
        }
    }
    fn remove(&self, key: &str) -> Result<(), Error> {
        match Params::remove(self, key) {
            Ok(()) | Err(openpilot_params::Error::Io(_)) => Ok(()),
            Err(error) => Err(error.into()),
        }
    }
    fn clear(&self, flags: u32) -> Result<(), Error> {
        match Params::clear(self, flags) {
            Ok(()) | Err(openpilot_params::Error::Io(_)) => Ok(()),
            Err(error) => Err(error.into()),
        }
    }
}

enum DefaultState<'a> {
    Missing,
    Invalid(&'a [u8]),
    Existing,
}

/// Keep failed conversions distinct from absent values so diagnostics precede the write.
fn default_state<'a>(value: Option<&'a [u8]>, info: &KeyInfo) -> DefaultState<'a> {
    let Some(value) = value.filter(|value| !value.is_empty()) else {
        return DefaultState::Missing;
    };
    let invalid = match info.kind {
        1 | 6 => false,
        0 => std::str::from_utf8(value).is_err(),
        2 => !integer_bytes(value),
        3 => !float_bytes(value),
        5 => match std::str::from_utf8(value)
            .ok()
            .and_then(|text| openpilot_logmessaged::JsonValue::parse(text).ok())
        {
            Some(value) => {
                if matches!(value.view(), openpilot_logmessaged::JsonView::Null) {
                    return DefaultState::Missing;
                }
                false
            }
            None => true,
        },
        _ => false,
    };
    if invalid {
        DefaultState::Invalid(value)
    } else {
        DefaultState::Existing
    }
}

pub fn set_defaults(params: &impl Parameters, overwrite: bool) -> Result<(), Error> {
    for info in KEYS {
        if let Some(value) = info.default {
            let raw = if overwrite {
                None
            } else {
                params.get(info.name)?
            };
            let replace = match default_state(raw.as_deref(), info) {
                DefaultState::Missing => true,
                DefaultState::Invalid(bytes) => {
                    params.cast_failed(info, bytes)?;
                    true
                }
                DefaultState::Existing => false,
            };
            if replace {
                params.put(info.name, value.as_bytes())?;
                if overwrite {
                    println!("SetToDefault[{}]={value}", info.name);
                }
            }
        }
    }
    Ok(())
}

/// One-time migration preserves legacy streaming, never legacy DM disablement.
/// Run before filling defaults so an absent migration marker remains observable.
pub fn configure_monitoring(params: &impl Parameters) -> Result<(), Error> {
    if params.get("DriverMonitoringMode")?.is_none() {
        if params.get("CarrotVisionEnabled")?.is_none() {
            let old = params.get("DisableDM")?.unwrap_or_default();
            let streaming = openpilot_manager_catalog::integer_value("DisableDM", &old)? == 2;
            params.put_bool("CarrotVisionEnabled", streaming)?;
        }
        params.put("DriverMonitoringMode", b"0")?;
    }
    Ok(())
}

/// Convert the retired ATC mode and the former add-on toggle before defaults.
pub fn migrate_atc(params: &impl Parameters) -> Result<(), Error> {
    const KEY: &str = "AutoTurnControlRightLaneChange";
    if params.get("AutoTurnControl")?.as_deref() == Some(b"4") {
        // Write the add-on first so interruption leaves the migration retryable.
        if params.get(KEY)?.is_none() {
            params.put(KEY, b"250")?;
        }
        params.put("AutoTurnControl", b"1")?;
    }
    if params.get(KEY)?.as_deref() == Some(b"1") {
        params.put(KEY, b"250")?;
    }
    Ok(())
}

/// carrot's `migrate_lateral_geometry_params`: retire the enable switch
/// without activating a value that was switched off. The ratio is written
/// before the switch is removed so an interruption leaves it retryable.
pub fn migrate_lateral_geometry(params: &impl Parameters) -> Result<(), Error> {
    const SWITCH: &str = "CenterToFrontRatioEnabled";
    if params.get(SWITCH)?.is_some() {
        if !params.boolean(SWITCH)? {
            params.put("CenterToFrontRatio", b"0")?;
        }
        params.remove(SWITCH)?;
    }
    Ok(())
}

/// JetlinkJoinDriving became 1 by default (2026-12-03): users wondered why the
/// internal model kept driving with the phone ready. A device that already
/// stored the old default 0 is switched to 1 once; a later choice of 0 stays.
pub fn migrate_jetlink_join(params: &impl Parameters) -> Result<(), Error> {
    const MARKER: &str = "JetlinkJoinDrivingDefaulted";
    if params.get(MARKER)?.is_none() {
        // The value first, so an interruption leaves the migration retryable.
        params.put("JetlinkJoinDriving", b"1")?;
        params.put_bool(MARKER, true)?;
    }
    Ok(())
}

/// NavModelCommand became 1 by default (2026-12-15): carrot always gives the
/// model the command input. A device that stored the old default 0 is switched
/// to 1 once; a later choice of 0, and the NOO input 2, stay.
pub fn migrate_nav_model_command(params: &impl Parameters) -> Result<(), Error> {
    const MARKER: &str = "NavModelCommandDefaulted";
    if params.get(MARKER)?.is_none() {
        // The value first, so an interruption leaves the migration retryable.
        if params.get("NavModelCommand")?.as_deref() == Some(b"0") {
            params.put("NavModelCommand", b"1")?;
        }
        params.put_bool(MARKER, true)?;
    }
    Ok(())
}

/// MapCarHeading is 0 by default (2026-12-15): carrot's mapsd draws the map
/// on the route pose with the whole route. A device that stored pin's
/// default 2 is switched to 0 once; a later choice of 1 or 2 stays.
pub fn migrate_map_car_heading(params: &impl Parameters) -> Result<(), Error> {
    const MARKER: &str = "MapCarHeadingDefaulted";
    if params.get(MARKER)?.is_none() {
        // The value first, so an interruption leaves the migration retryable.
        if params.get("MapCarHeading")?.as_deref() == Some(b"2") {
            params.put("MapCarHeading", b"0")?;
        }
        params.put_bool(MARKER, true)?;
    }
    Ok(())
}

/// AtcLaneCount and AtcTurnPointShift are 0 by default (2026-12-15), as carrot
/// behaves without either key. A device that stored pin's old default 1 is
/// switched to 0 once; a later choice of 1 stays.
pub fn migrate_atc_lane_defaults(params: &impl Parameters) -> Result<(), Error> {
    const MARKER: &str = "AtcLaneDefaultsMigrated";
    if params.get(MARKER)?.is_none() {
        // The values first, so an interruption leaves the migration retryable.
        for key in ["AtcLaneCount", "AtcTurnPointShift"] {
            if params.get(key)?.as_deref() == Some(b"1") {
                params.put(key, b"0")?;
            }
        }
        params.put_bool(MARKER, true)?;
    }
    Ok(())
}

/// Seed the stock camera time once, before defaults hide a missing key.
pub fn migrate_vehicle_navi_speed_ctrl_end(params: &impl Parameters) -> Result<(), Error> {
    const KEY: &str = "VehicleNaviSpeedCtrlEnd";
    if params.get(KEY)?.is_none() {
        let previous = params
            .get("AutoNaviSpeedCtrlEnd")?
            .and_then(|raw| std::str::from_utf8(&raw).ok()?.trim().parse::<u8>().ok());
        if let Some(seconds @ 3..=20) = previous {
            params.put_if_absent(KEY, seconds.to_string().as_bytes())?;
        }
    }
    Ok(())
}

pub fn write_onroad(params: &impl Parameters, started: bool) -> Result<(), Error> {
    params.put_bool("IsOnroad", started)?;
    params.put_bool("IsOffroad", !started)
}

/// RAM Params, where Carrot Web keeps a destination for one drive.
pub const MEMORY_PARAMS: &str = "/dev/shm/params";

/// carrot 8d6793589: manager start and the offroad transition remove Carrot
/// Web's `NavDestinationTemporary`. The CLEAR_ON_* flags only reach the
/// persistent store, and navd would route the next drive to the old target.
pub fn clear_session_destination(memory_root: impl AsRef<Path>) -> Result<(), Error> {
    match Params::for_runtime_at(memory_root.as_ref()) {
        Ok(memory) => Parameters::remove(&memory, "NavDestinationTemporary"),
        // As Parameters::remove: an unusable RAM store does not stop the manager.
        Err(openpilot_params::Error::Io(_)) => Ok(()),
        Err(error) => Err(error.into()),
    }
}

fn integer_bytes(bytes: &[u8]) -> bool {
    let value = bytes.trim_ascii();
    let value = match value.first() {
        Some(b'+' | b'-') => &value[1..],
        _ => value,
    };
    let mut previous_digit = false;
    let mut digits = 0_usize;
    for &byte in value {
        if byte.is_ascii_digit() {
            previous_digit = true;
            digits += 1;
        } else if byte == b'_' && previous_digit {
            previous_digit = false;
        } else {
            return false;
        }
    }
    // Python's default decimal conversion limit is 4300 digits.
    previous_digit && digits <= 4300
}
fn float_bytes(bytes: &[u8]) -> bool {
    let Ok(text) = std::str::from_utf8(bytes.trim_ascii()) else {
        return false;
    };
    let bytes = text.as_bytes();
    for (index, &byte) in bytes.iter().enumerate() {
        if byte == b'_'
            && !(index > 0
                && bytes[index - 1].is_ascii_digit()
                && bytes.get(index + 1).is_some_and(u8::is_ascii_digit))
        {
            return false;
        }
    }
    text.replace('_', "").parse::<f64>().is_ok()
}

/// Repair the stored stop threshold before any runtime or settings consumer starts.
pub fn configure_stopping_speed(params: &impl Parameters) -> Result<(), Error> {
    let raw = params.get("VEgoStopping")?.unwrap_or_default();
    let stored = openpilot_calibrationd::parameters::parse_float(&raw).unwrap_or(f64::NAN);
    if let Some(value) = openpilot_control_policy::stopping::speed(stored).repair {
        params.put("VEgoStopping", value.to_string().as_bytes())?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{cell::RefCell, collections::BTreeMap};

    #[derive(Default)]
    struct Store(RefCell<BTreeMap<String, Vec<u8>>>);
    impl Store {
        fn with(entries: &[(&str, &[u8])]) -> Self {
            Self(RefCell::new(
                entries
                    .iter()
                    .map(|(key, value)| ((*key).to_owned(), value.to_vec()))
                    .collect(),
            ))
        }
        fn value(&self, key: &str) -> Option<Vec<u8>> {
            self.0.borrow().get(key).cloned()
        }
    }
    impl Parameters for Store {
        fn get(&self, key: &str) -> Result<Option<Vec<u8>>, Error> {
            Ok(self.value(key).filter(|value| !value.is_empty()))
        }
        fn put(&self, key: &str, value: &[u8]) -> Result<(), Error> {
            self.0.borrow_mut().insert(key.to_owned(), value.to_vec());
            Ok(())
        }
        fn remove(&self, key: &str) -> Result<(), Error> {
            self.0.borrow_mut().remove(key);
            Ok(())
        }
        fn clear(&self, _flags: u32) -> Result<(), Error> {
            Ok(())
        }
    }

    #[test]
    fn retired_geometry_switch_is_removed_and_a_disabled_ratio_becomes_zero() {
        // Switched off: the stored ratio must not start applying.
        let off = Store::with(&[
            ("CenterToFrontRatioEnabled", b"0"),
            ("CenterToFrontRatio", b"44"),
        ]);
        migrate_lateral_geometry(&off).unwrap();
        assert_eq!(off.value("CenterToFrontRatio").as_deref(), Some(&b"0"[..]));
        assert_eq!(off.value("CenterToFrontRatioEnabled"), None);

        // Switched on: the ratio is kept.
        let on = Store::with(&[
            ("CenterToFrontRatioEnabled", b"1"),
            ("CenterToFrontRatio", b"44"),
        ]);
        migrate_lateral_geometry(&on).unwrap();
        assert_eq!(on.value("CenterToFrontRatio").as_deref(), Some(&b"44"[..]));
        assert_eq!(on.value("CenterToFrontRatioEnabled"), None);

        // No switch: nothing is touched, and a second run changes nothing.
        let none = Store::with(&[("CenterToFrontRatio", b"44")]);
        migrate_lateral_geometry(&none).unwrap();
        migrate_lateral_geometry(&on).unwrap();
        assert_eq!(
            none.value("CenterToFrontRatio").as_deref(),
            Some(&b"44"[..])
        );
        assert_eq!(on.value("CenterToFrontRatio").as_deref(), Some(&b"44"[..]));
    }

    #[test]
    fn stock_camera_time_inherits_only_a_valid_legacy_value_once() {
        const EXTERNAL: &str = "AutoNaviSpeedCtrlEnd";
        const STOCK: &str = "VehicleNaviSpeedCtrlEnd";
        for seconds in ["3", "11", "20"] {
            let params = Store::with(&[(EXTERNAL, seconds.as_bytes())]);
            migrate_vehicle_navi_speed_ctrl_end(&params).unwrap();
            set_defaults(&params, false).unwrap();
            assert_eq!(params.value(STOCK).as_deref(), Some(seconds.as_bytes()));
            params.put(EXTERNAL, b"9").unwrap();
            migrate_vehicle_navi_speed_ctrl_end(&params).unwrap();
            assert_eq!(params.value(STOCK).as_deref(), Some(seconds.as_bytes()));
        }
        let existing = Store::with(&[(EXTERNAL, b"10"), (STOCK, b"5")]);
        migrate_vehicle_navi_speed_ctrl_end(&existing).unwrap();
        assert_eq!(existing.value(STOCK).as_deref(), Some(&b"5"[..]));

        for raw in ["", "2", "21", "9x", "3.5", "-1", "999999999999"] {
            let params = Store::with(&[(EXTERNAL, raw.as_bytes())]);
            migrate_vehicle_navi_speed_ctrl_end(&params).unwrap();
            assert_eq!(params.value(STOCK), None);
            assert_eq!(params.value(EXTERNAL).as_deref(), Some(raw.as_bytes()));
        }
        let fresh = Store::default();
        migrate_vehicle_navi_speed_ctrl_end(&fresh).unwrap();
        set_defaults(&fresh, false).unwrap();
        assert_eq!(fresh.value(STOCK).as_deref(), Some(&b"7"[..]));
    }

    #[test]
    fn an_empty_stock_camera_file_does_not_restart_migration() {
        let root = tempfile::tempdir().unwrap();
        let params = Params::open(root.path(), "d").unwrap();
        params.put("AutoNaviSpeedCtrlEnd", b"15").unwrap();
        params.put("VehicleNaviSpeedCtrlEnd", b"").unwrap();
        migrate_vehicle_navi_speed_ctrl_end(&params).unwrap();
        assert_eq!(params.get("VehicleNaviSpeedCtrlEnd").unwrap(), Some(vec![]));
    }

    #[test]
    fn jetlink_join_turns_on_once_and_a_later_zero_stays() {
        let old = Store::with(&[("JetlinkJoinDriving", b"0")]);
        migrate_jetlink_join(&old).unwrap();
        assert_eq!(old.value("JetlinkJoinDriving").as_deref(), Some(&b"1"[..]));
        assert_eq!(
            old.value("JetlinkJoinDrivingDefaulted").as_deref(),
            Some(&b"1"[..])
        );
        // the driver switches it off again: the next start keeps that
        old.put("JetlinkJoinDriving", b"0").unwrap();
        migrate_jetlink_join(&old).unwrap();
        assert_eq!(old.value("JetlinkJoinDriving").as_deref(), Some(&b"0"[..]));
        // a new device
        let new = Store::with(&[]);
        migrate_jetlink_join(&new).unwrap();
        assert_eq!(new.value("JetlinkJoinDriving").as_deref(), Some(&b"1"[..]));
    }

    #[test]
    fn nav_model_command_turns_on_once_and_a_later_zero_stays() {
        let old = Store::with(&[("NavModelCommand", b"0")]);
        migrate_nav_model_command(&old).unwrap();
        assert_eq!(old.value("NavModelCommand").as_deref(), Some(&b"1"[..]));
        // the driver switches it off again: the next start keeps that
        old.put("NavModelCommand", b"0").unwrap();
        migrate_nav_model_command(&old).unwrap();
        assert_eq!(old.value("NavModelCommand").as_deref(), Some(&b"0"[..]));
        // the NOO input stays; a new device takes the default from set_defaults
        let noo = Store::with(&[("NavModelCommand", b"2")]);
        migrate_nav_model_command(&noo).unwrap();
        assert_eq!(noo.value("NavModelCommand").as_deref(), Some(&b"2"[..]));
        let new = Store::with(&[]);
        migrate_nav_model_command(&new).unwrap();
        assert_eq!(new.value("NavModelCommand"), None);
    }

    #[test]
    fn session_destination_leaves_ram_params_and_a_missing_one_is_fine() {
        let root = tempfile::tempdir().unwrap();
        let memory = Params::for_runtime_at(root.path()).unwrap();
        memory
            .put("NavDestinationTemporary", br#"{"latitude":37.5}"#)
            .unwrap();
        memory.put("LastGPSPosition", b"{}").unwrap();
        clear_session_destination(root.path()).unwrap();
        assert_eq!(memory.get("NavDestinationTemporary").unwrap(), None);
        assert!(memory.get("LastGPSPosition").unwrap().is_some());
        // nothing left to remove at the next transition
        clear_session_destination(root.path()).unwrap();
    }

    #[test]
    fn c3x_lite_leaves_out_micd_soundd_and_loggerd_and_records_no_audio() {
        let lite = Store::with(&[
            ("HardwareC3xLite", b"1"),
            ("DongleId", b"0123456789abcdef"),
            ("RecordAudio", b"1"),
        ]);
        let ignore = crate::lifecycle::ignore_list(&lite, &Default::default()).unwrap();
        assert_eq!(ignore, ["micd", "soundd", "loggerd"]);
        assert_eq!(lite.value("RecordAudio").as_deref(), Some(&b"0"[..]));
    }

    #[test]
    fn map_car_heading_returns_to_the_original_once_and_a_later_choice_stays() {
        let old = Store::with(&[("MapCarHeading", b"2")]);
        migrate_map_car_heading(&old).unwrap();
        assert_eq!(old.value("MapCarHeading").as_deref(), Some(&b"0"[..]));
        // the driver picks 2 again: the next start keeps that
        old.put("MapCarHeading", b"2").unwrap();
        migrate_map_car_heading(&old).unwrap();
        assert_eq!(old.value("MapCarHeading").as_deref(), Some(&b"2"[..]));
        let heading = Store::with(&[("MapCarHeading", b"1")]);
        migrate_map_car_heading(&heading).unwrap();
        assert_eq!(heading.value("MapCarHeading").as_deref(), Some(&b"1"[..]));
        // a new device takes the default from set_defaults
        let new = Store::with(&[]);
        migrate_map_car_heading(&new).unwrap();
        assert_eq!(new.value("MapCarHeading"), None);
    }

    #[test]
    fn atc_lane_defaults_return_to_zero_once_and_a_later_one_stays() {
        let old = Store::with(&[("AtcLaneCount", b"1"), ("AtcTurnPointShift", b"1")]);
        migrate_atc_lane_defaults(&old).unwrap();
        assert_eq!(old.value("AtcLaneCount").as_deref(), Some(&b"0"[..]));
        assert_eq!(old.value("AtcTurnPointShift").as_deref(), Some(&b"0"[..]));
        // the driver picks 1 again: the next start keeps that
        old.put("AtcLaneCount", b"1").unwrap();
        migrate_atc_lane_defaults(&old).unwrap();
        assert_eq!(old.value("AtcLaneCount").as_deref(), Some(&b"1"[..]));
        // a new device takes the defaults from set_defaults
        let new = Store::with(&[]);
        migrate_atc_lane_defaults(&new).unwrap();
        assert_eq!(new.value("AtcLaneCount"), None);
        assert_eq!(new.value("AtcTurnPointShift"), None);
    }
}
