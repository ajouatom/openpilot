use super::actions::Failure;
use crate::{
    param_changes::History, param_restore::Restore, params::Backend, settings::Catalog, Error,
    Value,
};

const EXCLUDED: &[&str] = &[
    "CarName",
    "CarParams",
    "CarParamsCache",
    "CarParamsPersistent",
    "CarParamsPrevRoute",
    "CarModel",
    "CarFingerprint",
    "SupportedCars",
    "CompletedTrainingVersion",
    "TrainingVersion",
    "TermsVersion",
    "HasAcceptedTerms",
    "CalibrationParams",
    "LiveParameters",
    "LiveTorqueParameters",
    "DongleId",
    "HardwareSerial",
    "DeviceSerial",
    "DeviceType",
    "LanguageSetting",
    "IsMetric",
    "OpenpilotEnabledToggle",
    "ExperimentalMode",
    "ExperimentalModeConfirmed",
    "SshEnabled",
    "AdbEnabled",
    "GithubUsername",
    "GithubSshKeys",
    "RecordFront",
    "RecordAudio",
    "GitBranch",
    "GitCommit",
    "GitCommitDate",
    "UpdaterState",
    "UpdaterTargetBranch",
    "UpdaterCurrentDescription",
    "UseWideCamera",
    // The harness and the car, not a taste: without them a camera SCC harness
    // loses openpilot longitudinal control at the next start.
    "HyundaiCameraSCC",
    "CanfdHDA2",
    "EnableRadarTracks",
    "SpeedFromPCM",
];
const PREFIXES: &[&str] = &[
    "CarParams",
    "Calibration",
    "CompletedTraining",
    "Git",
    "Github",
    "Updater",
    "Dongle",
    "Hardware",
    "DeviceSerial",
];

pub fn selected(name: &str, definition: &Value) -> bool {
    !name.is_empty()
        && matches!(definition, Value::Object(_))
        && definition.has("default")
        && !EXCLUDED.contains(&name)
        && !PREFIXES.iter().any(|prefix| name.starts_with(prefix))
}

/// Only with the car off: the defaults turn AlwaysLateral on and change the
/// longitudinal control, and one by one they reach a running control loop.
pub fn reset(params: &mut Backend, catalog: &Catalog, history: &History) -> Result<Value, Failure> {
    let Some(store) = params.native_params() else {
        return Err(Error::Source("params unavailable".into()).into());
    };
    super::fresh::reopen(Some(store))?;
    let is = |key, value: &[u8]| matches!(store.get(key), Ok(Some(raw)) if raw == value);
    if !is("IsOffroad", b"1") || !is("IsOnroad", b"0") {
        return Err(Failure::Onroad);
    }
    let mut values = Vec::new();
    for (name, definition) in crate::json_fields::fields(&catalog.by_name)? {
        let text = Value::Text(name.clone()).string().map_err(Error::from)?;
        if selected(&text, definition) {
            values.push((name.clone(), definition.get("default").clone()));
        }
    }
    let restored = Restore::new(params, catalog, history).apply(
        &Value::Object(values),
        &Value::Null,
        &Value::text("reset_defaults"),
    )?;
    let ok = !restored.get("result").get("fail_cnt").truth();
    let entries = crate::json_fields::array(restored.get("preview").get("entries"))?;
    let applied = entries
        .iter()
        .filter(|entry| entry.get("apply").truth())
        .map(|entry| {
            Ok((
                crate::json_fields::key(entry.get("key"))?,
                entry.get("value").clone(),
            ))
        })
        .collect::<Result<Vec<_>, Error>>()?;
    let message = if ok {
        "설정 초기화 성공"
    } else {
        "설정 초기화 실패"
    };
    let mut result = Value::object([
        ("ok", Value::Bool(ok)),
        ("message", Value::text(message)),
        (
            "error",
            if ok {
                Value::Null
            } else {
                Value::text(message)
            },
        ),
        ("values", Value::Object(applied)),
    ]);
    if let (Value::Object(result), Value::Object(restored)) = (&mut result, restored) {
        result.extend(restored);
    }
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_reset_runs_only_with_the_car_off() {
        let root = tempfile::tempdir().unwrap();
        let store = openpilot_params::Params::for_runtime_at(root.path()).unwrap();
        let mut params = Backend::native(store.clone(), root.path().into());
        let data = r#"{"params": [{"group": "g", "name": "AlwaysLateral", "default": 1,
            "min": 0, "max": 1, "unit": 1}, {"group": "g", "name": "HyundaiCameraSCC",
            "default": 0, "min": 0, "max": 3, "unit": 1}], "menu": []}"#;
        let catalog = Catalog::from_data(Value::parse(data).unwrap()).unwrap();
        let history = History::new(crate::param_changes::Paths {
            log: root.path().join("log"),
            baseline: root.path().join("baseline"),
        });
        store.put("AlwaysLateral", b"0").unwrap();
        store.put("HyundaiCameraSCC", b"1").unwrap();
        // Unknown, driving, and the moment between the manager's two writes.
        for known in [
            vec![],
            vec![("IsOffroad", "0"), ("IsOnroad", "1")],
            vec![("IsOffroad", "1")],
        ] {
            for (key, value) in known {
                store.put(key, value.as_bytes()).unwrap();
            }
            let result = reset(&mut params, &catalog, &history);
            assert!(matches!(result, Err(Failure::Onroad)));
            assert_eq!(store.get("AlwaysLateral").unwrap().unwrap(), b"0");
        }
        store.put("IsOnroad", b"0").unwrap();
        let result = reset(&mut params, &catalog, &history).unwrap();
        assert!(result.get("ok").truth());
        assert_eq!(store.get("AlwaysLateral").unwrap().unwrap(), b"1");

        // The wiring of the car stays.
        assert_eq!(store.get("HyundaiCameraSCC").unwrap().unwrap(), b"1");

        // A file that cannot be replaced is a failure, not a success.
        let path = store.directory().join("AlwaysLateral");
        std::fs::remove_file(&path).unwrap();
        std::fs::create_dir(&path).unwrap();
        // Params looks at a changed directory again after 10 ms.
        std::thread::sleep(std::time::Duration::from_millis(20));
        let result = reset(&mut params, &catalog, &history).unwrap();
        assert!(!result.get("ok").truth());
        assert!(params
            .put("AlwaysLateral", &Value::integer(1), None)
            .is_err());
    }
}
