//! CPV v1 uses the complete catalog for its digest, and the local vehicle
//! determines which settings can be observed and shown.
use super::super::{catalog, observed_value, valid_setting};
use carrot_platform::Params;
use carrot_protocol::settings::SettingSpec;
use serde_json::{Map, Value, json};
use sha2::{Digest, Sha256};
use std::{collections::BTreeMap, sync::LazyLock};

type Specs = BTreeMap<String, SettingSpec>;

pub(super) struct Context {
    pub car: String,
    pub hash: String,
    pub specs: Specs,
    pub upload: Option<Value>,
}

struct Metadata {
    version: i64,
    hash: String,
    catalog: Map<String, Value>,
}

// settings.py:get_settings_cached applies the gap limit before brand filtering.
// popular_values.py:_settings_hash sorts object keys, never the params array.
fn metadata(levels: u8) -> Option<Metadata> {
    let source = catalog()?;
    let mut rows = Vec::with_capacity(source.params.len());
    for def in &source.params {
        let spec = def.spec(levels);
        rows.push(json!({
            "default": spec.default, "max": spec.max, "min": spec.min,
            "name": def.name, "unit": spec.unit,
        }));
    }
    let bytes = serde_json::to_vec(&json!({"apilot": source.apilot, "params": rows})).ok()?;
    let mut catalog = Map::new();
    for mut row in rows {
        let name = row.as_object_mut()?.remove("name")?;
        catalog.insert(name.as_str()?.to_owned(), row);
    }
    Some(Metadata {
        version: source.apilot,
        hash: format!("{:x}", Sha256::digest(bytes)),
        catalog,
    })
}

fn upload(params: &Params, car: &str, meta: &Metadata, specs: &Specs, levels: u8) -> Option<Value> {
    let device = params.popular_device_id()?;
    let mut values = BTreeMap::new();
    for (name, spec) in specs {
        if let Some(value) = observed_value(params, name, spec, levels)
            && valid_setting(spec, &value)
        {
            values.insert(name, value);
        }
    }
    if values.is_empty() || values.len() > 500 || meta.catalog.len() > 500 {
        return None;
    }
    let (repo, remote) = params.popular_repo().unwrap_or_default();
    Some(json!({
        "schema_version": 1,
        "device_id": device,
        "repo_id": repo,
        "repo_remote": remote,
        "car_key_type": "CarSelected3",
        "car_key": car,
        "settings_version": meta.version,
        "settings_hash": meta.hash,
        "app_commit": params.popular_commit().unwrap_or_default(),
        "param_catalog": meta.catalog,
        "values": values,
    }))
}

pub(super) fn read(params: &Params, collect: bool) -> Option<Context> {
    static THREE: LazyLock<Option<Metadata>> = LazyLock::new(|| metadata(3));
    static FOUR: LazyLock<Option<Metadata>> = LazyLock::new(|| metadata(4));

    let car = params.popular_car()?;
    let vehicle = params.vehicle_context();
    let levels = vehicle.max_gap_levels;
    let meta = if levels == 4 { &FOUR } else { &THREE }.as_ref()?;
    let specs = catalog()?
        .params
        .iter()
        .filter(|def| def.visible(&vehicle.brand, vehicle.ray_pedal_control))
        .map(|def| (def.name.clone(), def.spec(levels)))
        .collect();
    let upload = if collect {
        upload(params, &car, meta, &specs, levels)
    } else {
        None
    };
    Some(Context {
        car,
        hash: meta.hash.clone(),
        specs,
        upload,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    #[test]
    fn python_digest_includes_hidden_definitions_and_adapts_only_gap_limits() {
        // Compare both implementations on this checkout, including newly added settings.
        const REFERENCE: &str = r#"
import json
from pathlib import Path
from openpilot.selfdrive.carrot.server.services.popular_values import _settings_hash
from openpilot.selfdrive.carrot.server.services.settings import group_index, with_vehicle_gap_limits

data = json.loads(Path("openpilot/selfdrive/carrot_settings.json").read_bytes())
for levels in (3, 4):
    adapted, _, by_name, _ = with_vehicle_gap_limits((data, *group_index(data)), levels)
    print(_settings_hash(adapted, list(by_name)))
"#;
        let output = std::process::Command::new("/usr/bin/python3")
            .current_dir("../../../../../..")
            .args(["-c", REFERENCE])
            .output()
            .unwrap();
        let stderr = String::from_utf8_lossy(&output.stderr);
        assert!(output.status.success(), "{stderr}");
        let hashes = String::from_utf8(output.stdout).unwrap();
        let mut digests = hashes.lines();
        for levels in [3, 4] {
            let data = metadata(levels).unwrap();
            assert_eq!(data.hash, digests.next().unwrap());
            assert!(data.catalog.contains_key("LongTuningKpV"));
            assert_eq!(
                data.catalog["CruiseGapLevels"],
                json!({"default": levels, "max": levels, "min": 2, "unit": 1})
            );
        }
    }

    #[test]
    fn upload_requires_device_and_observations_and_respects_collection_scope() {
        let root = std::env::temp_dir().join(format!("cw-cpv-{}", getrandom::u64().unwrap()));
        let dir = root.join("d");
        fs::create_dir(&root).unwrap();
        fs::create_dir(&dir).unwrap();
        let params = Params::open(&root, "d").unwrap();
        let put = |key: &str, value: &str| fs::write(dir.join(key), value).unwrap();
        assert!(read(&params, true).is_none());
        put("CarSelected3", " mock ");
        assert!(read(&params, true).is_none());
        put("CarSelected3", " MODEL ");
        put("CarName", "KIA MODEL");
        put("DongleId", "UnregisteredDevice");
        put("ShowCustomBrightness", "55");
        assert!(read(&params, true).unwrap().upload.is_none());
        put("HardwareSerial", "example");
        put("ShowCustomBrightness", "invalid");
        put("SoundLanguageSetting", "unrecognized");
        put("LongTuningKpV", "1");
        assert!(read(&params, true).unwrap().upload.is_none());
        put("SoundLanguageSetting", "ko");
        put("CruiseGapLevels", "4");
        put(
            "GitRemote",
            "https://user:example@github.com/demo/project.git",
        );
        let lookup = read(&params, false).unwrap();
        assert!(lookup.upload.is_none());
        assert!(!lookup.specs.contains_key("LongTuningKpV"));
        let snapshot = read(&params, true).unwrap().upload.unwrap();
        assert_eq!(snapshot["schema_version"], 1);
        assert_eq!(snapshot["device_id"], "example");
        assert_eq!(snapshot["repo_id"], "demo/project");
        assert_eq!(snapshot["repo_remote"], "https://github.com/demo/project");
        assert_eq!(snapshot["car_key"], "MODEL");
        assert_eq!(snapshot["car_key_type"], "CarSelected3");
        assert_eq!(snapshot["settings_hash"], lookup.hash);
        assert_eq!(
            snapshot["values"],
            json!({"CruiseGapLevels": 3, "SoundLanguageSetting": "ko"})
        );
        put("LongitudinalPersonalityMax", "4");
        let four = read(&params, false).unwrap();
        assert_ne!(four.hash, lookup.hash);
        assert_eq!(four.specs["CruiseGapLevels"].max, Some(4));
        fs::remove_dir_all(root).unwrap();
    }
}
