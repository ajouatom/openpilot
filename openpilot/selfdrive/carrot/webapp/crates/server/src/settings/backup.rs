//! A backup is a read of the supplied Params namespace. Preview never applies a setting.
mod codec;
pub(crate) mod restore;

use super::{catalog, valid_setting};
use carrot_platform::{BACKUP_FIELDS, BackupField, BackupKind, Params};
use carrot_protocol::{
    ErrorCode::{self, InvalidRequest, Unavailable},
    backup::{BackupChange, BackupLabel, BackupPreview, BackupQr},
    settings::{SettingSpec, SettingValue},
};
use serde_json::Value;
use std::{collections::BTreeMap, sync::LazyLock};

// The old QR reader uses every typed default to resolve codes, including excluded keys.
static NAMES: LazyLock<Vec<&str>> =
    LazyLock::new(|| BACKUP_FIELDS.iter().map(|f| f.name).collect());

pub(crate) fn export(params: &Params) -> Result<BTreeMap<String, String>, ErrorCode> {
    BACKUP_FIELDS
        .iter()
        .filter(|field| !field.excluded())
        .map(|field| {
            let value = params.backup_value(field).map_err(|_| Unavailable)?;
            Ok((field.name.to_owned(), value))
        })
        .collect()
}

#[cfg(target_os = "linux")]
pub(crate) fn save_device(params: &Params, media: &std::path::Path) -> Result<(), ErrorCode> {
    let content = serde_json::to_vec(&export(params)?).map_err(|_| Unavailable)?;
    carrot_platform::transfer::save_backup(media, &content, codec::MAX_BYTES as u64)
        .map_err(|_| Unavailable)
}

pub(crate) fn qr(params: &Params) -> Result<BackupQr, ErrorCode> {
    let values = export(params)?;
    Ok(BackupQr {
        payload: codec::encode(&values, &NAMES).map_err(|_| Unavailable)?,
        count: values.len(),
    })
}

fn normalize(field: &BackupField, input: &Value) -> Option<String> {
    let text = match input {
        Value::String(text) => text.as_str(),
        Value::Number(n) => &n.to_string(),
        Value::Bool(b) if field.kind == BackupKind::Bool => return Some(u8::from(*b).to_string()),
        _ => return None,
    };
    match field.kind {
        BackupKind::Bool => match text.trim().to_ascii_lowercase().as_str() {
            "1" | "true" | "on" | "yes" => Some("1".into()),
            "0" | "false" | "off" | "no" | "" => Some("0".into()),
            _ => None,
        },
        BackupKind::Int => Some(text.trim().parse::<i64>().ok()?.to_string()),
        BackupKind::Float => {
            let number = text.trim().parse::<f64>().ok()?;
            number.is_finite().then(|| format!("{number:?}"))
        }
        BackupKind::Text => {
            (input.is_string() && !text.contains(char::is_control)).then(|| text.to_owned())
        }
    }
}

fn valid_value(spec: &SettingSpec, value: &str) -> bool {
    match spec.default {
        SettingValue::Number(_) => value
            .parse()
            .is_ok_and(|n| valid_setting(spec, &SettingValue::Number(n))),
        SettingValue::Text(_) => valid_setting(spec, &SettingValue::Text(value.to_owned())),
    }
}

pub(crate) fn preview(params: &Params, payload: &str) -> Result<BackupPreview, ErrorCode> {
    let values = codec::decode(payload, &NAMES).map_err(|_| InvalidRequest)?;
    if values.is_empty()
        || values
            .keys()
            .any(|k| k.is_empty() || k.len() > 255 || k.contains(char::is_control))
    {
        return Err(InvalidRequest);
    }
    let catalog = catalog().ok_or(Unavailable)?;
    let vehicle = params.vehicle_context();
    let mut result = BackupPreview {
        revision: None,
        changes: vec![],
        same: 0,
        skipped: vec![],
    };
    for (key, raw) in values {
        let field = NAMES
            .binary_search(&key.as_str())
            .ok()
            .map(|i| &BACKUP_FIELDS[i]);
        let Some(field) = field.filter(|f| !f.excluded()) else {
            result.skipped.push(key);
            continue;
        };
        let Some(value) = normalize(field, &raw) else {
            result.skipped.push(key);
            continue;
        };
        let current = params.backup_value(field).map_err(|_| Unavailable)?;
        if current == value {
            result.same += 1;
            continue;
        }
        // Native-only keys have a Params type but no Carrot UI range or vehicle filter.
        let label = if let Some(def) = catalog.params.iter().find(|def| def.name == key) {
            let spec = def.spec(vehicle.max_gap_levels);
            if !valid_value(&spec, &value)
                || !def.visible(&vehicle.brand, vehicle.ray_pedal_control)
            {
                result.skipped.push(key);
                continue;
            }
            Some(BackupLabel {
                title: def.title(),
                default: spec.default,
                display_unit: spec.display_unit,
            })
        } else {
            None
        };
        result.changes.push(BackupChange {
            key,
            label,
            current,
            value,
        });
    }
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every setting changed at once, with long random values, still fits in one QR code.
    #[test]
    fn a_fully_customized_catalog_fits_one_code() {
        let mut seed = 0x2545_f491_u32;
        let mut next = |limit: u32| {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            seed % limit
        };
        let values: BTreeMap<_, _> = BACKUP_FIELDS
            .iter()
            .filter(|field| !field.excluded())
            .map(|field| {
                let value = match field.kind {
                    BackupKind::Bool => next(2).to_string(),
                    BackupKind::Int => (i64::from(next(2000)) - 1000).to_string(),
                    BackupKind::Float => format!("{}.{:04}", next(100), next(10_000)),
                    BackupKind::Text => {
                        (0..24).map(|_| char::from(b'A' + next(26) as u8)).collect()
                    }
                };
                (field.name.to_owned(), value)
            })
            .collect();
        assert!(values.len() > 200);
        let payload = codec::encode(&values, &NAMES).unwrap();
        println!("{} settings, {} characters", values.len(), payload.len());
        let restored = codec::decode(&payload, &NAMES).unwrap();
        assert_eq!(restored.len(), values.len());
        assert!(values.iter().all(|(key, value)| restored[key] == *value));
    }
}
