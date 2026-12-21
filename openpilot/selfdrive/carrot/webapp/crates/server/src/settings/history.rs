//! JSON Lines shared with server/services/param_changes.py.
use carrot_platform::{ReadError, StateFile, StateFiles};
use carrot_protocol::settings::{SettingChange, SettingValue};
use serde_json::{Value, json};
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, VecDeque};

const GENESIS: &str = "0000000000000000000000000000000000000000000000000000000000000000";
const CAPACITY: usize = 1000;
const RECENT: usize = 50;

fn record_hash(record: &Value) -> Result<String, ReadError> {
    // Match Python's compact UTF-8, sorted keys and null for missing fields.
    // The legacy digest excludes metadata, including our vehicle scope.
    let body = json!({
        "engaged": record["engaged"],
        "name": record["name"],
        "next": record["next"],
        "prev": record["prev"],
        "prev_hash": record["prev_hash"],
        "source": record["source"],
        "ts": record["ts"],
    });
    let bytes = serde_json::to_vec(&body).map_err(|_| ReadError::Malformed)?;
    Ok(format!("{:x}", Sha256::digest(bytes)))
}

fn verified(bytes: &[u8]) -> Result<VecDeque<Value>, ReadError> {
    let text = std::str::from_utf8(bytes).map_err(|_| ReadError::Malformed)?;
    let mut previous = GENESIS.to_owned();
    let mut records = VecDeque::new();
    // Verify even records hidden from this vehicle or due to roll off the end.
    for line in text.lines().filter(|line| !line.trim().is_empty()) {
        let record: Value = serde_json::from_str(line).map_err(|_| ReadError::Malformed)?;
        if record["prev_hash"] != previous {
            return Err(ReadError::Malformed);
        }
        previous = record_hash(&record)?;
        if record["hash"] != previous {
            return Err(ReadError::Malformed);
        }
        if records.len() == CAPACITY {
            records.pop_front();
        }
        records.push_back(record);
    }
    Ok(records)
}

pub(crate) fn recent(
    files: &StateFiles,
    scope: &str,
    values: &BTreeMap<String, SettingValue>,
) -> Result<Vec<SettingChange>, ReadError> {
    let bytes = files.read(StateFile::History)?.unwrap_or_default();
    Ok(verified(&bytes)?
        .into_iter()
        .rev()
        .filter(|record| !scope.trim().is_empty() && record["scope"] == scope)
        .filter_map(|record| serde_json::from_value::<SettingChange>(record).ok())
        .filter(|change| values.contains_key(&change.name))
        .take(RECENT)
        .collect())
}

fn source(value: &str) -> &str {
    match value.trim() {
        "voice_assistant" | "web_ui" | "profile" | "restore" | "reset_defaults" | "intro"
        | "undo" | "device" => value.trim(),
        _ => "unknown",
    }
}

pub(crate) fn append(
    files: &StateFiles,
    scope: &str,
    changes: &[SettingChange],
) -> Result<(), ReadError> {
    if changes.is_empty() {
        return Ok(());
    }
    if scope.trim().is_empty() || changes.iter().any(|change| change.name.trim().is_empty()) {
        return Err(ReadError::Malformed);
    }

    let mut bytes = files.read(StateFile::History)?.unwrap_or_default();
    let mut records = verified(&bytes)?;
    let keep = CAPACITY.saturating_sub(changes.len());
    let mut previous = GENESIS.to_owned();
    if records.len() > keep {
        // Re-anchor the surviving suffix only on rollover, keeping unknown fields.
        records.drain(..records.len() - keep);
        bytes.clear();
    } else {
        // Leave all previous bytes intact, even noncanonical whitespace.
        if let Some(last) = records.back() {
            previous = last["hash"].as_str().ok_or(ReadError::Malformed)?.into();
        }
        records.clear();
        if !bytes.is_empty() && !bytes.ends_with(b"\n") {
            bytes.push(b'\n');
        }
    }

    let new = changes[changes.len().saturating_sub(CAPACITY)..]
        .iter()
        .map(|change| {
            json!({
                "engaged": false,
                "name": change.name.trim(),
                "next": change.next,
                "prev": change.prev,
                "scope": scope,
                "source": source(&change.source),
                "ts": change.ts,
            })
        });
    for mut record in records.into_iter().chain(new) {
        record["prev_hash"] = Value::String(previous);
        previous = record_hash(&record)?;
        record["hash"] = Value::String(previous.clone());
        serde_json::to_writer(&mut bytes, &record).map_err(|_| ReadError::Malformed)?;
        bytes.push(b'\n');
    }
    files.write(StateFile::History, &bytes)
}

#[cfg(test)]
mod tests {
    use super::*;

    // hashlib.sha256(json.dumps(..., ensure_ascii=False, sort_keys=True,
    // separators=(",", ":")).encode()).hexdigest() from the Python writer.
    const FIRST: &str = "8f62a7d6af4fc03a49d7005168b3a115c55384af11aaebd95fc9dc9c14f0269d";
    const SECOND: &str = "b41e30a1b73fc203e03e7c6130f1f6c50b65d30b46fbb6675576943a2b56c5e2";

    fn legacy() -> String {
        let first = json!({
            "ts": 1700000000, "name": "Mode", "prev": "한글\n\t\"\\", "next": "中文 🥕",
            "source": "device", "engaged": false, "prev_hash": GENESIS, "hash": FIRST,
        });
        let second = json!({
            "ts": 1700000001, "name": "Mode", "prev": null, "next": -1,
            "source": "web_ui", "engaged": true, "prev_hash": FIRST, "hash": SECOND,
            "extra": {"format": 2},
        });
        format!(" {first}\r\n\n{second}")
    }

    fn change(ts: u64) -> SettingChange {
        SettingChange {
            ts,
            name: "Mode".into(),
            prev: SettingValue::Number(1),
            next: SettingValue::Number(2),
            source: "device".into(),
        }
    }

    fn with_files(test: impl FnOnce(&StateFiles)) {
        let root = std::env::temp_dir().join(format!("cw-history-{}", getrandom::u64().unwrap()));
        std::fs::create_dir(&root).unwrap();
        let files = StateFiles::open(&root).unwrap();
        test(&files);
        drop(files);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn scoped_write_keeps_the_python_digest() {
        with_files(|files| {
            let change = SettingChange {
                prev: SettingValue::Text("한글\n\t\"\\".into()),
                next: SettingValue::Text("中文 🥕".into()),
                ..change(1700000000)
            };
            append(files, "vehicle", &[change]).unwrap();
            let bytes = files.read(StateFile::History).unwrap().unwrap();
            let record: Value = serde_json::from_slice(&bytes).unwrap();
            assert_eq!(record["hash"], FIRST);
            assert_eq!(record["scope"], "vehicle");
        });
    }

    #[test]
    fn verifies_python_chain_and_preserves_legacy_bytes_without_exposing_them() {
        with_files(|files| {
            let values = BTreeMap::from([("Mode".into(), SettingValue::Number(2))]);
            let old = legacy();
            files.write(StateFile::History, old.as_bytes()).unwrap();
            assert!(recent(files, "a", &values).unwrap().is_empty());
            append(files, "a", &[change(1)]).unwrap();
            append(files, "b", &[change(2)]).unwrap();
            let mut hidden = change(3);
            hidden.name = "Hidden".into();
            append(files, "a", &[hidden]).unwrap();
            let bytes = files.read(StateFile::History).unwrap().unwrap();
            assert!(bytes.starts_with(old.as_bytes()));
            assert_eq!(recent(files, "a", &values).unwrap(), [change(1)]);
            assert_eq!(recent(files, "b", &values).unwrap(), [change(2)]);
            assert!(recent(files, "", &values).unwrap().is_empty());
        });
    }

    #[test]
    fn refuses_corrupt_history_even_when_the_bad_record_is_unscoped() {
        with_files(|files| {
            let old = legacy();
            for broken in [
                old.replace("한글", "changed"),
                format!("{old}\n{old}"),
                format!("{old}\n{{"),
            ] {
                files.write(StateFile::History, broken.as_bytes()).unwrap();
                assert_eq!(
                    recent(files, "a", &BTreeMap::new()),
                    Err(ReadError::Malformed)
                );
                assert_eq!(append(files, "a", &[change(1)]), Err(ReadError::Malformed));
                assert_eq!(
                    files.read(StateFile::History).unwrap().unwrap(),
                    broken.as_bytes()
                );
            }
        });
    }

    #[test]
    fn rollover_relinks_retained_records_and_limits_visible_results() {
        with_files(|files| {
            files
                .write(StateFile::History, legacy().as_bytes())
                .unwrap();
            let changes: Vec<_> = (1..1000).map(change).collect();
            append(files, "a", &changes).unwrap();
            let bytes = files.read(StateFile::History).unwrap().unwrap();
            let records = verified(&bytes).unwrap();
            assert_eq!(records.len(), CAPACITY);
            assert_eq!(records[0]["prev_hash"], GENESIS);
            assert_eq!(records[0]["extra"]["format"], 2);
            let values = BTreeMap::from([("Mode".into(), SettingValue::Number(2))]);
            let expected: Vec<_> = (950..1000).rev().map(change).collect();
            assert_eq!(recent(files, "a", &values).unwrap(), expected);
        });
    }
}
