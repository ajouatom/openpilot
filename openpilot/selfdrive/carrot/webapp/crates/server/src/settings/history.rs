//! JSON Lines shared with server/services/param_changes.py.
//!
//! A log that fails its check is never edited. The next append gives that file
//! its own name and starts a new chain whose first record names it, so changes
//! keep being recorded and the older entries stay readable.
use carrot_platform::{ReadError, StateFile, StateFiles};
use carrot_protocol::settings::{
    HistoryCheck, HistoryFault, HistoryRestart, SettingChange, SettingValue, SettingsHistory,
};
use serde_json::{Value, json};
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, BTreeSet, HashSet, VecDeque};

const GENESIS: &str = "0000000000000000000000000000000000000000000000000000000000000000";
const CAPACITY: usize = 1000;
pub(crate) const MAX_CHANGES: usize = 500;
/// Not a catalog name or an accepted source, so no setting can produce this record.
const LOG: &str = "param_changes";
const RESTARTED: &str = "history_restarted";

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

/// Parse one line on its own. A break elsewhere does not make it unreadable.
fn readable(line: &[u8]) -> Option<Value> {
    let record: Value = serde_json::from_slice(line).ok()?;
    (record["hash"] == record_hash(&record).ok()?).then_some(record)
}

fn lines(bytes: &[u8]) -> impl DoubleEndedIterator<Item = &[u8]> {
    bytes
        .split(|&byte| byte == b'\n')
        .filter(|line| !line.trim_ascii().is_empty())
}

struct Log {
    bytes: Vec<u8>,
    records: VecDeque<Value>,
    check: HistoryCheck,
}

impl Log {
    fn read(files: &StateFiles) -> Result<Self, ReadError> {
        match files.read(StateFile::History) {
            Ok(bytes) => Ok(Self::verify(bytes.unwrap_or_default())),
            Err(ReadError::TooLarge) => {
                // Beyond the larger limit only the file itself can be kept.
                let bytes = files.read_damaged_history(None).ok().flatten();
                let mut log = Self::verify(bytes.unwrap_or_default());
                if log.check.reason.is_none() {
                    log.check.broken_at = Some(log.check.checked + 1);
                    log.check.reason = Some(HistoryFault::Unreadable);
                }
                Ok(log)
            }
            Err(error) => Err(error),
        }
    }

    fn verify(bytes: Vec<u8>) -> Self {
        let mut previous = GENESIS.to_owned();
        let mut records = VecDeque::new();
        let mut check = HistoryCheck {
            checked: 0,
            broken_at: None,
            reason: None,
        };
        // Verify even records hidden from this vehicle or due to roll off the end.
        for line in lines(&bytes) {
            let fault = match serde_json::from_slice::<Value>(line) {
                Ok(record) if record.is_object() => {
                    if record["prev_hash"] != previous {
                        Some(HistoryFault::Unlinked)
                    } else if let Ok(hash) = record_hash(&record)
                        && record["hash"] == hash
                    {
                        previous = hash;
                        if records.len() == CAPACITY {
                            records.pop_front();
                        }
                        records.push_back(record);
                        None
                    } else {
                        Some(HistoryFault::Altered)
                    }
                }
                _ => Some(HistoryFault::Unreadable),
            };
            if fault.is_some() {
                check.broken_at = Some(check.checked + 1);
                check.reason = fault;
                break;
            }
            check.checked += 1;
        }
        Self {
            bytes,
            records,
            check,
        }
    }
}

/// Newest first, continuing into the logs that were set aside.
fn collect(
    files: &StateFiles,
    bytes: &[u8],
    seen: &mut HashSet<String>,
    records: &mut Vec<Value>,
    restarts: &mut Vec<HistoryRestart>,
) {
    for record in lines(bytes).rev().filter_map(readable) {
        if records.len() == CAPACITY {
            return;
        }
        if record["source"] != RESTARTED {
            records.push(record);
            continue;
        }
        if let (Some(ts), Ok(check)) = (
            record["ts"].as_u64(),
            serde_json::from_value(record["damaged"].clone()),
        ) {
            restarts.push(HistoryRestart { ts, check });
        }
        if let Some(name) = record["prev"].as_str()
            && seen.insert(name.to_owned())
            && let Ok(Some(older)) = files.read_damaged_history(Some(name))
        {
            collect(files, &older, seen, records, restarts);
        }
    }
}

pub(crate) struct Filter {
    pub name: Option<String>,
    pub source: Option<String>,
    pub limit: usize,
}

pub(crate) fn query(
    files: &StateFiles,
    scope: Option<&str>,
    values: &BTreeMap<String, SettingValue>,
    filter: &Filter,
) -> Result<SettingsHistory, ReadError> {
    let log = Log::read(files)?;
    let mut records = Vec::new();
    let mut restarts = Vec::new();
    collect(
        files,
        &log.bytes,
        &mut HashSet::new(),
        &mut records,
        &mut restarts,
    );
    let mut sources = BTreeSet::new();
    let mut changes: Vec<_> = records
        .into_iter()
        .filter(|record| scope.is_some_and(|id| !id.trim().is_empty() && record["scope"] == id))
        .filter_map(|record| serde_json::from_value::<SettingChange>(record).ok())
        .filter(|change| values.contains_key(&change.name))
        .map(|change| SettingChange {
            source: source(&change.source).into(),
            ..change
        })
        .inspect(|change| {
            sources.insert(change.source.clone());
        })
        .filter(|change| filter.name.as_ref().is_none_or(|name| *name == change.name))
        .filter(|change| filter.source.as_ref().is_none_or(|s| *s == change.source))
        .collect();
    let total = changes.len();
    changes.truncate(filter.limit);
    Ok(SettingsHistory {
        changes,
        total,
        sources: sources.into_iter().collect(),
        check: log.check,
        restarts,
        recorded: true,
    })
}

/// Read only the marker. Settings are loaded often and the full check is not needed.
pub(crate) fn restarted(files: &StateFiles) -> Option<u64> {
    let bytes = files.read(StateFile::History).ok()??;
    let marker = RESTARTED.as_bytes();
    lines(&bytes)
        .rev()
        .filter(|line| line.windows(marker.len()).any(|part| part == marker))
        .find_map(|line| readable(line).filter(|record| record["source"] == RESTARTED))?["ts"]
        .as_u64()
}

pub(crate) fn source(value: &str) -> &str {
    match value.trim() {
        "voice_assistant" | "web_ui" | "profile" | "restore" | "reset_defaults" | "intro"
        | "undo" | "popular" | "device" => value.trim(),
        _ => "unknown",
    }
}

/// Keep the damaged file and describe it in the first record of the new chain.
fn restart(files: &StateFiles, log: &Log, ts: u64) -> Result<Value, ReadError> {
    let name = files.keep_damaged_history()?;
    Ok(json!({
        "engaged": false,
        "name": LOG,
        "prev": name,
        "next": format!("{:x}", Sha256::digest(&log.bytes)),
        "source": RESTARTED,
        "ts": ts,
        "damaged": log.check,
    }))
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

    let log = Log::read(files)?;
    let marker = match log.check.reason {
        None => None,
        Some(_) => Some(restart(files, &log, changes[0].ts)?),
    };
    let restarting = marker.is_some();
    let (mut bytes, mut records) = if restarting {
        (Vec::new(), VecDeque::new())
    } else {
        (log.bytes, log.records)
    };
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
    for mut record in marker.into_iter().chain(records).chain(new) {
        record["prev_hash"] = Value::String(previous);
        previous = record_hash(&record)?;
        record["hash"] = Value::String(previous.clone());
        serde_json::to_writer(&mut bytes, &record).map_err(|_| ReadError::Malformed)?;
        bytes.push(b'\n');
    }
    if restarting {
        // The damaged file has its own name now. Replace only the live name.
        files.restart_history(&bytes)
    } else {
        files.write(StateFile::History, &bytes)
    }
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
            let old = legacy();
            files.write(StateFile::History, old.as_bytes()).unwrap();
            assert!(seen(files, "a").changes.is_empty());
            append(files, "a", &[change(1)]).unwrap();
            append(files, "b", &[change(2)]).unwrap();
            let mut hidden = change(3);
            hidden.name = "Hidden".into();
            append(files, "a", &[hidden]).unwrap();
            let bytes = files.read(StateFile::History).unwrap().unwrap();
            assert!(bytes.starts_with(old.as_bytes()));
            assert_eq!(seen(files, "a").changes, [change(1)]);
            assert_eq!(seen(files, "b").changes, [change(2)]);
            assert!(seen(files, "").changes.is_empty());
        });
    }

    fn seen(files: &StateFiles, scope: &str) -> SettingsHistory {
        let values = BTreeMap::from([("Mode".into(), SettingValue::Number(2))]);
        let filter = Filter {
            name: None,
            source: None,
            limit: MAX_CHANGES,
        };
        query(files, Some(scope), &values, &filter).unwrap()
    }

    fn live(files: &StateFiles) -> Vec<u8> {
        files.read(StateFile::History).unwrap().unwrap()
    }

    #[test]
    fn a_damaged_log_is_kept_untouched_and_recording_continues() {
        let old = legacy();
        for (broken, checked, reason) in [
            (old.replace("한글", "changed"), 0, HistoryFault::Altered),
            (format!("{old}\n{old}"), 2, HistoryFault::Unlinked),
            (format!("{old}\n{{"), 2, HistoryFault::Unreadable),
            (format!("{old}\n42\n"), 2, HistoryFault::Unreadable),
        ] {
            with_files(|files| {
                files.write(StateFile::History, broken.as_bytes()).unwrap();
                let check = HistoryCheck {
                    checked,
                    broken_at: Some(checked + 1),
                    reason: Some(reason),
                };
                // Reading reports the fault but does not start a recovery.
                assert_eq!(seen(files, "a").check, check);
                assert_eq!(live(files), broken.as_bytes());
                assert_eq!(restarted(files), None);
                append(files, "a", &[change(1)]).unwrap();
                append(files, "a", &[change(2)]).unwrap();
                let name = "param_changes.damaged-1.jsonl";
                let kept = files.read_damaged_history(Some(name)).unwrap().unwrap();
                assert_eq!(kept, broken.as_bytes());
                let first: Value =
                    serde_json::from_slice(lines(&live(files)).next().unwrap()).unwrap();
                assert_eq!(first["prev"], name);
                assert_eq!(first["next"], format!("{:x}", Sha256::digest(&kept)));
                let after = seen(files, "a");
                assert_eq!(after.changes, [change(2), change(1)]);
                assert_eq!(after.check.checked, 3);
                assert_eq!(after.check.reason, None);
                assert_eq!(after.restarts, [HistoryRestart { ts: 1, check }]);
                assert_eq!(restarted(files), Some(1));
            });
        }
    }

    #[test]
    fn entries_around_the_fault_and_in_earlier_logs_stay_readable() {
        with_files(|files| {
            append(files, "a", &[change(1), change(2), change(3)]).unwrap();
            let bytes = live(files);
            let text = String::from_utf8(bytes).unwrap();
            // Only the altered record is unreadable, not the ones after it.
            let broken = text.replacen("\"ts\":2", "\"ts\":9", 1);
            files.write(StateFile::History, broken.as_bytes()).unwrap();
            assert_eq!(seen(files, "a").changes, [change(3), change(1)]);
            append(files, "a", &[change(4)]).unwrap();
            // Power loss while the old writer was adding a line.
            let mut cut = live(files);
            append(files, "a", &[change(5)]).unwrap();
            let full = live(files);
            cut.extend(&full[cut.len()..full.len() - 20]);
            files.write(StateFile::History, &cut).unwrap();
            assert_eq!(seen(files, "a").check.checked, 2);
            append(files, "a", &[change(6)]).unwrap();
            let after = seen(files, "a");
            assert_eq!(after.changes, [change(6), change(4), change(3), change(1)]);
            assert_eq!(after.restarts.len(), 2);
            assert_eq!(restarted(files), Some(6));
            for (number, expected) in [(1, broken.as_bytes()), (2, &cut)] {
                let name = format!("param_changes.damaged-{number}.jsonl");
                let kept = files.read_damaged_history(Some(&name)).unwrap().unwrap();
                assert_eq!(kept, expected);
            }
        });
    }

    #[test]
    fn an_interrupted_recovery_keeps_one_copy_and_an_oversized_log_recovers() {
        with_files(|files| {
            files.write(StateFile::History, b"{").unwrap();
            // Power loss after the copy was named and before the new log appeared.
            files.keep_damaged_history().unwrap();
            append(files, "a", &[change(1)]).unwrap();
            assert_eq!(seen(files, "a").changes, [change(1)]);
            let second = "param_changes.damaged-2.jsonl";
            assert_eq!(files.read_damaged_history(Some(second)), Ok(None));
        });
        let root = std::env::temp_dir().join(format!("cw-history-{}", getrandom::u64().unwrap()));
        std::fs::create_dir(&root).unwrap();
        let files = StateFiles::open(&root).unwrap();
        append(&files, "a", &[change(1)]).unwrap();
        let mut large = live(&files);
        large.resize(3 * 1024 * 1024, b' ');
        std::fs::write(root.join("state/param_changes.jsonl"), &large).unwrap();
        append(&files, "a", &[change(2)]).unwrap();
        assert_eq!(seen(&files, "a").changes, [change(2), change(1)]);
        let kept = std::fs::read(root.join("state/param_changes.damaged-1.jsonl")).unwrap();
        assert_eq!(kept, large);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn concurrent_writers_recover_once_and_lose_no_change() {
        let root = std::env::temp_dir().join(format!("cw-history-{}", getrandom::u64().unwrap()));
        std::fs::create_dir(&root).unwrap();
        StateFiles::open(&root)
            .unwrap()
            .write(StateFile::History, b"{")
            .unwrap();
        std::thread::scope(|threads| {
            for writer in 0..4 {
                let root = &root;
                threads.spawn(move || {
                    for i in 0..5 {
                        // A busy disk can outlast the bounded wait for the lock.
                        let files = std::iter::repeat_with(|| StateFiles::open(root))
                            .take(20)
                            .find_map(Result::ok)
                            .unwrap();
                        append(&files, "a", &[change(writer * 10 + i)]).unwrap();
                    }
                });
            }
        });
        let files = StateFiles::read_only(&root).unwrap();
        let after = seen(&files, "a");
        assert_eq!(after.changes.len(), 20);
        assert_eq!(after.check.checked, 21);
        assert_eq!(after.check.reason, None);
        assert_eq!(after.restarts.len(), 1);
        assert_eq!(
            append(&files, "a", &[change(1)]),
            Err(ReadError::PermissionDenied)
        );
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn filters_by_name_and_source_and_reports_the_full_count() {
        with_files(|files| {
            let from = |ts, source: &str| SettingChange {
                source: source.into(),
                ..change(ts)
            };
            let changes = [from(1, "undo"), from(2, "invented"), from(3, "undo")];
            append(files, "a", &changes).unwrap();
            let values = BTreeMap::from([("Mode".into(), SettingValue::Number(2))]);
            let ask = |name: Option<&str>, source: Option<&str>, limit| {
                let filter = Filter {
                    name: name.map(Into::into),
                    source: source.map(Into::into),
                    limit,
                };
                query(files, Some("a"), &values, &filter).unwrap()
            };
            let undo = ask(Some("Mode"), Some("undo"), 1);
            assert_eq!(undo.changes, [from(3, "undo")]);
            assert_eq!(undo.total, 2);
            assert_eq!(undo.sources, ["undo", "unknown"]);
            assert_eq!(ask(None, Some("unknown"), 9).changes, [from(2, "unknown")]);
            assert!(ask(Some("Other"), None, 9).changes.is_empty());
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
            let log = Log::verify(bytes);
            assert_eq!(log.check.reason, None);
            assert_eq!(log.records.len(), CAPACITY);
            assert_eq!(log.records[0]["prev_hash"], GENESIS);
            assert_eq!(log.records[0]["extra"]["format"], 2);
            let after = seen(files, "a");
            assert_eq!(after.total, 999);
            let expected: Vec<_> = (500..1000).rev().map(change).collect();
            assert_eq!(after.changes, expected);
        });
    }
}
