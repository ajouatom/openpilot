//! Conditional, selected restore. A copy is durable before the first Params put.
use crate::settings::{audit, edit, read};
use carrot_platform::{Params, SettingsWriter, StateFile, StateFiles};
use carrot_protocol::{
    ApplyResult,
    ErrorCode::{self, Conflict, InvalidRequest, Unavailable},
    backup::{BackupPreview, BackupRestore, PreviousBackup},
    settings::SettingsSnapshot,
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Serialize, Deserialize, PartialEq)]
struct Original {
    value: String,
    version: String,
}

#[derive(Serialize, Deserialize)]
struct RestoreCopy {
    source: String,
    originals: BTreeMap<String, Original>,
}

impl RestoreCopy {
    fn load(files: &StateFiles) -> Result<Option<Self>, ErrorCode> {
        files
            .read(StateFile::BeforeRestore)
            .map_err(|_| Unavailable)?
            .map(|bytes| serde_json::from_slice(&bytes).map_err(|_| Unavailable))
            .transpose()
    }

    fn save(&self, files: &StateFiles, previous: Option<&Self>) -> Result<(), ErrorCode> {
        // A retry of untouched keys belongs to the same restore, even after restart.
        // A later edit of the same value has a different Params version.
        if previous.is_some_and(|old| {
            old.source == self.source
                && self
                    .originals
                    .iter()
                    .all(|(key, item)| old.originals.get(key) == Some(item))
        }) {
            return Ok(());
        }
        let bytes = serde_json::to_vec(self).map_err(|_| Unavailable)?;
        files
            .write(StateFile::BeforeRestore, &bytes)
            .map_err(|_| Unavailable)?;
        if files
            .read(StateFile::BeforeRestore)
            .map_err(|_| Unavailable)?
            .as_ref()
            != Some(&bytes)
        {
            return Err(Unavailable);
        }
        Ok(())
    }
}

pub(crate) fn previous(files: &StateFiles) -> Result<PreviousBackup, ErrorCode> {
    let values = RestoreCopy::load(files)?
        .map(|record| {
            record
                .originals
                .into_iter()
                .map(|(key, item)| (key, item.value))
                .collect()
        })
        .unwrap_or_default();
    Ok(PreviousBackup { values })
}

struct Comparison {
    preview: BackupPreview,
    previous: Option<RestoreCopy>,
    data: SettingsSnapshot,
    scope: Option<String>,
    source: String,
}

fn compare(files: &StateFiles, params: &Params, payload: &str) -> Result<Comparison, ErrorCode> {
    let mut preview = super::preview(params, payload)?;
    let (data, scope) = read(params, true).ok_or(Unavailable)?;
    let source = audit::digest((payload, edit::context(&data, scope.as_deref())));
    let previous = RestoreCopy::load(files)?;
    // Legacy downloads can fill absent keys from defaults. Never offer to replace
    // those, native-only values, or values we could not restore from the copy.
    preview.changes.retain(|change| {
        if data.versions.contains_key(&change.key)
            && super::valid_value(&data.items[&change.key].spec, &change.current)
        {
            true
        } else {
            preview.skipped.push(change.key.clone());
            false
        }
    });
    preview.skipped.sort();
    let versions: Vec<_> = preview
        .changes
        .iter()
        .map(|row| &data.versions[&row.key])
        .collect();
    preview.revision = Some(audit::digest((
        &source,
        &preview.changes,
        versions,
        &previous,
    )));
    Ok(Comparison {
        preview,
        previous,
        data,
        scope,
        source,
    })
}

pub(crate) fn preview(
    files: &StateFiles,
    params: &Params,
    payload: &str,
) -> Result<BackupPreview, ErrorCode> {
    Ok(compare(files, params, payload)?.preview)
}

pub(crate) fn apply(
    files: &StateFiles,
    writer: &SettingsWriter,
    patch: BackupRestore,
    observer: Option<&audit::Observer>,
) -> Result<ApplyResult, ErrorCode> {
    apply_with(files, writer.params(), patch, observer, |key, value| {
        // A failed sync may follow a successful rename. Only the final read decides.
        let _ = writer.put_setting(key, value);
    })
}

fn apply_with(
    files: &StateFiles,
    params: &Params,
    patch: BackupRestore,
    observer: Option<&audit::Observer>,
    mut put: impl FnMut(&str, &str),
) -> Result<ApplyResult, ErrorCode> {
    let Comparison {
        preview,
        previous,
        data,
        scope,
        source,
    } = compare(files, params, &patch.payload)?;
    if patch.keys.is_empty() || patch.expected_revision.is_empty() {
        return Err(InvalidRequest);
    }
    if preview.revision.as_ref() != Some(&patch.expected_revision) {
        return Err(Conflict);
    }
    let mut changes: BTreeMap<_, _> = preview
        .changes
        .into_iter()
        .map(|row| (row.key.clone(), row))
        .collect();
    let mut targets = Vec::with_capacity(patch.keys.len().min(changes.len()));
    let mut originals = BTreeMap::new();
    for key in patch.keys {
        // Removing each selection rejects duplicates as well as skipped and unchanged keys.
        let change = changes.remove(&key).ok_or(InvalidRequest)?;
        originals.insert(
            key.clone(),
            Original {
                value: change.current,
                version: data.versions[&key].clone(),
            },
        );
        targets.push((key, change.value));
    }
    RestoreCopy { source, originals }.save(files, previous.as_ref())?;
    let mut result = ApplyResult {
        applied: vec![],
        failed: vec![],
        incomplete: false,
        history_failed: false,
    };
    if let Some(observer) = observer {
        result.history_failed = observer
            .observe(files, scope.as_deref(), &data.values, "device")
            .is_err();
    }
    for (key, value) in &targets {
        put(key, value);
    }
    let after = read(params, true);
    if let Some((snapshot, next_scope)) = &after {
        result.incomplete = edit::context(snapshot, next_scope.as_deref())
            != edit::context(&data, scope.as_deref());
        if let Some(observer) = observer {
            result.history_failed |= observer
                .observe(files, next_scope.as_deref(), &snapshot.values, "restore")
                .is_err();
        }
    } else {
        result.incomplete = true;
    }
    for (key, target) in targets {
        let current = params.setting_with_version(&key);
        if current.as_ref().is_ok_and(|(raw, _)| raw == &target) {
            result.applied.push(key);
        } else {
            // A third value or a missing file needs review, not a blind retry.
            result.incomplete |= current.is_err()
                || after.as_ref().is_none_or(|(snapshot, _)| {
                    snapshot.versions.get(&key) != data.versions.get(&key)
                });
            result.failed.push(key);
        }
    }
    Ok(result)
}

#[cfg(test)]
mod tests;
