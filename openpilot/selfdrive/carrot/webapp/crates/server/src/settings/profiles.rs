//! Profiles store saved settings separately from the active Params namespace.
mod git;
mod store;

use super::{audit, read, valid_setting};
use carrot_platform::{Params, SettingsBatch, StateFiles};
use carrot_protocol::{
    ApplyResult,
    ErrorCode::{self, Conflict, InvalidRequest, NotFound, Unavailable},
    profiles::*,
    settings::{ActiveProfile, SettingSpec, SettingValue, SettingsSnapshot},
};
use serde_json::Value;
use std::{
    collections::{BTreeMap, HashSet},
    path::Path,
};
use store::{DEFAULT_ID, Store};

type Values = BTreeMap<String, SettingValue>;

fn eligible(name: &str, spec: &SettingSpec) -> bool {
    !spec.search_only && name != "NNFF" && !carrot_platform::BACKUP_EXCLUDED.contains(&name)
}

fn legacy_value(raw: &Value, spec: &SettingSpec) -> Option<SettingValue> {
    let value = match spec.default {
        SettingValue::Number(_) => SettingValue::Number(match raw {
            Value::Bool(b) if spec.min == Some(0) && spec.max == Some(1) => i64::from(*b),
            Value::String(text) => text.trim().parse().ok()?,
            _ => raw.as_i64()?,
        }),
        SettingValue::Text(_) => SettingValue::Text(raw.as_str()?.into()),
    };
    valid_setting(spec, &value).then_some(value)
}

fn encoded(values: Values) -> BTreeMap<String, Value> {
    values
        .into_iter()
        .map(|(name, value)| {
            (
                name,
                match value {
                    SettingValue::Number(n) => Value::from(n),
                    SettingValue::Text(s) => Value::String(s),
                },
            )
        })
        .collect()
}

fn current(data: &SettingsSnapshot) -> Values {
    data.values
        .iter()
        .filter(|(key, value)| {
            let spec = &data.items[*key].spec;
            eligible(key, spec) && valid_setting(spec, value)
        })
        .map(|(key, value)| (key.clone(), value.clone()))
        .collect()
}

fn targets(data: &SettingsSnapshot, current: &Values, profile: Option<&store::Profile>) -> Values {
    current
        .keys()
        .filter_map(|key| {
            let spec = &data.items[key].spec;
            let value = match profile {
                None if super::defaults::protected(key) => return None,
                None => spec.default.clone(),
                Some(p) => legacy_value(p.values.get(key)?, spec)?,
            };
            Some((key.clone(), value))
        })
        .collect()
}

/// A setting added after the profile was saved is not a difference.
fn matches(targets: &Values, current: &Values) -> bool {
    !targets.is_empty()
        && targets
            .iter()
            .all(|(key, value)| current.get(key) == Some(value))
}

/// The profile named beside the settings title. Unknown if the store is damaged.
pub(crate) fn active(files: &StateFiles, data: &SettingsSnapshot) -> Option<ActiveProfile> {
    let store = Store::read(files).ok()?;
    let current = current(data);
    let profile = store.active();
    let targets = targets(data, &current, profile);
    Some(ActiveProfile {
        id: profile.map_or(DEFAULT_ID, |p| &p.id).to_owned(),
        name: profile.map_or_else(String::new, |p| p.name.clone()),
        matches: matches(&targets, &current),
    })
}

/// Hold StateFiles for the entire session. A revision covers the source values,
/// vehicle and saved file together, including profiles changed by another tab.
pub(crate) struct Profiles<'a> {
    files: &'a StateFiles,
    params: &'a Params,
    store: Store,
    data: SettingsSnapshot,
    scope: Option<String>,
    current: Values,
}

impl<'a> Profiles<'a> {
    pub(crate) fn load(files: &'a StateFiles, params: &'a Params) -> Result<Self, ErrorCode> {
        let (data, scope) = read(params, false).ok_or(Unavailable)?;
        let current = current(&data);
        Ok(Self {
            files,
            params,
            store: Store::read(files)?,
            data,
            scope,
            current,
        })
    }

    fn revision(&self) -> String {
        audit::digest((&self.scope, &self.current, &self.store))
    }

    fn check(&self, expected: &str) -> Result<(), ErrorCode> {
        if expected.is_empty() {
            return Err(InvalidRequest);
        }
        if expected != self.revision() {
            return Err(Conflict);
        }
        if self.scope.is_none() || self.current.is_empty() {
            return Err(Unavailable);
        }
        Ok(())
    }

    fn targets(&self, profile: Option<&store::Profile>) -> Values {
        targets(&self.data, &self.current, profile)
    }

    pub(crate) fn index(&self, writable: bool) -> ProfileIndex {
        let profiles = std::iter::once(None)
            .chain(self.store.profiles.iter().map(Some))
            .map(|p| {
                let targets = self.targets(p);
                ProfileInfo {
                    id: p.map_or(DEFAULT_ID, |p| &p.id).to_owned(),
                    name: p.map_or_else(String::new, |p| p.name.clone()),
                    updated_at: p.map_or_else(String::new, |p| p.updated_at.clone()),
                    git: p.and_then(store::Profile::git),
                    matches: matches(&targets, &self.current),
                    active: p.map(|p| &p.id) == self.store.active().map(|p| &p.id),
                }
            })
            .collect();
        ProfileIndex {
            revision: self.revision(),
            profiles,
            can_manage: writable && self.scope.is_some() && !self.current.is_empty(),
            limit: store::LIMIT,
            name_limit: store::NAME_LIMIT,
        }
    }

    pub(crate) fn preview(&self, id: String) -> Result<ProfileDetail, ErrorCode> {
        let p = if id == DEFAULT_ID {
            None
        } else {
            Some(
                self.store
                    .profiles
                    .iter()
                    .find(|p| p.id == id)
                    .ok_or(NotFound)?,
            )
        };
        let values = self.targets(p);
        let current = values
            .keys()
            .map(|k| (k.clone(), self.current[k].clone()))
            .collect();
        Ok(ProfileDetail {
            revision: self.revision(),
            id,
            name: p.map_or_else(String::new, |p| p.name.clone()),
            skipped: p.map_or(0, |p| p.values.len() - values.len()),
            current,
            values,
        })
    }

    pub(crate) fn change(mut self, patch: ProfileMutation) -> Result<ProfileIndex, ErrorCode> {
        self.check(&patch.expected_revision)?;
        use ProfileAction::*;
        match (
            patch.action,
            patch.id.as_deref(),
            patch.name.as_deref(),
            patch.values,
        ) {
            (Create, None, Some(name), None) => self.store.create(
                name,
                encoded(self.current.clone()),
                git::capture(self.params),
            )?,
            (Rename, Some(id), Some(name), None) => self.store.update(id, Some(name), None)?,
            (Delete, Some(id), None, None) => self.store.delete(id)?,
            (Overwrite, Some(id), None, None) => {
                self.store
                    .update(id, None, Some(encoded(self.current.clone())))?;
                self.store.active = Some(id.to_owned());
            }
            (Edit, Some(id), None, Some(values)) if id != DEFAULT_ID => {
                let detail = self.preview(id.to_owned())?;
                if values.iter().any(|(key, value)| {
                    !detail.values.contains_key(key)
                        || !valid_setting(&self.data.items[key].spec, value)
                }) {
                    return Err(InvalidRequest);
                }
                self.store.update(id, None, Some(encoded(values)))?;
            }
            _ => return Err(InvalidRequest),
        }
        self.store.write(self.files)?;
        self.store = Store::read(self.files)?;
        Ok(self.index(true))
    }

    pub(crate) fn apply(
        self,
        root: &Path,
        prefix: &str,
        patch: ApplyProfile,
        observer: Option<&audit::Observer>,
    ) -> Result<ApplyResult, ErrorCode> {
        self.check(&patch.expected_revision)?;
        let detail = self.preview(patch.id)?;
        if patch.keys.is_empty() && matches(&detail.values, &self.current) {
            // Nothing to write. The profile only becomes the current one.
            mark(self.files, self.params, &detail.id);
            return Ok(ApplyResult {
                applied: Vec::new(),
                failed: Vec::new(),
                incomplete: false,
                history_failed: false,
            });
        }
        let mut seen = HashSet::new();
        if patch.keys.is_empty()
            || patch.keys.iter().any(|key| {
                !seen.insert(key)
                    || !detail.values.contains_key(key)
                    || detail.current.get(key) == detail.values.get(key)
            })
        {
            return Err(InvalidRequest);
        }
        let targets: Vec<_> = patch
            .keys
            .into_iter()
            .map(|key| {
                let raw = match &detail.values[&key] {
                    SettingValue::Number(n) => n.to_string(),
                    SettingValue::Text(s) => s.clone(),
                };
                (key, raw)
            })
            .collect();

        // Flush the selected files before taking the native Params lock, just
        // like backup restore. The profile store remains locked throughout.
        let batch = SettingsBatch::open(root, prefix).map_err(|_| Unavailable)?;
        let (writer, prepared) = batch.prepare_profile(&targets).map_err(|_| Unavailable)?;
        // The built-in profile is the full reset by another door.
        if detail.id == DEFAULT_ID && !writer.params().offroad() {
            return Err(Conflict);
        }
        let live = Profiles::load(self.files, writer.params())?;
        let outcome = live.publish(&patch.expected_revision, &targets, observer, || {
            prepared.publish(&writer).is_ok()
        })?;
        if outcome.failed.is_empty() && !outcome.incomplete {
            mark(self.files, writer.params(), &detail.id);
        }
        Ok(outcome)
    }

    fn publish(
        self,
        expected: &str,
        targets: &[(String, String)],
        observer: Option<&audit::Observer>,
        publish: impl FnOnce() -> bool,
    ) -> Result<ApplyResult, ErrorCode> {
        self.check(expected)?;
        let mut outcome = ApplyResult {
            applied: Vec::new(),
            failed: Vec::new(),
            incomplete: false,
            history_failed: false,
        };
        if let Some(observer) = observer {
            outcome.history_failed = observer
                .observe(
                    self.files,
                    self.scope.as_deref(),
                    &self.data.values,
                    "device",
                )
                .is_err();
        }
        outcome.incomplete = !publish();
        // A failed directory sync can still leave replacements visible. Only
        // report values confirmed by readback, never replay the batch.
        let after = read(self.params, false);
        if let Some((after, scope)) = &after {
            if let Some(observer) = observer {
                outcome.history_failed |= observer
                    .observe(self.files, scope.as_deref(), &after.values, "profile")
                    .is_err();
            }
            outcome.incomplete |= *scope != self.scope;
        } else {
            outcome.incomplete = true;
        }
        for (key, target) in targets {
            match self.params.setting_with_version(key) {
                Ok((raw, _)) if raw == *target => outcome.applied.push(key.clone()),
                _ => {
                    // Only a confirmed unchanged value can be retried directly.
                    outcome.incomplete |= after.as_ref().is_none_or(|(snapshot, _)| {
                        snapshot.values.get(key) != self.data.values.get(key)
                    });
                    outcome.failed.push(key.clone());
                }
            }
        }
        Ok(outcome)
    }
}

/// Only every value of a profile makes it the current one. The values are already
/// confirmed, so a failed marker changes the displayed name and nothing else.
fn mark(files: &StateFiles, params: &Params, id: &str) {
    let Ok(mut live) = Profiles::load(files, params) else {
        return;
    };
    let index = live.index(true);
    if index
        .profiles
        .iter()
        .any(|p| p.id == id && p.matches && !p.active)
    {
        live.store.active = (id != DEFAULT_ID).then(|| id.to_owned());
        let _ = live.store.write(files);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use carrot_platform::BRIGHTNESS_KEY as LIGHT;
    use std::fs;

    #[test]
    fn staged_profiles_recheck_the_vehicle_and_report_partial_replacements() {
        let root = std::env::temp_dir().join(format!("cw-profile-{}", getrandom::u64().unwrap()));
        let dir = root.join("d");
        fs::create_dir_all(&dir).unwrap();
        let volume = "SoundVolumeAdjust";
        for (key, value) in [("CarName", "KIA EXAMPLE"), (LIGHT, "37"), (volume, "20")] {
            fs::write(dir.join(key), value).unwrap();
        }
        let files = StateFiles::open(&root).unwrap();
        let batch = SettingsBatch::open(&root, "d").unwrap();
        let targets = [
            (LIGHT.to_owned(), "100".into()),
            (volume.to_owned(), "0".into()),
        ];
        let (writer, prepared) = batch.prepare_profile(&targets).unwrap();
        let load = || Profiles::load(&files, writer.params()).unwrap();
        let revision = load().revision();
        fs::write(dir.join("CarName"), "KIA OTHER").unwrap();
        let live = load();
        assert!(matches!(
            live.publish(&revision, &targets, None, || panic!("stale batch")),
            Err(Conflict)
        ));
        let live = load();
        let revision = live.revision();
        let unchanged = live.publish(&revision, &targets, None, || true).unwrap();
        assert_eq!(unchanged.failed, [LIGHT, volume]);
        assert!(!unchanged.incomplete);
        let result = load()
            .publish(&revision, &targets, None, || {
                // A key disappears after the revision check, before the renames.
                fs::remove_file(dir.join(LIGHT)).unwrap();
                prepared.publish(&writer).is_ok()
            })
            .unwrap();
        assert_eq!(result.failed, [LIGHT]);
        assert_eq!(result.applied, [volume]);
        assert!(result.incomplete);
        assert!(!dir.join(LIGHT).exists());
        assert_eq!(fs::read(dir.join(volume)).unwrap(), b"0");
        fs::remove_dir_all(root).unwrap();
    }
}
