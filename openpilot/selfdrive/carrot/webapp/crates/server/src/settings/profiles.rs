//! Profiles store saved settings separately from the active Params namespace.
mod store;

use super::{audit, read, valid_number};
use carrot_platform::{Params, ProfileWriter, StateFiles};
use carrot_protocol::{
    ApplyResult,
    ErrorCode::{self, Conflict, Forbidden, InvalidRequest, NotFound, Unavailable},
    profiles::*,
    settings::{SettingSpec, SettingValue, SettingsSnapshot},
};
use serde_json::Value;
use std::collections::{BTreeMap, HashSet};
use store::{DEFAULT_ID, Store};

type Values = BTreeMap<String, SettingValue>;

fn eligible(name: &str, spec: &SettingSpec) -> bool {
    !spec.search_only
        && !matches!(
            name,
            "NNFF"
                | "DriverMonitoringEnabled"
                | "ModelVSignalDecel"
                | "DriverMonitoringSessionDisabled"
                | "JetsonLegacyUpdatePending"
        )
}

fn valid(spec: &SettingSpec, value: &SettingValue) -> bool {
    match (&spec.default, value) {
        (SettingValue::Number(default), SettingValue::Number(v)) => {
            valid_number(spec, *default, *v)
        }
        (SettingValue::Text(_), SettingValue::Text(v)) => {
            matches!(v.as_str(), "auto" | "ko" | "en" | "zh-CHS" | "zh-Hans")
        }
        _ => false,
    }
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
    valid(spec, &value).then_some(value)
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

/// Hold StateFiles for the entire session. A revision covers the source values,
/// vehicle and saved file together, including profiles changed by another tab.
pub(crate) struct Profiles<'a> {
    files: &'a StateFiles,
    store: Store,
    data: SettingsSnapshot,
    scope: Option<String>,
    current: Values,
}

impl<'a> Profiles<'a> {
    pub(crate) fn load(files: &'a StateFiles, params: &Params) -> Result<Self, ErrorCode> {
        let (data, scope) = read(params, false).ok_or(Unavailable)?;
        let current = data
            .values
            .iter()
            .filter(|(key, value)| {
                let spec = &data.items[*key].spec;
                eligible(key, spec) && valid(spec, value)
            })
            .map(|(key, value)| (key.clone(), value.clone()))
            .collect();
        Ok(Self {
            files,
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
        self.current
            .keys()
            .filter_map(|key| {
                let spec = &self.data.items[key].spec;
                let value = match profile {
                    None => spec.default.clone(),
                    Some(p) => legacy_value(p.values.get(key)?, spec)?,
                };
                Some((key.clone(), value))
            })
            .collect()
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
                    matches: !targets.is_empty() && targets == self.current,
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

    pub(crate) fn change(
        mut self,
        patch: ProfileMutation,
        parked: impl Fn() -> bool,
    ) -> Result<ProfileIndex, ErrorCode> {
        self.check(&patch.expected_revision)?;
        use ProfileAction::*;
        match (
            patch.action,
            patch.id.as_deref(),
            patch.name.as_deref(),
            patch.values,
        ) {
            (Create, None, Some(name), None) => {
                self.store.create(name, encoded(self.current.clone()))?
            }
            (Rename, Some(id), Some(name), None) => self.store.update(id, Some(name), None)?,
            (Delete, Some(id), None, None) => self.store.delete(id)?,
            (Overwrite, Some(id), None, None) => {
                self.store
                    .update(id, None, Some(encoded(self.current.clone())))?
            }
            (Edit, Some(id), None, Some(values)) if id != DEFAULT_ID => {
                let detail = self.preview(id.to_owned())?;
                if values.iter().any(|(key, value)| {
                    !detail.values.contains_key(key) || !valid(&self.data.items[key].spec, value)
                }) {
                    return Err(InvalidRequest);
                }
                self.store.update(id, None, Some(encoded(values)))?;
            }
            _ => return Err(InvalidRequest),
        }
        if !parked() {
            return Err(Forbidden);
        }
        self.store.write(self.files)?;
        self.store = Store::read(self.files)?;
        Ok(self.index(parked()))
    }

    pub(crate) fn apply(
        self,
        writer: &ProfileWriter,
        patch: ApplyProfile,
        parked: impl Fn() -> bool,
        observer: &audit::Observer,
    ) -> Result<ApplyResult, ErrorCode> {
        self.check(&patch.expected_revision)?;
        let detail = self.preview(patch.id)?;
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
        if !parked() {
            return Err(Forbidden);
        }
        let _ = observer.observe(
            self.files,
            self.scope.as_deref(),
            &self.data.values,
            "device",
        );
        let mut outcome = ApplyResult {
            applied: Vec::new(),
            failed: Vec::new(),
            incomplete: false,
        };
        let mut keys = patch.keys.into_iter();
        while let Some(key) = keys.next() {
            let value = match &detail.values[&key] {
                SettingValue::Number(n) => n.to_string(),
                SettingValue::Text(s) => s.clone(),
            };
            match writer.put(&key, &value, &parked) {
                Ok(()) => outcome.applied.push(key),
                Err(carrot_platform::WriteError::Forbidden) => {
                    // A change of vehicle state ends the whole request.
                    outcome.failed.push(key);
                    outcome.failed.extend(keys);
                    break;
                }
                Err(_) => outcome.failed.push(key),
            }
        }
        // Even on error a rename may already have occurred. Never replay a batch.
        if let Some((after, scope)) = read(writer.params(), false) {
            let _ = observer.observe(self.files, scope.as_deref(), &after.values, "profile");
            outcome.incomplete = scope != self.scope
                || outcome
                    .applied
                    .iter()
                    .any(|k| after.values.get(k) != detail.values.get(k))
                || outcome
                    .failed
                    .iter()
                    .any(|k| !after.values.contains_key(k) || after.values[k] == detail.values[k]);
        } else {
            outcome.incomplete = true;
        }
        Ok(outcome)
    }
}
