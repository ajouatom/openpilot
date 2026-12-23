//! Compute comparisons from known values, not from how many edits were logged.
use super::history;
use carrot_platform::{ReadError, StateFile, StateFiles};
use carrot_protocol::{ErrorCode, settings::*};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::{
    collections::BTreeMap,
    sync::Mutex,
    time::{SystemTime, UNIX_EPOCH},
};

type Values = BTreeMap<String, SettingValue>;

fn now() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_secs()
}

// BTreeMap gives the same sorted, compact UTF-8 serialization as param_fingerprint.
pub(super) fn digest(value: impl Serialize) -> String {
    format!(
        "{:x}",
        Sha256::digest(serde_json::to_vec(&value).expect("JSON settings data"))
    )
}

pub(super) fn scope(data: &SettingsSnapshot, identity: (String, String)) -> String {
    scope_for(
        identity,
        data.vehicle_brand.as_deref(),
        data.ray_pedal_control,
        data.max_gap_levels,
        data.is_metric,
        data.items.keys().map(String::as_str).collect(),
    )
}

// The single-key and snapshot readers must bind writes to the same visible keys, in order.
pub(super) fn scope_for(
    identity: (String, String),
    brand: Option<&str>,
    ray: bool,
    levels: u8,
    metric: Option<bool>,
    keys: Vec<&str>,
) -> String {
    digest((identity, brand, ray, levels, metric, keys))
}

fn changes(before: &Values, after: &Values, source: &str, ts: u64) -> Vec<SettingChange> {
    after
        .iter()
        .filter_map(|(name, next)| {
            let prev = before.get(name)?;
            (prev != next).then(|| SettingChange {
                name: name.clone(),
                prev: prev.clone(),
                next: next.clone(),
                source: source.into(),
                ts,
            })
        })
        .collect()
}

#[derive(Default)]
pub(crate) struct Observer(Mutex<Option<(String, Values)>>);

impl Observer {
    /// The caller holds the state directory lock across the sample and update.
    pub(crate) fn observe(
        &self,
        files: &StateFiles,
        scope: Option<&str>,
        values: &Values,
        source: &str,
    ) -> Result<(), ReadError> {
        let mut previous = self.0.lock().map_err(|_| ReadError::Malformed)?;
        if let (Some(scope), Some((last, before))) = (scope, previous.as_ref())
            && last == scope
        {
            history::append(files, scope, &changes(before, values, source, now()))?;
        }
        *previous = scope.map(|id| (id.to_owned(), values.clone()));
        Ok(())
    }
}

#[derive(Serialize, Deserialize)]
struct Baseline {
    fingerprint: String,
    ts: u64,
    // Legacy two-field files remain readable but cannot establish a match.
    scope: Option<String>,
    values: Option<Values>,
    #[serde(flatten)]
    other: BTreeMap<String, serde_json::Value>,
}

impl Baseline {
    fn read(files: &StateFiles) -> Result<Option<Self>, ReadError> {
        let Some(bytes) = files.read(StateFile::Baseline)? else {
            return Ok(None);
        };
        let baseline: Self = serde_json::from_slice(&bytes).map_err(|_| ReadError::Malformed)?;
        if baseline.fingerprint.len() != 8
            || !baseline.fingerprint.bytes().all(|c| c.is_ascii_hexdigit())
            || baseline.scope.is_some() != baseline.values.is_some()
            || baseline
                .values
                .as_ref()
                .is_some_and(|values| digest(values)[..8] != baseline.fingerprint)
        {
            return Err(ReadError::Malformed);
        }
        Ok(Some(baseline))
    }
}

pub(crate) fn inspect(
    files: &StateFiles,
    scope: Option<String>,
    values: Values,
    editable: bool,
    save: Option<SaveBaseline>,
    recorded: bool,
) -> Result<SettingsAudit, ErrorCode> {
    let fingerprint = digest(&values)[..8].to_owned();
    let stored = Baseline::read(files);
    let available = scope.is_some() && !values.is_empty() && stored.is_ok();
    let mut baseline = stored.unwrap_or_default();
    let mut revision = digest((&scope, &values, &baseline));
    let mut differences = Vec::new();
    let mut comparison = if !available {
        Comparison::Unavailable
    } else if let Some(reference) = &baseline {
        if let Some(before) = &reference.values
            && scope == reference.scope
            && before.keys().eq(values.keys())
        {
            differences = changes(before, &values, "baseline", reference.ts);
            if differences.is_empty() {
                Comparison::Same
            } else {
                Comparison::Different
            }
        } else {
            Comparison::Incompatible
        }
    } else {
        Comparison::Missing
    };
    if let Some(patch) = save {
        if !editable {
            return Err(ErrorCode::Forbidden);
        }
        if !available {
            return Err(ErrorCode::Unavailable);
        }
        if patch.expected_revision != revision {
            return Err(ErrorCode::Conflict);
        }
        if comparison != Comparison::Same {
            baseline = Some(Baseline {
                fingerprint: fingerprint.clone(),
                ts: now(),
                scope: scope.clone(),
                values: Some(values.clone()),
                other: baseline.map(|data| data.other).unwrap_or_default(),
            });
            let bytes = serde_json::to_vec(&baseline).map_err(|_| ErrorCode::Unavailable)?;
            files
                .write(StateFile::Baseline, &bytes)
                .map_err(|_| ErrorCode::Unavailable)?;
            revision = digest((&scope, &values, &baseline));
            comparison = Comparison::Same;
            differences.clear();
        }
    }
    let history = scope
        .as_deref()
        .filter(|_| recorded)
        .and_then(|id| history::recent(files, id, &values).ok());
    Ok(SettingsAudit {
        fingerprint,
        count: values.len(),
        revision,
        can_save: editable && available && comparison != Comparison::Same,
        baseline_ts: baseline.as_ref().map(|data| data.ts),
        baseline_code: baseline.map(|data| data.fingerprint),
        comparison,
        differences,
        history_available: history.is_some(),
        history: history.unwrap_or_default(),
    })
}
