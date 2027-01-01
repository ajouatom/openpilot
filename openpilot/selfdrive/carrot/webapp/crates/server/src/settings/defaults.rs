//! Reset visible Carrot controls to their vehicle-specific catalog defaults.
use super::{Catalog, audit, edit, read, valid_setting};
use carrot_platform::{Params, ReadError, SettingsBatch, StateFiles};
use carrot_protocol::{
    ErrorCode::{self, Conflict, Unavailable},
    settings::{SettingValue, SettingsSnapshot},
};
use std::{collections::BTreeSet, path::Path, sync::LazyLock};

// A launch-time catalog may change defaults, but cannot extend reset to a
// credential, stock control or other Params key outside the shipped catalog.
static NAMES: LazyLock<Option<BTreeSet<String>>> = LazyLock::new(|| {
    let catalog: Catalog =
        serde_json::from_str(include_str!("../../../../../../carrot_settings.json")).ok()?;
    Some(catalog.params.into_iter().map(|def| def.name).collect())
});

// api_set_default excludes whole families, including keys introduced later.
// UseWideCamera is a stock Params key also exposed by the Carrot catalog.
pub(super) fn protected(name: &str) -> bool {
    matches!(
        name,
        "CarName"
            | "CarModel"
            | "CarFingerprint"
            | "SupportedCars"
            | "TrainingVersion"
            | "TermsVersion"
            | "HasAcceptedTerms"
            | "LiveParameters"
            | "LiveTorqueParameters"
            | "DeviceType"
            | "LanguageSetting"
            | "IsMetric"
            | "OpenpilotEnabledToggle"
            | "ExperimentalMode"
            | "ExperimentalModeConfirmed"
            | "SshEnabled"
            | "AdbEnabled"
            | "RecordFront"
            | "RecordAudio"
            | "UseWideCamera"
            | "DriverMonitoringEnabled"
            // The harness and the car, not a taste: without them a camera SCC
            // harness loses openpilot longitudinal control at the next start.
            | "HyundaiCameraSCC"
            | "CanfdHDA2"
            | "EnableRadarTracks"
            | "SpeedFromPCM"
    ) || [
        "CarParams",
        "Calibration",
        "CompletedTraining",
        "Git",
        "Updater",
        "Dongle",
        "Hardware",
        "DeviceSerial",
    ]
    .iter()
    .any(|prefix| name.starts_with(prefix))
}

pub(crate) struct Plan {
    revision: String,
    targets: Vec<(String, String)>,
    skipped: u32,
}

pub(crate) fn preview(params: &Params) -> Result<Plan, ErrorCode> {
    let (data, scope) = read(params, true).ok_or(Unavailable)?;
    plan(params, &data, scope.as_deref())
}

fn plan(params: &Params, data: &SettingsSnapshot, scope: Option<&str>) -> Result<Plan, ErrorCode> {
    // For the preview, and again under the writer lock: the defaults turn
    // AlwaysLateral on, which a running control loop would follow at once.
    if !params.offroad() {
        return Err(Conflict);
    }
    let names = NAMES.as_ref().ok_or(Unavailable)?;
    let mut versions = Vec::new();
    let mut targets = Vec::new();
    let mut skipped = Vec::new();
    for (key, item) in &data.items {
        if protected(key) || !names.contains(key) {
            continue;
        }
        // A version requires a supported control and a valid observed value.
        // Unlike ordinary backup restore, reset may turn off ModelVSignalDecel.
        let default = &item.spec.default;
        let Some(version) = data
            .versions
            .get(key)
            .filter(|_| valid_setting(&item.spec, default))
        else {
            // A sparse namespace is normal. Never synthesize missing controls.
            if !matches!(params.setting_with_version(key), Err(ReadError::MissingKey)) {
                skipped.push(key);
            }
            continue;
        };
        versions.push((key, version));
        if data.values.get(key) != Some(default) {
            let raw = match default {
                SettingValue::Number(n) => n.to_string(),
                SettingValue::Text(s) => s.clone(),
            };
            targets.push((key.clone(), raw));
        }
    }
    let revision = audit::digest((edit::context(data, scope), versions, &targets, &skipped));
    Ok(Plan {
        revision,
        targets,
        skipped: skipped.len() as u32,
    })
}

impl Plan {
    pub(crate) fn revision(&self) -> String {
        self.revision.clone()
    }

    pub(crate) fn count(&self) -> u32 {
        self.targets.len() as u32
    }

    pub(crate) fn skipped(&self) -> u32 {
        self.skipped
    }

    pub(crate) fn apply(
        self,
        root: &Path,
        prefix: &str,
        files: &StateFiles,
        observer: Option<&audit::Observer>,
    ) -> Result<u32, ErrorCode> {
        let batch = SettingsBatch::open(root, prefix).map_err(|_| Unavailable)?;
        let (writer, prepared) = batch.prepare(&self.targets).map_err(|_| Unavailable)?;
        let params = writer.params();
        // Staging precedes the native Params lock. Recheck every observed
        // version, including matching keys that might now require a reset.
        let (before, scope) = read(params, true).ok_or(Unavailable)?;
        if plan(params, &before, scope.as_deref())?.revision != self.revision {
            return Err(Conflict);
        }
        if let Some(observer) = observer {
            let _ = observer.observe(files, scope.as_deref(), &before.values, "device");
        }
        let result = prepared.publish(&writer);
        // Even a failed directory sync can leave individual replacements visible.
        if let Some(observer) = observer
            && let Some((after, scope)) = read(params, false)
        {
            let _ = observer.observe(files, scope.as_deref(), &after.values, "reset_defaults");
        }
        result.map_err(|_| Unavailable)?;
        Ok(self.confirmed(params))
    }

    // A successful directory sync does not guarantee each rename succeeded.
    fn confirmed(&self, params: &Params) -> u32 {
        self.targets
            .iter()
            .filter(|(key, target)| {
                params
                    .setting_with_version(key)
                    .is_ok_and(|(raw, _)| raw == *target)
            })
            .count() as u32
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    #[test]
    fn reset_rechecks_versions_and_confirms_only_changed_carrot_controls() {
        let root = std::env::temp_dir().join(format!("cw-defaults-{}", getrandom::u64().unwrap()));
        let dir = root.join("d");
        fs::create_dir_all(&dir).unwrap();
        let untouched = [
            ("IsOffroad", "1"),
            ("IsOnroad", "0"),
            ("CarName", "KIA EXAMPLE"),
            ("IsMetric", "1"),
            ("LongTuningKpV", "50"),
            ("HardwareC3xLite", "1"),
            ("UseWideCamera", "0"),
            ("HyundaiCameraSCC", "1"),
            ("CanfdHDA2", "1"),
            ("EnableRadarTracks", "1"),
            ("SpeedFromPCM", "0"),
            ("GithubSshKeys", "fixture"),
            ("DriverMonitoringEnabled", "0"),
            ("MapboxSecretKey", "fixture"),
            ("PathOffset", "bad"),
            ("NNFF", "0"),
        ];
        for (key, value) in untouched.into_iter().chain([
            ("ShowCustomBrightness", "37"),
            ("SoundLanguageSetting", "ko"),
            ("AtcGapSeek", "1"),
            ("CruiseGapLevels", "2"),
        ]) {
            fs::write(dir.join(key), value).unwrap();
        }
        let params = Params::open(&root, "d").unwrap();
        let files = StateFiles::open(&root).unwrap();
        let observer = audit::Observer::default();
        let stale = preview(&params).unwrap();
        assert_eq!(stale.count(), 4);
        assert_eq!(stale.skipped(), 1);
        // Same displayed number, different bytes and native version.
        fs::write(dir.join("ShowCustomBrightness"), "037").unwrap();
        let plan = preview(&params).unwrap();
        assert_ne!(stale.revision(), plan.revision());
        assert_eq!(
            stale.apply(&root, "d", &files, Some(&observer)),
            Err(Conflict)
        );
        // The car is started after the preview.
        fs::write(dir.join("IsOnroad"), "1").unwrap();
        assert!(matches!(preview(&params), Err(Conflict)));
        assert_eq!(
            plan.apply(&root, "d", &files, Some(&observer)),
            Err(Conflict)
        );
        fs::write(dir.join("IsOnroad"), "0").unwrap();
        let plan = preview(&params).unwrap();
        assert_eq!(plan.confirmed(&params), 0);
        assert_eq!(plan.apply(&root, "d", &files, Some(&observer)), Ok(4));
        assert_eq!(params.setting_int("CruiseGapLevels").unwrap(), 3);
        assert_eq!(preview(&params).unwrap().count(), 0);
        let (after, scope) = read(&params, false).unwrap();
        let filter = super::super::history::Filter {
            name: None,
            source: None,
            limit: 10,
        };
        let history =
            super::super::history::query(&files, scope.as_deref(), &after.values, &filter)
                .unwrap()
                .changes;
        assert_eq!(history.len(), 4);
        assert!(
            history
                .iter()
                .all(|change| change.source == "reset_defaults")
        );
        for (key, value) in untouched {
            assert_eq!(fs::read_to_string(dir.join(key)).unwrap(), value, "{key}");
        }
        assert!(!dir.join("ShowDateTime").exists());
        assert!(protected("CompletedTrainingVersion"));
        assert!(protected("CarParamsPersistent"));
        assert!(protected("RecordAudio"));
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn partial_readback_does_not_count_missing_or_unchanged_values() {
        let root = std::env::temp_dir().join(format!("cw-partial-{}", getrandom::u64().unwrap()));
        let dir = root.join("d");
        fs::create_dir_all(&dir).unwrap();
        fs::write(dir.join("IsOffroad"), "1").unwrap();
        fs::write(dir.join("IsOnroad"), "0").unwrap();
        fs::write(dir.join("ShowCustomBrightness"), "40").unwrap();
        fs::write(dir.join("SoundLanguageSetting"), "ko").unwrap();
        fs::write(dir.join("NNFF"), "1").unwrap();
        let params = Params::open(&root, "d").unwrap();
        let plan = preview(&params).unwrap();
        assert_eq!(plan.count(), 3);
        assert_eq!(plan.skipped(), 0);
        fs::write(dir.join("ShowCustomBrightness"), "100").unwrap();
        fs::remove_file(dir.join("NNFF")).unwrap();
        assert_eq!(plan.confirmed(&params), 1);
        fs::remove_dir_all(root).unwrap();
    }
}
