//! Use the same catalog as the native UI. Cache only the vehicle-neutral source.
#[cfg(unix)]
pub(crate) mod audit;
#[cfg(unix)]
pub(crate) mod backup;
#[cfg(unix)]
pub(crate) mod defaults;
#[cfg(unix)]
pub(crate) mod edit;
#[cfg(unix)]
pub(crate) mod history;
#[cfg(unix)]
pub(crate) mod intro;
#[cfg(unix)]
pub(crate) mod network;
#[cfg(unix)]
pub(crate) mod popular;
#[cfg(unix)]
pub(crate) mod profiles;
#[cfg(unix)]
pub(crate) mod ssh;
#[cfg(unix)]
pub(crate) mod vehicle;

use carrot_protocol::settings::*;
use serde::Deserialize;
use std::{collections::BTreeMap, io, path::Path, sync::OnceLock};

#[derive(Deserialize)]
struct Catalog {
    #[cfg(unix)]
    apilot: i64,
    menu: Vec<Node>,
    params: Vec<Definition>,
}

#[derive(Deserialize)]
struct Node {
    id: String,
    #[serde(flatten)]
    labels: SettingText,
    #[serde(default)]
    groups: Vec<Node>,
    #[serde(default)]
    params: Vec<String>,
}

#[derive(Deserialize)]
struct Definition {
    name: String,
    #[serde(default)]
    hidden_brands: Vec<String>,
    /// Cars that use it: any one line, and in a line every word (`!`: not).
    #[serde(default)]
    cars: Vec<String>,
    #[serde(default)]
    hidden_devices: Vec<String>,
    /// This web draws the C3 screen on every device, with these settings.
    #[serde(default)]
    new_web: bool,
    /// Still acts where it is not used, so another value than the default stays in the menu.
    #[serde(default)]
    keep_changed: bool,
    title: String,
    etitle: String,
    ctitle: String,
    descr: String,
    edescr: String,
    cdescr: String,
    #[serde(flatten)]
    spec: SettingSpec,
}

static CATALOG: OnceLock<Option<Catalog>> = OnceLock::new();

/// An explicit launch-time catalog applies to every settings consumer for this process.
/// The first readable one of `paths` applies.
pub fn load_catalog(paths: &[&Path]) -> io::Result<()> {
    CATALOG
        .set(Some(read_catalog(paths)?))
        .map_err(|_| io::Error::other("catalog already loaded"))
}

fn read_catalog(paths: &[&Path]) -> io::Result<Catalog> {
    let mut result = Err(io::ErrorKind::NotFound.into());
    for path in paths {
        result = std::fs::File::open(path).and_then(|file| {
            serde_json::from_reader(io::BufReader::new(file))
                .map_err(|err| io::Error::new(io::ErrorKind::InvalidData, err))
        });
        match &result {
            Ok(_) => break,
            Err(error) => eprintln!("cannot use settings {}: {error}", path.display()),
        }
    }
    result
}

fn catalog() -> Option<&'static Catalog> {
    CATALOG
        .get_or_init(|| {
            serde_json::from_str(include_str!("../../../../../carrot_settings.json")).ok()
        })
        .as_ref()
}

type Items = BTreeMap<String, SettingItem>;

impl Definition {
    fn visible(&self, brand: &str, ray: bool) -> bool {
        brand.is_empty()
            || !self
                .hidden_brands
                .iter()
                .any(|b| b.trim().eq_ignore_ascii_case(brand))
            || (brand == "hyundai"
                && ray
                && matches!(
                    self.name.as_str(),
                    "LongTuningKpV" | "LongTuningKiV" | "LongTuningKf"
                ))
    }

    fn unused(&self, facts: Option<&[String]>, device: &str) -> bool {
        let holds = |facts: &[String], line: &str| {
            line.split_whitespace().all(|word| {
                let (word, wanted) = word.strip_prefix('!').map_or((word, true), |w| (w, false));
                facts.iter().any(|fact| fact == word) == wanted
            })
        };
        facts.is_some_and(|facts| {
            !self.cars.is_empty() && !self.cars.iter().any(|line| holds(facts, line))
        }) || (!self.new_web && self.hidden_devices.iter().any(|name| name == device))
    }

    fn spec(&self, levels: u8) -> SettingSpec {
        let mut spec = self.spec.clone();
        if self.name == "CruiseGapLevels" {
            spec.max = Some(levels.into());
            spec.default = SettingValue::Number(levels.into());
            if let Some(options) = &mut spec.options {
                for list in [&mut options.ko, &mut options.en, &mut options.zh] {
                    list.truncate(usize::from(levels - 1));
                }
            }
        }
        spec
    }

    fn title(&self) -> SettingText {
        SettingText {
            ko: self.title.clone(),
            en: self.etitle.clone(),
            zh: self.ctitle.clone(),
        }
    }

    fn item(&self, levels: u8) -> SettingItem {
        SettingItem {
            title: self.title(),
            description: SettingText {
                ko: self.descr.clone(),
                en: self.edescr.clone(),
                zh: self.cdescr.clone(),
            },
            spec: self.spec(levels),
        }
    }
}

impl Node {
    fn append_sections<'a>(
        &'a self,
        items: &Items,
        path: &mut Vec<&'a Self>,
        out: &mut Vec<SettingSection>,
    ) {
        if !self.groups.is_empty() {
            for child in &self.groups {
                path.push(child);
                child.append_sections(items, path, out);
                path.pop();
            }
            return;
        }
        let names: Vec<_> = self
            .params
            .iter()
            .filter(|k| items.contains_key(*k))
            .cloned()
            .collect();
        if names.is_empty() {
            return;
        }
        let join = |field: fn(&SettingText) -> &str| {
            path.iter()
                .map(|n| field(&n.labels))
                .collect::<Vec<_>>()
                .join(" · ")
        };
        out.push(SettingSection {
            id: if path.is_empty() {
                self.id.clone()
            } else {
                path.iter()
                    .map(|n| n.id.as_str())
                    .collect::<Vec<_>>()
                    .join("__")
            },
            labels: (!path.is_empty()).then(|| SettingText {
                ko: join(|s| &s.ko),
                en: join(|s| &s.en),
                zh: join(|s| &s.zh),
            }),
            items: names,
        });
    }

    fn group(&self, items: &Items) -> SettingGroup {
        let mut sections = vec![];
        self.append_sections(items, &mut vec![], &mut sections);
        let count = sections
            .iter()
            .flat_map(|s| &s.items)
            .filter(|name| {
                let spec = &items[*name].spec;
                spec.detail_parent.is_none() && !spec.search_only
            })
            .count();
        SettingGroup {
            id: self.id.clone(),
            labels: self.labels.clone(),
            count,
            sections,
        }
    }
}

fn categories(catalog: &Catalog, items: &Items) -> Vec<SettingCategory> {
    let category = |cat: &Node| SettingCategory {
        id: cat.id.clone(),
        labels: cat.labels.clone(),
        groups: cat.groups.iter().map(|g| g.group(items)).collect(),
    };
    catalog.menu.iter().map(category).collect()
}

/// A setting without use on this car or device leaves the menu. Only the search
/// still finds it, and its title says so. Values, versions and history keep it.
#[cfg(unix)]
pub(crate) fn set_aside_unused(
    data: &mut SettingsSnapshot,
    facts: Option<&[String]>,
    device: &str,
) {
    let Some(catalog) = catalog() else { return };
    let brand = data.vehicle_brand.clone().unwrap_or_default();
    let mut unused = Vec::new();
    for def in &catalog.params {
        let changed = def.keep_changed
            && data
                .values
                .get(&def.name)
                .is_some_and(|value| *value != def.spec.default);
        if def.visible(&brand, data.ray_pedal_control) && (changed || !def.unused(facts, device)) {
            continue;
        }
        let mut item = def.item(data.max_gap_levels);
        item.spec.search_only = true;
        item.spec.detail_parent = None;
        item.title.ko += " · 지금 차와 기기에서는 효과 없음";
        item.title.en += " · No effect on this car or device";
        item.title.zh += " · 对当前车辆和设备无效";
        data.items.insert(def.name.clone(), item);
        unused.push(def.name.as_str());
    }
    // A setting this car uses does not go away with its parent.
    for item in data.items.values_mut() {
        if item
            .spec
            .detail_parent
            .as_deref()
            .is_some_and(|parent| unused.contains(&parent))
        {
            item.spec.detail_parent = None;
        }
    }
    data.categories = categories(catalog, &data.items);
}

pub(crate) fn snapshot(brand: String, ray: bool, levels: u8) -> Option<SettingsSnapshot> {
    let catalog = catalog()?;
    let items: Items = catalog
        .params
        .iter()
        .filter(|p| p.visible(&brand, ray))
        .map(|p| (p.name.clone(), p.item(levels)))
        .collect();
    let categories = categories(catalog, &items);
    Some(SettingsSnapshot {
        vehicle_brand: (!brand.is_empty()).then_some(brand),
        ray_pedal_control: ray,
        max_gap_levels: levels,
        is_metric: None,
        categories,
        items,
        values: BTreeMap::new(),
        versions: BTreeMap::new(),
        unit_indices: None,
        unit_cycle: None,
        favorites: None,
        can_customize: false,
        profile: None,
        history_restarted: None,
    })
}

#[cfg(unix)]
pub(crate) fn read(
    params: &carrot_platform::Params,
    editable: bool,
) -> Option<(SettingsSnapshot, Option<String>)> {
    let (vehicle, identity) = params.vehicle_profile();
    let mut result = snapshot(
        vehicle.brand,
        vehicle.ray_pedal_control,
        vehicle.max_gap_levels,
    )?;
    result.is_metric = params.is_metric().ok();
    let scope = identity.map(|id| audit::scope(&result, id));
    let context = editable.then(|| edit::context(&result, scope.as_deref()));
    for (name, item) in &result.items {
        let spec = &item.spec;
        if let Some(context) = &context
            && edit::supported(name, spec, result.is_metric)
        {
            if let Some((value, version)) =
                edit::versioned(params, name, spec, result.max_gap_levels, context)
            {
                result.values.insert(name.clone(), value);
                result.versions.insert(name.clone(), version);
            }
        } else if let Some(value) = observed_value(params, name, spec, result.max_gap_levels) {
            result.values.insert(name.clone(), value);
        }
    }
    Some((result, scope))
}

/// What only the search finds shows its value too. One that `hidden_brands`
/// left out of `read` has none yet.
#[cfg(unix)]
pub(crate) fn observe_found(data: &mut SettingsSnapshot, params: &carrot_platform::Params) {
    for (name, item) in &data.items {
        if item.spec.search_only
            && !data.values.contains_key(name)
            && let Some(value) = observed_value(params, name, &item.spec, data.max_gap_levels)
        {
            data.values.insert(name.clone(), value);
        }
    }
}

#[cfg(unix)]
fn observed_value(
    params: &carrot_platform::Params,
    name: &str,
    spec: &SettingSpec,
    max_gap_levels: u8,
) -> Option<SettingValue> {
    let (raw, _) = params.setting_with_version(name).ok()?;
    observed(name, spec, max_gap_levels, raw)
}

#[cfg(unix)]
fn observed(name: &str, spec: &SettingSpec, levels: u8, raw: String) -> Option<SettingValue> {
    let value = match spec.default {
        SettingValue::Text(_) => SettingValue::Text(raw),
        SettingValue::Number(_) => {
            let n = raw.trim().parse::<i64>().ok()?;
            let n = if name == "CruiseGapLevels" {
                let max = i64::from(levels);
                if n <= 0 { max } else { n.clamp(2, max) }
            } else {
                allowed(spec, n)
            };
            SettingValue::Number(n)
        }
    };
    valid_setting(spec, &value).then_some(value)
}

#[cfg(unix)]
pub(crate) fn valid_setting(spec: &SettingSpec, value: &SettingValue) -> bool {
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

/// A range can become narrower than what an earlier version saved. Offer the
/// nearest allowed value, so the setting can still be seen and changed.
#[cfg(unix)]
fn allowed(spec: &SettingSpec, raw: i64) -> i64 {
    let SettingValue::Number(default) = spec.default else {
        return raw;
    };
    if valid_number(spec, default, raw) {
        return raw;
    }
    let near = raw.max(spec.min.unwrap_or(raw));
    let near = near.min(spec.max.unwrap_or(near));
    [near, near.max(spec.nonzero_min.unwrap_or(near))]
        .into_iter()
        .find(|&n| valid_number(spec, default, n))
        .unwrap_or(default)
}

// Sentinels and the automatic default can lie outside the editable range.
#[cfg(unix)]
fn valid_number(spec: &SettingSpec, default: i64, raw: i64) -> bool {
    raw == default
        || spec.unit_sentinels.contains(&raw)
        || (spec.min.is_none_or(|v| raw >= v)
            && spec.max.is_none_or(|v| raw <= v)
            && (raw == 0 || spec.nonzero_min.is_none_or(|v| raw >= v)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeSet;

    #[cfg(unix)]
    #[test]
    fn a_value_outside_a_narrowed_range_is_shown_as_the_nearest_allowed_one() {
        let spec = |default, min, max, nonzero_min| {
            let mut spec = serde_json::from_value::<SettingSpec>(serde_json::json!({
                "default": default, "min": min, "max": max, "step": 1,
            }))
            .unwrap();
            spec.nonzero_min = nonzero_min;
            spec
        };
        let stopping = spec(-50, -100, -50, None);
        for (raw, shown) in [(0, -50), (-49, -50), (-300, -100), (-70, -70)] {
            assert_eq!(allowed(&stopping, raw), shown);
        }
        let ratio = spec(0, 0, 200, Some(30));
        for (raw, shown) in [(0, 0), (10, 30), (900, 200), (-5, 0), (31, 31)] {
            assert_eq!(allowed(&ratio, raw), shown);
        }
        // An automatic default outside the range stays what it is.
        assert_eq!(allowed(&spec(-1, 5, 9, None), -1), -1);
    }

    /// Resets of earlier versions wrote 0, which is below the range.
    #[cfg(unix)]
    #[test]
    fn a_zero_of_an_earlier_reset_is_shown_as_it_is() {
        let data = snapshot("hyundai".into(), false, 4).unwrap();
        for name in [
            "CruiseButtonTest1",
            "CruiseButtonTest2",
            "CruiseButtonTest3",
            "CruiseSpeedUnitBasic",
            "SoundVolumeAdjust",
            "SoundVolumeAdjustEngage",
        ] {
            let spec = &data.items[name].spec;
            let zero = SettingValue::Number(0);
            assert_ne!(spec.default, zero, "{name}");
            assert_eq!(observed(name, spec, 4, "0".into()), Some(zero), "{name}");
        }
    }

    #[test]
    fn a_missing_or_broken_catalog_falls_back_to_the_next() {
        let id = getrandom::u64().unwrap();
        let root = std::env::temp_dir().join(format!("carrot-catalogs-{id:016x}"));
        std::fs::create_dir(&root).unwrap();
        let (checkout, admitted) = (root.join("checkout"), root.join("admitted"));
        let catalog = |apilot| format!(r#"{{"apilot":{apilot},"menu":[],"params":[]}}"#);
        let used = || read_catalog(&[&checkout, &admitted]).map(|found| found.apilot);
        assert!(used().is_err());
        std::fs::write(&admitted, catalog(1)).unwrap();
        assert_eq!(used().unwrap(), 1);
        std::fs::write(&checkout, "{").unwrap();
        assert_eq!(used().unwrap(), 1);
        std::fs::write(&checkout, catalog(2)).unwrap();
        assert_eq!(used().unwrap(), 2);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[cfg(unix)]
    #[test]
    fn a_setting_without_use_is_only_found_by_the_search() {
        let car = |brand: &str, facts: &[&str], device: &str, values: &[(&str, i64)]| {
            let facts: Vec<String> = facts.iter().chain([&brand]).map(|f| (*f).into()).collect();
            let mut data = snapshot(brand.into(), false, 4).unwrap();
            let names = data.items.len();
            for (name, value) in values {
                data.values
                    .insert((*name).into(), SettingValue::Number(*value));
            }
            set_aside_unused(&mut data, Some(&facts), device);
            assert!(data.items.len() >= names);
            let listed: Vec<_> = data
                .categories
                .iter()
                .flat_map(|c| &c.groups)
                .flat_map(|g| &g.sections)
                .flat_map(|s| &s.items)
                .collect();
            assert_eq!(listed.len(), data.items.len());
            let count: usize = data
                .categories
                .iter()
                .flat_map(|c| &c.groups)
                .map(|g| g.count)
                .sum();
            (data, count)
        };
        let (data, count) = car("hyundai", &["canfd", "angle", "long"], "mici", &[]);
        assert!(count <= 95 + 5, "{count}");
        for name in [
            "CustomSteerMax",
            "SpeedFromPCM",
            "TeslaAutoSpeedLimit",
            "LongTuningKpV",
            "ShowDebugUI",
        ] {
            let item = &data.items[name];
            assert!(
                item.spec.search_only && item.title.ko.contains("효과 없음"),
                "{name}"
            );
        }
        // This web draws with them on a C4 as well.
        assert!(!data.items["ShowTpms"].spec.search_only);
        assert_eq!(
            data.items["RadarTrackFlip"].spec.detail_parent.as_deref(),
            Some("EnableRadarTracks")
        );

        let (data, _) = car(
            "tesla",
            &["angle", "long"],
            "tizi",
            &[("CanfdBlinkerKick", 1)],
        );
        assert!(data.items["RadarTrackFlip"].spec.detail_parent.is_none());
        assert!(!data.items["RadarTrackFlip"].spec.search_only);
        assert!(!data.items["TeslaAutoSpeedLimit"].spec.search_only);
        assert!(!data.items["CanfdBlinkerKick"].spec.search_only);
        assert!(data.items["HyundaiCameraSCC"].spec.search_only);

        let mut unknown = snapshot(String::new(), false, 4).unwrap();
        set_aside_unused(&mut unknown, None, "");
        assert!(
            unknown
                .items
                .values()
                .all(|item| !item.title.ko.contains("효과 없음"))
        );
    }

    #[test]
    fn menu_and_search_share_one_vehicle_filtered_catalog() {
        for (brand, ray, hidden) in [
            ("hyundai", false, true),
            ("toyota", false, false),
            ("hyundai", true, false),
            ("", false, false),
        ] {
            let data = snapshot(brand.into(), ray, 4).unwrap();
            let groups: Vec<_> = data.categories.iter().flat_map(|c| &c.groups).collect();
            let names: Vec<_> = groups
                .iter()
                .flat_map(|g| &g.sections)
                .flat_map(|s| &s.items)
                .collect();
            assert_eq!(names.len(), data.items.len());
            assert_eq!(
                names.into_iter().collect::<BTreeSet<_>>(),
                data.items.keys().collect()
            );
            assert_eq!(
                groups.iter().map(|g| g.count).sum::<usize>(),
                data.items
                    .values()
                    .filter(|i| !i.spec.search_only && i.spec.detail_parent.is_none())
                    .count()
            );
            for name in ["LongTuningKpV", "LongTuningKiV", "LongTuningKf"] {
                assert_eq!(data.items.contains_key(name), !hidden);
            }
            assert!(data.items["NNFF"].spec.search_only);
            assert_eq!(
                data.items["AutoTurnControlRightLaneChange"]
                    .spec
                    .detail_parent
                    .as_deref(),
                Some("AutoTurnControl")
            );
        }
    }
}
