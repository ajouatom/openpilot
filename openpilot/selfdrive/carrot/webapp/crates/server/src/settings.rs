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

pub(crate) fn snapshot(brand: String, ray: bool, levels: u8) -> Option<SettingsSnapshot> {
    let catalog = catalog()?;
    let items: Items = catalog
        .params
        .iter()
        .filter(|p| p.visible(&brand, ray))
        .map(|p| (p.name.clone(), p.item(levels)))
        .collect();
    let categories = catalog
        .menu
        .iter()
        .map(|cat| SettingCategory {
            id: cat.id.clone(),
            labels: cat.labels.clone(),
            groups: cat.groups.iter().map(|g| g.group(&items)).collect(),
        })
        .collect();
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

    #[test]
    fn menu_and_search_share_one_vehicle_filtered_catalog() {
        for (brand, ray, hidden) in [
            ("hyundai", false, true),
            ("toyota", false, true),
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
