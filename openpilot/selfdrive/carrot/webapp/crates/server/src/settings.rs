//! Use the same catalog as the native UI. Cache only the vehicle-neutral source.
#[cfg(unix)]
pub(crate) mod audit;
#[cfg(unix)]
pub(crate) mod backup;
#[cfg(unix)]
mod history;
#[cfg(unix)]
pub(crate) mod network;
#[cfg(unix)]
pub(crate) mod popular;
#[cfg(unix)]
pub(crate) mod profiles;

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
pub fn load_catalog(path: &Path) -> io::Result<()> {
    let file = std::fs::File::open(path)?;
    let parsed = serde_json::from_reader(io::BufReader::new(file))
        .map_err(|err| io::Error::new(io::ErrorKind::InvalidData, err))?;
    CATALOG
        .set(Some(parsed))
        .map_err(|_| io::Error::other("catalog already loaded"))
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
        favorites: None,
        can_customize: false,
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
    for (name, item) in &result.items {
        let spec = &item.spec;
        if editable && name == carrot_platform::BRIGHTNESS_KEY {
            if let Ok(current) = params.brightness() {
                result
                    .values
                    .insert(name.clone(), SettingValue::Number(current.value.into()));
                result.versions.insert(name.clone(), current.version);
            }
            continue;
        }
        if let Some(value) = observed_value(params, name, spec, result.max_gap_levels) {
            result.values.insert(name.clone(), value);
        }
    }
    let scope = identity.map(|id| audit::scope(&result, id));
    Some((result, scope))
}

#[cfg(unix)]
fn observed_value(
    params: &carrot_platform::Params,
    name: &str,
    spec: &SettingSpec,
    max_gap_levels: u8,
) -> Option<SettingValue> {
    match spec.default {
        SettingValue::Text(_) => params.setting_text(name).ok().map(SettingValue::Text),
        SettingValue::Number(default) => params.setting_int(name).ok().and_then(|raw| {
            let max = i64::from(max_gap_levels);
            if name == "CruiseGapLevels" {
                return Some(SettingValue::Number(if raw <= 0 {
                    max
                } else {
                    raw.clamp(2, max)
                }));
            }
            valid_number(spec, default, raw).then_some(SettingValue::Number(raw))
        }),
    }
}

#[cfg(unix)]
fn valid_setting(spec: &SettingSpec, value: &SettingValue) -> bool {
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

// Sentinels and the automatic default can lie outside the editable range.
#[cfg(unix)]
fn valid_number(spec: &SettingSpec, default: i64, raw: i64) -> bool {
    raw == default
        || spec.unit_sentinels.contains(&raw)
        || (spec.min.is_none_or(|v| raw >= v)
            && spec.max.is_none_or(|v| raw <= v)
            && (raw == 0 || spec.nonzero_min.is_none_or(|v| raw >= v)))
}

#[cfg(unix)]
pub(crate) fn brightness_value(params: &carrot_platform::Params, value: i64) -> Option<u8> {
    let def = catalog()?
        .params
        .iter()
        .find(|p| p.name == carrot_platform::BRIGHTNESS_KEY)?;
    let vehicle = params.vehicle_context();
    let spec = &def.spec;
    let (min, max) = (spec.min?, spec.max?);
    // The UI increments by unit. A value previously saved by another client
    // may be anywhere in the integer range and must remain restorable.
    if !def.visible(&vehicle.brand, vehicle.ray_pedal_control)
        || !matches!(spec.default, SettingValue::Number(_))
        || !(min..=max).contains(&value)
    {
        return None;
    }
    value.try_into().ok()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeSet;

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
