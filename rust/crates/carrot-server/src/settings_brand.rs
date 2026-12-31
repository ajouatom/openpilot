//! Which settings do something on the car and device in use.
use crate::{
    json_fields::{array, field, fields, key, set},
    params::Backend,
    settings::Catalog,
    settings_menu::count_items,
    Error, Value,
};
use num_traits::ToPrimitive;

// opendbc HyundaiFlags.
const CANFD: u32 = 1 << 13;

#[derive(Default)]
pub struct Vehicle {
    pub brand: String,
    pub ray_pedal_control: bool,
    pub hda1_ccnc: bool,
    pub device: String,
    /// The new web draws the C3 screen on every device, with these settings.
    pub new_web: bool,
    /// What `cars` conditions ask about. None while the car is unknown.
    pub facts: Option<Vec<String>>,
    /// `keep_changed` settings with a value other than their default.
    pub changed: Vec<String>,
}

/// The car of the last drive: its brand and model, `canfd` (Hyundai), `angle`
/// steering, `long` (openpilot longitudinal), `pcm` cruise, `min_steer` speed
/// and `plan`: SpeedFromPCM (0 or 3) lets the planner's speed press the buttons
/// of the car's own cruise. None for a car that is not known or only watched.
pub(crate) fn facts(car_params: &[u8], speed_from_pcm: i64) -> Option<Vec<String>> {
    let reader =
        capnp::serialize::read_message(&mut std::io::Cursor::new(car_params), Default::default())
            .ok()?;
    let cp = reader
        .get_root::<openpilot_cereal::car_capnp::car_params::Reader<'_>>()
        .ok()?;
    let brand = cp.get_brand().ok()?.to_str().ok()?.trim().to_lowercase();
    if matches!(brand.as_str(), "" | "mock") || cp.get_dashcam_only() || cp.get_passive() {
        return None;
    }
    let angle = openpilot_cereal::car_capnp::car_params::SteerControlType::Angle;
    let (long, pcm) = (cp.get_openpilot_longitudinal_control(), cp.get_pcm_cruise());
    // controlsd hud.rs picks the speed, only these two brands press for it.
    let plan = pcm
        && !long
        && matches!(brand.as_str(), "hyundai" | "mazda")
        && !matches!(speed_from_pcm, 1 | 2);
    let mut facts: Vec<String> = [
        ("canfd", brand == "hyundai" && cp.get_flags() & CANFD != 0),
        ("angle", cp.get_steer_control_type().ok()? == angle),
        ("long", long),
        ("pcm", pcm),
        ("min_steer", cp.get_min_steer_speed() > 0.),
        ("plan", plan),
    ]
    .into_iter()
    .filter(|(_, holds)| *holds)
    .map(|(name, _)| name.to_owned())
    .collect();
    facts.push(cp.get_car_fingerprint().ok()?.to_string().ok()?);
    facts.push(brand);
    Some(facts)
}

impl Vehicle {
    pub(crate) fn current(params: &Backend, catalog: &Catalog) -> Result<Self, Error> {
        let mut changed = Vec::new();
        for (_, item) in fields(&catalog.by_name)? {
            if item.get("keep_changed").truth() {
                let name = item.get("name").string()?;
                let default = item.get("default");
                // As numbers: a BOOL parameter reads as true or false.
                if params.get(&name, default).int().ok() != default.int().ok() {
                    changed.push(name);
                }
            }
        }
        let speed_from_pcm = params
            .get("SpeedFromPCM", &Value::integer(2))
            .int()
            .ok()
            .and_then(|value| value.to_i64())
            .unwrap_or(2);
        Ok(Self {
            brand: params.vehicle_brand().trim().to_lowercase(),
            ray_pedal_control: params.ray_pedal_control(),
            hda1_ccnc: params.hda1_ccnc(),
            device: crate::params_http::device_type(),
            new_web: params.get("CarrotWebMode", &Value::integer(0)).number_eq(1),
            facts: params
                .native_params()
                .and_then(|params| params.get("CarParamsPersistent").ok().flatten())
                .and_then(|bytes| facts(&bytes, speed_from_pcm)),
            changed,
        })
    }

    /// True when the setting has no effect here. `cars` lists the cars that use
    /// it: any one line, and in a line every word (`!` before a word: not).
    fn unused(&self, item: &Value) -> Result<bool, Error> {
        let listed = |list: &str, value: &str| -> Result<bool, Error> {
            Ok(item.has(list)
                && array(item.get(list))?.iter().any(|name| {
                    name.string()
                        .is_ok_and(|n| n.trim().to_lowercase() == value)
                }))
        };
        let name = item.get("name").string()?;
        // The Ray EV Comma Pedal keeps adjustable speed PID gains.
        let ray_gain = self.brand == "hyundai"
            && self.ray_pedal_control
            && matches!(
                name.as_str(),
                "LongTuningKpV" | "LongTuningKiV" | "LongTuningKf"
            );
        let other_car = match &self.facts {
            Some(facts) if item.has("cars") => {
                let mut used = false;
                for line in array(item.get("cars"))? {
                    used |= line.string()?.split_whitespace().all(|word| {
                        let (word, wanted) =
                            word.strip_prefix('!').map_or((word, true), |w| (w, false));
                        facts.iter().any(|fact| fact == word) == wanted
                    });
                }
                !used
            }
            _ => false,
        };
        let unused = other_car
            || (!self.brand.is_empty() && listed("hidden_brands", &self.brand)? && !ray_gain)
            // joongyu01/carrot-wip-dev: also hidden while the car is unknown.
            || (item.get("visible_hda1").truth() && !self.hda1_ccnc)
            || (listed("hidden_devices", &self.device)?
                && !(self.new_web && item.get("new_web").truth()));
        Ok(unused && !self.changed.contains(&name))
    }
}

impl Catalog {
    /// The menu for one car and device. A setting without use there leaves its
    /// group and menu for `hidden`, where the web's search still finds it.
    pub fn for_vehicle(&self, vehicle: &Vehicle) -> Result<Self, Error> {
        let mut hidden = Vec::new();
        for (_, items) in fields(&self.groups)? {
            for item in array(items)? {
                if vehicle.unused(item)? {
                    hidden.push(item.clone());
                }
            }
        }
        if hidden.is_empty() {
            return Ok(self.clone());
        }
        let is_hidden = |name: &Value| hidden.iter().any(|item| item.get("name") == name);
        let mut result = self.clone();
        let mut orphans = Vec::new();
        if let Value::Object(groups) = &mut result.groups {
            for (_, items) in groups {
                let mut shown = array(items)?.clone();
                shown.retain(|item| !is_hidden(item.get("name")));
                for item in &mut shown {
                    // A setting this car uses does not go away with its parent.
                    if item.get("detail_parent").truth() && is_hidden(item.get("detail_parent")) {
                        set(item, "detail_parent", Value::Null)?;
                        orphans.push(item.clone());
                    }
                }
                *items = Value::Array(shown);
            }
        }
        for item in orphans {
            set(&mut result.by_name, &item.get("name").string()?, item)?;
        }
        let mut group_list = array(&result.groups_list)?.clone();
        for group in &mut group_list {
            let group_key = key(group.get("group"))?;
            let count = match field(fields(&result.groups)?, &group_key) {
                Some(items) => array(items)?
                    .iter()
                    .filter(|item| {
                        !item.get("detail_parent").truth() && !item.get("search_only").truth()
                    })
                    .count(),
                None => 0,
            };
            set(group, "count", Value::integer(count))?;
        }
        result.groups_list = Value::Array(group_list);
        if !matches!(result.categories, Value::Null) {
            let mut categories = array(&result.categories)?.clone();
            for category in &mut categories {
                let mut groups = array(category.get("groups"))?.clone();
                for group in &mut groups {
                    let mut section_list = array(group.get("sections"))?.clone();
                    for section in &mut section_list {
                        let items = array(section.get("items"))?
                            .iter()
                            .filter(|name| !is_hidden(name))
                            .cloned()
                            .collect();
                        set(section, "items", Value::Array(items))?;
                    }
                    section_list.retain(|section| section.get("items").truth());
                    let count = count_items(&section_list, &result.by_name)?;
                    set(group, "sections", Value::Array(section_list))?;
                    set(group, "count", Value::integer(count))?;
                }
                groups.retain(|group| group.get("count").truth());
                set(category, "groups", Value::Array(groups))?;
            }
            result.categories = Value::Array(categories);
        }
        result.hidden = Value::Array(hidden);
        Ok(result)
    }
}
