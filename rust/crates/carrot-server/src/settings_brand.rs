use crate::{
    json_fields::{array, field, fields, key, set},
    settings::Catalog,
    settings_menu::count_items,
    Error, Value,
};

impl Catalog {
    pub fn for_brand(
        &self,
        brand: &str,
        ray_pedal_control: bool,
        hda1_ccnc: bool,
        device: &str,
    ) -> Result<Self, Error> {
        let brand = brand.trim().to_lowercase();
        let mut hidden = Vec::new();
        if !brand.is_empty() {
            for (_, items) in fields(&self.groups)? {
                for item in array(items)? {
                    if !item.has("hidden_brands") {
                        continue;
                    }
                    for candidate in array(item.get("hidden_brands"))? {
                        if candidate.string()?.trim().to_lowercase() == brand {
                            hidden.push(item.get("name").py_string()?);
                            break;
                        }
                    }
                }
            }
        }
        // The Ray EV Comma Pedal keeps adjustable speed PID gains.
        if brand == "hyundai" && ray_pedal_control {
            hidden.retain(|name| {
                !["LongTuningKpV", "LongTuningKiV", "LongTuningKf"]
                    .iter()
                    .any(|gain| *name == Value::text(gain))
            });
        }
        // visible_hda1 (joongyu01/carrot-wip-dev): an HDA1 CCNC-only setting is
        // listed only on such a car and stays hidden while the car is unknown.
        if !hda1_ccnc {
            for (_, items) in fields(&self.groups)? {
                for item in array(items)? {
                    if item.get("visible_hda1").truth() {
                        hidden.push(item.get("name").py_string()?);
                    }
                }
            }
        }
        // hidden_devices (joongyu01): neither this device's screen nor this web
        // uses the setting. The new web has its own menu and does not read it.
        for (_, items) in fields(&self.groups)? {
            for item in array(items)? {
                if item.has("hidden_devices")
                    && array(item.get("hidden_devices"))?
                        .iter()
                        .any(|name| name.text_eq(device))
                {
                    hidden.push(item.get("name").py_string()?);
                }
            }
        }
        if hidden.is_empty() {
            return Ok(self.clone());
        }
        let mut result = self.clone();
        if let Value::Object(groups) = &mut result.groups {
            for (_, items) in groups {
                *items = Value::Array(
                    array(items)?
                        .iter()
                        .filter(|item| !hidden.contains(item.get("name")))
                        .cloned()
                        .collect(),
                );
            }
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
                            .filter(|name| !hidden.contains(name))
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
        Ok(result)
    }
}
