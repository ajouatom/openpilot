use super::{Map, ReadError, Value, WebSettings};

struct Layout {
    mode: &'static str,
    primary: &'static str,
    secondary: &'static str,
    ratio: &'static str,
    default_ratio: f64,
}

const LAYOUTS: [Layout; 2] = [
    Layout {
        mode: "carrot_navi_horizontal_mode",
        primary: "carrot_navi_horizontal_area_1",
        secondary: "carrot_navi_horizontal_area_2",
        ratio: "carrot_navi_split_ratio",
        default_ratio: 0.7,
    },
    Layout {
        mode: "carrot_navi_vertical_mode",
        primary: "carrot_navi_vertical_area_1",
        secondary: "carrot_navi_vertical_area_2",
        ratio: "carrot_navi_vertical_split_ratio",
        default_ratio: 0.5,
    },
];

impl WebSettings {
    // A missing file defaults to full vision. An existing file lacking a
    // mode predates this setting and must retain split for that orientation.
    pub(super) fn fresh() -> Self {
        Self(Map::from_iter(
            LAYOUTS.map(|layout| (layout.mode.into(), "area_1".into())),
        ))
    }

    pub(super) fn add_layout_fields(&self, values: &mut Map<String, Value>) {
        for layout in LAYOUTS {
            let mode = self
                .choice(layout.mode, &["split", "area_1", "area_2"])
                .unwrap_or_else(|_| "area_1".into());
            // Live slots from drive/core/content_catalog.json.
            let primary = self
                .choice(layout.primary, &["vision", "navigation", "drive_insights"])
                .unwrap_or_else(|_| "vision".into());
            let secondary = self
                .choice(
                    layout.secondary,
                    &["navigation", "vision", "drive_insights", "mapbox"],
                )
                .unwrap_or_else(|_| "navigation".into());
            let ratio = match self.0.get(layout.ratio) {
                Some(Value::String(text)) => text.trim().parse::<f64>().ok(),
                Some(Value::Bool(flag)) => Some(f64::from(u8::from(*flag))),
                Some(number) => number.as_f64(),
                None => None,
            }
            .unwrap_or(layout.default_ratio);
            // Match Python round(ratio / 0.05), including ties to even.
            let ratio = if ratio.is_nan() {
                0.3
            } else {
                ratio.clamp(0.3, 0.7)
            };
            let ratio = (ratio / 0.05).round_ties_even() * 0.05;
            values.insert(layout.mode.into(), mode.into());
            values.insert(layout.primary.into(), primary.into());
            values.insert(layout.secondary.into(), secondary.into());
            values.insert(layout.ratio.into(), format!("{ratio:.2}").into());
        }
    }
}

pub(super) fn resolve_duplicates(values: &mut Map<String, Value>) {
    for layout in LAYOUTS {
        if values[layout.primary] == values[layout.secondary] {
            let fallback = if values[layout.primary] == "navigation" {
                "vision"
            } else {
                "navigation"
            };
            values.insert(layout.secondary.into(), fallback.into());
        }
    }
}

pub(super) fn validate_pairs(values: &Map<String, Value>) -> Result<(), ReadError> {
    for layout in LAYOUTS {
        if let Some(primary) = values.get(layout.primary)
            && values.get(layout.secondary) == Some(primary)
        {
            return Err(ReadError::InvalidPatch);
        }
    }
    Ok(())
}
