use serde::Serialize;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ColorMode {
    Default,
    Eco,
    Apply,
    Vehicle,
    External,
}
impl ColorMode {
    pub const fn code(self) -> u8 {
        match self {
            Self::Default => 0,
            Self::Eco => 1,
            Self::Apply => 2,
            Self::Vehicle => 3,
            Self::External => 4,
        }
    }
}
fn strip(value: &str) -> &str {
    value.trim_matches(|ch: char| ch.is_whitespace() || ('\u{1c}'..='\u{1f}').contains(&ch))
}
fn label(source: &str) -> String {
    match source {
        "atc" | "atc2" => "turn".into(),
        "hda" => "cam".into(),
        "hda_section" => "section".into(),
        "hda_bump" => "bump".into(),
        "hda_curve" => "curve".into(),
        "hda_ramp" => "ramp".into(),
        "hda_atc" => "atc".into(),
        "cam" | "section" | "bump" | "police" | "waze" | "road" | "route" | "school" | "gas"
        | "vturn" | "model" | "turn" => source.into(),
        _ => source.chars().take(8).collect(),
    }
}
/// `deceleration_source_presentation`; `vehicle_navi_active` is the stock
/// navigation being the active guide (available and no external navigation).
pub fn reason(source: &str, provider: &str, vehicle_navi_active: bool) -> (String, ColorMode) {
    let source = strip(source).to_lowercase();
    let (mut text, mode) = if source.is_empty() {
        ("apply".into(), ColorMode::Apply)
    } else if source == "gas" && vehicle_navi_active {
        ("gas".into(), ColorMode::Vehicle)
    } else if matches!(
        source.as_str(),
        "hda"
            | "hda_section"
            | "hda_bump"
            | "hda_curve"
            | "hda_ramp"
            | "hda_atc"
            | "school"
            | "cam:v"
            | "bump:v"
            | "curve:v"
            | "ramp:v"
            | "school:v"
    ) {
        (label(&source), ColorMode::Vehicle)
    } else if matches!(
        source.as_str(),
        "cam" | "section" | "bump" | "police" | "waze" | "road" | "atc" | "atc2" | "route"
    ) || source.ends_with(":n")
    {
        (
            label(source.strip_suffix(":n").unwrap_or(&source)),
            ColorMode::External,
        )
    } else if let Some(base) = source.strip_suffix(":v") {
        (
            label(base),
            if matches!(
                base,
                "cam" | "section" | "bump" | "curve" | "ramp" | "school"
            ) {
                ColorMode::Vehicle
            } else {
                ColorMode::Apply
            },
        )
    } else if let Some(base) = source.strip_suffix(":c") {
        (label(base), ColorMode::Apply)
    } else {
        (label(&source), ColorMode::Apply)
    };
    let prefix = match provider {
        "hda" => Some("HDA"),
        "naver_v1" => Some("N"),
        "tmap_legacy" => Some("T"),
        _ => None,
    };
    if let Some(prefix) = prefix {
        text = format!("{prefix} {text}");
    }
    (text, mode)
}
/// `format_vehicle_navi_junction`: the stock-navi fork/merge badge, or empty.
#[must_use]
pub fn vehicle_navi_junction(junction_type: u64, side: u64, distance_m: f64) -> String {
    let kind = match junction_type {
        1 => "FORK",
        2 => "MERGE",
        _ => return String::new(),
    };
    let rounded = if distance_m.is_finite() {
        distance_m.round_ties_even().max(0.0)
    } else {
        0.0
    };
    let distance = if rounded == 0.0 {
        "NOW".to_owned()
    } else {
        format!("{rounded:.0}m")
    };
    match side {
        1 => format!("<- {kind} {distance}"),
        2 => format!("{kind} -> {distance}"),
        _ => format!("{kind} {distance}"),
    }
}
pub struct Navigation<'a> {
    pub vehicle_available: bool,
    pub external_active: bool,
    pub owner: &'a str,
    pub lifecycle: &'a str,
}
impl Navigation<'_> {
    pub fn status(&self) -> Option<(&'static str, ColorMode)> {
        if !self.lifecycle.is_empty() {
            if self.lifecycle == "guiding" && !self.owner.is_empty() {
                return Some((
                    match self.owner {
                        "naver_v1" => "NAVER",
                        "tmap_legacy" => "TMAP",
                        _ => "NAVI",
                    },
                    ColorMode::External,
                ));
            }
            return self
                .vehicle_available
                .then_some(("vNAVI", ColorMode::Vehicle));
        }
        if self.external_active {
            Some(("NAVI", ColorMode::External))
        } else {
            self.vehicle_available
                .then_some(("vNAVI", ColorMode::Vehicle))
        }
    }
}
pub fn external_connected(remote: &str, connected: bool) -> bool {
    !strip(remote).is_empty() || connected
}
#[derive(Serialize)]
pub struct Override {
    pub active: bool,
    pub speed_kph: f64,
    pub label: String,
    pub speed_color_mode: u8,
    pub force_persist: bool,
}
pub struct SetSpeed<'a> {
    pub cruise_target: Option<f64>,
    pub desired_speed: Option<f64>,
    pub source: &'a str,
    pub provider: &'a str,
    pub set_speed_kph: f64,
    pub max_label: &'a str,
    pub vehicle_navi_active: bool,
}
impl SetSpeed<'_> {
    /// A live cruise target uses the same units as SET. Keep zero for a stop.
    pub fn plan_target(&self, active: bool) -> Option<f64> {
        self.cruise_target.filter(|target| {
            active
                && self.set_speed_kph > 0.
                && self.set_speed_kph < 255.
                && (0.0..255.0).contains(target)
        })
    }

    pub fn compute(&self) -> Override {
        if let Some(target) = self
            .cruise_target
            .filter(|target| *target > self.set_speed_kph + 0.5)
        {
            return Override {
                active: true,
                speed_kph: target,
                label: "eco".into(),
                speed_color_mode: ColorMode::Eco.code(),
                force_persist: true,
            };
        }
        if let Some(speed) = self
            .desired_speed
            .filter(|speed| *speed > 0.0 && *speed < 200.0 && *speed < self.set_speed_kph)
        {
            let (label, mode) = reason(self.source, self.provider, self.vehicle_navi_active);
            return Override {
                active: true,
                speed_kph: speed,
                label,
                speed_color_mode: mode.code(),
                force_persist: true,
            };
        }
        Override {
            active: false,
            speed_kph: self.set_speed_kph,
            label: self.max_label.into(),
            speed_color_mode: ColorMode::Default.code(),
            force_persist: false,
        }
    }
}

#[cfg(test)]
mod plan_target_tests {
    use super::SetSpeed;

    #[test]
    fn display_live_target_even_at_set_or_zero_and_never_substitute_desired_speed() {
        let mut speed = SetSpeed {
            cruise_target: Some(80.),
            desired_speed: Some(40.),
            source: "cam",
            provider: "",
            set_speed_kph: 80.,
            max_label: "MAX",
            vehicle_navi_active: false,
        };
        for target in [80., 46., 0., 82.] {
            speed.cruise_target = Some(target);
            assert_eq!(speed.plan_target(true), Some(target));
            assert_eq!(speed.plan_target(false), None);
        }
        for invalid in [None, Some(-1.), Some(255.), Some(f64::NAN)] {
            speed.cruise_target = invalid;
            assert_eq!(speed.plan_target(true), None);
        }
        speed.cruise_target = Some(50.);
        speed.set_speed_kph = 255.;
        assert_eq!(speed.plan_target(true), None);
    }
}
