use model::SpeedOverrideKind as Kind;

/// `carrot/deceleration_source.py` `deceleration_source_presentation`.
/// 무엇 때문에 느리게 가는지 짧은 이름과 색 종류로 바꾼다.
pub(crate) fn present(source: &str, vehicle_navi: bool, label: &mut String) -> Kind {
    label.clear();
    label.extend(source.trim().chars().flat_map(char::to_lowercase));
    if label.is_empty() {
        label.push_str("apply");
        return Kind::Slowdown;
    }
    let kind = kind(label, vehicle_navi);
    if kind != Kind::VehicleNavi || label != "gas" {
        name_reason(label);
    }
    kind
}

fn kind(source: &str, vehicle_navi: bool) -> Kind {
    let from_vehicle = matches!(
        source,
        "hda" | "hda_section" | "hda_bump" | "hda_curve" | "hda_ramp" | "hda_atc" | "school"
    );
    let from_outside =
        matches!(source, "cam" | "section" | "bump" | "police" | "waze" | "road" | "atc" | "atc2" | "route");
    let marked_vehicle =
        matches!(source.strip_suffix(":v"), Some("cam" | "section" | "bump" | "curve" | "ramp" | "school"));
    if (source == "gas" && vehicle_navi) || from_vehicle || marked_vehicle {
        Kind::VehicleNavi
    } else if from_outside || source.ends_with(":n") {
        Kind::ExternalNavi
    } else {
        Kind::Slowdown
    }
}

/// `carrot/deceleration_source.py` `DECELERATION_SOURCE_LABELS`. 모르는 이름은 여덟 글자까지만 적는다.
fn name_reason(label: &mut String) {
    let base = [":n", ":v", ":c"].iter().find_map(|mark| label.strip_suffix(mark)).unwrap_or(label);
    let name = match base {
        "atc" | "atc2" => "turn",
        "hda" => "cam",
        "hda_section" => "section",
        "hda_bump" => "bump",
        "hda_curve" => "curve",
        "hda_ramp" => "ramp",
        "hda_atc" => "atc",
        _ => {
            let end = base.char_indices().nth(8).map_or(base.len(), |(at, _)| at);
            label.truncate(end);
            return;
        }
    };
    label.clear();
    label.push_str(name);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn shown(source: &str, vehicle_navi: bool) -> (String, Kind) {
        let mut label = String::new();
        let kind = present(source, vehicle_navi, &mut label);
        (label, kind)
    }

    #[test]
    fn follows_the_legacy_table() {
        let cases = [
            ("", false, "apply", Kind::Slowdown),
            (" GAS ", true, "gas", Kind::VehicleNavi),
            ("gas", false, "gas", Kind::Slowdown),
            ("hda_curve", false, "curve", Kind::VehicleNavi),
            ("hda_atc", false, "atc", Kind::VehicleNavi),
            ("cam:v", false, "cam", Kind::VehicleNavi),
            ("section:v", false, "section", Kind::VehicleNavi),
            ("turn:v", false, "turn", Kind::Slowdown),
            ("atc", false, "turn", Kind::ExternalNavi),
            ("atc2", false, "turn", Kind::ExternalNavi),
            ("curve:n", false, "curve", Kind::ExternalNavi),
            ("cam:c", false, "cam", Kind::Slowdown),
            ("vturn", false, "vturn", Kind::Slowdown),
            ("somethinglong", false, "somethin", Kind::Slowdown),
        ];
        for (source, navi, label, kind) in cases {
            assert_eq!(shown(source, navi), (label.to_owned(), kind), "{source}");
        }
    }
}
