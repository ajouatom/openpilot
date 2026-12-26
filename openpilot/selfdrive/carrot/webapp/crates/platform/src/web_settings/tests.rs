use super::*;
use serde_json::json;

#[test]
fn policy_and_preferences_expose_disjoint_fields() {
    let settings = WebSettings(Map::new());
    assert_eq!(
        Value::Object(settings.update_policy().unwrap()),
        json!({"auto_update_git_pull": false, "auto_update_reboot": "off"})
    );
    let settings = WebSettings(Map::from_iter([
        ("auto_update_git_pull".into(), " YES ".into()),
        ("auto_update_reboot".into(), " PARK ".into()),
        ("web_language".into(), "ko".into()),
        ("private".into(), true.into()),
    ]));
    let policy = settings.update_policy().unwrap();
    assert_eq!(
        Value::Object(policy.clone()),
        json!({"auto_update_git_pull": true, "auto_update_reboot": "park"})
    );
    let preferences = settings.preferences().unwrap();
    assert!(!preferences.contains_key("private"));
    assert!(policy.keys().all(|key| !preferences.contains_key(key)));
    assert_eq!(
        WebSettings::validate_patch(&policy),
        Err(ReadError::InvalidPatch)
    );
}

#[test]
fn legacy_layout_normalizes_each_orientation_and_live_slot() {
    let raw = json!({
        "carrot_navi_horizontal_mode": " AREA_2 ",
        "carrot_navi_horizontal_area_1": " Navigation ",
        "carrot_navi_horizontal_area_2": "navigation",
        "carrot_navi_split_ratio": "0.325",
        "carrot_navi_vertical_mode": "bad",
        "carrot_navi_vertical_area_1": "mapbox",
        "carrot_navi_vertical_area_2": "mapbox",
        "carrot_navi_vertical_split_ratio": 0.68,
        "replay_hud_visible": false
    });
    let settings = WebSettings(raw.as_object().unwrap().clone());
    let values = settings.preferences().unwrap();
    assert_eq!(values["carrot_navi_horizontal_mode"], "area_2");
    assert_eq!(values["carrot_navi_horizontal_area_1"], "navigation");
    assert_eq!(values["carrot_navi_horizontal_area_2"], "vision");
    assert_eq!(values["carrot_navi_split_ratio"], "0.30");
    assert_eq!(values["carrot_navi_vertical_mode"], "area_1");
    assert_eq!(values["carrot_navi_vertical_area_1"], "vision");
    assert_eq!(values["carrot_navi_vertical_area_2"], "mapbox");
    assert_eq!(values["carrot_navi_vertical_split_ratio"], "0.70");
    assert_eq!(values["drive_hud_visible"], true);
}

#[test]
fn policy_writes_accept_only_canonical_values_for_the_selected_field() {
    for mode in ["off", "park", "disengaged"] {
        assert!(WebSettings::valid_policy_value(
            "auto_update_reboot",
            &json!(mode)
        ));
    }
    for (key, value) in [
        ("auto_update_git_pull", json!(1)),
        ("auto_update_reboot", json!(" PARK ")),
        ("auto_update_reboot", json!("unsafe")),
        ("web_language", json!("en")),
        ("private", json!(true)),
    ] {
        assert!(!WebSettings::valid_policy_value(key, &value));
    }
}
