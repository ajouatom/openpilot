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
    assert_eq!(settings.preferences().unwrap().len(), 6);
    assert_eq!(
        WebSettings::validate_patch(&policy),
        Err(ReadError::InvalidPatch)
    );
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
