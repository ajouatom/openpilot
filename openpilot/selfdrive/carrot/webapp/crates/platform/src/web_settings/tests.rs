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
fn policy_write_requires_both_canonical_fields() {
    for mode in ["off", "park", "disengaged"] {
        let patch = json!({"auto_update_git_pull": true, "auto_update_reboot": mode});
        assert_eq!(
            WebSettings::validate_update_policy(patch.as_object().unwrap()),
            Ok(())
        );
    }
    for patch in [
        json!({"auto_update_git_pull": false}),
        json!({"auto_update_reboot": "park"}),
        json!({"auto_update_git_pull": 1, "auto_update_reboot": "park"}),
        json!({"auto_update_git_pull": true, "auto_update_reboot": " PARK "}),
        json!({"auto_update_git_pull": true, "auto_update_reboot": "unsafe"}),
        json!({"auto_update_git_pull": false, "auto_update_reboot": "off", "web_language": "en"}),
    ] {
        assert_eq!(
            WebSettings::validate_update_policy(patch.as_object().unwrap()),
            Err(ReadError::InvalidPatch)
        );
    }
}
