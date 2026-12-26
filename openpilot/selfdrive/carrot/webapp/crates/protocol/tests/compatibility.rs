use carrot_protocol::ApiError;
use serde_json::{Value, json};

#[test]
fn legacy_failures_round_trip_without_free_form_diagnostics() {
    let cases: Vec<Value> =
        serde_json::from_str(include_str!("../../../schemas/fixtures/legacy-http.json")).unwrap();
    for case in cases {
        let mut expected = case["expected"].clone();
        if expected.get("code").is_none() {
            assert_eq!(case["status"], 200);
            assert_eq!(case["response"]["ok"], true);
            continue;
        }
        expected["type"] = json!("about:blank");
        expected["status"] = case["status"].clone();
        expected["title"] = json!("Test failure");
        expected["request_id"] = json!("23");
        let error: ApiError = serde_json::from_value(expected.clone()).unwrap();
        assert_eq!(
            serde_json::to_value(error).unwrap(),
            expected,
            "{}",
            case["path"]
        );
    }
}
