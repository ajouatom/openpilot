use super::*;
use crate::http::{
    CAPABILITIES, HostSources, SettingsRoot, UPLOAD_PREFERENCE, router_with_sources,
};
use crate::jobs::JobStore;
use serde_json::json;
use std::fs;

#[tokio::test]
async fn upload_reset_requires_preference_writes_and_clears_both_keys_without_disclosing_them() {
    let root = std::env::temp_dir().join(format!("cw-upload-{}", getrandom::u64().unwrap()));
    fs::create_dir(&root).unwrap();
    let path = root.join("state/web_settings.json");
    let read = || request(Method::GET, UPLOAD_PREFERENCE);
    let reset = || request(Method::DELETE, UPLOAD_PREFERENCE);
    let host = |write_preferences| {
        router_with_sources(
            access(),
            JobStore::memory(),
            Some(root.clone()),
            SettingsRoot::read_only(root.clone(), "d".into()),
            Default::default(),
            HostSources {
                write_preferences,
                ..Default::default()
            },
        )
    };
    let reader = host(false);
    let writer = host(true);
    let standalone = router(access());
    for (app, reads, writes) in [
        (&standalone, false, false),
        (&reader, true, false),
        (&writer, true, true),
    ] {
        let caps = send(app, request(Method::GET, CAPABILITIES), StatusCode::OK).await;
        let names = caps["supported_features"].as_array().unwrap();
        assert_eq!(names.contains(&json!("read_upload_preference")), reads);
        assert_eq!(names.contains(&json!("reset_upload_preference")), writes);
    }
    send(&standalone, read(), StatusCode::SERVICE_UNAVAILABLE).await;
    assert_eq!(
        send(&reader, read(), StatusCode::OK).await,
        json!({"stored":false})
    );
    send(&writer, reset(), StatusCode::NO_CONTENT).await;
    assert!(!root.join("state").exists());
    fs::create_dir(root.join("state")).unwrap();
    let keep = r#""future":{"raw": 1.234567890123456789},"web_language":"ko""#;
    for (keys, stored) in [
        (r#""web_upload_url":"https://private.invalid""#, true),
        (r#""toss_upload_url":"legacy""#, true),
        (r#""web_upload_url":" ","toss_upload_url":"stale""#, true),
        (r#""web_upload_url":null"#, true),
        (r#""toss_upload_url":42"#, true),
        (r#""web_upload_url":"\t","toss_upload_url":"""#, false),
    ] {
        let original = format!("{{{keys},{keep}}}");
        fs::write(&path, &original).unwrap();
        assert_eq!(
            send(&reader, read(), StatusCode::OK).await,
            json!({"stored":stored})
        );
        send(&reader, reset(), StatusCode::SERVICE_UNAVAILABLE).await;
        assert_eq!(fs::read_to_string(&path).unwrap(), original);
        send(&writer, reset(), StatusCode::NO_CONTENT).await;
        assert_eq!(fs::read_to_string(&path).unwrap(), format!("{{{keep}}}"));
        assert_eq!(
            send(&reader, read(), StatusCode::OK).await,
            json!({"stored":false})
        );
    }
    let untouched = format!("{{ {keep} }}\n");
    fs::write(&path, &untouched).unwrap();
    send(&writer, reset(), StatusCode::NO_CONTENT).await;
    assert_eq!(fs::read_to_string(&path).unwrap(), untouched);
    let duplicate = r#"{"web_upload_url":"a","web_upload_url":"b"}"#;
    fs::write(&path, duplicate).unwrap();
    send(&writer, reset(), StatusCode::SERVICE_UNAVAILABLE).await;
    assert_eq!(fs::read_to_string(&path).unwrap(), duplicate);
    fs::remove_dir_all(root).unwrap();
}
