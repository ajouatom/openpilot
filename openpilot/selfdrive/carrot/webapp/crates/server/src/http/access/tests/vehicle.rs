use super::*;
use crate::{
    http::{SettingsRoot, VEHICLE, router_with_services},
    jobs::JobStore,
};
use serde_json::json;
use std::fs;

const EV6: &str = "Kia EV6 (with HDA II) 2022-24";
const SONATA: &str = "Hyundai Sonata 2020-23";
const UNKNOWN: &str = "Unknown Model 2099";
const DASHCAM: &str = "Tesla Model X (with HW4) 2024";

fn patch(snapshot: &Value, name: &str) -> Request {
    let mut req = request(Method::PATCH, VEHICLE);
    req.headers_mut().insert(
        header::CONTENT_TYPE,
        HeaderValue::from_static("application/json"),
    );
    let body = json!({"name": name, "version": snapshot["version"]});
    *req.body_mut() = Body::from(body.to_string());
    req
}

#[tokio::test]
async fn vehicle_selection_requires_a_catalog_match_and_waits_for_the_new_fingerprint() {
    let root = std::env::temp_dir().join(format!("cw-vehicle-{}", getrandom::u64().unwrap()));
    let dir = root.join("d");
    fs::create_dir_all(&dir).unwrap();
    let selected = dir.join("CarSelected3");
    let fingerprint = dir.join("CarName");
    fs::write(&selected, "MOCK").unwrap();
    fs::write(&fingerprint, "HYUNDAI_SONATA").unwrap();
    fs::write(dir.join("SupportedCars"), format!("{EV6}\n")).unwrap();
    fs::write(
        dir.join("SupportedCars_other"),
        format!("{UNKNOWN}\n{EV6}\n"),
    )
    .unwrap();
    fs::write(dir.join("SupportedCars_tesla"), DASHCAM).unwrap();
    let app = |params| {
        router_with_services(
            access(),
            JobStore::memory(),
            None,
            Some(params),
            Default::default(),
        )
    };
    let trial = app(SettingsRoot::read_only(root.clone(), "d".into()).with_vehicle());
    let readonly = app(SettingsRoot::read_only(root.clone(), "d".into()));
    let read = || request(Method::GET, VEHICLE);
    let initial = send(&trial, read(), StatusCode::OK).await;
    assert!(initial["selected"].is_null());
    assert_eq!(initial["fingerprint"], "HYUNDAI_SONATA");
    assert!(initial["version"].is_string());
    let vehicles = initial["vehicles"].as_array().unwrap();
    let find = |name: &str| vehicles.iter().find(|v| v["name"] == name).unwrap();
    assert_eq!(find(EV6)["platform"], "KIA_EV6");
    assert!(find(UNKNOWN)["platform"].is_null());
    assert!(find(DASHCAM)["platform"].is_null());
    assert_eq!(vehicles.iter().filter(|v| v["name"] == EV6).count(), 1);
    let view = send(&readonly, read(), StatusCode::OK).await;
    assert!(view["version"].is_null());
    send(
        &readonly,
        patch(&initial, EV6),
        StatusCode::SERVICE_UNAVAILABLE,
    )
    .await;
    send(&trial, patch(&initial, UNKNOWN), StatusCode::BAD_REQUEST).await;
    send(&trial, patch(&initial, DASHCAM), StatusCode::BAD_REQUEST).await;
    assert_eq!(fs::read(&selected).unwrap(), b"MOCK");

    let saved = send(&trial, patch(&initial, EV6), StatusCode::OK).await;
    assert_eq!(saved["selected"], EV6);
    assert_eq!(saved["fingerprint"], "HYUNDAI_SONATA");
    assert_eq!(saved["restart_required"], true);
    assert_ne!(saved["version"], initial["version"]);
    assert_eq!(saved["vehicles"], initial["vehicles"]);
    send(&trial, patch(&initial, SONATA), StatusCode::CONFLICT).await;
    assert_eq!(fs::read_to_string(selected).unwrap(), EV6);
    assert_eq!(fs::read(&fingerprint).unwrap(), b"HYUNDAI_SONATA");
    assert_eq!(send(&trial, read(), StatusCode::OK).await, saved);

    // After restart, card supplies the fingerprint independently of the manual selection.
    fs::write(fingerprint, "KIA_EV6").unwrap();
    let active = send(&trial, read(), StatusCode::OK).await;
    assert_eq!(active["selected"], EV6);
    assert_eq!(active["fingerprint"], "KIA_EV6");
    assert_eq!(active["restart_required"], false);
    fs::remove_dir_all(root).unwrap();
}
