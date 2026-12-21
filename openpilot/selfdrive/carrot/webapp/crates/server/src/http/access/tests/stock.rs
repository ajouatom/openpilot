use super::*;
use crate::{
    http::{HostSources, NetworkSource, SettingsRoot, router_with_sources},
    jobs::JobStore,
};
use carrot_platform::TrainingGuide;
use carrot_protocol::stock::{StockNetwork, WifiNetwork};
use serde_json::json;
use std::{fs, path::PathBuf};

const SETTINGS: &str = "/api/v1/device/settings";
const NETWORK: &str = "/api/v1/device/network";

struct Fixture(PathBuf);

impl Fixture {
    fn new() -> Self {
        let root = std::env::temp_dir().join(format!("cw-stock-{}", getrandom::u64().unwrap()));
        let dir = root.join("d");
        fs::create_dir_all(&dir).unwrap();
        for (key, value) in [
            ("DongleId", "test-dongle"),
            ("Version", "1.2.3"),
            ("IsMetric", "1"),
            ("IsOffroad", "1"),
            ("AdbEnabled", "0"),
            ("GithubSshKeys", "private-fixture"),
        ] {
            fs::write(dir.join(key), value).unwrap();
        }
        Self(root)
    }

    fn app(&self, state: VehicleState, trial: bool, sources: HostSources) -> Router {
        let params = if trial {
            SettingsRoot::StockTrial(self.0.clone(), "d".into())
        } else {
            SettingsRoot::ReadOnly(self.0.clone(), "d".into())
        };
        router_with_sources(
            access().with_vehicle_state(move || state),
            JobStore::memory(),
            Some(self.0.clone()),
            params,
            Default::default(),
            sources,
        )
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        fs::remove_dir_all(&self.0).unwrap();
    }
}

async fn read(app: &Router) -> Value {
    send(app, request(Method::GET, SETTINGS), StatusCode::OK).await
}

fn control<'a>(data: &'a Value, key: &str) -> &'a Value {
    data["controls"]
        .as_array()
        .unwrap()
        .iter()
        .find(|item| item["key"] == key)
        .unwrap()
}

fn patch(item: &Value, value: &str, confirmed: bool) -> Request {
    let mut req = request(Method::PATCH, SETTINGS);
    req.headers_mut().insert(
        header::CONTENT_TYPE,
        HeaderValue::from_static("application/json"),
    );
    let body = json!({
        "key": item["key"], "value": value, "version": item["version"], "confirmed": confirmed
    });
    *req.body_mut() = Body::from(body.to_string());
    req
}

#[tokio::test]
async fn stock_writes_require_a_parked_trial_and_a_fresh_version() {
    let f = Fixture::new();
    let trial = f.app(VehicleState::Parked, true, Default::default());
    let initial = read(&trial).await;
    let metric = control(&initial, "IsMetric");
    assert_eq!(metric["value"], "1");
    assert_eq!(metric["writable"], true);
    assert!(metric["version"].is_string());
    for (state, enabled, status) in [
        (VehicleState::Parked, false, StatusCode::SERVICE_UNAVAILABLE),
        (VehicleState::Moving, true, StatusCode::FORBIDDEN),
        (VehicleState::Unknown, true, StatusCode::FORBIDDEN),
    ] {
        let app = f.app(state, enabled, Default::default());
        let snapshot = read(&app).await;
        let blocked = control(&snapshot, "IsMetric");
        assert_eq!(blocked["writable"], false);
        assert!(blocked["version"].is_null());
        send(&app, patch(metric, "0", false), status).await;
    }
    let file = f.0.join("d/IsMetric");
    assert_eq!(fs::read(&file).unwrap(), b"1");
    let saved = send(&trial, patch(metric, "0", false), StatusCode::OK).await;
    assert_eq!(saved["value"], "0");
    assert_ne!(saved["version"], metric["version"]);
    send(&trial, patch(metric, "1", false), StatusCode::CONFLICT).await;
    assert_eq!(fs::read(&file).unwrap(), b"0");
    let after = read(&trial).await;
    let current = control(&after, "IsMetric");
    assert_eq!(current, &saved);
    send(&trial, patch(current, "1", false), StatusCode::OK).await;
    assert_eq!(fs::read(file).unwrap(), b"1");
}

#[tokio::test]
async fn enabling_adb_requires_confirmation_and_rechecks_offroad_state() {
    let f = Fixture::new();
    let app = f.app(VehicleState::Parked, true, Default::default());
    let snapshot = read(&app).await;
    let adb = control(&snapshot, "AdbEnabled");
    assert_eq!(adb["confirm"], true);
    let offroad = f.0.join("d/IsOffroad");
    let file = f.0.join("d/AdbEnabled");
    send(&app, patch(adb, "1", false), StatusCode::FORBIDDEN).await;
    fs::write(&offroad, "0").unwrap();
    send(&app, patch(adb, "1", true), StatusCode::FORBIDDEN).await;
    assert_eq!(fs::read(&file).unwrap(), b"0");
    fs::write(offroad, "1").unwrap();
    let saved = send(&app, patch(adb, "1", true), StatusCode::OK).await;
    assert_eq!(saved["confirm"], false);
    assert_eq!(fs::read(file).unwrap(), b"1");
}

#[tokio::test]
async fn stock_reads_limit_params_and_serve_host_network_and_one_based_guide_pages() {
    let f = Fixture::new();
    let training = f.0.join("training");
    fs::create_dir(&training).unwrap();
    let pages = [b"\x89PNG\r\n\x1a\nfirst", b"\x89PNG\r\n\x1a\nfinal"];
    for (index, bytes) in pages.iter().enumerate() {
        fs::write(training.join(format!("step{index}.png")), bytes).unwrap();
    }
    let network = StockNetwork {
        ipv4: Some("192.0.2.12".into()),
        networks: vec![WifiNetwork {
            ssid: "Test WiFi".into(),
            connected: true,
            security: "WPA2".into(),
            signal: Some(82),
        }],
    };
    let expected = json!(network);
    let sources = HostSources {
        guide: Some(TrainingGuide::open(&training).unwrap()),
        network: Some(NetworkSource::fixture(network)),
        ..Default::default()
    };
    let app = f.app(VehicleState::Parked, false, sources);
    let data = read(&app).await;
    assert_eq!(data["identity"]["DongleId"], "test-dongle");
    assert_eq!(data["software"]["Version"], "1.2.3");
    assert!(!data.to_string().contains("private-fixture"));
    assert_eq!(data["guide_pages"], 2);
    assert_eq!(
        send(&app, request(Method::GET, NETWORK), StatusCode::OK).await,
        expected
    );
    let page = |n| request(Method::GET, &format!("/api/v1/device/guide/{n}"));
    for (n, bytes) in [(1, pages[0]), (2, pages[1])] {
        let response = app.clone().oneshot(page(n)).await.unwrap();
        assert_eq!(response.status(), StatusCode::OK);
        assert_eq!(response.headers()[header::CONTENT_TYPE], "image/png");
        let body = to_bytes(response.into_body(), 1024).await.unwrap();
        assert_eq!(&body[..], bytes);
    }
    for n in [0, 3] {
        send(&app, page(n), StatusCode::NOT_FOUND).await;
    }
}
