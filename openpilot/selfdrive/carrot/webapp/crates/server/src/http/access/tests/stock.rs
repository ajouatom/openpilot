use super::*;
use crate::{
    http::{HostSources, NetworkSource, SettingsRoot, router_with_services, router_with_sources},
    jobs::JobStore,
    system::SystemSource,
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
            ("DevicePosition", "> 0.3°"),
            ("IsMetric", "1"),
            ("AdbEnabled", "0"),
            ("GithubSshKeys", "private-fixture"),
        ] {
            fs::write(dir.join(key), value).unwrap();
        }
        Self(root)
    }

    fn app(&self, trial: bool, sources: HostSources) -> Router {
        let params = if trial {
            SettingsRoot::read_only(self.0.clone(), "d".into()).with_stock()
        } else {
            SettingsRoot::read_only(self.0.clone(), "d".into())
        };
        router_with_sources(
            access(),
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
async fn metric_writes_require_a_trial_and_fresh_version_without_vehicle_state() {
    let f = Fixture::new();
    let trial = f.app(true, Default::default());
    let initial = read(&trial).await;
    let metric = control(&initial, "IsMetric");
    assert_eq!(metric["value"], "1");
    assert_eq!(metric["writable"], true);
    assert!(metric["version"].is_string());
    let readonly = f.app(false, Default::default());
    let snapshot = read(&readonly).await;
    let blocked = control(&snapshot, "IsMetric");
    assert_eq!(blocked["writable"], false);
    assert!(blocked["version"].is_null());
    send(
        &readonly,
        patch(metric, "0", false),
        StatusCode::SERVICE_UNAVAILABLE,
    )
    .await;
    let file = f.0.join("d/IsMetric");
    assert_eq!(fs::read(&file).unwrap(), b"1");
    let saved = send(&trial, patch(metric, "0", false), StatusCode::OK).await;
    assert_eq!(saved["value"], "0");
    assert_ne!(saved["version"], metric["version"]);
    send(&trial, patch(metric, "1", false), StatusCode::CONFLICT).await;
    assert_eq!(fs::read(&file).unwrap(), b"0");
    fs::write(f.0.join("d/IsOffroad"), "0").unwrap();
    let after = read(&trial).await;
    let current = control(&after, "IsMetric");
    assert_eq!(current, &saved);
    send(&trial, patch(current, "1", false), StatusCode::OK).await;
    assert_eq!(fs::read(file).unwrap(), b"1");
}

#[tokio::test]
async fn enabling_adb_requires_confirmation_even_when_onroad() {
    let f = Fixture::new();
    for (key, value) in [("IsOffroad", "0"), ("IsOnroad", "1"), ("IsEngaged", "1")] {
        fs::write(f.0.join("d").join(key), value).unwrap();
    }
    let app = f.app(true, Default::default());
    let snapshot = read(&app).await;
    let adb = control(&snapshot, "AdbEnabled");
    assert_eq!(adb["writable"], true);
    assert_eq!(adb["confirm"], true);
    let file = f.0.join("d/AdbEnabled");
    send(&app, patch(adb, "1", false), StatusCode::FORBIDDEN).await;
    assert_eq!(fs::read(&file).unwrap(), b"0");
    let saved = send(&app, patch(adb, "1", true), StatusCode::OK).await;
    assert_eq!(saved["confirm"], false);
    assert_eq!(fs::read(file).unwrap(), b"1");
}

#[tokio::test]
async fn stock_identity_uses_the_configured_hardware_model_over_a_stale_param() {
    let f = Fixture::new();
    fs::write(f.0.join("d/DeviceType"), "tici").unwrap();
    let params_only = f.app(false, Default::default());
    assert_eq!(read(&params_only).await["identity"]["DeviceType"], "tici");

    let params = SettingsRoot::read_only(f.0.clone(), "d".into()).with_device_identity(f.0.clone());
    let app = router_with_services(
        access(),
        JobStore::memory(),
        Some(f.0.clone()),
        Some(params),
        Default::default(),
    );
    assert!(read(&app).await["identity"].get("DeviceType").is_none());
    let tree = f.0.join("sys/firmware/devicetree/base");
    fs::create_dir_all(&tree).unwrap();
    fs::write(tree.join("model"), "comma mici\0").unwrap();
    let snapshot = read(&app).await;
    assert_eq!(snapshot["identity"]["DeviceType"], "mici");
    assert_eq!(control(&snapshot, "IsMetric")["writable"], false);
    let full = f.app(
        false,
        HostSources {
            system: Some(SystemSource::new(
                &f.0,
                &f.0.join("models"),
                &f.0.join("catalog"),
            )),
            ..Default::default()
        },
    );
    assert_eq!(read(&full).await["identity"]["DeviceType"], "mici");
    fs::remove_file(f.0.join("d/DeviceType")).unwrap();
    fs::write(tree.join("model"), "comma tici\0").unwrap();
    assert_eq!(read(&app).await["identity"]["DeviceType"], "tici");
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
        ..Default::default()
    };
    let sources = HostSources {
        guide: Some(TrainingGuide::open(&training).unwrap()),
        network: Some(NetworkSource::fixture(network)),
        ..Default::default()
    };
    let app = f.app(false, sources);
    let data = read(&app).await;
    assert_eq!(data["identity"]["DongleId"], "test-dongle");
    assert_eq!(data["identity"]["DevicePosition"], "> 0.3°");
    assert_eq!(data["software"]["Version"], "1.2.3");
    assert!(!data.to_string().contains("private-fixture"));
    assert_eq!(data["guide_pages"], 2);
    let unknown = send(&app, request(Method::GET, NETWORK), StatusCode::OK).await;
    assert_eq!(unknown["ipv4"], "192.0.2.12");
    assert_eq!(unknown["networks"][0]["ssid"], "Test WiFi");
    // A choice that was never saved is unknown, not off. Only the APN has a default.
    for key in ["sim_state", "hotspot", "roaming", "metered"] {
        assert!(unknown[key].is_null(), "{key}");
    }
    assert_eq!(unknown["apn"], "");
    for (key, value) in [
        ("HotspotOnBoot", "2"),
        ("GsmRoaming", "0"),
        ("GsmMetered", "1"),
        ("GsmApn", "carrier.example"),
    ] {
        fs::write(f.0.join("d").join(key), value).unwrap();
    }
    let before: Vec<_> = fs::read_dir(f.0.join("d")).unwrap().collect();
    for method in [Method::GET, Method::POST] {
        let data = send(&app, request(method, NETWORK), StatusCode::OK).await;
        assert_eq!(data["hotspot"], true);
        assert_eq!(data["roaming"], false);
        assert_eq!(data["metered"], true);
        assert_eq!(data["apn"], "carrier.example");
    }
    assert_eq!(before.len(), fs::read_dir(f.0.join("d")).unwrap().count());
    fs::write(f.0.join("d/GsmApn"), "bad\nvalue").unwrap();
    fs::write(f.0.join("d/GsmRoaming"), "yes").unwrap();
    let invalid = send(&app, request(Method::GET, NETWORK), StatusCode::OK).await;
    assert!(invalid["apn"].is_null() && invalid["roaming"].is_null());
    let page = |n| request(Method::GET, &format!("/api/v1/device/guide/{n}"));
    for (n, bytes) in [("1", pages[0]), ("%32", pages[1])] {
        let response = app.clone().oneshot(page(n)).await.unwrap();
        assert_eq!(response.status(), StatusCode::OK);
        assert!(!response.headers()["x-request-id"].is_empty());
        assert_eq!(response.headers()[header::CONTENT_TYPE], "image/png");
        assert_eq!(
            response.headers()[header::CONTENT_LENGTH],
            bytes.len().to_string()
        );
        let body = to_bytes(response.into_body(), 1024).await.unwrap();
        assert_eq!(&body[..], bytes);
    }
    // Startup validation must not authorize unrelated data swapped in later.
    fs::write(training.join("step0.png"), b"not a PNG").unwrap();
    send(&app, page("1"), StatusCode::SERVICE_UNAVAILABLE).await;
    for n in ["0", "3"] {
        send(&app, page(n), StatusCode::NOT_FOUND).await;
    }
}

#[cfg(feature = "openapi")]
#[test]
fn guide_contract_describes_raw_png_and_problem_json() {
    use crate::http::{ApiDoc, GUIDE_PAGE};
    use utoipa::OpenApi;
    let doc = serde_json::to_value(ApiDoc::openapi()).unwrap();
    let responses = &doc["paths"][GUIDE_PAGE]["get"]["responses"];
    assert_eq!(
        responses["200"]["content"]["image/png"]["schema"],
        json!({"type": "string", "format": "binary"})
    );
    assert_eq!(
        responses["default"]["content"]["application/problem+json"]["schema"]["$ref"],
        "#/components/schemas/ApiError"
    );
}
