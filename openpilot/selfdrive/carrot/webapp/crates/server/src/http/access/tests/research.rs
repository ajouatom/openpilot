//! Consent and export rules of the voluntary steering study, with a stand-in exporter.
use super::*;
use crate::{
    http::{
        CAPABILITIES, HostSources, Research, SETTING_VALUE, SETTINGS, STEERING_SUMMARY,
        SettingsRoot, router_with_sources,
    },
    jobs::JobStore,
};
use axum::extract::ConnectInfo;
use serde_json::json;
use std::{fs, net::SocketAddr, path::PathBuf};

const MODE: &str = "CarrotResearchMode";
const NEAR: &str = "192.168.0.7:50000";
const FAR: &str = "203.0.113.7:50000";
const EXPORTER: &str = r#"
import json, os
print('library noise')
def export_summary(root):
  if root != 'study':
    raise ValueError(root)
  if os.path.exists('withdraw'):
    with open('../d/CarrotResearchMode', 'w') as out:
      out.write('0')
  with open('summary.json') as source:
    return json.load(source)
"#;

struct Fixture(PathBuf);

impl Drop for Fixture {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

impl Fixture {
    fn new() -> Self {
        let root = std::env::temp_dir().join(format!("cw-study-{}", getrandom::u64().unwrap()));
        let modules = root.join("checkout/openpilot/selfdrive/modeld");
        fs::create_dir_all(&modules).unwrap();
        fs::create_dir(root.join("d")).unwrap();
        fs::write(modules.join("steering_research.py"), "ROOT = 'study'\n").unwrap();
        fs::write(modules.join("steering_summary.py"), EXPORTER).unwrap();
        let fixture = Self(root);
        fixture.put("IsMetric", "1");
        fixture.put(MODE, "0");
        fixture
    }

    fn put(&self, key: &str, value: &str) {
        fs::write(self.0.join("d").join(key), value).unwrap();
    }

    fn mode(&self) -> String {
        fs::read_to_string(self.0.join("d").join(MODE)).unwrap()
    }

    fn summary(&self, value: &Value) {
        fs::write(self.0.join("checkout/summary.json"), value.to_string()).unwrap();
    }

    fn app(&self, research: bool) -> Router {
        router_with_sources(
            access(),
            JobStore::memory(),
            None,
            SettingsRoot::read_only(self.0.clone(), "d".into()).with_settings(),
            Default::default(),
            HostSources {
                research: research
                    .then(|| Research::new("/usr/bin/python3".into(), self.0.join("checkout"))),
                ..Default::default()
            },
        )
    }
}

fn from(mut request: Request, peer: &str) -> Request {
    let peer: SocketAddr = peer.parse().unwrap();
    request.extensions_mut().insert(ConnectInfo(peer));
    request
}

fn forwarded(mut request: Request, header: &'static str) -> Request {
    let value = HeaderValue::from_static("10.0.0.3");
    request.headers_mut().insert(header, value);
    request
}

fn export() -> Request {
    from(request(Method::POST, STEERING_SUMMARY), NEAR)
}

#[tokio::test]
#[ignore = "this branch has no CarrotResearchMode setting"]
async fn only_a_direct_local_action_turns_research_on() {
    let f = Fixture::new();
    let app = f.app(false);
    let set = |value: i64, version: &Value, source: Option<&str>| {
        let mut body = json!({ "name": MODE, "value": value, "expected_version": version });
        if let Some(source) = source {
            body["source"] = source.into();
        }
        let mut req = request(Method::PATCH, SETTING_VALUE);
        let json = HeaderValue::from_static("application/json");
        req.headers_mut().insert(header::CONTENT_TYPE, json);
        *req.body_mut() = Body::from(body.to_string());
        req
    };
    let snapshot = send(&app, request(Method::GET, SETTINGS), StatusCode::OK).await;
    let version = &snapshot["versions"][MODE];
    assert!(version.is_string());
    for request in [
        set(1, version, None),
        from(set(1, version, None), FAR),
        forwarded(from(set(1, version, None), NEAR), "forwarded"),
        forwarded(from(set(1, version, None), NEAR), "x-forwarded-for"),
    ] {
        send(&app, request, StatusCode::FORBIDDEN).await;
    }
    for source in ["undo", "reset_defaults", "popular"] {
        let request = from(set(1, version, Some(source)), NEAR);
        send(&app, request, StatusCode::BAD_REQUEST).await;
    }
    for source in ["web_ui", "profile", "restore", "intro"] {
        let request = from(set(1, version, Some(source)), NEAR);
        send(&app, request, StatusCode::BAD_REQUEST).await;
    }
    assert_eq!(f.mode(), "0");
    let saved = send(&app, from(set(1, version, None), NEAR), StatusCode::OK).await;
    assert_eq!(f.mode(), "1");
    // Leaving the study never depends on where the request came from.
    let off = from(set(0, &saved["version"], None), FAR);
    send(&app, off, StatusCode::OK).await;
    assert_eq!(f.mode(), "0");
}

#[tokio::test]
async fn a_summary_needs_consent_a_parked_car_and_a_local_browser() {
    let f = Fixture::new();
    let capable = |app: Router| async move {
        let caps = send(&app, request(Method::GET, CAPABILITIES), StatusCode::OK).await;
        let features = caps["supported_features"].as_array().unwrap().clone();
        features.contains(&json!("export_steering_summary"))
    };
    let app = f.app(true);
    assert!(capable(app.clone()).await);
    assert!(!capable(f.app(false)).await);
    send(&f.app(false), export(), StatusCode::SERVICE_UNAVAILABLE).await;

    let summary = json!({
        "schema": "test", "scale": 1_000_000, "fields": ["n"], "horizons_ms": [200],
        "groups": ["entry"], "totals": [[1]],
    });
    f.summary(&summary);
    f.put("IsOffroad", "1");
    f.put("IsOnroad", "0");
    send(&app, export(), StatusCode::FORBIDDEN).await;
    f.put(MODE, "1");
    f.put("DisableLogging", "1");
    send(&app, export(), StatusCode::FORBIDDEN).await;
    f.put("DisableLogging", "0");
    for request in [
        request(Method::POST, STEERING_SUMMARY),
        from(request(Method::POST, STEERING_SUMMARY), FAR),
        forwarded(export(), "x-forwarded-for"),
    ] {
        send(&app, request, StatusCode::FORBIDDEN).await;
    }
    let mut foreign = export();
    let other = HeaderValue::from_static(OTHER);
    foreign.headers_mut().insert(header::ORIGIN, other);
    send(&app, foreign, StatusCode::FORBIDDEN).await;
    for (key, busy, parked) in [
        ("IsOffroad", "0", "1"),
        ("IsOnroad", "1", "0"),
        ("IsEngaged", "1", "0"),
    ] {
        f.put(key, busy);
        send(&app, export(), StatusCode::CONFLICT).await;
        f.put(key, parked);
    }
    assert_eq!(send(&app, export(), StatusCode::OK).await, summary);

    f.summary(&Value::Null);
    send(&app, export(), StatusCode::NOT_FOUND).await;
    let mut extra = summary.clone();
    extra["dongle"] = "private".into();
    f.summary(&extra);
    send(&app, export(), StatusCode::UNPROCESSABLE_ENTITY).await;
    fs::write(f.0.join("checkout/summary.json"), "{").unwrap();
    send(&app, export(), StatusCode::UNPROCESSABLE_ENTITY).await;

    // Consent withdrawn while the files are read.
    f.summary(&summary);
    fs::write(f.0.join("checkout/withdraw"), "").unwrap();
    send(&app, export(), StatusCode::FORBIDDEN).await;
    assert_eq!(f.mode(), "0");
}
