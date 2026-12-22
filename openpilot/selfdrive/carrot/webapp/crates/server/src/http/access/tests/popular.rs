use super::*;
use crate::{
    http::{HostSources, PopularConfig, SettingsRoot, router_with_sources},
    jobs::JobStore,
    settings::popular::Service,
};
use axum::{
    Json,
    extract::RawQuery,
    routing::{get, post},
};
use carrot_platform::{BRIGHTNESS_KEY as LIGHT, Params};
use carrot_protocol::popular::PopularUpload;
use serde_json::json;
use std::{
    fs,
    path::PathBuf,
    sync::{Arc, Mutex},
    time::Instant,
};

const READ: &str = "/api/v1/settings/popular";
const REFRESH: &str = "/api/v1/settings/popular/refresh";
const DEVICE: &str = "test-dongle";

#[derive(Default)]
struct Upstream {
    queries: Vec<Value>,
    snapshots: Vec<Value>,
    empty: bool,
    offline: bool,
    reject_upload: bool,
}

async fn popular(
    State(state): State<Arc<Mutex<Upstream>>>,
    RawQuery(raw): RawQuery,
) -> (StatusCode, Json<Value>) {
    let mut query = json!({});
    for pair in raw.unwrap_or_default().split('&') {
        if let Some((key, value)) = pair.split_once('=') {
            query[key] = json!(value.replace('+', " ").replace("%20", " "));
        }
    }
    let mut upstream = state.lock().unwrap();
    upstream.queries.push(query.clone());
    if upstream.offline {
        return (StatusCode::SERVICE_UNAVAILABLE, Json(json!({"ok": false})));
    }
    query["ok"] = json!(true);
    query["popular_values"] = json!({});
    if !upstream.empty {
        query["popular_values"][LIGHT] = json!({
            "sample": 10, "value": 80, "count": 5, "share": 0.5,
            "top_values": [
                {"value": 80, "count": 5, "share": 0.5},
                {"value": 60, "count": 3, "share": 0.3}
            ]
        });
    }
    (StatusCode::OK, Json(query))
}

async fn snapshot(
    State(state): State<Arc<Mutex<Upstream>>>,
    Json(payload): Json<Value>,
) -> (StatusCode, Json<Value>) {
    let mut upstream = state.lock().unwrap();
    upstream.snapshots.push(payload);
    if upstream.reject_upload {
        return (
            StatusCode::ACCEPTED,
            Json(json!({"ok": true, "accepted": false})),
        );
    }
    (StatusCode::OK, Json(json!({"ok": true, "accepted": true})))
}

struct Fixture {
    app: Router,
    root: PathBuf,
    base: String,
    upstream: Arc<Mutex<Upstream>>,
}

fn config(base: &str, upload: bool) -> PopularConfig {
    PopularConfig {
        popular_url: format!("{base}/popular"),
        snapshot_url: upload.then(|| format!("{base}/snapshot")),
        access_headers: None,
    }
}

impl Fixture {
    async fn new(upload: bool) -> Self {
        let root = std::env::temp_dir().join(format!("cw-popular-{}", getrandom::u64().unwrap()));
        let dir = root.join("d");
        fs::create_dir_all(&dir).unwrap();
        for (key, value) in [
            ("CarSelected3", "KIA EV6"),
            ("DongleId", DEVICE),
            (LIGHT, "35"),
        ] {
            fs::write(dir.join(key), value).unwrap();
        }
        let upstream = Arc::new(Mutex::new(Upstream::default()));
        let server = Router::new()
            .route("/api/carrot-settings/popular", get(popular))
            .route("/api/carrot-settings/snapshot", post(snapshot))
            .with_state(upstream.clone());
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let base = format!(
            "http://{}/api/carrot-settings",
            listener.local_addr().unwrap()
        );
        tokio::spawn(async move { axum::serve(listener, server).await.unwrap() });
        let app = router_with_sources(
            access(),
            JobStore::memory(),
            Some(root.clone()),
            SettingsRoot::read_only(root.clone(), "d".into()),
            Default::default(),
            HostSources {
                popular: Some(config(&base, upload)),
                ..Default::default()
            },
        );
        Self {
            app,
            root,
            base,
            upstream,
        }
    }

    fn service(&self, upload: bool) -> Service {
        Service::new(config(&self.base, upload)).with_startup(self.root.clone(), self.root.clone())
    }

    async fn read(&self) -> Value {
        send(&self.app, request(Method::GET, READ), StatusCode::OK).await
    }

    async fn refresh(&self) -> Value {
        send(&self.app, request(Method::POST, REFRESH), StatusCode::OK).await
    }
}

#[tokio::test]
async fn startup_retries_readiness_and_download_without_replaying_a_post() {
    let f = Fixture::new(true).await;
    tokio::task::spawn_blocking(move || {
        let params = Params::open(&f.root, "d").unwrap();
        let mut service = f.service(true);
        let boot = f.root.join("proc/sys/kernel/random/boot_id");
        let marker = f.root.join("state/popular-boot");
        fs::remove_file(f.root.join("d/CarSelected3")).unwrap();
        assert!(!service.startup(&params));
        assert!(f.upstream.lock().unwrap().queries.is_empty());
        fs::write(f.root.join("d/CarSelected3"), "KIA EV6").unwrap();
        fs::remove_file(f.root.join("d/DongleId")).unwrap();
        assert!(!service.startup(&params));
        fs::write(f.root.join("d/DongleId"), DEVICE).unwrap();
        assert!(!service.startup(&params)); // No boot identity yet.
        assert!(!marker.exists());
        {
            let mut upstream = f.upstream.lock().unwrap();
            assert!(upstream.snapshots.is_empty());
            assert_eq!(upstream.queries.len(), 1);
            upstream.offline = true;
            upstream.reject_upload = true;
        }
        fs::create_dir_all(boot.parent().unwrap()).unwrap();
        fs::write(&boot, "boot-a").unwrap();
        let concurrent = Instant::now();
        assert!(!service.startup(&params));
        let overlapping = service.load(&params, true, concurrent).unwrap();
        assert!(matches!(overlapping.upload, PopularUpload::Failed));
        assert_eq!(fs::read(&marker).unwrap().len(), 32);
        f.upstream.lock().unwrap().offline = false;
        assert!(service.startup(&params));
        assert!(service.startup(&params));
        let ordinary = service.load(&params, false, Instant::now()).unwrap();
        assert!(matches!(ordinary.upload, PopularUpload::NotRequested));
        assert_eq!(f.upstream.lock().unwrap().queries.len(), 3);
        assert!(f.service(true).startup(&params));
        assert_eq!(f.upstream.lock().unwrap().snapshots.len(), 1);

        fs::write(boot, "boot-b").unwrap();
        f.upstream.lock().unwrap().reject_upload = false;
        let mut next = f.service(true);
        assert!(next.startup(&params));
        assert_eq!(f.upstream.lock().unwrap().snapshots.len(), 2);
        let manual = next.load(&params, true, Instant::now()).unwrap();
        assert!(matches!(manual.upload, PopularUpload::Uploaded));
        assert_eq!(f.upstream.lock().unwrap().snapshots.len(), 3);
    })
    .await
    .unwrap();
}

#[tokio::test]
async fn startup_requires_opt_in_and_shares_the_first_manual_refresh() {
    let f = Fixture::new(true).await;
    tokio::task::spawn_blocking(move || {
        let params = Params::open(&f.root, "d").unwrap();
        let boot = f.root.join("proc/sys/kernel/random/boot_id");
        fs::create_dir_all(boot.parent().unwrap()).unwrap();
        fs::write(boot, "boot-a").unwrap();
        assert!(Service::new(config(&f.base, true)).startup(&params));
        assert!(f.upstream.lock().unwrap().queries.is_empty());
        assert!(f.service(false).startup(&params));
        assert!(!f.root.join("state").exists());
        assert!(f.upstream.lock().unwrap().snapshots.is_empty());
        let mut service = f.service(true);
        let manual = service.load(&params, true, Instant::now()).unwrap();
        assert!(matches!(manual.upload, PopularUpload::Uploaded));
        assert!(service.startup(&params));
        assert_eq!(f.upstream.lock().unwrap().queries.len(), 2);
        assert!(f.service(true).startup(&params));
        assert_eq!(f.upstream.lock().unwrap().snapshots.len(), 1);
    })
    .await
    .unwrap();
}

impl Drop for Fixture {
    fn drop(&mut self) {
        fs::remove_dir_all(&self.root).unwrap();
    }
}

#[tokio::test]
async fn automatic_reads_share_one_download_and_manual_refresh_bypasses_cache() {
    let f = Fixture::new(false).await;
    let (first, second) = tokio::join!(f.read(), f.read());
    assert_eq!(first, second);
    assert_eq!(first, f.read().await);
    assert!(first["fetched_at"].as_u64().unwrap() > 0);
    assert_eq!(
        first,
        json!({
            "status": "ready", "upload": "disabled", "fetched_at": first["fetched_at"],
            "popular_values": {(LIGHT): {
                "sample": 10, "top_values": [{"value": 80, "count": 5}, {"value": 60, "count": 3}]
            }}
        })
    );
    assert_eq!(f.upstream.lock().unwrap().queries.len(), 1);
    f.upstream.lock().unwrap().empty = true;
    let empty = f.refresh().await;
    assert_eq!(empty["status"], "ready");
    assert_eq!(empty["upload"], "disabled");
    assert_eq!(empty["popular_values"], json!({}));
    assert_eq!(f.read().await, empty);
    let upstream = f.upstream.lock().unwrap();
    assert_eq!(upstream.queries.len(), 2);
    assert!(upstream.snapshots.is_empty());
}

#[tokio::test]
async fn only_same_origin_refresh_uploads_the_observed_snapshot() {
    let f = Fixture::new(true).await;
    let mut foreign = request(Method::POST, REFRESH);
    foreign
        .headers_mut()
        .insert(header::ORIGIN, HeaderValue::from_static(OTHER));
    send(&f.app, foreign, StatusCode::FORBIDDEN).await;
    let read = f.read().await;
    assert_eq!(read["upload"], "not_requested");
    assert!(f.upstream.lock().unwrap().snapshots.is_empty());
    let refreshed = f.refresh().await;
    assert_eq!(refreshed["upload"], "uploaded");
    assert_eq!(refreshed["status"], "ready");
    for result in [&read, &refreshed] {
        assert!(!result.to_string().contains(DEVICE));
        assert!(result.get("device_id").is_none());
    }
    {
        let upstream = f.upstream.lock().unwrap();
        assert_eq!(upstream.snapshots.len(), 1);
        let payload = &upstream.snapshots[0];
        assert_eq!(payload["schema_version"], 1);
        assert_eq!(payload["device_id"], DEVICE);
        assert_eq!(payload["car_key_type"], "CarSelected3");
        assert_eq!(payload["car_key"], "KIA EV6");
        assert_eq!(payload["values"], json!({(LIGHT): 35}));
        assert_eq!(payload["param_catalog"][LIGHT]["max"], 100);
        let hash = payload["settings_hash"].as_str().unwrap();
        assert_eq!(hash.len(), 64);
        let query =
            json!({"car_key_type":"CarSelected3", "car_key":"KIA EV6", "settings_hash":hash});
        assert_eq!(upstream.queries, [query.clone(), query]);
    }
    f.upstream.lock().unwrap().reject_upload = true;
    let failed = f.refresh().await;
    assert_eq!(failed["upload"], "failed");
    assert_eq!(failed["status"], "ready");
    assert_eq!(f.upstream.lock().unwrap().queries.len(), 3);
}

#[tokio::test]
async fn failed_download_only_reuses_data_from_the_current_vehicle() {
    let f = Fixture::new(false).await;
    let first = f.read().await;
    assert_eq!(first["status"], "ready");
    f.upstream.lock().unwrap().offline = true;
    let stale = f.refresh().await;
    assert_eq!(stale["status"], "stale");
    assert_eq!(stale["popular_values"], first["popular_values"]);
    assert_eq!(stale["fetched_at"], first["fetched_at"]);
    let car = f.root.join("d/CarSelected3");
    fs::write(&car, "KIA EV9").unwrap();
    let unavailable = f.read().await;
    assert_eq!(unavailable["status"], "unavailable");
    assert_eq!(unavailable["popular_values"], json!({}));
    assert_eq!(unavailable["fetched_at"], 0);
    fs::remove_file(car).unwrap();
    assert_eq!(f.read().await["status"], "no_vehicle");
    let upstream = f.upstream.lock().unwrap();
    assert_eq!(upstream.queries.len(), 3);
    assert_eq!(upstream.queries[2]["car_key"], "KIA EV9");
}
