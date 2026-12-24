//! Exercise the same handler, storage and adapter together. No device paths or system bus.
use super::{
    tests::{ADDRESS, bus},
    *,
};
use crate::{
    http::{Access, HostSources, SettingsRoot, router_with_sources},
    jobs::JobStore,
};
use axum::{
    Router,
    body::{Body, to_bytes},
    http::Request,
};
use serde_json::{Value, json};
use std::{fs, path::PathBuf, time::Duration};
use tower::ServiceExt;

struct Fixture(PathBuf);

impl Drop for Fixture {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

impl Fixture {
    fn source(&self, bus: &str, writable: bool) -> Bluetooth {
        Bluetooth(Arc::new(Host {
            bluez: Bluez::isolated(bus.to_owned()),
            storage: Arc::new(Storage::new(
                self.0.join("bluetooth.json"),
                self.0.join("runtime"),
            )),
            radio: Radio::isolated(),
            writable,
            changes: Mutex::new(()),
            monitor: Mutex::new(()),
            b1: Mutex::default(),
            board: None,
        }))
    }

    fn app(&self, source: Bluetooth) -> Router {
        let writable = source.writable();
        router_with_sources(
            Access::new("127.0.0.1:31337".parse().unwrap()),
            JobStore::memory(),
            None,
            SettingsRoot::read_only(self.0.clone(), "d".into()),
            Default::default(),
            HostSources {
                bluetooth: Some(source),
                obd: Some(crate::http::Obd::new(self.0.join("obd_diag"), writable)),
                ..Default::default()
            },
        )
    }
}

async fn request(app: &Router, body: Value, expected: u16) -> Value {
    let req = Request::builder()
        .uri("/api/v1/bluetooth")
        .method(if body.is_null() { "GET" } else { "POST" })
        .header("host", "127.0.0.1:31337")
        .header("origin", "http://127.0.0.1:31337")
        .header("content-type", "application/json")
        .body(if body.is_null() {
            Body::empty()
        } else {
            Body::from(body.to_string())
        })
        .unwrap();
    let response = app.clone().oneshot(req).await.unwrap();
    assert_eq!(response.status(), expected);
    serde_json::from_slice(&to_bytes(response.into_body(), 65536).await.unwrap()).unwrap()
}

async fn wait(app: &Router, ready: impl Fn(&Value) -> bool) -> Value {
    tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let state = request(app, Value::Null, 200).await;
            if ready(&state) {
                return state;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .expect("missing Bluetooth state change")
}

#[tokio::test]
async fn paired_configuration_reaches_the_daemon_files_without_sending_input() {
    let Some((_service, address)) = bus().await else {
        return;
    };
    let root = Fixture(std::env::temp_dir().join(format!("cw-bt-{}", getrandom::u64().unwrap())));
    fs::create_dir_all(root.0.join("d")).unwrap();
    let reader = root.app(root.source(&address, false));
    assert_eq!(request(&reader, Value::Null, 200).await["available"], true);
    request(&reader, json!({"action":"scan"}), 503).await;
    let app = root.app(root.source(&address, true));
    request(&app, json!({"action":"connect","address":"invalid"}), 400).await;
    request(
        &app,
        json!({"action":"send","address":ADDRESS,"button":"up"}),
        400,
    )
    .await;
    let config = json!({"name":"Keyboard","profile":"generic","enabled":false,
        "gestures":{"double":true,"long":false},"mapping":{"key:115@double":"gapAdjustCruise"}});
    let save = json!({"action":"save","address":ADDRESS,"config":config});
    request(&app, save.clone(), 409).await;
    let key = root.0.join("d/ObdBleAddress");
    let select = json!({"action":"dongle","previous":"","address":ADDRESS});
    request(
        &app,
        json!({"action":"dongle","previous":"","address":"00:00:00:00:00:00"}),
        404,
    )
    .await;
    let selected = request(&app, select.clone(), 200).await;
    assert_eq!(selected["obd_address"], ADDRESS);
    assert_eq!(selected["devices"][0]["paired"], false);
    assert_eq!(fs::read_to_string(&key).unwrap(), ADDRESS);
    request(&app, select.clone(), 409).await;
    request(
        &app,
        json!({"action":"dongle","previous":ADDRESS,"address":""}),
        200,
    )
    .await;
    assert!(!key.exists());
    request(&app, select, 200).await;

    let pair = json!({"action":"pair","address":ADDRESS});
    request(&app, pair.clone(), 200).await;
    let challenge = wait(&app, |s| s["prompt"].is_object()).await;
    request(&app, json!({"action":"cancel","address":ADDRESS}), 200).await;
    let answer = |s: &Value| json!({"action":"answer","id":s["prompt"]["id"],"value":"yes"});
    request(&app, pair, 200).await;
    let second = wait(&app, |s| s["prompt"].is_object()).await;
    request(&app, answer(&challenge), 409).await;
    request(&app, answer(&second), 200).await;
    wait(&app, |s| {
        s["pairing"].is_null() && s["devices"][0]["connected"] == true
    })
    .await;
    assert_eq!(
        request(&app, save, 200).await["devices"][0]["config"],
        config
    );
    let learn = json!({"action":"learn","address":ADDRESS,"enabled":true});
    assert_eq!(request(&app, learn.clone(), 200).await["learning"], ADDRESS);
    let stopped = request(&app, json!({"action":"disconnect","address":ADDRESS}), 200).await;
    assert!(stopped["learning"].is_null());
    request(&app, learn, 409).await;
    request(&app, json!({"action":"forget","address":ADDRESS}), 200).await;
    assert!(!key.exists());
    let stored: Value =
        serde_json::from_slice(&fs::read(root.0.join("bluetooth.json")).unwrap()).unwrap();
    assert_eq!(stored["devices"], json!({}));
    let files = fs::read_dir(root.0.join("runtime")).unwrap();
    for file in files {
        assert!(matches!(
            file.unwrap().file_name().to_str(),
            Some("learn.json" | "cancelled.json")
        ));
    }
}

#[tokio::test]
async fn forgetting_a_device_bluez_no_longer_knows_removes_its_settings() {
    let Some((bus, address)) = bus().await else {
        return;
    };
    let root = Fixture(std::env::temp_dir().join(format!("cw-bt-{}", getrandom::u64().unwrap())));
    fs::create_dir_all(root.0.join("d")).unwrap();
    let app = root.app(root.source(&address, true));
    let config = root.0.join("bluetooth.json");
    let key = root.0.join("d/ObdBleAddress");
    let other = "AA:BB:CC:DD:EE:FF";
    let remote = json!({"name":"Keyboard","profile":"generic","enabled":false,
        "gestures":{"double":false,"long":false},"mapping":{}});
    let saved = json!({"version":1,"devices":{ADDRESS:remote, other:remote}});
    fs::write(&config, saved.to_string()).unwrap();
    fs::write(&key, ADDRESS).unwrap();
    let stored = || serde_json::from_slice::<Value>(&fs::read(&config).unwrap()).unwrap();
    let forget = json!({"action":"forget","address":ADDRESS});

    // Without its adapter BlueZ lists nothing, which says nothing about the device.
    bus.drop_device().await;
    bus.plug_adapter(false).await;
    request(&app, forget.clone(), 503).await;
    assert_eq!(stored(), saved);
    assert_eq!(fs::read_to_string(&key).unwrap(), ADDRESS);

    bus.plug_adapter(true).await;
    request(&app, json!({"action":"connect","address":ADDRESS}), 404).await;
    assert_eq!(stored(), saved);
    request(&app, forget, 200).await;
    assert_eq!(stored()["devices"], json!({other:remote}));
    assert!(!key.exists());
}

#[tokio::test]
async fn board_selection_observes_the_owner_and_shutdown_releases_discovery() {
    let Some((bus, address)) = bus().await else {
        return;
    };
    let root = Fixture(std::env::temp_dir().join(format!("cw-b1-{}", getrandom::u64().unwrap())));
    fs::create_dir_all(root.0.join("runtime")).unwrap();
    let source = root.source(&address, true);
    let app = root.app(source.clone());
    let register = json!({"action":"b1_register", "address": ADDRESS});
    let forget = json!({"action":"b1_forget", "address": ADDRESS});
    request(&app, register.clone(), 503).await;
    let (shutdown, stop) = watch::channel(false);
    let worker = source.clone();
    let monitor = tokio::spawn(async move { worker.monitor(stop).await });
    wait(&app, |s| s["b1"]["state"] == "idle").await;
    tokio::time::timeout(Duration::from_secs(1), source.monitor(shutdown.subscribe()))
        .await
        .unwrap();
    request(&app, json!({"action":"scan"}), 200).await;
    for (name, service) in [(true, false), (false, true)] {
        bus.advertise(name, service).await;
        request(&app, register.clone(), 400).await;
    }
    bus.advertise(true, true).await;
    request(&app, register.clone(), 409).await;
    assert!(!root.0.join("b1-discovery.json").exists());
    let report = |name: &str, value: Value| {
        let temp = root.0.join("tmp");
        fs::write(&temp, value.to_string()).unwrap();
        fs::rename(&temp, root.0.join(name)).unwrap();
    };
    let parked = || {
        report(
            "runtime/status.json",
            json!({"stationary":true, "time":super::storage::now()}),
        )
    };
    parked();
    let selected = request(&app, register.clone(), 200).await;
    assert_eq!(selected["devices"][0]["b1"], true);
    assert_eq!(selected["devices"][0]["paired"], false);
    assert_eq!(selected["b1"]["selected"], ADDRESS);
    assert_eq!(selected["b1"]["state"], "pending");
    assert!(selected["b1"]["address"].is_null());
    report(
        "b1-monitor.json",
        json!({"address":ADDRESS, "key":"ab".repeat(32)}),
    );
    report(
        "b1-update.json",
        json!({"mac": ADDRESS, "status":"current"}),
    );
    report(
        "carrot-b1-link.json",
        json!({"time":super::storage::now(), "state":"ready", "private":"not for HTTP"}),
    );
    let linked = wait(&app, |s| s["b1"]["state"] == "ready").await;
    assert_eq!(
        linked["b1"],
        json!({"address": ADDRESS, "selected": ADDRESS, "state":"ready", "firmware":"current"})
    );
    parked();
    assert_eq!(request(&app, register, 200).await["b1"]["address"], ADDRESS);
    report(
        "carrot-b1-link.json",
        json!({"time":super::storage::now()-3., "state":"ready"}),
    );
    wait(&app, |s| s["b1"]["state"] == "offline").await;
    let ota = fs::File::open(root.0.join("runtime/b1-ota.lock")).unwrap();
    ota.try_lock().unwrap();
    parked();
    request(&app, forget.clone(), 409).await;
    assert!(root.0.join("b1-monitor.json").exists());
    drop(ota);
    parked();
    request(
        &app,
        json!({"action":"b1_forget", "address":"02:ff:ff:ff:ff:ff"}),
        409,
    )
    .await;
    assert!(root.0.join("b1-monitor.json").exists());
    assert_eq!(request(&app, forget, 200).await["b1"]["state"], "disabled");
    assert!(!root.0.join("b1-monitor.json").exists());
    assert!(root.0.join("b1-update.json").exists());
    shutdown.send(true).unwrap();
    monitor.await.unwrap();
    let peer = Bluez::isolated(address);
    assert!(!peer.snapshot().await.unwrap().discovering);
    assert!(source.0.b1.lock().await.is_none());
    let (shutdown, stop) = watch::channel(false);
    let worker = source.clone();
    let monitor = tokio::spawn(async move { worker.monitor(stop).await });
    wait(&app, |s| s["b1"]["state"] == "disabled").await;
    drop(shutdown);
    monitor.await.unwrap();
    assert!(source.0.b1.lock().await.is_none());
}
