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
    fn app(&self, bus: &str, writable: bool) -> Router {
        let source = Bluetooth(Arc::new(Host {
            bluez: Bluez::isolated(bus.to_owned()),
            storage: Arc::new(Storage::new(
                self.0.join("bluetooth.json"),
                self.0.join("runtime"),
            )),
            radio: Radio::isolated(),
            writable,
            changes: Mutex::new(()),
        }));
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
    let reader = root.app(&address, false);
    assert_eq!(request(&reader, Value::Null, 200).await["available"], true);
    request(&reader, json!({"action":"scan"}), 503).await;
    let app = root.app(&address, true);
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
