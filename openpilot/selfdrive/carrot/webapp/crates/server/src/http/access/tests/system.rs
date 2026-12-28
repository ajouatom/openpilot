use super::*;
use crate::{
    http::{
        CAPABILITIES, HostSources, NetworkSource, SYSTEM_STATUS, SettingsRoot, router_with_sources,
    },
    jobs::JobStore,
    system::SystemSource,
    telemetry::Telemetry,
};
use carrot_protocol::{
    stock::StockNetwork,
    stream::{Reading, StateTopic},
};
use serde_json::json;
use std::{fs, path::PathBuf};

struct Fixture(PathBuf);

impl Fixture {
    fn new() -> Self {
        let root = std::env::temp_dir().join(format!("cw-system-{}", getrandom::u64().unwrap()));
        fs::create_dir(&root).unwrap();
        fs::create_dir(root.join("d")).unwrap();
        Self(root)
    }

    fn write(&self, name: &str, value: &str) {
        let path = self.0.join(name);
        fs::create_dir_all(path.parent().unwrap()).unwrap();
        fs::write(path, value).unwrap();
    }

    fn router(&self, telemetry: Telemetry) -> Router {
        router_with_sources(
            access(),
            JobStore::memory(),
            Some(self.0.clone()),
            SettingsRoot::read_only(self.0.clone(), "d".into()),
            telemetry,
            HostSources {
                system: Some(SystemSource::new(
                    &self.0,
                    &self.0.join("models"),
                    &self.0.join("catalog"),
                )),
                network: Some(NetworkSource::fixture(StockNetwork {
                    ipv4: Some("192.0.2.42".into()),
                    ..Default::default()
                })),
                ..Default::default()
            },
        )
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        fs::remove_dir_all(&self.0).unwrap();
    }
}

async fn read(app: &Router) -> Value {
    send(app, request(Method::GET, SYSTEM_STATUS), StatusCode::OK).await
}

#[tokio::test]
async fn snapshot_uses_boot_selection_and_only_expected_support_fields() {
    let f = Fixture::new();
    let app = f.router(Telemetry::default());
    let caps = send(&app, request(Method::GET, CAPABILITIES), StatusCode::OK).await;
    assert!(
        caps["supported_features"]
            .as_array()
            .unwrap()
            .contains(&json!("system_status"))
    );
    let empty = read(&app).await;
    assert!(empty["identity"]["imei"].is_null());
    assert_eq!(empty["failed_fields"], json!([]));
    assert_eq!(empty["runtime"]["state"], "unavailable");
    assert!(empty["runtime"]["boot_time"].is_null());
    assert!(!f.0.join("state").exists());

    for (name, value) in [
        ("d/HardwareSerial", "SERIAL"),
        ("d/DongleId", "demo-dongle"),
        ("d/GithubSshKeys", "private-fixture"),
        ("d/DevicePosition", "> 0.3°"),
        ("d/Version", "0.11.0"),
        ("d/GitBranch", "test-branch"),
        ("d/GitCommit", "123456789"),
        ("d/LastUpdateTime", "unrelated"),
        (
            "d/InternalDrivingModelStatus",
            r#"{"selected":"cheddar","running":"cheddar","error":null}"#,
        ),
        ("proc/uptime", "7380.82 20000.0\n"),
        ("proc/stat", "cpu 10 0 2\nbtime 1767315600\nprocesses 34\n"),
        ("proc/sys/kernel/random/boot_id", "boot-a\n"),
        ("sys/firmware/devicetree/base/model", "comma tizi\0"),
        (
            "models/boot-selection.json",
            r#"{"boot":"boot-a","selected":"now"}"#,
        ),
        ("models/selection.json", r#"{"selected":"pending"}"#),
        (
            "catalog/catalog.json",
            r#"{"now":{"name":"Active"},"pending":{"name":"Pending"}}"#,
        ),
        (
            "state/git.json",
            r#"{"git_pull_time":1767312000,"other":"private-fixture"}"#,
        ),
        (
            "dev/shm/modem",
            r#"{"imei":"000000123456789","iccid":"private-fixture","sim_state":"READY"}"#,
        ),
    ] {
        f.write(name, value);
    }
    let status = read(&app).await;
    assert_eq!(status["software"]["version"], "0.11.0");
    assert_eq!(status["software"]["branch"], "test-branch");
    assert_eq!(status["software"]["model"], "Cheddar");
    assert_eq!(status["software"]["last_update"], "1767312000");
    assert_eq!(status["identity"]["hardware_serial"], "SERIAL");
    assert_eq!(status["identity"]["position"], "> 0.3°");
    assert_eq!(status["identity"]["device_type"], "tizi");
    assert_eq!(status["identity"]["imei"], "000000123456789");
    assert_eq!(status["connectivity"]["ipv4"], "192.0.2.42");
    assert_eq!(status["connectivity"]["sim_state"], "READY");
    assert_eq!(status["runtime"]["uptime_seconds"], 7380);
    assert_eq!(status["runtime"]["boot_time"], 1767315600);
    assert_eq!(status["failed_fields"], json!([]));
    assert!(!status.to_string().contains("private-fixture"));

    // The external selection counts while its GPU is attached or in use.
    f.write("d/UsbGpuActive", "1");
    assert_eq!(read(&app).await["software"]["model"], "Active");
    f.write("d/UsbGpuActive", "0");
    f.write("sys/bus/usb/devices/2-1/idVendor", "add1\n");
    f.write("sys/bus/usb/devices/2-1/idProduct", "0001\n");
    f.write("sys/bus/usb/devices/2-1/speed", "10000\n");
    assert_eq!(read(&app).await["software"]["model"], "Cheddar");
    fs::remove_file(f.0.join("d/UsbGpuActive")).unwrap();
    assert_eq!(read(&app).await["software"]["model"], "Active");

    f.write("proc/stat", "btime 0\n");
    let invalid = read(&app).await;
    assert!(invalid["runtime"]["boot_time"].is_null());
    assert_eq!(invalid["runtime"]["uptime_seconds"], 7380);
    assert_eq!(invalid["failed_fields"], json!(["boot_time"]));

    f.write("proc/sys/kernel/random/boot_id", "boot-b");
    f.write("d/Version", "bad\nvalue");
    f.write("state/git.json", "{");
    f.write("proc/uptime", "NaN 42");
    std::os::unix::fs::symlink("GithubSshKeys", f.0.join("d/GitCommitDate")).unwrap();
    let next = read(&app).await;
    assert!(next["software"]["model"].is_null());
    assert!(next["software"]["commit_date"].is_null());
    assert_eq!(
        next["failed_fields"],
        json!([
            "version",
            "commit_date",
            "last_update",
            "uptime_seconds",
            "boot_time"
        ])
    );
    assert!(!next.to_string().contains("private-fixture"));
    assert_eq!(fs::read_to_string(f.0.join("state/git.json")).unwrap(), "{");
}

#[tokio::test(start_paused = true)]
async fn diagnostics_expire_on_the_same_clock_as_the_device_stream() {
    let f = Fixture::new();
    let feed = Telemetry::new(&[StateTopic::DeviceState]);
    let app = f.router(feed.clone());
    let device = Reading::Device {
        memory_usage_percent: Some(0),
        free_space_percent: Some(123.),
        cpu_temp_c: vec![None, Some(47.5), Some(42.)],
        device_type: "mici".into(),
        started: false,
    };
    assert!(feed.publish(1, 1, true, device.clone()));
    let data = read(&app).await;
    assert_eq!(data["identity"]["device_type"], "mici");
    assert_eq!(data["runtime"]["state"], "live");
    assert_eq!(data["runtime"]["memory_usage_percent"], 0);
    assert_eq!(data["runtime"]["cpu_temp_c"], 47.5);
    assert!(data["runtime"]["free_space_percent"].is_null());
    tokio::time::advance(std::time::Duration::from_secs(5)).await;
    let stale = read(&app).await;
    assert_eq!(stale["runtime"]["state"], "stale");
    assert!(stale["runtime"]["cpu_temp_c"].is_null());
    assert!(feed.publish(2, 2, false, device));
    let invalid = read(&app).await;
    assert_eq!(invalid["runtime"]["state"], "invalid");
    assert!(invalid["runtime"]["memory_usage_percent"].is_null());
}
