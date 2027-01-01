//! Read the JetLink daemon's volatile reports, matching jetlink_status.py.
//! Nothing here opens a transport or contacts the host.
use super::{ModelFiles, json, monotonic};
use crate::Directory;
use serde_json::Value;
use std::net::IpAddr;

const LINK: &str = "carrot-jetlink.json";
const MODEL: &str = "carrot-jetlink-model.json";
const LIMIT: u64 = 64 * 1024;
const TEXT: usize = 240;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Host {
    Jetson,
    Mac,
    Ios,
    Android,
    Other,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Severity {
    Ok,
    Warning,
    Error,
    Unknown,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Update {
    pub state: String,
    pub fraction: Option<f64>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Jetlink {
    pub host: Host,
    pub state: &'static str,
    pub severity: Severity,
    pub stage: Option<&'static str>,
    /// Free text from the host or driver. Redact it before leaving the device.
    pub detail: Option<String>,
    pub update: Option<Update>,
    pub addresses: Vec<String>,
    pub temperature: Option<f64>,
    pub active: bool,
    /// Whether the host's own health report is current.
    pub fresh: bool,
}

const STATES: &[&str] = &[
    "waiting",
    "connecting",
    "loading",
    "updating",
    "ready",
    "retrying",
    "blocked",
    "stopped",
];
const CONNECTING: &[&str] = &[
    "usb-setup",
    "network-setup",
    "runtime-handoff",
    "waiting-host",
    "usb-probe",
    "transport-selection",
];

fn known(value: &Value, allowed: &[&'static str]) -> Option<&'static str> {
    allowed.iter().find(|name| value == **name).copied()
}

fn text(value: &Value) -> Option<String> {
    let short: String = value.as_str()?.trim().chars().take(TEXT).collect();
    (!short.is_empty()).then_some(short)
}

/// `(coreml|ane|ane-whole|ane-both)-Apple[ _-]<family><n>[ _-](Pro|Max|Ultra)`
fn apple(device: &str, families: &[char]) -> bool {
    let device = device.to_ascii_lowercase();
    let Some(rest) = [
        "coreml-apple",
        "ane-whole-apple",
        "ane-both-apple",
        "ane-apple",
    ]
    .iter()
    .find_map(|prefix| device.strip_prefix(prefix)) else {
        return false;
    };
    let separator = |c| matches!(c, ' ' | '_' | '-');
    let Some(rest) = rest
        .strip_prefix(separator)
        .and_then(|chip| chip.strip_prefix(families))
    else {
        return false;
    };
    let digits = rest.bytes().take_while(u8::is_ascii_digit).count();
    let (number, tier) = rest.split_at(digits);
    digits > 0
        && !number.starts_with('0')
        && (tier.is_empty()
            || tier
                .strip_prefix(separator)
                .is_some_and(|tier| matches!(tier, "pro" | "max" | "ultra")))
}

fn android(device: &str) -> bool {
    let device = device.to_ascii_lowercase();
    ["htp-whole-", "htp-", "gpu-", "npu-"].iter().any(|prefix| {
        device.strip_prefix(prefix).is_some_and(|name| {
            !name.is_empty()
                && name
                    .bytes()
                    .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'.' | b'-'))
        })
    })
}

fn host(link: &Value) -> Host {
    let peer = &link["peer"];
    if !peer.is_object() {
        return Host::Other;
    }
    let device = peer["device"].as_str().unwrap_or_default();
    let backend = peer["backend"].as_str().unwrap_or_default();
    let protocol = peer["protocol"].as_i64();
    let named = &peer["carrot_host"];
    let mac = matches!(protocol, Some(2 | 3))
        && (named.is_null() || named == "mac")
        && backend == "ort"
        && apple(device, &['m']);
    let provisioned = protocol == Some(3) && named.is_null();
    let phone = provisioned && matches!(backend, "ort" | "litert") && android(device);
    let transport = match link["transport"].as_str().unwrap_or("usb") {
        "auto" if mac => "usb",
        "auto" if phone => "android",
        other => other,
    };
    if transport == "ios" && provisioned && backend == "ort" && apple(device, &['a', 'm']) {
        return Host::Ios;
    }
    if transport == "android" && phone {
        return Host::Android;
    }
    match named.as_str() {
        Some("jetson") => return Host::Jetson,
        Some("mac") => return Host::Mac,
        _ => {}
    }
    if backend == "trt" && device.to_ascii_lowercase().contains("orin") {
        Host::Jetson
    } else if transport == "usb" && mac {
        Host::Mac
    } else {
        Host::Other
    }
}

/// Stale reports become null. Connecting blocks the daemon for longer than one report.
fn fresh(value: &Value, link: bool, now: f64) -> Value {
    let limit = match value["state"].as_str() {
        Some("connecting") if link => match value["preparation"]["stage"].as_str() {
            Some("usb-setup" | "network-setup") => 22.0,
            _ => 8.0,
        },
        _ => 3.0,
    };
    match value["updated"].as_f64() {
        Some(updated) if (0.0..limit).contains(&(now - updated)) => value.clone(),
        _ => Value::Null,
    }
}

fn stage(link: &Value, model: &Value) -> Option<&'static str> {
    if model["active"] == true {
        return None;
    }
    let phase = &link["preparation"]["stage"];
    match link["state"].as_str()? {
        "connecting" => known(phase, CONNECTING).or(Some("connecting")),
        "loading" => known(phase, &["resident-wait", "waiting"]).or(Some("loading")),
        "ready" if model.is_object() => Some(if model["warp_preparing"] == true {
            "video"
        } else {
            "switching"
        }),
        _ => None,
    }
}

fn address(value: &Value) -> Option<String> {
    let address: IpAddr = value["address"].as_str()?.parse().ok()?;
    let local = match address {
        IpAddr::V4(ip) => ip.is_link_local(),
        IpAddr::V6(ip) => ip.segments()[0] & 0xffc0 == 0xfe80,
    };
    (!local && !address.is_loopback() && !address.is_unspecified()).then(|| address.to_string())
}

fn diagnose(saved: &Value, model: &Value, now: f64) -> Option<Jetlink> {
    let link = fresh(saved, true, now);
    let model = fresh(model, false, now);
    let active = model["active"] == true;
    let involved = matches!(
        saved["state"].as_str(),
        Some("connecting" | "loading" | "retrying" | "blocked")
    );
    // A remembered peer still counts, so a dead daemon stays visible.
    if saved["peer"].as_object().is_none_or(|peer| peer.is_empty()) && !involved && !active {
        return None;
    }
    let mut result = Jetlink {
        host: host(saved),
        state: known(&link["state"], STATES).unwrap_or("disconnected"),
        severity: Severity::Unknown,
        stage: stage(&link, &model),
        detail: None,
        update: None,
        addresses: vec![],
        temperature: None,
        active,
        fresh: false,
    };
    if result.state == "updating" && result.host == Host::Jetson {
        let update = &link["host_update"];
        let state = update["state"].as_str().unwrap_or("checking");
        result.severity = if state == "failed" {
            Severity::Error
        } else {
            Severity::Warning
        };
        result.update = Some(Update {
            state: known(
                &update["state"],
                &["waiting_internet", "downloading", "verifying", "failed"],
            )
            .unwrap_or("checking")
            .into(),
            fraction: update["fraction"]
                .as_f64()
                .filter(|n| (0.0..=1.0).contains(n)),
        });
        result.active = false;
        result.fresh = true;
        return Some(result);
    }
    let model_error = text(&model["error"]).filter(|_| !active);
    if result.state == "waiting" && !active && model_error.is_none() {
        return Some(result);
    }
    if matches!(
        result.state,
        "retrying" | "stopped" | "disconnected" | "waiting" | "blocked"
    ) {
        result.severity = Severity::Error;
        result.detail = text(&link["error"]).or(model_error);
        return Some(result);
    }
    let health = &link["telemetry"]["carrot_health"];
    let age = link["telemetry_updated"]
        .as_f64()
        .zip(health["age_s"].as_f64())
        .map(|(updated, age)| now - updated + age);
    if age.is_some_and(|age| (0.0..3.0).contains(&age)) {
        result.fresh = true;
        result.severity = match health["severity"].as_str() {
            Some("ok") => Severity::Ok,
            Some("warning") => Severity::Warning,
            Some("error") => Severity::Error,
            _ => Severity::Unknown,
        };
        // An all-clear sentence adds nothing to the state itself.
        result.detail = text(&health["reason"]).filter(|_| result.severity != Severity::Ok);
        result.temperature = health["temp_c"]
            .as_f64()
            .filter(|n| (-20.0..=150.0).contains(n));
        result.addresses = health["addresses"]
            .as_array()
            .into_iter()
            .flatten()
            .take(8)
            .filter_map(address)
            .collect();
    }
    if model_error.is_some() {
        result.severity = Severity::Error;
        result.detail = model_error;
    }
    Some(result)
}

impl ModelFiles {
    pub fn jetlink(&self) -> Option<Jetlink> {
        let shm = Directory::open(&self.root.join("dev/shm")).ok()?;
        let read = |name| json::<Value>(&shm, name, LIMIT).unwrap_or(Value::Null);
        let (link, model) = (read(LINK), read(MODEL));
        // Sample after both reads: a concurrent replacement can be newer than this reader.
        diagnose(&link, &model, monotonic())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn jetson(state: &str) -> Value {
        json!({
            "state": state, "updated": 99.0, "transport": "usb",
            "peer": {"device": "Orin NX", "backend": "trt", "protocol": 3, "carrot_host": "jetson"},
            "telemetry_updated": 99.0,
            "telemetry": {"carrot_health": {
                "age_s": 0.5, "severity": "ok", "reason": "ok", "temp_c": 61.5,
                "addresses": [{"address": "127.0.0.1"}, {"address": "fe80::1"}, {"address": "192.168.0.7"}, {"address": "x"}, {}]
            }}
        })
    }

    #[test]
    fn current_health_reports_temperature_and_routable_addresses() {
        let value = diagnose(&jetson("ready"), &Value::Null, 100.0).unwrap();
        assert_eq!((value.host, value.severity), (Host::Jetson, Severity::Ok));
        assert_eq!(value.addresses, ["192.168.0.7"]);
        assert_eq!(value.temperature, Some(61.5));
        assert!(value.fresh && !value.active && value.detail.is_none());

        let mut hot = jetson("ready");
        hot["telemetry"]["carrot_health"]["severity"] = json!("warning");
        hot["telemetry"]["carrot_health"]["reason"] = json!("throttled");
        hot["telemetry"]["carrot_health"]["temp_c"] = json!(999);
        let model = json!({"active": true, "updated": 99.5});
        let value = diagnose(&hot, &model, 100.0).unwrap();
        assert_eq!(value.severity, Severity::Warning);
        assert_eq!(value.detail.as_deref(), Some("throttled"));
        assert!(value.active && value.temperature.is_none());
    }

    #[test]
    fn stale_health_is_unknown_and_a_stale_link_is_an_error() {
        let mut old = jetson("ready");
        old["telemetry_updated"] = json!(97.0);
        let value = diagnose(&old, &Value::Null, 100.0).unwrap();
        assert_eq!(value.severity, Severity::Unknown);
        assert!(!value.fresh && value.addresses.is_empty() && value.temperature.is_none());
        let value = diagnose(&jetson("ready"), &Value::Null, 102.5).unwrap();
        assert_eq!(value.state, "disconnected");
        assert_eq!(value.severity, Severity::Error);
        // A monotonic value from another boot is not current either.
        let value = diagnose(&jetson("ready"), &Value::Null, 50.0).unwrap();
        assert_eq!(value.state, "disconnected");
    }

    #[test]
    fn absence_is_quiet_but_a_failed_model_is_not() {
        assert_eq!(diagnose(&Value::Null, &Value::Null, 100.0), None);
        let waiting = json!({"state": "waiting", "updated": 99.0});
        assert_eq!(diagnose(&waiting, &Value::Null, 100.0), None);
        let value = diagnose(&jetson("waiting"), &Value::Null, 100.0).unwrap();
        assert_eq!(
            (value.state, value.severity),
            ("waiting", Severity::Unknown)
        );
        let failed = json!({"error": "model rejected", "updated": 99.0});
        let value = diagnose(&jetson("ready"), &failed, 100.0).unwrap();
        assert_eq!(value.severity, Severity::Error);
        assert_eq!(value.detail.as_deref(), Some("model rejected"));
        let value = diagnose(&jetson("waiting"), &failed, 100.0).unwrap();
        assert_eq!(value.severity, Severity::Error);
    }

    #[test]
    fn connection_stages_outlive_a_blocked_daemon() {
        let mut link = json!({"state": "connecting", "updated": 80.0,
            "preparation": {"stage": "usb-setup", "message": ""}});
        let value = diagnose(&link, &Value::Null, 100.0).unwrap();
        assert_eq!(
            (value.state, value.stage),
            ("connecting", Some("usb-setup"))
        );
        link["preparation"]["stage"] = json!("usb-probe");
        let value = diagnose(&link, &Value::Null, 100.0).unwrap();
        assert_eq!((value.state, value.stage), ("disconnected", None));
        link["updated"] = json!(93.0);
        let value = diagnose(&link, &Value::Null, 100.0).unwrap();
        assert_eq!(value.stage, Some("usb-probe"));
        link["preparation"] = json!("broken");
        let value = diagnose(&link, &Value::Null, 100.0).unwrap();
        assert_eq!(value.stage, Some("connecting"));
    }

    #[test]
    fn jetson_update_reports_its_own_stage() {
        let mut link = jetson("updating");
        link["host_update"] = json!({"state": "downloading", "fraction": 0.4});
        let value = diagnose(&link, &Value::Null, 100.0).unwrap();
        assert_eq!(value.severity, Severity::Warning);
        let update = value.update.unwrap();
        assert_eq!(
            (update.state.as_str(), update.fraction),
            ("downloading", Some(0.4))
        );
        link["host_update"] = json!({"state": "failed", "fraction": 7});
        let value = diagnose(&link, &Value::Null, 100.0).unwrap();
        assert_eq!(value.severity, Severity::Error);
        assert_eq!(value.update.unwrap().fraction, None);
    }

    #[test]
    fn peers_are_named_like_the_onroad_badge() {
        let label =
            |transport: &str, peer: Value| host(&json!({"transport": transport, "peer": peer}));
        let mac = json!({"protocol": 3, "backend": "ort", "device": "coreml-Apple M4 Pro"});
        assert_eq!(label("usb", mac.clone()), Host::Mac);
        assert_eq!(label("auto", mac.clone()), Host::Mac);
        assert_eq!(label("ios", mac), Host::Ios);
        let engine = json!({"protocol": 3, "backend": "ort", "device": "ane-both-Apple_A18_Pro"});
        assert_eq!(label("ios", engine), Host::Ios);
        let phone = json!({"protocol": 3, "backend": "litert", "device": "htp-SM8750"});
        assert_eq!(label("auto", phone.clone()), Host::Android);
        assert_eq!(label("android", phone.clone()), Host::Android);
        assert_eq!(label("usb", phone), Host::Other);
        let old = json!({"backend": "trt", "device": "Jetson Orin Nano"});
        assert_eq!(label("usb", old), Host::Jetson);
        assert_eq!(
            label(
                "usb",
                json!({"protocol": 3, "backend": "ort", "device": "coreml-Apple M0"})
            ),
            Host::Other
        );
        assert_eq!(host(&json!({})), Host::Other);
    }
}
