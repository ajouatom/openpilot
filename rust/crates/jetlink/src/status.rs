//! Source display status: saved HELLO is identity; only fresh telemetry is health.
use crate::peer::{self, Kind};
use serde::Serialize;
use serde_json::{json, Value};
use std::{fs, net::IpAddr, path::Path};
pub const LINK_STATUS: &str = "/dev/shm/carrot-jetlink.json";
pub const MODEL_STATUS: &str = "/dev/shm/carrot-jetlink-model.json";
pub const RECOVERY_STATUS: &str = "/dev/shm/carrot-egpu-recovery.json";
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct Badge {
    pub text: String,
    pub style: String,
}
impl Badge {
    fn new(text: impl Into<String>, style: &str) -> Self {
        Self {
            text: text.into(),
            style: style.into(),
        }
    }
}
fn numeric(value: &Value) -> Option<f64> {
    value
        .as_f64()
        .or_else(|| value.as_bool().map(|value| if value { 1. } else { 0. }))
}
fn float(value: &Value) -> Option<f64> {
    numeric(value).or_else(|| openpilot_runtime_core::python_float::parse(value.as_str()?))
}
fn truth(value: &Value) -> bool {
    match value {
        Value::Null => false,
        Value::Bool(value) => *value,
        Value::Number(_) => numeric(value) != Some(0.),
        Value::String(value) => !value.is_empty(),
        Value::Array(value) => !value.is_empty(),
        Value::Object(value) => !value.is_empty(),
    }
}
fn text(value: &Value) -> String {
    match value {
        Value::String(value) => value.clone(),
        Value::Null => "None".into(),
        Value::Bool(true) => "True".into(),
        Value::Bool(false) => "False".into(),
        _ => value.to_string(),
    }
}
fn limited(value: &Value) -> String {
    text(value).chars().take(240).collect()
}
pub fn read_json(path: &Path) -> Value {
    fs::read(path)
        .ok()
        .and_then(|data| serde_json::from_slice::<Value>(&data).ok())
        .filter(Value::is_object)
        .unwrap_or_else(|| json!({}))
}
/// Written within the last 3 s. Callers sample `now` before reading, so a
/// concurrent atomic replacement can carry a timestamp up to that read later
/// than `now` (carrot d3268a253); such a report is fresh, not stale. Status
/// files live in /dev/shm, so no earlier boot's clock can appear here.
/// A link still connecting (carrot `_fresh(..., handshake=True)`) outlives a
/// blocking HELLO and the reconnect pause (8 s), or a bounded root setup of
/// the gadget or the NCM network (22 s).
pub fn fresh(value: &Value, now: f64) -> bool {
    let limit = match (
        value["state"].as_str(),
        value["preparation"]["stage"].as_str(),
    ) {
        (Some("connecting"), Some("usb-setup" | "network-setup")) => 22.,
        (Some("connecting"), _) => 8.,
        _ => 3.,
    };
    numeric(&value["updated"]).is_some_and(|updated| (-1. ..limit).contains(&(now - updated)))
}
pub fn read_fresh(path: &Path, now: f64) -> Value {
    let value = read_json(path);
    if fresh(&value, now) {
        value
    } else {
        json!({})
    }
}
/// Whether the Jetlink model is the one driving now.
pub fn model_active(path: &Path, now: f64) -> bool {
    read_fresh(path, now)["active"] == true
}
pub fn read_recovery(path: &Path, now: f64) -> Value {
    let value = read_fresh(path, now);
    if matches!(
        value["state"].as_str(),
        Some("waiting" | "recovering" | "ready" | "stopped")
    ) {
        value
    } else {
        json!({})
    }
}
pub fn read_delivery(cache: &Path) -> Value {
    let value = read_json(&cache.join("status.json"));
    if numeric(&value["schema_version"]) == Some(1.)
        && matches!(
            value["state"].as_str(),
            Some(
                "checking"
                    | "downloading"
                    | "verifying"
                    | "ready"
                    | "waiting_for_ignition"
                    | "compiling"
                    | "compiled"
                    | "error"
                    | "waiting_for_network"
                    | "installing"
                    | "installed"
            )
        )
    {
        value
    } else {
        json!({})
    }
}
/// Why the eGPU does not drive; nothing to say while the Jetlink model does.
pub fn recovery_badge(value: &Value, model: &Value) -> Option<Badge> {
    if truth(&model["active"]) {
        return None;
    }
    Some(match value["state"].as_str()? {
        "waiting" | "recovering" => Badge::new("eGPU RETRY", "loading"),
        "ready" => Badge::new("eGPU READY", "ready"),
        "stopped" => Badge::new("eGPU ERROR", "error"),
        _ => return None,
    })
}
pub fn delivery_badge(value: &Value) -> Option<Badge> {
    Some(match value["state"].as_str()? {
        "waiting_for_network" => Badge::new(
            if value["error_code"] == "clock" {
                "eGPU CLOCK"
            } else {
                "eGPU NET"
            },
            "loading",
        ),
        "downloading" | "verifying" | "installing" => Badge::new("eGPU SETUP", "loading"),
        "installed" => Badge::new("eGPU NEXT", "ready"),
        "error" => Badge::new(
            if value["error_code"] == "rejected" {
                "eGPU FILE"
            } else {
                "eGPU ERROR"
            },
            "error",
        ),
        _ => return None,
    })
}
pub fn update_badge(value: &Value) -> Badge {
    match value["state"].as_str() {
        Some("waiting_internet") => {
            Badge::new("Jetson 업데이트 필요 · 인터넷 연결 대기", "loading")
        }
        Some("downloading") => {
            let percent = numeric(&value["fraction"])
                .filter(|value| (0. ..=1.).contains(value))
                .map_or_else(String::new, |value| {
                    format!(
                        " {:.0}%",
                        if value == 0. {
                            0.
                        } else {
                            (value * 100.).trunc()
                        }
                    )
                });
            Badge::new(format!("Jetson 업데이트 다운로드 중{percent}"), "loading")
        }
        Some("verifying") => Badge::new("Jetson 업데이트 검증·적용 중", "loading"),
        Some("failed") => Badge::new("Jetson 업데이트 실패 · 재시도 대기", "error"),
        _ => Badge::new("Jetson 업데이트 확인 중", "loading"),
    }
}
/// The model library's name for a Jetson graph, as carrot's
/// `contracts.model_name`. Asked every second, so each answer is kept: the
/// catalog and the boot's Parallax package do not change while running.
fn catalog_name(sha256: &str) -> Option<String> {
    static NAMES: std::sync::Mutex<std::collections::BTreeMap<String, Option<String>>> =
        std::sync::Mutex::new(std::collections::BTreeMap::new());
    let mut names = NAMES.lock().ok()?;
    if let Some(name) = names.get(sha256) {
        return name.clone();
    }
    let library = crate::jetson_model::library();
    let name = if sha256 == crate::parallax::MODEL_SHA {
        crate::jetson_model::pick(&library)
            .ok()
            .filter(|pick| pick.spec.sha256 == sha256)
            .map(|pick| pick.name)
    } else {
        library.available().ok().and_then(|models| {
            models.iter().find_map(|(key, entry)| {
                (library.model_spec(key).ok()?["sha256"] == sha256)
                    .then(|| entry["name"].as_str().map(str::to_owned))?
            })
        })
    };
    names.insert(sha256.to_owned(), name.clone());
    name
}
pub fn model_name(sha256: &str) -> String {
    if let Some(name) = crate::jetson_pick::model_name(sha256) {
        return name.into();
    }
    match sha256 {
        "09d080f36965bb2a0790500452bd328aa03c484d0222aa79d1ad9f021a522aec" => "Cinque v2".into(),
        crate::contract::SHA256 => "Native Cinque v3".into(),
        _ => catalog_name(sha256).unwrap_or_else(|| {
            format!("App model {}", sha256.chars().take(12).collect::<String>())
        }),
    }
}

/// Where a connection stopped, for the errors a user can act on. The peer's
/// own text follows it in the web card.
fn stopped_at(error: &str) -> Option<&'static str> {
    [
        (
            crate::parallax::MISMATCH,
            "버전 다름 · 콤마와 Jetson 재시작 필요",
        ),
        (
            crate::client::NOT_INSTALLED,
            "모델 없음 · 콤마와 Jetson 재시작 필요",
        ),
        (
            "host lacks v2 stateful support",
            "프로그램이 옛 버전 · 갱신 필요",
        ),
        ("unsupported USB speed", "USB3 케이블 필요"),
        ("deadline exceeded", "응답 없음"),
        ("gadget setup failed", "USB 준비 실패"),
        ("preparation failed", "모델 준비 실패"),
        ("engine failed", "모델 준비 실패"),
        (crate::runtime::TOO_SLOW, "속도 부족 · 내장 모델 주행"),
    ]
    .into_iter()
    .find_map(|(text, step)| error.contains(text).then_some(step))
}
/// The step in front of its error, or the error alone.
fn explained(error: String) -> String {
    match stopped_at(&error) {
        Some(step) => format!("{step} ({error})"),
        None => error,
    }
}

/// carrot's `preparation_text`: what a host that is not driving yet is doing.
pub fn preparation_text(link: &Value, model: &Value) -> &'static str {
    if truth(&model["active"]) {
        return "";
    }
    let preparation = &link["preparation"];
    match (link["state"].as_str(), preparation["stage"].as_str()) {
        (Some("connecting"), stage) => match stage {
            Some("usb-setup") => "USB 연결 준비 중",
            Some("network-setup") => "USB 통신 준비 중",
            Some("runtime-handoff") => "실행 프로그램 시작 중",
            Some("waiting-host") => "응답 대기 중",
            Some("usb-probe") => "응답 확인 중",
            Some("transport-selection") => "연결 장치 확인 중",
            _ => "연결 대기",
        },
        (Some("loading"), Some("resident-wait")) => "시동 끄고 모델 준비 필요",
        (Some("loading"), Some("waiting")) => {
            if text(&preparation["message"])
                .to_lowercase()
                .contains("ignition off")
            {
                "시동 끄고 모델 준비 필요"
            } else {
                "모델 준비 보류"
            }
        }
        (Some("loading"), _) => "모델 준비 중",
        (Some("ready"), _) if truth(model) => {
            if truth(&model["warp_preparing"]) {
                "콤마 영상 준비 중"
            } else {
                "모델 전환 대기"
            }
        }
        _ => "",
    }
}

pub fn host_label(value: &Value, mode: &str) -> &'static str {
    if !value.is_object() {
        return "Jetlink";
    }
    let mode = if mode == "auto" {
        match peer::classify(value, "usb") {
            Some(Kind::Mac) => "usb",
            Some(Kind::Android) => "android",
            _ => "auto",
        }
    } else {
        mode
    };
    if mode == "ios" && peer::classify(value, "tcp") == Some(Kind::Ios) {
        return "iOS";
    }
    if mode == "android" && peer::classify(value, "usb") == Some(Kind::Android) {
        return "Android";
    }
    match value["carrot_host"].as_str() {
        Some("jetson") => return "jetSON",
        Some("mac") => return "MAC",
        _ => {}
    }
    if value["backend"] == "trt"
        && text(value.get("device").unwrap_or(&Value::String(String::new())))
            .to_lowercase()
            .contains("orin")
    {
        return "jetSON";
    }
    if mode == "usb" && peer::classify(value, "usb") == Some(Kind::Mac) {
        return "MAC";
    }
    "Jetlink"
}
#[derive(Clone, Debug, Serialize)]
pub struct Diagnostics {
    pub label: String,
    pub state: String,
    pub severity: String,
    pub reason: String,
    pub addresses: Vec<String>,
    pub temp_c: Option<Value>,
    pub active: bool,
    pub fresh: bool,
    /// The model the host serves or prepares, for the web's model library.
    pub sha256: Option<String>,
    /// Download/upload/build progress while preparing it.
    pub preparation: Value,
}
pub fn diagnostics(saved: &Value, link: &Value, model: &Value, now: f64) -> Option<Diagnostics> {
    if !truth(&saved["peer"])
        && !matches!(
            saved["state"].as_str(),
            Some("connecting" | "loading" | "retrying" | "blocked")
        )
        && !truth(&model["active"])
    {
        return None;
    }
    let mut result = Diagnostics {
        label: host_label(&saved["peer"], saved["transport"].as_str().unwrap_or("usb")).into(),
        state: link["state"].as_str().unwrap_or("disconnected").into(),
        severity: "unknown".into(),
        reason: preparation_text(link, model).into(),
        addresses: Vec::new(),
        temp_c: None,
        active: truth(&model["active"]),
        fresh: false,
        sha256: link["sha256"]
            .as_str()
            .filter(|sha| sha.len() == 64 && sha.bytes().all(|b| b.is_ascii_hexdigit()))
            .map(str::to_owned),
        preparation: if link["state"] == "loading" {
            let item = &link["preparation"];
            serde_json::json!({
                "stage": item["stage"].as_str().map(|v| v.chars().take(40).collect::<String>()),
                "fraction": item["fraction"].as_f64().filter(|v| (0. ..=1.).contains(v)),
                "message": item["message"].as_str().map(|v| v.chars().take(200).collect::<String>()),
            })
        } else {
            Value::Null
        },
    };
    let preparation = &link["preparation"];
    if link["state"] == "loading"
        && matches!(
            preparation["stage"].as_str(),
            Some("waiting" | "resident-wait")
        )
    {
        let message = preparation.get("message").map_or_else(String::new, text);
        let message: String = message.chars().take(160).collect();
        result.reason = format!("{} · {message}", result.reason)
            .trim_end_matches([' ', '·'])
            .to_owned();
    }
    if link["state"] == "updating" && result.label == "jetSON" {
        let badge = update_badge(&link["host_update"]);
        result.severity = if badge.style == "error" {
            "error"
        } else {
            "warning"
        }
        .into();
        result.reason = badge.text;
        result.fresh = true;
        result.active = false;
        return Some(result);
    }
    let error = if !truth(&model["active"]) && truth(&model["error"]) {
        explained(limited(&model["error"]))
    } else {
        String::new()
    };
    if !error.is_empty() {
        result.severity = "error".into();
        result.reason = error.clone();
    }
    if link["state"] == "waiting" && !truth(&model["active"]) && error.is_empty() {
        result.reason = "Host not connected".into();
        return Some(result);
    }
    if matches!(
        result.state.as_str(),
        "retrying" | "stopped" | "disconnected" | "waiting" | "blocked"
    ) {
        result.severity = "error".into();
        result.reason = if truth(&link["error"]) {
            explained(limited(&link["error"]))
        } else {
            "Host connection unavailable".into()
        };
        return Some(result);
    }
    let health = &link["telemetry"]["carrot_health"];
    let age = float(&link["telemetry_updated"])
        .zip(float(&health["age_s"]))
        .map(|(updated, age)| now - updated + age);
    if !age.is_some_and(|age| (0. ..3.).contains(&age)) {
        return Some(result);
    }
    result.fresh = true;
    result.severity = health["severity"]
        .as_str()
        .filter(|value| matches!(*value, "ok" | "warning" | "error" | "unknown"))
        .unwrap_or("unknown")
        .into();
    result.reason = health.get("reason").map_or_else(String::new, limited);
    if numeric(&health["temp_c"])
        .is_some_and(|value| value.is_finite() && (-20. ..=150.).contains(&value))
    {
        result.temp_c = Some(health["temp_c"].clone());
    }
    if let Some(entries) = health["addresses"].as_array() {
        for entry in entries.iter().take(8) {
            let address = entry["address"]
                .as_str()
                .and_then(|value| value.parse::<IpAddr>().ok())
                .or_else(|| {
                    entry["address"]
                        .as_u64()
                        .and_then(|value| u32::try_from(value).ok())
                        .map(|value| IpAddr::V4(value.into()))
                });
            if let Some(address) = address {
                let local = match address {
                    IpAddr::V4(value) => value.is_link_local(),
                    IpAddr::V6(value) => value.is_unicast_link_local(),
                };
                if !address.is_loopback() && !address.is_unspecified() && !local {
                    result.addresses.push(address.to_string());
                }
            }
        }
    }
    if !error.is_empty() {
        result.severity = "error".into();
        result.reason = error;
    } else if result.severity == "ok" && !result.active {
        let progress = preparation_text(link, model);
        if !progress.is_empty() {
            result.reason = progress.into();
        }
    }
    Some(result)
}
pub fn badge(saved: &Value, link: &Value, model: &Value, now: f64) -> Option<Badge> {
    let mut label =
        host_label(&link["peer"], link["transport"].as_str().unwrap_or("usb")).to_owned();
    if link["state"] == "updating" && label == "jetSON" {
        return Some(update_badge(&link["host_update"]));
    }
    if let Some(health) = diagnostics(saved, link, model, now) {
        label = health.label;
        if health.state == "waiting" && health.severity == "unknown" {
            return None;
        }
        if health.severity == "error" {
            let step = stopped_at(&health.reason).unwrap_or("ERROR");
            return Some(Badge::new(format!("{label} {step}"), "error"));
        }
        if health.severity == "warning" {
            return Some(Badge::new(format!("{label} HOT"), "loading"));
        }
        if label == "jetSON"
            && link["state"] == "ready"
            && (!health.fresh || health.severity == "unknown")
        {
            return Some(Badge::new(format!("{label} DATA?"), "loading"));
        }
    }
    if truth(&model["active"]) {
        return Some(Badge::new(label, "active"));
    }
    // Connecting and loading always have a progress text.
    let progress = preparation_text(link, model);
    if !progress.is_empty() {
        return Some(Badge::new(format!("{label} {progress}"), "loading"));
    }
    Some(match link["state"].as_str()? {
        "ready" => Badge::new(format!("{label} READY"), "ready"),
        "retrying" => Badge::new(format!("{label} RETRY"), "error"),
        _ => return None,
    })
}
pub fn write(path: &Path, value: &Value) -> std::io::Result<()> {
    let temporary = path.with_extension("tmp");
    fs::write(&temporary, serde_json::to_vec(value)?)?;
    fs::rename(temporary, path)
}

#[cfg(test)]
mod freshness_tests {
    use super::fresh;
    use serde_json::json;

    #[test]
    fn an_egpu_that_gave_up_does_not_cover_the_jetson_that_drives() {
        let stopped = json!({"state": "stopped"});
        let badge = |active: bool| super::recovery_badge(&stopped, &json!({ "active": active }));
        assert_eq!(badge(false).unwrap().text, "eGPU ERROR");
        assert!(badge(true).is_none());
    }

    #[test]
    fn a_report_written_after_the_reader_sampled_its_clock_is_fresh() {
        // carrot d3268a253: the read follows the clock sample, so `updated`
        // can be slightly newer than `now`.
        assert!(fresh(&json!({"updated": 100.2}), 100.));
        assert!(fresh(&json!({"updated": 100.}), 102.9));
        assert!(!fresh(&json!({"updated": 100.}), 103.));
        assert!(!fresh(&json!({"updated": 105.}), 100.));
        assert!(!fresh(&json!({}), 100.));
    }
}

#[cfg(test)]
mod badge_tests {
    //! tools/jetlink/test_connection_startup.py (badge part).
    use super::*;
    use serde_json::json;

    fn link(state: &str, stage: &str) -> Value {
        json!({"updated": 20., "state": state, "peer": {"carrot_host": "jetson"},
               "error": "", "preparation": {"stage": stage}})
    }
    fn shown(link: &Value, model: &Value, now: f64) -> Option<(String, String)> {
        let fresh_link = if fresh(link, now) { link } else { &Value::Null };
        let model = if fresh(model, now) {
            model
        } else {
            &Value::Null
        };
        badge(link, fresh_link, model, now).map(|b| (b.text, b.style))
    }
    fn pair(text: &str, style: &str) -> Option<(String, String)> {
        Some((text.into(), style.into()))
    }
    fn idle() -> Value {
        json!({"updated": 20., "active": false, "error": ""})
    }

    #[test]
    fn wait_and_model_preparation_are_progress_not_red() {
        let mut waiting = link("connecting", "waiting-host");
        waiting["error"] = json!("last unanswered initial HELLO");
        assert_eq!(
            shown(&waiting, &idle(), 20.),
            pair("jetSON 응답 대기 중", "loading")
        );
        assert_eq!(
            shown(&link("loading", "hello"), &idle(), 20.),
            pair("jetSON 모델 준비 중", "loading")
        );
    }

    #[test]
    fn deferred_and_resident_waits_explain_ignition_off() {
        for (message, text) in [
            (
                "Jetlink model setup requires ignition off",
                "시동 끄고 모델 준비 필요",
            ),
            ("Jetson disconnected", "모델 준비 보류"),
        ] {
            let mut value = link("loading", "waiting");
            value["preparation"]["message"] = json!(message);
            assert_eq!(
                shown(&value, &idle(), 20.),
                pair(&format!("jetSON {text}"), "loading")
            );
            let health = diagnostics(&value, &value, &idle(), 20.).unwrap();
            assert!(health.reason.contains(message));
        }
        assert_eq!(
            shown(&link("loading", "resident-wait"), &idle(), 20.),
            pair("jetSON 시동 끄고 모델 준비 필요", "loading")
        );
    }

    #[test]
    fn a_blocking_hello_does_not_expire_as_an_error_but_a_stall_does() {
        let value = link("connecting", "waiting-host");
        for age in [3., 5., 7.9] {
            assert_eq!(
                shown(&value, &idle(), 20. + age),
                pair("jetSON 응답 대기 중", "loading")
            );
        }
        let model = json!({"updated": 28., "active": false, "error": ""});
        assert_eq!(shown(&value, &model, 28.), pair("jetSON ERROR", "error"));
        for state in ["ready", "loading", "retrying", "blocked"] {
            let model = json!({"updated": 23., "active": false, "error": ""});
            assert_eq!(
                shown(&link(state, "x"), &model, 23.),
                pair("jetSON ERROR", "error")
            );
        }
    }

    #[test]
    fn setup_lease_covers_the_bounded_helper_without_hiding_failure() {
        for (stage, text) in [
            ("usb-setup", "USB 연결 준비 중"),
            ("network-setup", "USB 통신 준비 중"),
        ] {
            let value = link("connecting", stage);
            let model = |now: f64| json!({"updated": now, "active": false, "error": ""});
            assert_eq!(
                shown(&value, &model(40.), 40.),
                pair(&format!("jetSON {text}"), "loading")
            );
            assert_eq!(
                shown(&value, &model(42.), 42.),
                pair("jetSON ERROR", "error")
            );
            let mut blocked = value.clone();
            blocked["state"] = json!("blocked");
            blocked["error"] = json!("unsafe cleanup");
            assert_eq!(shown(&blocked, &idle(), 20.), pair("jetSON ERROR", "error"));
        }
    }

    #[test]
    fn a_real_error_overrides_startup_progress() {
        for (state, model_error) in [
            ("blocked", ""),
            ("retrying", ""),
            ("connecting", "inference failed"),
            ("loading", "warp validation failed"),
        ] {
            let mut value = link(state, "waiting-host");
            value["error"] = json!("failed");
            let model = json!({"updated": 20., "active": false, "error": model_error});
            assert_eq!(shown(&value, &model, 20.), pair("jetSON ERROR", "error"));
        }
    }

    #[test]
    fn a_known_failure_names_the_step_it_stopped_at() {
        let mut value = link("retrying", "x");
        for (error, step) in [
            (
                crate::Error::Contract(crate::parallax::MISMATCH).to_string(),
                "버전 다름 · 콤마와 Jetson 재시작 필요",
            ),
            (
                crate::Error::Contract(crate::client::NOT_INSTALLED).to_string(),
                "모델 없음 · 콤마와 Jetson 재시작 필요",
            ),
            (crate::Error::Deadline.to_string(), "응답 없음"),
        ] {
            value["error"] = json!(error);
            assert_eq!(
                shown(&value, &idle(), 20.),
                pair(&format!("jetSON {step}"), "error")
            );
            let reason = diagnostics(&value, &value, &idle(), 20.).unwrap().reason;
            assert_eq!(reason, format!("{step} ({error})"));
        }
        // A ready peer that is too slow to drive.
        let ready = link("ready", "ready");
        let model = json!({"updated": 20., "active": false,
            "error": format!("Jetlink {} 55 ms", crate::runtime::TOO_SLOW)});
        assert_eq!(
            shown(&ready, &model, 20.),
            pair("jetSON 속도 부족 · 내장 모델 주행", "error")
        );
    }

    #[test]
    fn a_ready_host_explains_the_warp_then_says_it_is_used() {
        let mut value = link("ready", "ready");
        value["telemetry_updated"] = json!(20.);
        value["telemetry"] = json!({"carrot_health": {"age_s": 0., "severity": "ok"}});
        let mut model =
            json!({"updated": 20., "active": false, "error": "", "warp_preparing": true});
        assert_eq!(
            shown(&value, &model, 20.),
            pair("jetSON 콤마 영상 준비 중", "loading")
        );
        assert_eq!(
            diagnostics(&value, &value, &model, 20.).unwrap().reason,
            "콤마 영상 준비 중"
        );
        model["warp_preparing"] = json!(false);
        assert_eq!(
            shown(&value, &model, 20.),
            pair("jetSON 모델 전환 대기", "loading")
        );
        model["active"] = json!(true);
        assert_eq!(shown(&value, &model, 20.), pair("jetSON", "active"));
        // All active hosts use their bare label.
        value["peer"] = json!({"carrot_host": "mac"});
        assert_eq!(shown(&value, &model, 20.), pair("MAC", "active"));
    }
}
