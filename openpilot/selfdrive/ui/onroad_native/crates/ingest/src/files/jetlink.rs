//! 링크로 이어진 연산 장치(Jetson · Mac · 휴대폰). `common/jetlink_status.py` `badge`

use model::{Compute, ComputeState};
use serde_json::Value;

use super::compute::badge;
use super::{age, text, truthy};

const MAX_AGE: f64 = 3.0;
/// 연결을 여는 동안은 소식이 뜸하다.
const CONNECTING_MAX_AGE: f64 = 8.0;
const SETUP_MAX_AGE: f64 = 22.0;

/// 두 상태 파일의 값. 읽지 못했으면 `Null`이다.
pub(super) fn status(saved: &Value, model: &Value, now: f64) -> Option<Compute> {
    let link = if fresh(saved, link_max_age(saved), now) { saved } else { &Value::Null };
    let model = if fresh(model, MAX_AGE, now) { model } else { &Value::Null };
    let state = text(link, "state");
    let running = truthy(model, "active");
    let label = host_label(saved);
    if state == "updating" && label == "jetSON" {
        return Some(updating(&link["host_update"]));
    }
    if known_host(saved) || running {
        match health(link, model, running, now) {
            Health::Absent => return None,
            Health::Error => return Some(badge(format!("{label} ERROR"), ComputeState::Error)),
            Health::Hot => return Some(badge(format!("{label} HOT"), ComputeState::Loading)),
            Health::Unknown if label == "jetSON" && state == "ready" => {
                return Some(badge(format!("{label} DATA?"), ComputeState::Loading));
            }
            Health::Unknown | Health::Good => {}
        }
    }
    if running {
        return Some(badge(label, ComputeState::Active));
    }
    let (word, state) = match state {
        "ready" if truthy(model, "warp_preparing") => ("콤마 영상 준비 중", ComputeState::Loading),
        "ready" if truthy_object(model) => ("모델 전환 대기", ComputeState::Loading),
        "ready" => ("READY", ComputeState::Ready),
        "connecting" => (connecting(link), ComputeState::Loading),
        "loading" => (loading(link), ComputeState::Loading),
        "retrying" => ("RETRY", ComputeState::Error),
        _ => return None,
    };
    Some(badge(format!("{label} {word}"), state))
}

fn truthy_object(value: &Value) -> bool {
    value.as_object().is_some_and(|fields| !fields.is_empty())
}

/// 한 번이라도 이어졌거나 잇는 중인 장치가 있다.
fn known_host(saved: &Value) -> bool {
    truthy(saved, "peer") || matches!(text(saved, "state"), "connecting" | "loading" | "retrying" | "blocked")
}

fn fresh(value: &Value, limit: f64, now: f64) -> bool {
    age(value, "updated", now).is_some_and(|age| age < limit)
}

fn link_max_age(link: &Value) -> f64 {
    match (text(link, "state"), stage(link)) {
        ("connecting", "usb-setup" | "network-setup") => SETUP_MAX_AGE,
        ("connecting", _) => CONNECTING_MAX_AGE,
        _ => MAX_AGE,
    }
}

fn stage(link: &Value) -> &str {
    text(&link["preparation"], "stage")
}

enum Health {
    /// 장치가 없다. 고장이 아니라서 아무것도 띄우지 않는다
    Absent,
    Error,
    Hot,
    Good,
    Unknown,
}

/// `jetlink_status.py` `diagnostics`
fn health(link: &Value, model: &Value, running: bool, now: f64) -> Health {
    let model_error = !running && truthy(model, "error");
    let state = text(link, "state");
    if state == "waiting" && !running && !model_error {
        return Health::Absent;
    }
    let lost = matches!(state, "" | "retrying" | "stopped" | "disconnected" | "waiting" | "blocked");
    if lost || model_error {
        return Health::Error;
    }
    let report = &link["telemetry"]["carrot_health"];
    let (sent, before) = (link["telemetry_updated"].as_f64(), report["age_s"].as_f64());
    let measured = sent.zip(before).map(|(sent, before)| now - sent + before);
    if !measured.is_some_and(|age| (0.0..MAX_AGE).contains(&age)) {
        return Health::Unknown;
    }
    match text(report, "severity") {
        "error" => Health::Error,
        "warning" => Health::Hot,
        "ok" => Health::Good,
        _ => Health::Unknown,
    }
}

/// `jetlink_status.py` `preparation_text`
fn connecting(link: &Value) -> &'static str {
    match stage(link) {
        "usb-setup" => "USB 연결 준비 중",
        "network-setup" => "USB 통신 준비 중",
        "runtime-handoff" => "실행 프로그램 시작 중",
        "waiting-host" => "응답 대기 중",
        "usb-probe" => "응답 확인 중",
        "transport-selection" => "연결 장치 확인 중",
        _ => "연결 대기",
    }
}

fn loading(link: &Value) -> &'static str {
    let message = text(&link["preparation"], "message").to_lowercase();
    match stage(link) {
        "resident-wait" => "시동 끄고 모델 준비 필요",
        "waiting" if message.contains("ignition off") => "시동 끄고 모델 준비 필요",
        "waiting" => "모델 준비 보류",
        _ => "모델 준비 중",
    }
}

/// `jetlink_status.py` `update_badge`
fn updating(update: &Value) -> Compute {
    let (words, state) = match text(update, "state") {
        "waiting_internet" => ("Jetson 업데이트 필요 · 인터넷 연결 대기", ComputeState::Loading),
        "downloading" => {
            let share = update["fraction"].as_f64().filter(|share| (0.0..=1.0).contains(share));
            let percent = share.map(|share| format!(" {}%", (share * 100.0) as u32)).unwrap_or_default();
            return badge(format!("Jetson 업데이트 다운로드 중{percent}"), ComputeState::Loading);
        }
        "verifying" => ("Jetson 업데이트 검증·적용 중", ComputeState::Loading),
        "failed" => ("Jetson 업데이트 실패 · 재시도 대기", ComputeState::Error),
        _ => ("Jetson 업데이트 확인 중", ComputeState::Loading),
    };
    badge(words, state)
}

/// `jetlink_status.py` `host_label`
fn host_label(link: &Value) -> &'static str {
    let peer = &link["peer"];
    let transport = link.get("transport").and_then(Value::as_str).unwrap_or("usb");
    let (mac, phone) = (is_mac(peer), is_app(peer));
    match transport {
        "ios" if phone && peer["backend"] == "ort" && is_apple(text(peer, "device"), "am") => return "iOS",
        "android" if is_android(peer, phone) => return "Android",
        "auto" if !mac && is_android(peer, phone) => return "Android",
        _ => {}
    }
    match text(peer, "carrot_host") {
        "jetson" => return "jetSON",
        "mac" => return "MAC",
        _ => {}
    }
    if peer["backend"] == "trt" && text(peer, "device").to_lowercase().contains("orin") {
        return "jetSON";
    }
    if mac && matches!(transport, "usb" | "auto") { "MAC" } else { "Jetlink" }
}

/// `jetlink_peer.py` `is_mac_peer`
fn is_mac(peer: &Value) -> bool {
    matches!(peer["protocol"].as_i64(), Some(2 | 3))
        && (peer["carrot_host"].is_null() || peer["carrot_host"] == "mac")
        && peer["backend"] == "ort"
        && is_apple(text(peer, "device"), "m")
}

/// `jetlink_peer.py` `may_provision`. 휴대폰 앱이 스스로 알리는 모양이다.
fn is_app(peer: &Value) -> bool {
    peer["protocol"].as_i64() == Some(3) && peer["carrot_host"].is_null()
}

fn is_android(peer: &Value, app: bool) -> bool {
    let device = text(peer, "device").to_lowercase();
    let chip = ["htp-whole-", "htp-", "gpu-", "npu-"].iter().find_map(|kind| device.strip_prefix(kind));
    let named = |name: &str| {
        !name.is_empty() && name.chars().all(|c| c.is_ascii_alphanumeric() || matches!(c, '_' | '.' | '-'))
    };
    app && matches!(text(peer, "backend"), "ort" | "litert") && chip.is_some_and(named)
}

/// `coreml-Apple M3 Pro` 같은 이름. `families`는 받아들일 칩 머리글자다.
fn is_apple(device: &str, families: &str) -> bool {
    let device = device.to_lowercase();
    let separated = |rest: &str| rest.strip_prefix([' ', '_', '-']).map(str::to_owned);
    let chip = ["coreml", "ane-whole", "ane-both", "ane"]
        .iter()
        .find_map(|engine| device.strip_prefix(engine)?.strip_prefix("-apple"))
        .and_then(separated);
    let Some(chip) = chip else { return false };
    let Some(number) = chip.strip_prefix(|c| families.contains(c)) else { return false };
    let grade = number.trim_start_matches(|c: char| c.is_ascii_digit());
    let digits = &number[..number.len() - grade.len()];
    let known = grade.is_empty() || separated(grade).is_some_and(|g| matches!(&*g, "pro" | "max" | "ultra"));
    !digits.is_empty() && !digits.starts_with('0') && known
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    const NOW: f64 = 100.0;

    fn jetson(state: &str) -> Value {
        json!({"updated": 99.0, "state": state, "peer": {"carrot_host": "jetson"},
               "telemetry_updated": 99.0, "telemetry": {"carrot_health": {"age_s": 0.5, "severity": "ok"}}})
    }

    fn label(link: &Value, model: &Value) -> Option<(String, ComputeState)> {
        status(link, model, NOW).map(|shown| (shown.label, shown.state))
    }

    #[test]
    fn follows_a_jetson_from_link_to_drive() {
        let running = json!({"updated": 99.0, "active": true});
        assert_eq!(label(&Value::Null, &Value::Null), None);
        assert_eq!(label(&jetson("waiting"), &Value::Null), None);
        let ready = label(&jetson("ready"), &Value::Null);
        assert_eq!(ready, Some(("jetSON READY".into(), ComputeState::Ready)));
        let active = label(&jetson("ready"), &running);
        assert_eq!(active, Some(("jetSON".into(), ComputeState::Active)));
        assert_eq!(label(&jetson("retrying"), &running).unwrap().0, "jetSON ERROR");
    }

    #[test]
    fn heat_and_silence_are_told_apart() {
        let mut link = jetson("ready");
        link["telemetry"]["carrot_health"]["severity"] = json!("warning");
        assert_eq!(label(&link, &Value::Null).unwrap().0, "jetSON HOT");
        link["telemetry_updated"] = json!(90.0);
        assert_eq!(label(&link, &Value::Null).unwrap().0, "jetSON DATA?");
        link["updated"] = json!(90.0);
        assert_eq!(label(&link, &Value::Null).unwrap().0, "jetSON ERROR");
    }

    #[test]
    fn setup_steps_may_take_longer() {
        let mut link = json!({"updated": 85.0, "state": "connecting", "preparation": {"stage": "usb-setup"}});
        assert_eq!(label(&link, &Value::Null).unwrap().0, "Jetlink USB 연결 준비 중");
        link["preparation"]["stage"] = json!("usb-probe");
        assert_eq!(label(&link, &Value::Null).unwrap().0, "Jetlink ERROR");
    }

    #[test]
    fn hosts_are_named_from_what_they_say() {
        let named = |transport: &str, peer: Value| host_label(&json!({"transport": transport, "peer": peer}));
        let app = |backend: &str, device: &str| json!({"protocol": 3, "backend": backend, "device": device});
        assert_eq!(named("usb", app("ort", "coreml-Apple M3 Pro")), "MAC");
        assert_eq!(named("ios", app("ort", "ane-whole-Apple A17")), "iOS");
        assert_eq!(named("ios", app("ort", "ane-both-Apple_A18_Pro")), "iOS");
        assert_eq!(named("android", app("litert", "htp-SM8650")), "Android");
        assert_eq!(named("auto", app("ort", "gpu-Adreno_750")), "Android");
        assert_eq!(named("usb", json!({"backend": "trt", "device": "AGX Orin"})), "jetSON");
        assert_eq!(named("usb", app("ort", "coreml-Apple M0")), "Jetlink");
    }
}
