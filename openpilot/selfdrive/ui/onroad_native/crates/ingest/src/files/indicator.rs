//! 자동 방향지시등 안내. `common/indicator_display.py` `clean` · `lines`

use model::{Indicator, IndicatorStatus};
use serde_json::Value;

use super::{age, text};

pub(super) const MAX_BYTES: u64 = 1024;
const MAX_AGE: f64 = 0.6;

/// 모르는 값이 하나라도 있으면 안내하지 않는다.
pub(super) fn parse(value: &Value, now: f64) -> Option<Indicator> {
    let current = age(value, "stamp", now)? < MAX_AGE && value.get("version")?.as_i64()? == 1;
    if !current {
        return None;
    }
    let (state, status) = state(text(value, "state"))?;
    let side = match text(value, "direction") {
        "left" => "좌",
        "right" => "우",
        _ => return None,
    };
    let (origin, reason) = (origin(text(value, "origin"))?, reason(text(value, "reason"))?);
    let lamp = lamp(text(value, "lamp"))?;
    Some(Indicator {
        text1: format!("{side} · {origin} · {state}"),
        text2: format!("{reason} / 차량 램프 {lamp}"),
        status,
    })
}

fn state(name: &str) -> Option<(&'static str, IndicatorStatus)> {
    Some(match name {
        "prepare" => ("준비", IndicatorStatus::Pending),
        "request" => ("점등 요청", IndicatorStatus::Pending),
        "confirmed" => ("점등 확인", IndicatorStatus::Confirmed),
        "ended" => ("종료", IndicatorStatus::Ended),
        _ => return None,
    })
}

fn lamp(name: &str) -> Option<&'static str> {
    Some(match name {
        "left" => "좌 ON",
        "right" => "우 ON",
        "both" => "양쪽 ON",
        "off" => "OFF",
        "unknown" => "미확인",
        _ => return None,
    })
}

fn origin(name: &str) -> Option<&'static str> {
    Some(match name {
        "turn" => "TBT 턴",
        "lane" => "ATC 차선변경",
        "tbt" => "TBT 우측",
        "manual" => "운전자 차선접근",
        "manual_turn" => "운전자 수동 턴",
        "model_path" => "모델 경로",
        "model_desire" => "모델 차선변경",
        "model_turn" => "모델 턴",
        "bluetooth" => "BT 리모컨",
        _ => return None,
    })
}

fn reason(name: &str) -> Option<&'static str> {
    Some(match name {
        "confirming" => "조건 확인 중",
        "approach" => "턴 지점 접근",
        "turning" => "턴 진행 중",
        "boundary" => "차선 경계 접근 중",
        "waiting_conditions" => "차선·주변 조건 대기",
        "front" => "전방 거리·상대속도 조건 대기",
        "bsd" => "우측 BSD 감지",
        "admission" => "송신 조건 확인 중",
        "inputs" => "입력 상태 대기",
        "peer" => "수신 장치 확인 대기",
        "completed" => "완료",
        "returned" => "차선 안으로 복귀",
        "geometry" => "차선 위치 불확실",
        "relabel" => "차선 위치 변경",
        "driver_opposite" => "운전자 반대 조향",
        "driver" | "driver_override" => "운전자 조작",
        "route_or_distance" => "경로·거리 조건 종료",
        "route" => "경로 조건 종료",
        "timeout" => "유지 시간 종료",
        "cancelled" | "ended" => "요청 종료",
        "disabled" => "기능 꺼짐",
        "start" => "시작 조건 종료",
        "atc" => "다른 ATC 동작",
        "start_timeout" => "차선변경 시작 대기 초과",
        "isolation" => "이전 표시 깜박이 종료 대기",
        "turn_started" => "턴 시작",
        "maneuver" => "차선변경 조건 종료",
        "interrupted" => "차선변경 중단",
        "route_jump" => "경로 거리 변경",
        "invalid" => "입력 무효",
        "active" => "유지 중",
        "waiting" => "시작 대기",
        "changing" => "차선변경 중",
        "finishing" => "차선변경 마무리",
        "trigger" => "조건 충족",
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn writes_the_two_legacy_lines() {
        let mut value = json!({"version": 1, "stamp": 10.0, "state": "confirmed", "origin": "lane",
                               "direction": "left", "reason": "changing", "lamp": "left"});
        let shown = parse(&value, 10.5).unwrap();
        assert_eq!(shown.text1, "좌 · ATC 차선변경 · 점등 확인");
        assert_eq!(shown.text2, "차선변경 중 / 차량 램프 좌 ON");
        assert_eq!(shown.status, IndicatorStatus::Confirmed);
        assert_eq!(parse(&value, 10.7), None);
        assert_eq!(parse(&value, 9.9), None);
        value["reason"] = json!("모르는 까닭");
        assert_eq!(parse(&value, 10.1), None);
    }
}
