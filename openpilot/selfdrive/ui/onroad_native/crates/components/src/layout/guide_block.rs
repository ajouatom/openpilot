//! C3 오른쪽 아래. 표지판이 오른쪽 끝, 회전 안내가 표지판 왼쪽에 놓인다.
//! 두 자리 모두 고정이다. 옆 내용이 길어지거나 사라져도 서로 밀지 않는다.

use core::fmt::Write;

use arrayvec::ArrayVec;
use model::TurnGuide;
use scene::{Point, Rect, Rgba};

use super::{LaneDock, Row, SpeedBlock, row};
use crate::Ui;
use crate::screen::road::farthest_shift;
use crate::state::SpeedLimit;
use crate::tokens::font::weight;
use crate::tokens::{layout, speed_limit, turn_guide};

/// 남은 시간·거리·ATC 상태를 한 줄로 이은 글자.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Eta {
    pub text: Row,
    pub size: f32,
    pub w: f32,
}

#[derive(Clone, Debug, PartialEq)]
pub struct TurnBlock {
    /// 오른쪽 맞춤 자리
    pub right: f32,
    pub max_width: f32,
    pub distance: Row,
    /// 자릿수가 바뀌어도 화살표가 움직이지 않게 비워 둔 폭
    pub distance_w: f32,
    pub road: Row,
    pub eta: Eta,
    /// ATC 가 취소되었을 때만 주의색
    pub eta_color: Rgba,
    pub turn: i32,
    /// 화살표와 거리의 크기. 좁아서 속도에 닿을 때만 1 보다 작다
    pub scale: f32,
}

#[derive(Clone, Debug, PartialEq)]
pub struct GuideBlock {
    pub turn: Option<TurnBlock>,
    pub limit: Option<SpeedLimit>,
    pub sign: Point,
    pub base_y: f32,
}

/// 차량 내비 말고는 알릴 것이 없을 때의 문구.
const V_NAVI: &str = "V-NAVI";

/// ATC 상태 문구와 색.
pub fn atc_status(guide: &TurnGuide) -> (&'static str, Rgba) {
    let t = turn_guide::C3;
    let kind = guide.atc.as_bytes();
    let has = |word: &[u8]| kind.windows(word.len()).any(|part| part.eq_ignore_ascii_case(word));
    if kind.is_empty() || kind.get(..4).is_some_and(|head| head.eq_ignore_ascii_case(b"none")) {
        (V_NAVI, t.color)
    } else if has(b"cancel") {
        ("ATC 취소", t.caution)
    } else if has(b"prepare") {
        ("ATC 준비", t.color)
    } else {
        ("ATC 작동", t.color)
    }
}

impl GuideBlock {
    pub(super) fn new(ui: &Ui<'_>, dock: &LaneDock, speed: &SpeedBlock) -> Self {
        let sign = speed_limit::C3;
        let base_y = ui.foot() - layout::c3::BOTTOM;
        let x = ui.width() - layout::c3::PAD_X - sign.radius;
        let right = x - sign.radius - turn_guide::c3::GAP;
        let navigation = &ui.now.navigation;
        Self {
            turn: navigation.turn.as_ref().map(|guide| TurnBlock::new(ui, guide, dock, speed, right)),
            limit: SpeedLimit::of(&navigation.speed_limits),
            sign: Point::new(x, base_y - speed_limit::c3::LIFT),
            base_y,
        }
    }

    /// 회전 안내가 쓰는 자리.
    pub fn turn_area(&self, ui: &Ui<'_>) -> Option<Rect> {
        let turn = self.turn.as_ref()?;
        let road = ui.text_width(&turn.road, turn_guide::c3::ROAD_SIZE, weight::TEXT).min(turn.max_width);
        let glyph = if turn.turn > 0 { turn_guide::c3::GLYPH_GAP * turn.scale } else { 0.0 };
        let width = (turn.distance_w + glyph).max(road).max(turn.eta.w);
        Some(Rect::new(turn.right - width - 24.0, self.base_y - 276.0, width + 24.0, 460.0))
    }
}

/// 좁은 화면에서 속도 묶음과 회전 안내 사이
const APART: f32 = 28.0;

impl TurnBlock {
    fn new(ui: &Ui<'_>, guide: &TurnGuide, dock: &LaneDock, speed: &SpeedBlock, right: f32) -> Self {
        let t = turn_guide::C3;
        let room = right - speed.reserved(ui).right() - APART;
        // 차로 안내를 함께 둘 수 있으면 길 이름을 줄인다.
        let beside = right - (ui.width() / 2.0 + dock.width / 2.0 + farthest_shift(ui) + 40.0);
        let max_width = match dock.count {
            1.. if ui.is_tight() && beside >= 320.0 => beside.min(480.0),
            _ if ui.is_tight() => t.max_width.min(room),
            0 => t.max_width,
            _ => (right - (ui.width() / 2.0 + dock.width / 2.0 + 28.0)).clamp(320.0, 480.0),
        };
        let distance = if guide.turn_distance > 0.0 { ui.distance(guide.turn_distance) } else { Row::new() };
        let distance_w = match distance.as_str() {
            "" => 0.0,
            text => {
                let width = |text| ui.number_width(text, t.distance_size, weight::VALUE);
                width("000m").max(width(text))
            }
        };
        let needed = distance_w + if guide.turn > 0 { turn_guide::c3::GLYPH_GAP } else { 0.0 };
        let scale = if ui.is_tight() && needed > room { room / needed } else { 1.0 };
        let (status, eta_color) = atc_status(guide);
        let road = if guide.main_text.is_empty() { &guide.road_name } else { &guide.main_text };
        Self {
            right,
            max_width,
            distance,
            distance_w: distance_w * scale,
            road: row([road.as_str()]),
            // 좁은 화면에서는 바닥 줄을 차로 안내에 내준다.
            eta: match ui.is_tight() && dock.count > 0 {
                true => Eta::default(),
                false => Eta::new(ui, guide, status, max_width),
            },
            eta_color,
            turn: guide.turn.max(0),
            scale,
        }
    }
}

impl Eta {
    fn new(ui: &Ui<'_>, guide: &TurnGuide, status: &str, max_width: f32) -> Self {
        const JOIN: &str = "·";
        let joined = |parts: &[Row]| {
            row(parts.iter().enumerate().flat_map(|(i, part)| [if i > 0 { JOIN } else { "" }, part]))
        };
        let width = |parts: &[Row], size: f32| ui.text_width(&joined(parts), size, weight::TEXT);
        let timed = guide.goal_seconds > 0.0;
        let has_goal = timed || guide.goal_distance > 0.0;
        let last = match guide.camera_text.as_str() {
            // 목적지가 있으면 길 안내 중인 것이 이미 보인다.
            "" => Some(status).filter(|status| !(has_goal && *status == V_NAVI)),
            text => Some(text),
        };
        let mut parts: ArrayVec<Row, 3> = [
            timed.then(|| ui.words.duration(guide.goal_seconds)),
            (guide.goal_distance > 0.0).then(|| ui.distance(guide.goal_distance)),
            last.map(|text| row([text])),
        ]
        .into_iter()
        .flatten()
        .collect();
        if timed && parts.len() > 1 {
            let short = parts[0];
            let _ = write!(parts[0], "({})", arrival(ui, guide.goal_seconds));
            if width(&parts, turn_guide::c3::ETA_MIN) > max_width {
                parts[0] = short;
            }
        }
        // 자리가 좁으면 먼저 글자를 조금 줄이고, 그래도 넘칠 때만 덜 중요한 것부터 뺀다.
        let size = match width(&parts, turn_guide::c3::ETA_SIZE) > max_width {
            true => turn_guide::c3::ETA_MIN,
            false => turn_guide::c3::ETA_SIZE,
        };
        while parts.len() > 1 && width(&parts, size) > max_width + 2.0 {
            parts.remove(usize::from(parts.len() > 2));
        }
        Self { w: width(&parts, size).min(max_width), text: joined(&parts), size }
    }
}

/// 지금 시각 + 남은 시간 = 도착 시각.
fn arrival(ui: &Ui<'_>, seconds: f32) -> Row {
    let clock = ui.now.clock;
    let now = u32::from(clock.hour) * 60 + u32::from(clock.minute);
    let at = (now + (seconds / 60.0).round() as u32) % 1440;
    let mut out = Row::new();
    let _ = write!(out, "{}:{:02}", at / 60, at % 60);
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, UiSnapshot};

    fn snapshot() -> UiSnapshot {
        let mut now = UiSnapshot::default();
        now.clock.hour = 23;
        now.clock.minute = 50;
        now.navigation.turn = Some(TurnGuide {
            turn_distance: 90.0,
            goal_distance: 12_300.0,
            goal_seconds: 1500.0,
            atc: "turn left prepare".into(),
            ..TurnGuide::default()
        });
        now
    }

    fn guide_of(ui: &Ui<'_>) -> GuideBlock {
        GuideBlock::new(ui, &LaneDock::new(ui), &SpeedBlock::new(ui, &mut Default::default(), false))
    }

    #[test]
    fn arrival_wraps_past_midnight() {
        let (now, fonts) = (snapshot(), fonts());
        let ui = ui(&now, Device::C3, 0.0, &fonts);
        let eta_of = |ui: &Ui<'_>| guide_of(ui).turn.unwrap().eta;
        let eta = eta_of(&ui);
        assert!(eta.text.starts_with("25분"), "{}", eta.text);
        assert!(eta.text.ends_with("ATC 준비"));
        assert_eq!(arrival(&ui, 1500.0).as_str(), "0:15");
    }

    #[test]
    fn the_arrow_stays_while_the_distance_loses_digits() {
        let (mut now, fonts) = (snapshot(), fonts());
        let mut width = |distance| {
            now.navigation.turn.as_mut().unwrap().turn_distance = distance;
            let ui = ui(&now, Device::C3, 0.0, &fonts);
            guide_of(&ui).turn.unwrap().distance_w
        };
        assert_eq!(width(120.0), width(9.0));
    }
}
