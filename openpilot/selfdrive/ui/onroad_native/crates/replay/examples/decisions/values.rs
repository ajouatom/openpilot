//! 한 프레임에 보여준 값. 이름과 뜻은 기존 UI 쪽 도구의 `legacy_decisions.py`와 같다.

use components::state::{self, DriveState, SpeedLimit, TrafficSignal};
use components::status::{device_status, link_status};
use components::{Layer, Screen, tokens};
use model::{
    AlertSize, AlertStatus, AssistAction, AssistColor, Blindspot, Device, LeadSource, Signal,
    SpeedOverrideKind, UiSnapshot,
};
use scene::{Item, Rgba, ShapeStyle};
use serde_json::{Map, Value, json};

use crate::sight::{Line, Sight};

type Values = Map<String, Value>;

pub struct Reader {
    sight: Sight,
    /// 제한속도를 넘은 표시는 앞 프레임을 기억한다
    limit: Screen,
}

fn same_ink(a: Rgba, b: Rgba) -> bool {
    (a.r, a.g, a.b) == (b.r, b.g, b.b)
}

fn text_at(lines: &[Line], index: usize) -> Value {
    lines.get(index).map_or(Value::Null, |line| json!(line.text))
}

fn drive_word(state: DriveState) -> &'static str {
    match state {
        DriveState::Engaged => "engaged",
        DriveState::Override => "override",
        DriveState::Off | DriveState::Waiting => "off",
    }
}

impl Reader {
    pub fn new(sight: Sight) -> Self {
        Self { sight, limit: Screen::new(Device::C3, "ko") }
    }

    pub fn read(&mut self, snapshot: &UiSnapshot, time: f64) -> Values {
        // 밝기에 따라 눌러 두는 색은 판단이 아니다.
        let now = &UiSnapshot { light: None, ..snapshot.clone() };
        let mut out = Values::new();
        out.insert("started".into(), json!(now.drive.started));
        if !now.drive.started {
            return out;
        }
        self.safety(now, &mut out);
        self.signal(now, &mut out);
        self.road(now, &mut out);
        self.speed(now, time, &mut out);
        self.modes(now, &mut out);
        self.guides(now, &mut out);
        self.device(now, &mut out);
        out
    }

    fn safety(&mut self, now: &UiSnapshot, out: &mut Values) {
        let alert = now.drive.alert.as_ref().filter(|_| self.sight.is_drawn(now, Layer::Alert));
        out.insert(
            "alert".into(),
            alert.map_or(Value::Null, |alert| {
                let size = match alert.size {
                    AlertSize::Small => "small",
                    AlertSize::Mid => "mid",
                    AlertSize::Full => "full",
                };
                let status = match alert.status {
                    AlertStatus::Normal => "normal",
                    AlertStatus::UserPrompt => "userPrompt",
                    AlertStatus::Critical => "critical",
                };
                json!([size, status])
            }),
        );
        if alert.is_some() {
            let lines = self.sight.lines(now, Layer::Alert);
            let text = |index: usize| lines.get(index).map_or("", |line| line.text.as_str());
            out.insert("alert_text".into(), json!([text(0), text(1)]));
        }
        self.sides(now, out);
        // 살피지 않을 때 어둡게 남는 이름은 상태가 아니다.
        let mut monitor = self.sight.lines(now, Layer::DriverMonitor);
        monitor.retain(|line| line.text != "DM");
        out.insert("driver_monitor".into(), text_at(&monitor, 0));
        out.insert("stop_object".into(), json!(self.sight.is_drawn(now, Layer::StopCone)));
    }

    /// 화면 양옆의 빛과 차선 위의 빛.
    fn sides(&mut self, now: &UiSnapshot, out: &mut Values) {
        let on_lane = self.sight.is_drawn(now, Layer::Blindspot);
        let width = components::size(Device::C3).0;
        let edges: Vec<(bool, Rgba)> = (self.sight.settled(now, Layer::SideLight).items.iter())
            .filter_map(|item| match item {
                Item::Glow(glow) if glow.center.x == 0.0 || glow.center.x == width => {
                    Some((glow.center.x == 0.0, glow.color))
                }
                _ => None,
            })
            .collect();
        let is_blinker = |color| same_ink(color, tokens::side_light::C3.blinker);
        let (seen, assist) = (now.car.blindspot, now.car.lane_change_assist);
        for (name, left, source, assist) in
            [("left", true, seen.left, assist.left), ("right", false, seen.right, assist.right)]
        {
            let mine = || edges.iter().filter(move |(side, _)| *side == left).map(|(_, color)| *color);
            let on_edge = mine().any(|color| !is_blinker(color));
            let shown = match source {
                _ if !on_lane && !on_edge => Value::Null,
                Blindspot { oem: true, vision: true } => json!("both"),
                Blindspot { oem: true, .. } => json!("oem"),
                Blindspot { vision: true, .. } => json!("vision"),
                Blindspot { .. } if assist => json!("radar"),
                Blindspot { .. } => Value::Null,
            };
            out.insert(format!("blindspot_{name}"), shown);
            out.insert(format!("blinker_{name}"), json!(mine().any(is_blinker)));
        }
    }

    fn signal(&mut self, now: &UiSnapshot, out: &mut Values) {
        let drawn = self.sight.is_drawn(now, Layer::TrafficLight);
        let signal = TrafficSignal::of(&now.navigation).filter(|_| drawn);
        let paused = signal.is_some_and(|signal| signal.paused);
        out.insert("signal_paused".into(), json!(paused));
        out.insert(
            "signal".into(),
            match signal.filter(|_| !paused).map(|signal| signal.signal) {
                Some(Signal::Red) => json!("red"),
                Some(Signal::Green) => json!("green"),
                Some(Signal::None) | None => Value::Null,
            },
        );
        let assist = signal.filter(|_| !paused).and_then(|signal| signal.assist);
        out.insert(
            "signal_assist".into(),
            assist.map_or(Value::Null, |assist| {
                let color = match assist.color {
                    AssistColor::None => "none",
                    AssistColor::Red => "red",
                    AssistColor::Green => "green",
                    AssistColor::Amber => "amber",
                };
                let action = match assist.action {
                    AssistAction::None => "none",
                    AssistAction::Stop => "stop",
                    AssistAction::Caution => "caution",
                    AssistAction::Go => "go",
                };
                json!([color, action, assist.stale])
            }),
        );
    }

    fn road(&mut self, now: &UiSnapshot, out: &mut Values) {
        let mut text = |layer| text_at(&self.sight.lines(now, layer), 0);
        out.insert("phase".into(), text(Layer::PhaseLabel));
        out.insert("lead_distance".into(), text(Layer::LeadBox));
        out.insert("follow_distance".into(), text(Layer::FollowLine));
        out.insert("follow_line".into(), json!(self.sight.is_drawn(now, Layer::FollowLine)));
        out.insert("lead".into(), json!(self.sight.is_drawn(now, Layer::LeadBox)));
        let by_radar = state::lead(now).map(|lead| lead.source != LeadSource::Vision);
        out.insert("lead_radar".into(), json!(by_radar));
        out.insert("lead_two".into(), json!(self.sight.is_drawn(now, Layer::SecondLead)));
    }

    fn speed(&mut self, now: &UiSnapshot, time: f64, out: &mut Values) {
        out.insert("speed".into(), json!(self.word(now, Layer::Speed)));
        out.insert("set_speed".into(), json!(self.word(now, Layer::SetSpeed)));
        let kind = match now.navigation.speed_override.as_ref().map(|reason| reason.kind) {
            Some(SpeedOverrideKind::Eco) => "eco",
            Some(SpeedOverrideKind::Slowdown) => "slowdown",
            Some(SpeedOverrideKind::ExternalNavi) => "NAVI",
            Some(SpeedOverrideKind::Normal) => "normal",
            Some(SpeedOverrideKind::VehicleNavi) | None => "vNAVI",
        };
        let reason = self.word(now, Layer::SpeedReason);
        out.insert(
            "speed_reason".into(),
            reason.rsplit_once(' ').map_or(Value::Null, |(label, kph)| json!([label, kph, kind])),
        );
        out.insert("junction".into(), text_at(&self.sight.lines(now, Layer::JunctionBadge), 0));

        self.sight.draw(&mut self.limit, now, time, Layer::SpeedLimit);
        // 표지판의 숫자와, 그 위에 적는 `CAM` · `+11` · `CAM +11`.
        let lines = self.sight.read_lines().into_iter();
        let (digits, labels): (Vec<Line>, Vec<Line>) =
            lines.partition(|line| line.text.chars().all(|c| c.is_ascii_digit()));
        let limit = SpeedLimit::of(&now.navigation.speed_limits).filter(|_| !digits.is_empty());
        let digits: String = digits.into_iter().map(|line| line.text).collect();
        // 넘으면 넘은 만큼을 적는다. 사라지는 중인 것은 이미 넘지 않은 것이다.
        let red = labels.iter().any(|line| line.text.contains('+') && line.color.a > 0.5);
        out.insert(
            "speed_limit".into(),
            limit.map_or(Value::Null, |limit| json!([digits, if limit.camera { "camera" } else { "road" }])),
        );
        out.insert("speed_limit_red".into(), json!(red));
    }

    /// 한 컴포넌트의 글자를 모두 이은 것. 숫자는 자리마다 따로 그려진다.
    fn word(&mut self, now: &UiSnapshot, layer: Layer) -> String {
        self.sight.lines(now, layer).into_iter().map(|line| line.text).collect()
    }

    fn modes(&mut self, now: &UiSnapshot, out: &mut Values) {
        let texts = self.sight.lines(now, Layer::DriveMode);
        out.insert("gear".into(), text_at(&texts, 0));
        out.insert("mode".into(), text_at(&texts, 1));
        let lit = (self.sight.settled(now, Layer::GapBar).items.iter())
            .filter(|item| matches!(item, Item::Shape(shape) if shape.style == ShapeStyle::Fill))
            .count();
        // 네 칸마다 외곽선과 빈 칸을 깔고, 켜진 칸만 한 번 더 칠한다.
        out.insert("gap".into(), json!((lit > 0).then(|| lit.saturating_sub(8).to_string())));
        let [gps, _, route, carrot] = link_status::resolve(now);
        out.insert("gps".into(), json!(gps.is_on));
        out.insert("route".into(), json!(route.is_on));
        out.insert("navigation".into(), json!(carrot.is_on.then_some(carrot.text)));
        out.insert("steer_state".into(), json!(drive_word(state::steer_state(now))));
        out.insert("cruise_state".into(), json!(drive_word(state::cruise_state(now))));
        out.insert("lane_mode".into(), json!(self.word(now, Layer::LaneMode) == "lanemode"));
    }

    fn guides(&mut self, now: &UiSnapshot, out: &mut Values) {
        let notice: Vec<String> = (self.sight.lines(now, Layer::AutoSignal).into_iter())
            .map(|line| line.text.trim_matches(['‹', '›', ' ']).to_owned())
            .collect();
        out.insert("auto_signal".into(), json!((!notice.is_empty()).then_some(notice)));
        out.insert("lanes".into(), json!(self.lanes(now)));
        let turn: Vec<String> =
            self.sight.lines(now, Layer::TurnGuide).into_iter().map(|line| line.text).collect();
        out.insert("turn".into(), json!(self.sight.is_drawn(now, Layer::TurnGuide)));
        let is_distance = |text: &&String| {
            let unit = text.trim_start_matches(|c: char| c.is_ascii_digit() || c == '.');
            unit != text.as_str() && matches!(unit, "m" | "km")
        };
        out.insert("turn_distance".into(), json!(turn.first().filter(is_distance)));
        let atc = [("ATC 준비", "prepare"), ("ATC 작동", "active"), ("ATC 취소", "canceled")];
        let state = atc.iter().find(|(word, _)| turn.iter().any(|text| text.contains(word)));
        out.insert("turn_atc".into(), json!(state.map(|(_, name)| name)));
    }

    /// 차로마다 `R` 가야 할 차로, `A` 갈 수 있는 차로, `-` 갈 수 없는 차로.
    fn lanes(&mut self, now: &UiSnapshot) -> Option<String> {
        // 화살표마다 그림자를 먼저 깐다. 화살표는 모두 같은 색이고 진하기만 다르다.
        let arrows = self.sight.settled(now, Layer::LaneGuide).items.iter().filter_map(|item| match item {
            Item::Icon(arrow) if same_ink(arrow.color, tokens::lane_guide::C3.ink) => Some(arrow.color.a),
            _ => None,
        });
        let out: String = arrows
            .map(|alpha| match alpha {
                _ if alpha > 0.99 => 'R',
                _ if alpha > 0.7 => 'A',
                _ => '-',
            })
            .collect();
        (!out.is_empty()).then_some(out)
    }

    fn device(&mut self, now: &UiSnapshot, out: &mut Values) {
        for slot in device_status::resolve(now) {
            let name = slot.name.to_lowercase();
            out.insert(format!("device_{name}"), json!(slot.value.as_str()));
            out.insert(format!("device_{name}_red"), json!(slot.is_bad));
        }
        let tires = self.sight.lines(now, Layer::TirePressure);
        let list = |values: Vec<Value>| if values.is_empty() { Value::Null } else { Value::Array(values) };
        out.insert("tires".into(), list(tires.iter().map(|tire| json!(tire.text)).collect()));
        let low = |tire: &Line| json!(same_ink(tire.color, tokens::tire_pressure::C3.low));
        out.insert("tires_low".into(), list(tires.iter().map(low).collect()));
    }
}
