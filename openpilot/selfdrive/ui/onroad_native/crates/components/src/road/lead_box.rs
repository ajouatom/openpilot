//! 앞차 박스. 앞차를 네 변으로 감싸고 거리를 0.1 m 까지 적는다. 위험은 색과 굵기로 함께 알린다.

use core::fmt::Write;

use arrayvec::ArrayString;
use model::Lead;
use scene::{Painter, Rect, Rgba};

use super::RoadScene;
use super::car_frame::{Bottom, CarFrame, Fade, Shadow};
pub use super::lead_place::LeadPlace;
use super::lead_place::{LeadFollower, RESTART, TextEnds};
use crate::layout::PlotBlock;
use crate::tokens::font::weight;
use crate::tokens::lead_box::{self, Tokens, c3, c4};
use crate::tokens::{color, metric, road_layer, turn_guide};
use crate::{Hold, Look, Phase, Shown, Ui, round, share, state};

/// 앞차 거리 숫자의 가운데와 기준선.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LeadText {
    pub x: f32,
    pub y: f32,
    pub size: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LeadLevel {
    Normal,
    Caution,
    Danger,
}

/// 이보다 느리게 가까워지면 부딪힐 때까지의 시간을 따지지 않는다(m/s).
const CLOSING: f32 = 0.3;

impl LeadLevel {
    /// 가깝거나 부딪힐 때까지 남은 시간이 짧으면 위험하다.
    pub fn of(lead: &Lead, v_ego_mps: f32, t: &Tokens) -> Self {
        let closing = lead.relative_speed.or(lead.speed.map(|speed| speed - v_ego_mps)).unwrap_or(0.0);
        let time = if closing < -CLOSING { lead.distance / -closing } else { f32::INFINITY };
        if lead.distance < t.danger_distance || time < t.danger_time {
            Self::Danger
        } else if lead.distance < t.caution_distance || time < t.caution_time {
            Self::Caution
        } else {
            Self::Normal
        }
    }

    fn color(self, lead: &Lead, t: &Tokens) -> Rgba {
        match self {
            Self::Danger => t.danger,
            Self::Caution => t.caution,
            Self::Normal if lead.radar => t.color,
            Self::Normal => t.vision,
        }
    }
}

/// 보여줄 앞차의 단계와 색. 디자인 원본은 1.2m 안의 앞차를 빼지만, 가까울수록 필요하므로 기존 UI 처럼 끝까지 보여 준다.
pub fn resolve(ui: &Ui<'_>) -> Option<(LeadLevel, Rgba)> {
    let t = lead_box::get(ui.device);
    let lead = state::lead(ui.now)?;
    let level = LeadLevel::of(lead, ui.now.car.v_ego_mps, t);
    Some((level, level.color(lead, t)))
}

/// 0.1 m 까지 적은 거리.
pub(super) fn meters_text(meters: f32) -> ArrayString<16> {
    let mut text = ArrayString::new();
    // 딱 절반이면 JS 의 toFixed 처럼 올린다.
    let tenths = (f64::from(meters) * 10.0 + 0.5).floor() / 10.0;
    let _ = write!(text, "{tenths:.1}m");
    text
}

/// 숫자를 아래 변 안(0)에 둘지 아래(1)로 내릴지. 둘 중 하나로 정하고 짧게 옮긴다.
#[derive(Clone, Copy, Debug, Default)]
struct DigitDrop {
    last: Option<f64>,
    goal: f32,
    value: f32,
}

/// 0 에서 1 까지 가는 빠르기(1/초)
const DROP_SPEED: f32 = 4.0;

impl DigitDrop {
    /// `spare`는 숫자 양옆으로 남는 아래 변의 길이다.
    fn follow(&mut self, time: f64, spare: f32) -> f32 {
        let place = |limit: f32| if spare < limit { 1.0 } else { 0.0 };
        match self.last.filter(|last| (time - last).abs() <= RESTART) {
            None => {
                self.goal = place(c3::DROP_IN);
                self.value = self.goal;
            }
            Some(last) => {
                if !(c3::DROP_OUT..=c3::DROP_IN + 32.0).contains(&spare) {
                    self.goal = place(c3::DROP_OUT);
                }
                let step = (time - last).max(0.0) as f32 * DROP_SPEED;
                self.value = (self.value + (self.goal - self.value).clamp(-step, step)).clamp(0.0, 1.0);
            }
        }
        self.last = Some(time);
        self.value
    }
}

#[derive(Debug, Default)]
pub struct LeadBox {
    follower: LeadFollower,
    lock: Phase,
    shown: Shown,
    drop: DigitDrop,
    meters: Hold,
}

/// 거리 숫자와 그 자리.
struct Digits {
    text: ArrayString<16>,
    place: LeadText,
    width: f32,
    /// 아래 변에서 비울 폭. C4 는 숫자가 늘 박스 아래에 있다
    slot: f32,
}

impl Digits {
    fn area(&self) -> Rect {
        let LeadText { x, y, size } = self.place;
        Rect::new(x - self.width / 2.0 - 10.0, y - size * 0.85, self.width + 20.0, size * 1.1)
    }
}

impl LeadBox {
    /// 이번 화면의 자리를 정한다. 도로 그림이 이 안을 비우므로 가장 먼저 부른다.
    pub fn place(&mut self, ui: &Ui<'_>, scene: &RoadScene<'_>) -> Option<LeadPlace> {
        let lead = state::lead(ui.now);
        self.shown = self.lock.follow(ui, lead.is_some());
        if lead.is_none() {
            self.follower.forget();
        }
        self.follower.follow(ui, scene, lead?)
    }

    pub fn draw(&mut self, ui: &Ui<'_>, scene: &mut RoadScene<'_>, p: &mut Painter<'_>) {
        let (Some(place), Some(lead), Some((level, color))) = (scene.lead, state::lead(ui.now), resolve(ui))
        else {
            return;
        };
        let digits = self.digits(ui, scene, &place, lead.distance);
        scene.lead_text = Some(digits.place);
        scene.taken.add(digits.area());
        if scene.yielding {
            return;
        }
        let frame = self.frame(ui, &place, level, color, digits.slot);
        let mut thinned = p.thinned(road_layer::get(ui.device).lead, false);
        frame.draw(&mut thinned.faded(self.shown.presence()));
        let LeadText { x, y, size } = digits.place;
        ui.number(p, &digits.text, x, y, Look::value(size, lead_box::get(ui.device).text).centered());
    }

    fn digits(&mut self, ui: &Ui<'_>, scene: &RoadScene<'_>, place: &LeadPlace, distance: f32) -> Digits {
        let t = lead_box::get(ui.device);
        let text = meters_text(self.meters.follow(ui, distance, t.digit_interval, t.digit_jump));
        if !ui.is_c3() {
            let size = t.digit_max;
            let width = ui.number_width(&text, size, weight::VALUE);
            let y = place.y + c4::DIGIT_DROP;
            let x = compact_digit_x(ui, scene, place.x, y, width);
            return Digits { text, place: LeadText { x, y, size }, width, slot: 0.0 };
        }
        let size = round((place.half * c3::DIGIT_SCALE).clamp(c3::DIGIT_MIN, t.digit_max)) as f32;
        let width = ui.number_width(&text, size, weight::VALUE);
        let drop = self.drop.follow(ui.time, place.half - (width + c3::DIGIT_GAP) / 2.0);
        let y = place.y + size * (0.36 + 0.78 * drop);
        // 숫자가 거의 다 내려간 뒤에 아래 변을 잇는다.
        let slot = (width + c3::DIGIT_GAP) * (1.0 - share(drop, 0.6, 1.0));
        Digits { text, place: LeadText { x: place.x, y, size }, width, slot }
    }

    fn frame(&self, ui: &Ui<'_>, place: &LeadPlace, level: LeadLevel, color: Rgba, slot: f32) -> CarFrame {
        let t = lead_box::get(ui.device);
        let danger = level == LeadLevel::Danger;
        // 처음 잡을 때 바깥에서 한 번 조인다.
        let grip = match self.shown.flow {
            Some(flow) if self.shown.on => (1.0 - (flow * 2.0).min(1.0)).powi(3) * t.grip,
            _ => 0.0,
        };
        let (highest, bottom) = match ui.is_c3() {
            true => {
                let under = t.under.alpha(t.under_alpha);
                (t.min_top, Bottom::Slot { width: slot, under, grow: c3::UNDER_GROW })
            }
            false => (14.0, Bottom::Bar(if danger { c4::BAR_DANGER } else { c4::BAR })),
        };
        let height = (place.y - (place.top - grip).max(highest)).max(t.min_box_height);
        let half = place.half + grip;
        CarFrame {
            rect: Rect::new(place.x - half, place.y - height, half * 2.0, height),
            color,
            stroke: if danger { t.stroke_danger } else { t.stroke },
            radius: t.radius,
            tint: Fade { near: t.tint_near, mid: t.tint_mid, mid_at: 0.45, far: 0.0 },
            ink: Fade { near: t.stroke_bottom, mid: t.stroke_mid, mid_at: 0.55, far: t.stroke_top },
            shadow: shadow(t),
            bottom,
        }
    }
}

/// 앞차와 앞앞차의 테두리가 함께 쓰는 그림자.
pub(super) fn shadow(t: &Tokens) -> Shadow {
    Shadow { color: color::SCRIM.alpha(t.shadow_alpha), blur: t.shadow_blur, shift: t.shadow_y }
}

/// 숫자와 그래프 사이
const TEXT_GAP: f32 = 6.0;
/// 숫자가 이보다 낮으면 오른쪽 아래 회전 안내와 같은 줄이다
const TURN_ROW: f32 = 184.0;

/// C4: 숫자는 왼쪽 속도 묶음과 오른쪽 회전 안내 사이에 둔다. 디버그 그래프를 켰으면 그 왼쪽에 머문다.
fn compact_digit_x(ui: &Ui<'_>, scene: &RoadScene<'_>, x: f32, y: f32, width: f32) -> f32 {
    let beside = |plot: &&PlotBlock| {
        plot.area.y < y && plot.area.bottom() > y - lead_box::C4.digit_max * metric::CAP_RATIO
    };
    let graph = scene.layout.plot.as_ref().filter(beside);
    let x = graph.map_or(x, |plot| x.min(plot.area.x - TEXT_GAP - width / 2.0));
    let x = x.max(TextEnds::new(ui, &scene.layout.speed).all + width / 2.0);
    if y <= TURN_ROW {
        return x.min(scene.view.w);
    }
    let turn = ui.now.navigation.turn.as_ref().map_or(0.0, |turn| turn.turn_distance);
    let reserved = if turn > 0.0 {
        24.0 + ui.text_width(&ui.distance(turn), turn_guide::C4.distance_size, weight::VALUE)
    } else {
        12.0
    };
    x.min(scene.view.w - reserved - width / 2.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, UiSnapshot};

    fn level(distance: f32, relative_speed: Option<f32>, speed: Option<f32>) -> LeadLevel {
        let lead = Lead { distance, relative_speed, speed, ..Lead::default() };
        LeadLevel::of(&lead, 20.0, &lead_box::C3)
    }

    #[test]
    fn danger_comes_from_distance_or_time() {
        assert_eq!(level(40.0, Some(0.0), None), LeadLevel::Normal);
        assert_eq!(level(10.9, Some(0.0), None), LeadLevel::Caution);
        assert_eq!(level(6.4, Some(5.0), None), LeadLevel::Danger);
        assert_eq!(level(40.0, Some(-7.0), None), LeadLevel::Caution);
        assert_eq!(level(40.0, Some(-14.0), None), LeadLevel::Danger);
        assert_eq!(level(40.0, None, Some(6.0)), LeadLevel::Danger);
        assert_eq!(level(40.0, None, None), LeadLevel::Normal);
    }

    #[test]
    fn a_car_seen_only_by_the_camera_is_dimmer() {
        let fonts = fonts();
        let mut now = UiSnapshot::default();
        let color = |now: &UiSnapshot| resolve(&ui(now, Device::C3, 0.0, &fonts)).map(|(_, color)| color);
        assert_eq!(color(&now), None);
        now.road.lead = Some(Lead { distance: 40.0, ..Lead::default() });
        assert_eq!(color(&now), Some(lead_box::C3.vision));
        now.road.lead = Some(Lead { distance: 40.0, radar: true, ..Lead::default() });
        assert_eq!(color(&now), Some(lead_box::C3.color));
        now.road.lead = Some(Lead { distance: 1.0, ..Lead::default() });
        assert_eq!(color(&now), Some(lead_box::C3.danger));
    }

    #[test]
    fn meters_round_half_up() {
        assert_eq!(meters_text(12.25).as_str(), "12.3m");
        assert_eq!(meters_text(7.0).as_str(), "7.0m");
        assert_eq!(meters_text(110.74).as_str(), "110.7m");
    }

    #[test]
    fn digits_stay_where_they_were_until_it_is_clearly_better() {
        let mut drop = DigitDrop::default();
        assert_eq!(drop.follow(1.0, 50.0), 1.0);
        assert_eq!(drop.follow(1.05, 80.0), 1.0);
        assert!((drop.follow(1.10, 93.0) - 0.8).abs() < 1e-3);
        let mut inside = DigitDrop::default();
        assert_eq!(inside.follow(1.0, 61.0), 0.0);
        assert_eq!(inside.follow(1.05, 40.0), 0.0);
        assert!(inside.follow(1.1, 33.0) > 0.0);
    }
}
