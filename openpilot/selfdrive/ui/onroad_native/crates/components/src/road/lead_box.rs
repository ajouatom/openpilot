//! 앞차 박스. 앞차를 네 변으로 감싸고 거리를 적는다. 테두리 색은 무엇으로 잡은 차인지,
//! 숫자 색과 테두리 굵기는 얼마나 위험한지 알린다.

use core::f64::consts::TAU;
use core::fmt::Write;

use arrayvec::ArrayString;
use model::{Lead, LeadSource};
use scene::{Painter, Point, Rect, Rgba};

use super::RoadScene;
use super::car_frame::{Bottom, CarFrame, Fade, Halo, Inside, Shadow};
pub use super::lead_place::LeadPlace;
use super::lead_place::{LeadFollower, RESTART, TextEnds};
use super::lead_tight::DigitSpot;
use crate::layout::PlotBlock;
use crate::tokens::font::weight;
use crate::tokens::lead_box::{self, Tokens, c3, c4};
use crate::tokens::{color, metric, road_layer, turn_guide};
use crate::{Hold, Latch, Layer, Look, Phase, Settle, Shown, Ui, lerp, round, share, state};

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

    /// 거리 숫자의 색.
    fn color(self, t: &Tokens) -> Rgba {
        match self {
            Self::Danger => t.danger.mix(t.text, 0.25),
            Self::Caution => t.caution,
            Self::Normal => t.text,
        }
    }
}

/// 테두리 아래쪽과 위쪽의 색. 기존 UI 와 같은 갈래로 나눈다.
fn source_colors(source: LeadSource, t: &Tokens) -> [Rgba; 2] {
    match source {
        LeadSource::Vision => [t.vision, t.vision_top],
        LeadSource::Scc => [t.scc, t.scc_top],
        LeadSource::Track => [t.track, t.track_top],
    }
}

/// 주행 방식 글자의 기준선에서 숫자의 기준선까지
const ABOVE_MODE: f32 = 76.0;

/// 차량 거리는 10 m 미만에서만 소수 한 자리로 표시한다.
pub(super) fn meters_text(meters: f32) -> ArrayString<8> {
    let mut text = ArrayString::new();
    let _ = if meters < 10.0 {
        let near = (f64::from(meters) * 10.0).round() / 10.0;
        write!(text, "{near:.1}m")
    } else {
        write!(text, "{}m", round(meters))
    };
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

/// 박스가 화면 아래로 내려왔는지. 켜질 때와 꺼질 때의 높이가 달라 오가지 않는다.
#[derive(Clone, Copy, Debug, Default)]
struct Low {
    on: Latch,
    phase: Phase,
}

impl Low {
    /// 내려온 정도 0 ~ 1.
    fn follow(&mut self, ui: &Ui<'_>, y: f32, on: f32, off: f32) -> f32 {
        let low = self.on.follow(y > on, y <= off);
        self.phase.follow(ui, low).k
    }
}

/// C3 숫자가 앉을 자리의 기억.
#[derive(Clone, Copy, Debug, Default)]
struct DigitPlace {
    drop: DigitDrop,
    /// 숫자를 박스 안으로 올린다
    inside: Low,
    /// 아래 변 가운데를 비워 주행 방식 글자가 앉게 한다
    open: Low,
    /// 기기보다 좁은 화면의 자리
    spot: DigitSpot,
}

#[derive(Debug, Default)]
pub struct LeadBox {
    follower: LeadFollower,
    lock: Phase,
    shown: Shown,
    digits: DigitPlace,
    meters: Hold,
    source: Settle<LeadSource>,
}

/// 거리 숫자와 그 자리.
struct Digits {
    text: ArrayString<8>,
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
    /// 다음 화면에서 새 자리에 바로 놓는다.
    pub fn forget_place(&mut self) {
        (self.follower, self.digits) = Default::default();
    }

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
        // 디자인 원본은 1.2m 안의 앞차를 빼지만, 가까울수록 필요하므로 기존 UI 처럼 끝까지 보여 준다.
        let (Some(place), Some(lead)) = (scene.lead, state::lead(ui.now)) else { return };
        let t = lead_box::get(ui.device);
        let level = LeadLevel::of(lead, ui.now.car.v_ego_mps, t);
        let source = self.source.follow(ui, lead.source, |_| t.source_after, t.source_blend);
        let digits = self.digits(ui, scene, &place, lead.distance);
        scene.lead_text = Some(digits.place);
        scene.taken.add(digits.area());
        let (from, to) = (source_colors(source.from, t), source_colors(source.value, t));
        let colors = [from[0].mix(to[0], source.k), from[1].mix(to[1], source.k)];
        let frame = self.frame(ui, &place, level, colors, digits.slot);
        let mut thinned = p.thinned(road_layer::get(ui.device).lead, false);
        frame.draw(&mut thinned.faded(self.shown.presence()));
        let LeadText { x, y, size } = digits.place;
        ui.number(p, &digits.text, x, y, Look::value(size, level.color(t)).centered());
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
        let room = width + c3::DIGIT_GAP;
        let drop = self.digits.drop.follow(ui.time, place.half - room / 2.0);
        // 바로 앞에 서면 아래 변이 화면 아래 글자와 겹친다. 그때는 숫자를 박스 안으로 올린다.
        let [inside_at, inside_out, open_at, open_out, highest] =
            [c3::DIGIT_INSIDE_AT, c3::DIGIT_INSIDE_OUT, c3::OPEN_AT, c3::OPEN_OUT, c3::DIGIT_INSIDE_MAX]
                .map(|y| ui.near_bottom(y));
        let inside = self.digits.inside.follow(ui, place.y, inside_at, inside_out);
        let open = self.digits.open.follow(ui, place.y, open_at, open_out);
        let open = if scene.layout.shown.has(Layer::LaneMode) { open } else { 0.0 };
        let raised = (place.y - c3::DIGIT_INSIDE_RISE).min(highest);
        // 차로 안내가 나오면 주행 방식 글자가 올라온다. 숫자는 늘 그 위에 둔다.
        let lowest = scene.layout.dock.label_y - scene.view.y - ABOVE_MODE;
        let y = lerp(place.y + size * (0.36 + 0.78 * drop), raised, inside).min(lowest);
        // 숫자가 거의 다 내려간 뒤에 아래 변을 잇는다.
        let slot = room * (1.0 - share(drop, 0.6, 1.0)) * (1.0 - inside) + c3::OPEN_WIDTH * open;
        let (at, slot) = match ui.is_tight() {
            true => (self.digits.spot.follow(ui, scene, place, [size, width]), c3::OPEN_WIDTH * open),
            false => (Point::new(place.x, y), slot),
        };
        Digits { text, place: LeadText { x: at.x, y: at.y, size }, width, slot }
    }

    fn frame(
        &self,
        ui: &Ui<'_>,
        place: &LeadPlace,
        level: LeadLevel,
        [color, light]: [Rgba; 2],
        slot: f32,
    ) -> CarFrame {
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
            light,
            stroke: if danger { t.stroke_danger } else { t.stroke },
            radius: t.radius,
            // 앞차로 눈이 가게 안쪽만 살짝 누른다. 테두리에 가까울수록 조금 더 진하다.
            inside: Inside {
                color: t.inner,
                stops: [(0.0, t.inner_bottom), (0.35, t.inner_mid), (0.65, t.inner_mid), (1.0, t.inner_top)],
            },
            ink: Fade { near: t.stroke_bottom, mid: t.stroke_mid, mid_at: 0.45, far: t.stroke_top },
            // 숨쉬는 것은 둘레의 빛뿐이다. 선과 숫자는 그대로라 깜박여 보이지 않는다. 위험하면 켜진 채로 있다.
            halo: Some(halo(if danger { 1.0 } else { breath(ui.time, t.glow_period) }, t)),
            shadow: shadow(t),
            bottom,
        }
    }
}

/// 천천히 커졌다 작아지는 정도 0 ~ 1.
fn breath(time: f64, period: f32) -> f32 {
    (0.5 - 0.5 * (time / f64::from(period) * TAU).cos()) as f32
}

fn halo(breath: f32, t: &Tokens) -> Halo {
    Halo {
        width: t.stroke + 1.0,
        line: lerp(t.glow_line_min, t.glow_line_max, breath),
        glow: lerp(t.glow_alpha_min, t.glow_alpha_max, breath),
        blur: lerp(t.glow_blur_min, t.glow_blur_max, breath),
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
    fn the_source_picks_the_frame_and_the_danger_picks_the_digits() {
        let t = &lead_box::C3;
        assert_eq!(source_colors(LeadSource::Vision, t)[0], t.vision);
        assert_eq!(source_colors(LeadSource::Scc, t), [t.scc, t.scc_top]);
        assert_eq!(source_colors(LeadSource::Track, t)[1], t.track_top);
        assert_eq!((LeadLevel::Normal.color(t), LeadLevel::Caution.color(t)), (t.text, t.caution));
        assert_ne!(LeadLevel::Danger.color(t), t.text);
    }

    #[test]
    fn a_source_that_flickers_does_not_change_the_color() {
        let (now, fonts, t) = (UiSnapshot::default(), fonts(), &lead_box::C3);
        let mut memory = Settle::default();
        let mut at = |time: f64, source| {
            let ui = ui(&now, Device::C3, time, &fonts);
            memory.follow(&ui, source, |_| t.source_after, t.source_blend)
        };
        assert_eq!(at(1.0, LeadSource::Scc).value, LeadSource::Scc);
        assert_eq!(at(1.1, LeadSource::Vision).value, LeadSource::Scc);
        assert_eq!(at(1.2, LeadSource::Scc).value, LeadSource::Scc);
        for time in [1.3, 1.45] {
            assert_eq!(at(time, LeadSource::Vision).value, LeadSource::Scc);
        }
        let turned = at(1.65, LeadSource::Vision);
        assert_eq!((turned.value, turned.from, turned.k), (LeadSource::Vision, LeadSource::Scc, 0.0));
    }

    #[test]
    fn the_halo_breathes_once_a_period() {
        for (time, expected) in [(0.0, 0.0), (1.8, 1.0), (3.6, 0.0), (5.4, 1.0)] {
            assert!((breath(time, 3.6) - expected).abs() < 1e-4, "{time}");
        }
    }

    #[test]
    fn only_nearby_cars_show_tenths() {
        assert_eq!(meters_text(7.0).as_str(), "7.0m");
        assert_eq!(meters_text(7.25).as_str(), "7.3m");
        assert_eq!(meters_text(9.94).as_str(), "9.9m");
        assert_eq!(meters_text(9.99).as_str(), "10.0m");
        assert_eq!(meters_text(10.0).as_str(), "10m");
        assert_eq!(meters_text(10.5).as_str(), "11m");
        assert_eq!(meters_text(110.74).as_str(), "111m");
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
