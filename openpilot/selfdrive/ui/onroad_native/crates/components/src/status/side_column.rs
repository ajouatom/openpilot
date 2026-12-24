//! C4 오른쪽 열. 신호등과 신뢰도 공, 차량 값. 색과 자리는 기존 화면 그대로다.

use model::{AssistAction, AssistColor, Navigation, SignalAssist, UiSnapshot};
use scene::{Painter, Point, Rect, Rgba, Ribbon};

use super::vehicle_rows;
use crate::Ui;
use crate::state::{DriveState, cruise_state};
use crate::tokens::{layout, side_column};

/// 기존 화면은 20 Hz 로 그리며 한 번에 이만큼 따라갔다.
const RATE: f64 = 20.0;
const LIGHT_FOLLOW: f32 = 1.0 / 11.0;
const BALL_FOLLOW: f32 = 1.0 / 11.0;
/// 이보다 오래 끊기면 따라가지 않고 바로 지금 값이 된다(걸음)
const LONGEST: f32 = 12.5;
/// 초록불을 보여주는 시간(초)
const GREEN_SHOWN: f64 = 2.0;
/// 신호등이 이만큼 옅어지면 신뢰도 공이 자리를 이어받는다
const LIGHT_GONE: f32 = 0.05;
/// 차량 값의 이름을 적어 두는 시간(초)
const NAMED: f64 = 5.0;
/// 원을 나눈 부챗살 수
const BALL_ROWS: usize = 64;

/// 열 맨 위의 신호등.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Light {
    #[default]
    None,
    Red,
    Green,
    /// 신호 감지를 멈춤
    Paused,
}

impl Light {
    pub fn resolve(now: &UiSnapshot) -> Self {
        match (now.navigation.signal_paused, now.plan.traffic_state) {
            (true, _) => Self::Paused,
            (false, 1) => Self::Red,
            (false, 2) => Self::Green,
            (false, _) => Self::None,
        }
    }
}

/// 위아래로 흐르는 공의 색.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tone {
    pub top: Rgba,
    pub bottom: Rgba,
}

/// 기존 화면처럼 핸들만 잡은 것은 개입으로 보지 않는다.
fn side_state(now: &UiSnapshot) -> DriveState {
    if now.drive.started { cruise_state(now) } else { DriveState::Off }
}

/// 운전자가 곧 개입할 가능성이 낮을수록 1 에 가깝다. 꺼져 있으면 화면 아래로 내려간다.
pub fn confidence(now: &UiSnapshot) -> f32 {
    if side_state(now) == DriveState::Off {
        return -0.5;
    }
    let calm = |likely: Option<f32>| 1.0 - likely.unwrap_or(1.0);
    calm(now.lateral.brake_disengage) * calm(now.lateral.steer_override)
}

/// 신뢰도 공의 색. `ball`은 지금 공의 높이다.
pub fn ball_tone(now: &UiSnapshot, ball: f32) -> Tone {
    let t = side_column::C4;
    let (top, bottom) = match side_state(now) {
        DriveState::Override => (t.override_top, t.override_bottom),
        DriveState::Engaged if ball > t.high_at => (t.high_top, t.high_bottom),
        DriveState::Engaged if ball > t.mid_at => (t.mid_top, t.mid_bottom),
        DriveState::Engaged => (t.low_top, t.low_bottom),
        DriveState::Off | DriveState::Waiting => (t.off_top, t.off_bottom),
    };
    Tone { top, bottom }
}

/// 신호 보조가 본 것이나 한 일이 있을 때만.
fn assist(navigation: &Navigation) -> Option<SignalAssist> {
    navigation.signal_assist.filter(|assist| *assist != SignalAssist::default())
}

#[derive(Debug, Default)]
pub struct SideColumn {
    last: Option<f64>,
    light: Light,
    /// 옅어지는 동안 그릴 색. 빨강이 사라질 때 초록으로 보이지 않게 마지막 색을 둔다
    lit: Light,
    light_alpha: f32,
    /// 초록불로 바뀐 순간. 처음부터 초록이면 이미 지나간 신호로 보고 `None`
    green_since: Option<f64>,
    ball: f32,
    started: bool,
    /// 이때까지 차량 값 옆에 이름을 적는다
    named_until: f64,
}

impl SideColumn {
    /// 차량 값의 이름을 켠다. 값이 없거나 이미 켜져 있으면 거짓이고, 그 손길은 원래 할 일을 한다.
    pub fn name_rows(&mut self, now: &UiSnapshot) -> bool {
        let time = self.last.unwrap_or(0.0);
        // 경고가 떠 있으면 이름을 그리지 않으므로 첫 탭도 받지 않는다.
        let hidden = now.drive.alert.is_some() || vehicle_rows::resolve(now).is_empty();
        if hidden || time < self.named_until {
            return false;
        }
        self.named_until = time + NAMED;
        true
    }

    pub fn draw(&mut self, ui: &Ui<'_>, p: &mut Painter<'_>) {
        self.follow(ui.now, ui.time);
        let (left, height) = (layout::c4::CONTENT_WIDTH, layout::c4::HEIGHT);
        p.fill_rect(Rect::new(left, 0.0, layout::c4::RAIL_WIDTH, height), side_column::C4.background);
        draw_corners(p);
        // 이름은 도로 화면을 덮으므로 경고에는 자리를 내준다.
        vehicle_rows::draw(ui, ui.time < self.named_until && ui.now.drive.alert.is_none(), p);
        let assist = assist(&ui.now.navigation);
        if self.light_alpha > 0.01 || assist.is_some() {
            draw_light(p, self.lit, self.light_alpha, assist);
        }
        if self.light_alpha <= LIGHT_GONE && assist.is_none() {
            draw_confidence(p, self.ball, ball_tone(ui.now, self.ball));
        }
    }

    fn follow(&mut self, now: &UiSnapshot, time: f64) {
        let steps = self.last.map(|last| ((time - last) * RATE) as f32);
        let steps = steps.filter(|steps| (-0.5..=LONGEST).contains(steps)).map(|steps| steps.max(0.0));
        self.last = Some(time);
        // 주행 화면이 새로 보이면 무슨 값인지 한 번 알려준다.
        if now.drive.started && (steps.is_none() || !self.started) {
            self.named_until = time + NAMED;
        }
        self.started = now.drive.started;
        self.follow_light(Light::resolve(now), time, steps);
        let goal = confidence(now);
        match steps {
            None => self.ball = goal,
            // 신호등이 공을 가린 동안에는 공도 멈춰 있다.
            Some(steps) if self.light_alpha <= LIGHT_GONE && now.navigation.signal_assist.is_none() => {
                self.ball = approach(self.ball, goal, BALL_FOLLOW, steps);
            }
            Some(_) => {}
        }
    }

    /// `steps`가 없으면 이어지는 화면이 아니라 처음부터 다시 본다.
    fn follow_light(&mut self, light: Light, time: f64, steps: Option<f32>) {
        let before = std::mem::replace(&mut self.light, light);
        if light == Light::Green {
            if steps.is_none() {
                self.green_since = None;
            } else if before != Light::Green {
                self.green_since = Some(time);
            }
        }
        let shown = match light {
            Light::Red | Light::Paused => true,
            Light::Green => self.green_since.is_some_and(|since| time - since <= GREEN_SHOWN),
            Light::None => false,
        };
        let goal = f32::from(u8::from(shown));
        if light != Light::None {
            self.lit = light;
        }
        // 켜지는 신호는 바로 보이고 꺼질 때만 옅어진다.
        self.light_alpha = match steps {
            Some(steps) if !shown && before != Light::Paused => {
                approach(self.light_alpha, goal, LIGHT_FOLLOW, steps)
            }
            _ => goal,
        };
    }
}

/// 걸음마다 남은 거리의 `share`만큼 다가간다.
fn approach(from: f32, goal: f32, share: f32, steps: f32) -> f32 {
    goal + (from - goal) * (1.0 - share).powf(steps)
}

fn draw_light(p: &mut Painter<'_>, light: Light, alpha: f32, assist: Option<SignalAssist>) {
    let t = side_column::C4;
    let center = Point::new(t.center_x, t.radius);
    let tone = match light {
        Light::Paused => return draw_paused(p, center),
        Light::Red => Tone { top: t.red_top, bottom: t.red_bottom },
        Light::Green | Light::None => Tone { top: t.green_top, bottom: t.green_bottom },
    };
    draw_ball(&mut p.faded(alpha), center, tone);
    if let Some(assist) = assist {
        draw_assist(p, center, assist);
    }
}

fn draw_paused(p: &mut Painter<'_>, center: Point) {
    let t = side_column::C4;
    let r = t.radius;
    p.fill_circle(center, r, t.paused_fill);
    p.stroke_circle(center, r, 1.0, t.paused_ring);
    for side in [-1.0, 1.0] {
        let left = center.x + side * r * 0.27 - r * 0.09;
        p.fill_rect(Rect::new(left, center.y - r * 0.45, r * 0.18, r * 0.9), t.paused_bar);
    }
}

/// 테두리는 신호 보조가 본 색, 가운데 점은 실제로 한 일이다.
fn draw_assist(p: &mut Painter<'_>, center: Point, assist: SignalAssist) {
    let t = side_column::C4;
    let ring = match assist.color {
        AssistColor::None => t.ring_none,
        AssistColor::Red => t.ring_red,
        AssistColor::Green => t.ring_green,
        AssistColor::Amber => t.ring_amber,
    };
    let ring = if assist.stale { t.background.mix(ring, 0.55) } else { ring };
    for inset in [3.0, 2.0, 1.0] {
        p.stroke_circle(center, t.radius - inset, 1.0, ring);
    }
    let dot = match assist.action {
        AssistAction::None => return,
        AssistAction::Stop => t.ring_red,
        AssistAction::Caution => t.ring_amber,
        AssistAction::Go => t.ring_green,
    };
    p.fill_circle(center, t.radius * 0.32, t.dot_under);
    p.fill_circle(center, t.radius * 0.23, dot);
}

fn draw_confidence(p: &mut Painter<'_>, ball: f32, tone: Tone) {
    let t = side_column::C4;
    let y = t.radius + (1.0 - ball) * (layout::c4::HEIGHT - t.radius * 2.0);
    draw_ball(p, Point::new(t.center_x, y), tone);
}

fn draw_ball(p: &mut Painter<'_>, center: Point, tone: Tone) {
    let radius = side_column::C4.radius;
    // 가운데에서 부챗살로 나누면 둘레 전체가 고르게 부드럽다.
    let rows: [[Point; 2]; BALL_ROWS] = std::array::from_fn(|row| {
        let (sin, cos) = (core::f32::consts::TAU * row as f32 / BALL_ROWS as f32).sin_cos();
        [center, center + Point::new(cos * radius, sin * radius)]
    });
    p.ribbon(Ribbon::new(&rows).closed().sides(false, true), |at| {
        tone.top.mix(tone.bottom, (at.point.y - center.y + radius) / (radius * 2.0))
    });
}

/// 카메라 네 모서리를 둥글게 깎는다.
fn draw_corners(p: &mut Painter<'_>) {
    use core::f32::consts::{FRAC_PI_2, PI};
    let t = side_column::C4;
    let r = t.corner;
    let (right, bottom) = (layout::c4::CONTENT_WIDTH, layout::c4::HEIGHT);
    // 모서리마다 둥근 부분의 가운데로 가는 방향과 호가 시작하는 각도
    let corners = [
        (Point::default(), 1.0, 1.0, PI),
        (Point::new(right, 0.0), -1.0, 1.0, -FRAC_PI_2),
        (Point::new(right, bottom), -1.0, -1.0, 0.0),
        (Point::new(0.0, bottom), 1.0, -1.0, FRAC_PI_2),
    ];
    for (corner, x, y, from) in corners {
        p.icon(corner, t.background, None, |icon| {
            icon.fill(|icon| {
                icon.move_to(0.0, 0.0);
                icon.arc(x * r, y * r, r, from, FRAC_PI_2);
                icon.close();
            });
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use model::ControlState;

    fn driving(state: ControlState) -> UiSnapshot {
        let mut now = UiSnapshot::default();
        (now.drive.started, now.drive.state) = (true, state);
        (now.lateral.brake_disengage, now.lateral.steer_override) = (Some(0.1), Some(0.2));
        now
    }

    /// 20 Hz 로 `seconds` 동안 같은 값을 보여준다.
    fn run(column: &mut SideColumn, now: &UiSnapshot, from: f64, seconds: f64) -> f64 {
        let frames = (seconds * RATE).round() as i32;
        (1..=frames).for_each(|frame| column.follow(now, from + f64::from(frame) / RATE));
        from + seconds
    }

    #[test]
    fn confidence_drops_as_the_driver_is_likely_to_step_in() {
        let now = driving(ControlState::Engaged);
        assert!((confidence(&now) - 0.72).abs() < 1e-6);
        assert_eq!(confidence(&driving(ControlState::Disengaged)), -0.5);
        let mut unknown = now.clone();
        unknown.lateral.brake_disengage = None;
        assert_eq!(confidence(&unknown), 0.0);
        let mut parked = now;
        parked.drive.started = false;
        assert_eq!(confidence(&parked), -0.5);
    }

    #[test]
    fn ball_color_follows_its_height_and_the_state() {
        let t = side_column::C4;
        let engaged = driving(ControlState::Engaged);
        for (ball, top) in
            [(0.51, t.high_top), (0.5, t.mid_top), (0.21, t.mid_top), (0.2, t.low_top), (-0.5, t.low_top)]
        {
            assert_eq!(ball_tone(&engaged, ball).top, top, "{ball}");
        }
        assert_eq!(ball_tone(&driving(ControlState::Override), 0.9).top, t.override_top);
        assert_eq!(ball_tone(&driving(ControlState::Disengaged), 0.9).top, t.off_top);
        // 핸들만 잡은 것은 색을 바꾸지 않는다.
        let mut held = engaged;
        (held.car.steering_pressed, held.drive.engaged) = (true, true);
        assert_eq!(ball_tone(&held, 0.9).top, t.high_top);
    }

    #[test]
    fn green_leaves_after_two_seconds() {
        let mut column = SideColumn::default();
        let mut now = driving(ControlState::Engaged);
        now.plan.traffic_state = 1;
        column.follow(&now, 0.0);
        assert_eq!((column.light, column.light_alpha), (Light::Red, 1.0));
        now.plan.traffic_state = 2;
        let time = run(&mut column, &now, 0.0, 1.9);
        assert_eq!((column.light, column.light_alpha), (Light::Green, 1.0));
        let time = run(&mut column, &now, time, 1.0);
        assert!(column.light_alpha < 0.8);
        run(&mut column, &now, time, 10.0);
        assert!(column.light_alpha < LIGHT_GONE);
    }

    #[test]
    fn row_names_show_once_and_again_when_tapped() {
        let mut column = SideColumn::default();
        let mut now = driving(ControlState::Engaged);
        run(&mut column, &now, 0.0, 6.0);
        assert!(!column.name_rows(&now), "차량 값이 없으면 홈으로 간다");
        now.settings.obd_paired = true;
        now.car.obd = Some(model::Obd { pack_power_kw: Some(5.0), ..Default::default() });
        now.car.obd.as_mut().unwrap().profile = model::ObdProfile::Electric;
        now.drive.alert = Some(model::Alert::default());
        assert!(!column.name_rows(&now), "경고 동안에는 이름이 없으니 홈으로 간다");
        now.drive.alert = None;
        assert!(column.name_rows(&now));
        assert!(!column.name_rows(&now), "이름이 보이는 동안 다시 누르면 홈으로 간다");
    }

    #[test]
    fn a_red_shows_at_once_and_never_turns_green_when_lost() {
        let mut column = SideColumn::default();
        let mut now = driving(ControlState::Engaged);
        column.follow(&now, 0.0);
        now.plan.traffic_state = 1;
        column.follow(&now, 0.05);
        assert_eq!((column.lit, column.light_alpha), (Light::Red, 1.0));
        now.plan.traffic_state = 0;
        column.follow(&now, 0.1);
        assert!(column.lit == Light::Red && column.light_alpha < 1.0);
        run(&mut column, &now, 0.1, 3.0);
        assert!(column.light_alpha < LIGHT_GONE);
    }

    #[test]
    fn a_green_seen_from_the_start_is_already_gone() {
        let mut column = SideColumn::default();
        let mut now = driving(ControlState::Engaged);
        now.plan.traffic_state = 2;
        run(&mut column, &now, 0.0, 1.0);
        assert_eq!(column.light_alpha, 0.0);
        assert_eq!(column.ball, confidence(&now));
    }

    #[test]
    fn pausing_shows_at_once_and_leaves_at_once() {
        let mut column = SideColumn::default();
        let mut now = driving(ControlState::Engaged);
        column.follow(&now, 0.0);
        now.navigation.signal_paused = true;
        column.follow(&now, 0.05);
        assert_eq!((column.light, column.light_alpha), (Light::Paused, 1.0));
        now.navigation.signal_paused = false;
        column.follow(&now, 0.1);
        assert_eq!((column.light, column.light_alpha), (Light::None, 0.0));
    }

    #[test]
    fn the_ball_follows_slowly_but_jumps_after_a_gap() {
        let mut column = SideColumn::default();
        column.follow(&driving(ControlState::Disengaged), 0.0);
        let engaged = driving(ControlState::Engaged);
        column.follow(&engaged, 0.05);
        assert!((column.ball - (-0.5 + 1.22 / 11.0)).abs() < 1e-3);
        column.follow(&engaged, 2.0);
        assert_eq!(column.ball, confidence(&engaged));
    }
}
