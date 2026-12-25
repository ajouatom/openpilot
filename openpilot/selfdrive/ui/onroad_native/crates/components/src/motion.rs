//! 움직임. 값은 motion 토큰 한 곳에만 있고 컴포넌트는 여기 있는 기억만 쓴다.
//!
//! 한 번 움직이고 멈춘다(반복은 방향지시등, 앞차 둘레의 옅은 빛, 끼어들기 길을 흐르는 빛뿐). 정보는 첫 화면부터 읽힌다. 화면을 건너뛰면 바로 끝 상태가 된다.
//! 전체 화면 경고 중에는 흐름을 쓰지 않는다.

use crate::Ui;
use crate::tokens::motion;

pub fn ease_out(u: f32) -> f32 {
    1.0 - (1.0 - u.clamp(0.0, 1.0)).powi(3)
}

pub fn ease_in(u: f32) -> f32 {
    u.clamp(0.0, 1.0).powi(2)
}

/// 되감았거나 오래 끊겼는지.
pub(crate) fn jumped(dt: f64) -> bool {
    !(-0.02..=motion::GAP as f64).contains(&dt)
}

/// 켜짐과 꺼짐이 지금 어디까지 왔는지.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Shown {
    pub on: bool,
    /// 지금 얼마나 보이나 0 ~ 1
    pub k: f32,
    /// 한 번 흐르는 빛이 어디까지 갔나 0 ~ 1. 끝났으면 `None`
    pub flow: Option<f32>,
}

impl Shown {
    /// 나타날 때는 첫 화면부터 읽히게, 사라질 때는 스르르.
    pub fn presence(&self) -> f32 {
        if self.on { self.k.max(motion::FLOOR) } else { self.k }
    }
}

/// 켜짐과 꺼짐을 기억한다.
#[derive(Clone, Copy, Debug, Default)]
pub struct Phase {
    last: Option<f64>,
    on: bool,
    /// 켜지거나 꺼진 순간. 처음부터 그랬으면 `None`
    since: Option<f64>,
    from: f32,
    k: f32,
}

impl Phase {
    pub fn follow(&mut self, ui: &Ui<'_>, on: bool) -> Shown {
        self.at(ui.time, ui.calm, on)
    }

    fn at(&mut self, time: f64, calm: bool, on: bool) -> Shown {
        let goal = f32::from(u8::from(on));
        if self.last.is_none_or(|last| jumped(time - last)) {
            *self = Self { last: None, on, since: None, from: goal, k: goal };
        }
        if self.on != on {
            (self.on, self.since, self.from) = (on, Some(time), self.k);
        }
        self.last = Some(time);
        let Some(since) = self.since else { return Shown { on, k: self.k, flow: None } };
        let age = (time - since) as f32;
        let k = if on { ease_out(age / motion::SHOW) } else { (age / motion::HIDE).clamp(0.0, 1.0) };
        self.k = self.from + (goal - self.from) * k;
        let flow = age / if on { motion::ON } else { motion::OFF };
        Shown { on, k: self.k, flow: (!calm && (0.0..1.0).contains(&flow)).then_some(flow) }
    }
}

/// 사라진 뒤에도 마지막 값을 잠깐 들고 있다가 놓아준다.
#[derive(Clone, Copy, Debug)]
pub struct Stay<T> {
    phase: Phase,
    value: Option<T>,
}

impl<T> Default for Stay<T> {
    fn default() -> Self {
        Self { phase: Phase::default(), value: None }
    }
}

impl<T> Stay<T> {
    /// 그릴 것이 있으면 값과 얼마나 보이는지를 준다.
    pub fn follow(&mut self, ui: &Ui<'_>, value: Option<T>) -> Option<(&T, Shown)> {
        let shown = self.phase.follow(ui, value.is_some());
        if value.is_some() {
            self.value = value;
        } else if shown.k < 0.01 {
            self.value = None;
        }
        self.value.as_ref().map(|value| (value, shown))
    }

    /// 매 화면 베끼지 않고 값이 바뀔 때만 담는다.
    pub fn follow_ref(&mut self, ui: &Ui<'_>, value: Option<&T>) -> Option<(&T, Shown)>
    where
        T: Clone + PartialEq,
    {
        let shown = self.phase.follow(ui, value.is_some());
        match value {
            Some(value) if self.value.as_ref() != Some(value) => self.value = Some(value.clone()),
            None if shown.k < 0.01 => self.value = None,
            _ => {}
        }
        self.value.as_ref().map(|value| (value, shown))
    }
}

/// 값이 바뀐 순간 1 에서 0 으로 식는다. 값이 없어진 것은 바뀐 것으로 보지 않는다.
#[derive(Clone, Copy, Debug)]
pub struct Change<T> {
    last: Option<f64>,
    value: Option<T>,
    since: Option<f64>,
}

impl<T> Default for Change<T> {
    fn default() -> Self {
        Self { last: None, value: None, since: None }
    }
}

impl<T: PartialEq> Change<T> {
    pub fn follow(&mut self, ui: &Ui<'_>, value: Option<T>) -> f32 {
        let time = ui.time;
        if self.last.is_none_or(|last| jumped(time - last)) {
            (self.value, self.since) = (value, None);
        } else if self.value != value {
            self.since = value.is_some().then_some(time);
            self.value = value;
        }
        self.last = Some(time);
        self.age(ui).map_or(0.0, |age| (1.0 - age / motion::CHANGE).clamp(0.0, 1.0).powf(1.5))
    }

    /// 마지막으로 바뀐 뒤 지난 시간(초).
    pub fn age(&self, ui: &Ui<'_>) -> Option<f32> {
        self.since.filter(|_| !ui.calm).map(|since| (ui.time - since) as f32)
    }
}

/// 매 화면 떨리는 값을 정해진 간격으로만 바꾼다.
#[derive(Clone, Copy, Debug, Default)]
pub struct Hold {
    last: Option<(f64, f32)>,
}

impl Hold {
    /// `jump`보다 크게 바뀌면 간격을 기다리지 않는다.
    pub fn follow(&mut self, ui: &Ui<'_>, value: f32, interval: f32, jump: f32) -> f32 {
        if let Some((time, held)) = self.last {
            let dt = ui.time - time;
            // 0.2 처럼 f32 로 딱 떨어지지 않는 간격이 한 프레임 밀리지 않게 천분의 일로 맞춘다.
            let interval = (f64::from(interval) * 1000.0).round() / 1000.0;
            if (0.0..interval).contains(&dt) && (value - held).abs() <= jump {
                return held;
            }
        }
        self.last = Some((ui.time, value));
        value
    }
}

/// 떨리는 값을 한 번 걸러 받아들이고, 바뀔 때는 앞 값과 서서히 섞는다.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settled<T> {
    pub value: T,
    /// 바로 앞 값. 바뀐 적이 없으면 `value`와 같다
    pub from: T,
    /// `from`에서 `value`로 얼마나 옮겨 왔나 0 ~ 1
    pub k: f32,
}

impl<T: PartialEq> Settled<T> {
    /// 앞 값과 새 값이 겹치지 않는 섞기. 앞의 것이 다 물러난 뒤 새 것이 나온다. `value`가 지금 보일 정도다.
    pub fn in_turn(&self, value: T) -> f32 {
        match (value == self.value, value == self.from) {
            (true, true) => 1.0,
            (true, false) => (self.k * 2.0 - 1.0).clamp(0.0, 1.0),
            (false, true) => (1.0 - self.k * 2.0).clamp(0.0, 1.0),
            (false, false) => 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct Settling<T> {
    shown: Settled<T>,
    want: T,
    /// `want`가 이어진 시간(초)
    run: f32,
    time: f64,
}

/// [`Settled`]의 기억.
#[derive(Clone, Copy, Debug)]
pub struct Settle<T> {
    now: Option<Settling<T>>,
}

impl<T> Default for Settle<T> {
    fn default() -> Self {
        Self { now: None }
    }
}

impl<T: Copy + PartialEq> Settle<T> {
    /// 새 값이 `wait(새 값)`초 이어져야 받아들이고 `fade`초에 걸쳐 섞는다.
    pub fn follow(&mut self, ui: &Ui<'_>, value: T, wait: impl FnOnce(T) -> f32, fade: f32) -> Settled<T> {
        self.at(ui.time, value, wait, fade)
    }

    /// 지금 보이는 값.
    pub fn value(&self) -> Option<T> {
        self.now.map(|now| now.shown.value)
    }

    fn at(&mut self, time: f64, value: T, wait: impl FnOnce(T) -> f32, fade: f32) -> Settled<T> {
        let Some(mut now) = self.now.filter(|now| !jumped(time - now.time)) else {
            let shown = Settled { value, from: value, k: 1.0 };
            self.now = Some(Settling { shown, want: value, run: 0.0, time });
            return shown;
        };
        let dt = (time - now.time).max(0.0) as f32;
        now.shown.k = (now.shown.k + dt / fade.max(1e-3)).min(1.0);
        now.run = if value == now.want { now.run + dt } else { 0.0 };
        (now.want, now.time) = (value, time);
        // 프레임 간격을 더해 가며 재므로 딱 떨어지는 시간이 한 프레임 밀리지 않게 조금 봐준다.
        if value != now.shown.value && now.run >= wait(value) - 1e-3 {
            now.shown = Settled { value, from: now.shown.value, k: 0.0 };
        }
        self.now = Some(now);
        now.shown
    }
}

/// 켜지면 바로 받아들이고 꺼진 것은 이어져야 받아들이며, 0 과 1 사이를 서서히 오간다.
#[derive(Clone, Copy, Debug, Default)]
pub struct Linger {
    last: Option<f64>,
    lit: Option<f64>,
    k: f32,
}

impl Linger {
    /// 꺼진 뒤 `hold`초까지는 켜진 것으로 보고 `fade`초에 걸쳐 옮긴다. 지금 켜진 정도 0 ~ 1 을 준다.
    pub fn follow(&mut self, ui: &Ui<'_>, on: bool, hold: f32, fade: f32) -> f32 {
        self.at(ui.time, on, hold, fade)
    }

    fn at(&mut self, time: f64, on: bool, hold: f32, fade: f32) -> f32 {
        let step = self.last.map(|last| time - last).filter(|dt| !jumped(*dt));
        if on || step.is_none() {
            self.lit = on.then_some(time);
        }
        let held = self.lit.is_some_and(|lit| time - lit <= f64::from(hold));
        self.k = match step {
            None => f32::from(u8::from(on)),
            Some(dt) => {
                let moved = dt.max(0.0) as f32 / fade;
                (self.k + if held { moved } else { -moved }).clamp(0.0, 1.0)
            }
        };
        self.last = Some(time);
        self.k * self.k * (3.0 - 2.0 * self.k)
    }
}

/// `on`에서 켜지고 `off`에서만 꺼진다. 순간순간 흔들리는 조건을 붙잡아 둔다.
#[derive(Clone, Copy, Debug, Default)]
pub struct Latch(bool);

impl Latch {
    pub fn follow(&mut self, on: bool, off: bool) -> bool {
        self.0 = on || (self.0 && !off);
        self.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn first_frame_is_already_settled() {
        let mut phase = Phase::default();
        assert_eq!(phase.at(3.0, false, true), Shown { on: true, k: 1.0, flow: None });
    }

    #[test]
    fn turning_on_flows_once() {
        let mut phase = Phase::default();
        phase.at(0.0, false, false);
        let start = phase.at(0.05, false, true);
        assert!(start.on && start.k == 0.0 && start.flow == Some(0.0) && start.presence() == motion::FLOOR);
        let mut time = 0.05;
        while time < 0.9 {
            time += 0.05;
            phase.at(time, false, true);
        }
        assert_eq!(phase.at(time + 0.05, false, true), Shown { on: true, k: 1.0, flow: None });
    }

    #[test]
    fn a_long_gap_skips_the_motion() {
        let mut phase = Phase::default();
        phase.at(0.0, false, false);
        assert_eq!(phase.at(2.0, false, true), Shown { on: true, k: 1.0, flow: None });
        // 되감았을 때도 같다.
        assert_eq!(phase.at(1.0, false, false), Shown { on: false, k: 0.0, flow: None });
    }

    #[test]
    fn a_new_value_has_to_last_before_it_is_shown() {
        let mut settle = Settle::default();
        let mut at = |time: f64, value: u8| settle.at(time, value, |_| 0.4, 0.2);
        assert_eq!(at(0.0, 1), Settled { value: 1, from: 1, k: 1.0 });
        // 잠깐 튄 값은 처음부터 다시 센다.
        for (time, value) in [(0.1, 2), (0.3, 2), (0.4, 1), (0.5, 2), (0.7, 2)] {
            assert_eq!(at(time, value).value, 1, "{time}");
        }
        assert_eq!(at(0.9, 2), Settled { value: 2, from: 1, k: 0.0 });
        let middle = at(1.0, 2);
        assert!((middle.k - 0.5).abs() < 1e-3 && middle.in_turn(1) < 1e-3 && middle.in_turn(2) < 1e-3);
        assert_eq!(at(1.2, 2).k, 1.0);
        // 되감거나 오래 끊기면 바로 그 값이다.
        assert_eq!(at(3.0, 3), Settled { value: 3, from: 3, k: 1.0 });
    }

    #[test]
    fn a_short_break_does_not_let_go() {
        let mut linger = Linger::default();
        let mut at = |time: f64, on: bool| linger.at(time, on, 1.0, 0.2);
        assert_eq!([at(0.0, false), at(0.1, true)], [0.0, 0.5]);
        assert_eq!(at(0.3, true), 1.0);
        // 1초까지는 끊겨도 그대로다.
        assert!((4..=12).all(|i| at(f64::from(i) * 0.1, false) == 1.0));
        assert!((0.1..0.3).contains(&at(1.35, false)));
        assert_eq!(at(1.5, false), 0.0);
        // 되감거나 오래 끊기면 바로 그 값이다.
        assert_eq!([at(9.0, true), at(3.0, false), at(3.1, false)], [1.0, 0.0, 0.0]);
    }

    #[test]
    fn latch_keeps_the_state_between_the_two_conditions() {
        let mut latch = Latch::default();
        assert!(!latch.follow(false, false));
        assert!(latch.follow(true, false));
        assert!(latch.follow(false, false));
        assert!(!latch.follow(false, true));
    }
}
