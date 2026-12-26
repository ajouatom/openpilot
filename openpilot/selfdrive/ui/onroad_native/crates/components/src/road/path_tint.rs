//! 길에 드는 색이 어디까지 왔나.
//!
//! 운전자가 개입하면 당근색이 앞에서부터 물러나고, 놓으면 내 차에서 앞으로 다시 차오른다.
//! 당근이 곧 속도를 줄이면 길 끝에서부터 붉어진다. 많이 줄일수록 내 차 가까이 내려온다.

use model::ControlState;
use scene::Rgba;

use crate::motion::jumped;
use crate::state::DriveState;
use crate::tokens::path::Tokens;
use crate::{Ui, ease_out, lerp};

/// 시각을 더해 가며 재므로 딱 떨어지는 시간이 한 프레임 밀리지 않게 조금 봐준다(초).
const SLACK: f32 = 1e-3;

fn smooth(u: f32) -> f32 {
    let u = u.clamp(0.0, 1.0);
    u * u * (3.0 - 2.0 * u)
}

/// 길의 한 자리의 색과 진하기.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Paint {
    pub color: Rgba,
    pub fill: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PathTint {
    /// 당근색이 내 차에서부터 찬 정도 0 ~ 1
    pub own: f32,
    /// 개입을 놓아 다시 차오르는 중
    pub rising: bool,
    /// 길 끝에서 내려온 붉은색의 몫 0 ~ 1
    pub red: f32,
}

impl PathTint {
    /// 길 전체가 한 상태의 색이라 자리마다 셈하지 않아도 된다.
    pub(super) fn is_flat(&self) -> bool {
        self.red <= 0.0 && (self.own <= 0.0 || self.own >= 1.0)
    }

    /// 길 한가운데에서 당근색이 찬 정도.
    pub(crate) fn share(&self) -> f32 {
        smooth(self.own)
    }

    /// 가까운 쪽 0, 먼 쪽 1 인 자리의 색. `base`는 당근이 몰 때, `held`는 운전자가 개입했을 때다.
    pub(super) fn at(&self, u: f32, base: Paint, held: Paint, t: &Tokens) -> Paint {
        let mine = smooth((ease_out(self.own) * (1.0 + t.retake_soft) - u) / t.retake_soft);
        let slow = if self.red > 0.0 {
            smooth((u - 1.0 + self.red * (1.0 + t.slow_soft)) / t.slow_soft)
        } else {
            0.0
        };
        let fill = lerp(held.fill, base.fill, mine);
        Paint {
            color: held.color.mix(base.color, mine).mix(t.brake, slow),
            fill: lerp(fill, fill.max(lerp(t.slow_near, t.slow_far, u)), slow),
        }
    }
}

/// 지금 길에 드는 색을 정하는 값.
#[derive(Clone, Copy, Debug)]
struct Wish {
    drive: DriveState,
    /// 페달로 개입함. 핸들만 잡은 것은 아니다
    pedal: bool,
    /// 곧 줄일 속도(km/h)
    drop: f32,
}

#[derive(Clone, Copy, Debug)]
struct Past {
    time: f64,
    tint: PathTint,
    /// 핸들을 잡고 있는 시간(초)
    touch: f32,
    taken: bool,
    /// 감속 예고가 켜짐
    lit: bool,
    /// 감속 예고를 켜거나 끌 까닭이 이어진 시간(초)
    run: f32,
}

/// [`PathTint`]의 기억.
#[derive(Clone, Copy, Debug, Default)]
pub struct TintMemory {
    past: Option<Past>,
}

impl TintMemory {
    pub fn follow(&mut self, ui: &Ui<'_>) -> PathTint {
        let wish = Wish {
            drive: ui.drive,
            pedal: ui.now.drive.state == ControlState::Override,
            drop: ui.now.plan.slowdown_kph.unwrap_or(0.0),
        };
        self.at(ui.time, wish, crate::tokens::path::get(ui.device))
    }

    fn at(&mut self, time: f64, wish: Wish, t: &Tokens) -> PathTint {
        let held = wish.drive == DriveState::Override;
        let engaged = wish.drive == DriveState::Engaged;
        let drop = if engaged { wish.drop } else { 0.0 };
        let reach = |lit: bool| {
            let share = ((drop - t.slow_on) / (t.slow_full - t.slow_on)).clamp(0.0, 1.0);
            if lit { lerp(t.slow_least, t.slow_most, share) } else { 0.0 }
        };
        let Some(past) = self.past.filter(|past| !jumped(time - past.time)) else {
            let lit = drop > t.slow_on;
            let tint = PathTint { own: f32::from(u8::from(!held)), rising: false, red: reach(lit) };
            self.past = Some(Past { time, tint, touch: 0.0, taken: held, lit, run: 0.0 });
            return tint;
        };
        let step = (time - past.time).max(0.0) as f32;

        // 핸들을 잠깐 스친 것으로는 길 색을 바꾸지 않는다.
        let touch = if held { past.touch + step } else { 0.0 };
        let taken = held && (past.taken || wish.pedal || touch >= t.retake_touch - SLACK);
        let moved = if taken { -step / t.retake_drain } else { step / t.retake_fill };
        let own = (past.tint.own + moved).clamp(0.0, 1.0);

        let turns = if past.lit { drop < t.slow_off } else { drop > t.slow_on };
        let run = if turns { past.run + step } else { 0.0 };
        let wait = if past.lit { t.slow_hold } else { t.slow_wait };
        let lit = past.lit != (turns && run >= wait - SLACK);
        let (last, goal) = (past.tint.red, reach(lit));
        let pace = if goal > last { t.slow_rise } else { t.slow_fall };
        let red = lerp(last, goal, 1.0 - (-step / pace).exp());

        let tint = PathTint { own, rising: engaged && own < 1.0, red: if red < 0.004 { 0.0 } else { red } };
        let run = if lit == past.lit { run } else { 0.0 };
        self.past = Some(Past { time, tint, touch, taken, lit, run });
        tint
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tokens::path::C3 as T;

    const DRIVING: Wish = Wish { drive: DriveState::Engaged, pedal: false, drop: 0.0 };
    const HANDS: Wish = Wish { drive: DriveState::Override, ..DRIVING };

    /// 20 Hz 로 `frames`장 이어 간다.
    struct Drive {
        memory: TintMemory,
        frame: u32,
    }

    impl Drive {
        fn new() -> Self {
            let mut drive = Self { memory: TintMemory::default(), frame: 0 };
            drive.go(DRIVING, 1);
            drive
        }

        fn go(&mut self, wish: Wish, frames: u32) -> PathTint {
            let mut tint = None;
            for _ in 0..frames {
                self.frame += 1;
                tint = Some(self.memory.at(f64::from(self.frame) * 0.05, wish, &T));
            }
            tint.unwrap()
        }
    }

    #[test]
    fn brushing_the_wheel_leaves_the_road_alone() {
        let mut drive = Drive::new();
        assert!(drive.go(HANDS, 3).is_flat());
        assert_eq!(drive.go(DRIVING, 1), PathTint { own: 1.0, rising: false, red: 0.0 });
    }

    #[test]
    fn taking_over_empties_the_road_and_letting_go_fills_it() {
        let mut drive = Drive::new();
        assert_eq!(drive.go(HANDS, 12).own, 0.0);
        let first = drive.go(DRIVING, 1);
        assert!(first.rising && first.own > 0.0 && first.own < 0.1);
        let tint = drive.go(DRIVING, 3);
        let (base, held) = (Paint { color: T.on, fill: 1.0 }, Paint { color: T.override_, fill: 0.0 });
        assert_eq!([0.0, 1.0].map(|u| tint.at(u, base, held, &T).fill), [1.0, 0.0]);
        assert_eq!(drive.go(DRIVING, 12), PathTint { own: 1.0, rising: false, red: 0.0 });
    }

    #[test]
    fn a_pedal_counts_at_once() {
        assert!(Drive::new().go(Wish { pedal: true, ..HANDS }, 1).own < 1.0);
    }

    #[test]
    fn a_coming_slowdown_reddens_the_far_end_first() {
        let mut drive = Drive::new();
        let slow = |drop: f32| Wish { drop, ..DRIVING };
        // 잠깐 튄 계획은 보이지 않는다.
        assert_eq!(drive.go(slow(9.0), 2).red, 0.0);
        assert_eq!(drive.go(DRIVING, 1).red, 0.0);
        let little = drive.go(slow(4.0), 40).red;
        let much = drive.go(slow(16.0), 40).red;
        assert!(T.slow_least < little && little < much && much < T.slow_most, "{little} {much}");
        let paint = Paint { color: T.on, fill: 0.1 };
        let tint = PathTint { own: 1.0, rising: false, red: little };
        let [near, far] = [0.0, 1.0].map(|u| tint.at(u, paint, paint, &T));
        assert_eq!(near, paint);
        assert!((far.color.g - T.brake.g).abs() < 1e-4 && (far.fill - T.slow_far).abs() < 1e-4);
        // 켠 값과 끄는 값 사이에서는 그대로 있다.
        assert!(drive.go(slow(2.0), 40).red > 0.2);
        assert_eq!(drive.go(DRIVING, 80).red, 0.0);
    }

    #[test]
    fn the_driver_ends_the_slowdown_hint() {
        let mut drive = Drive::new();
        assert!(drive.go(Wish { drop: 9.0, ..DRIVING }, 20).red > 0.0);
        assert_eq!(drive.go(Wish { drop: 9.0, ..HANDS }, 80).red, 0.0);
    }

    #[test]
    fn a_long_gap_shows_the_end_at_once() {
        let mut memory = TintMemory::default();
        memory.at(0.0, DRIVING, &T);
        assert_eq!(memory.at(9.0, HANDS, &T), PathTint { own: 0.0, rising: false, red: 0.0 });
    }
}
