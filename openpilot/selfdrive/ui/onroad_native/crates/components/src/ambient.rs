use scene::Rgba;

use crate::tokens::{ambient, motion};
use crate::{lerp, share};

/// 도로 바닥의 평균 밝기. 여기서부터 밝은 바닥으로 본다. 보통 바닥은 한낮에도 0.2 ~ 0.4 다.
const GROUND_FROM: f32 = 0.42;
/// 가장 밝은 바닥
const GROUND_TO: f32 = 0.6;
/// 가장 밝은 바닥에서 선 테두리의 진하기. 햇빛을 받은 콘크리트 위에서도 선과 테두리가 3:1 로 갈린다.
const GROUND_UNDER: f32 = 0.62;

/// 밖의 밝기. 색을 뒤집지 않고 진하기만 천천히 바꾼다.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Ambient {
    /// 위쪽 글자 뒤가 얼마나 하얀지 0 ~ 1
    pub glare: f32,
    /// 얼마나 어두운지 0 ~ 1
    pub dark: f32,
    /// 도로 위 선 뒤가 얼마나 밝은지 0 ~ 1
    pub ground: f32,
}

impl Ambient {
    fn of(light: Option<model::Light>) -> Self {
        let Some(light) = light else { return Self::default() };
        Self {
            glare: share(light.sky, ambient::glare::FROM, ambient::glare::TO),
            dark: share(light.exposure, ambient::dark::FROM, ambient::dark::TO),
            ground: share(light.ground, GROUND_FROM, GROUND_TO),
        }
    }

    /// 도로 위 선 아래에 까는 테두리의 진하기. 바닥이 밝을수록 `alpha`보다 진하다.
    pub fn under(&self, alpha: f32) -> f32 {
        lerp(alpha, alpha.max(GROUND_UNDER), self.ground)
    }

    /// 밤에는 기기가 화면을 크게 어둡게 하므로 흐린 회색을 끌어올린다. 밝은 글자와 상태색은 그대로다.
    pub fn ink(&self, color: Rgba) -> Rgba {
        if self.dark > 0.0 { color.lift(ambient::LIFT * self.dark) } else { color }
    }
}

/// 밝기를 따라가는 기억. 작은 변화는 무시해 글자가 숨 쉬듯 변하지 않게 한다.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct AmbientFollower {
    time: Option<f64>,
    goal: Ambient,
    now: Ambient,
}

impl AmbientFollower {
    pub fn follow(&mut self, light: Option<model::Light>, time: f64) -> Ambient {
        let goal = Ambient::of(light);
        let dt = self.time.map_or(-1.0, |before| time - before) as f32;
        self.time = Some(time);
        if !(0.0..=motion::GAP).contains(&dt) {
            (self.goal, self.now) = (goal, goal);
            return goal;
        }
        let settled = |next: f32, before: f32| match next == 0.0
            || next == 1.0
            || (next - before).abs() > ambient::HOLD
        {
            true => next,
            false => before,
        };
        self.goal = Ambient {
            glare: settled(goal.glare, self.goal.glare),
            dark: settled(goal.dark, self.goal.dark),
            ground: settled(goal.ground, self.goal.ground),
        };
        let step = 1.0 - (-dt / ambient::SETTLE).exp();
        self.now.glare = lerp(self.now.glare, self.goal.glare, step);
        self.now.dark = lerp(self.now.dark, self.goal.dark, step);
        self.now.ground = lerp(self.now.ground, self.goal.ground, step);
        self.now
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use model::Light;

    #[test]
    fn follows_slowly_and_ignores_small_changes() {
        let mut follower = AmbientFollower::default();
        let light = |sky| Some(Light { sky, ..Light::default() });
        let start = follower.follow(light(0.6), 0.0).glare;
        let first = follower.follow(light(0.61), 0.05).glare;
        assert_eq!(first, start);
        let bright = follower.follow(light(0.9), 0.10).glare;
        assert!(bright > start && bright < start + 0.05);
    }

    #[test]
    fn a_long_gap_starts_over() {
        let mut follower = AmbientFollower::default();
        follower.follow(None, 0.0);
        assert_eq!(follower.follow(Some(Light { sky: 1.0, ..Light::default() }), 5.0).glare, 1.0);
    }

    #[test]
    fn lines_get_a_darker_rim_only_on_bright_ground() {
        let under = |ground, alpha| Ambient::of(Some(Light { ground, ..Light::default() })).under(alpha);
        assert_eq!((under(0.0, 0.3), under(0.4, 0.3)), (0.3, 0.3));
        assert!(under(0.5, 0.3) > 0.3 && under(0.5, 0.3) < GROUND_UNDER);
        assert!((under(0.9, 0.3) - GROUND_UNDER).abs() < 1e-6);
        assert_eq!(under(0.9, 0.8), 0.8);
    }
}
