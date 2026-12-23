use scene::Rgba;

use crate::tokens::{ambient, motion};
use crate::{lerp, share};

/// 밖의 밝기. 색을 뒤집지 않고 진하기만 천천히 바꾼다.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Ambient {
    /// 위쪽 글자 뒤가 얼마나 하얀지 0 ~ 1
    pub glare: f32,
    /// 얼마나 어두운지 0 ~ 1
    pub dark: f32,
}

impl Ambient {
    fn of(light: Option<model::Light>) -> Self {
        let Some(light) = light else { return Self::default() };
        Self {
            glare: share(light.sky, ambient::glare::FROM, ambient::glare::TO),
            dark: share(light.exposure, ambient::dark::FROM, ambient::dark::TO),
        }
    }

    /// 밤에 아이보리 글자와 하얀 판을 살짝 누른다. 상태색은 그대로 둔다.
    pub fn ink(&self, color: Rgba) -> Rgba {
        if self.dark > 0.0 { color.dim(lerp(1.0, ambient::INK, self.dark)) } else { color }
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
        self.goal =
            Ambient { glare: settled(goal.glare, self.goal.glare), dark: settled(goal.dark, self.goal.dark) };
        let step = 1.0 - (-dt / ambient::SETTLE).exp();
        self.now.glare = lerp(self.now.glare, self.goal.glare, step);
        self.now.dark = lerp(self.now.dark, self.goal.dark, step);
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
        let light = |sky| Some(Light { sky, exposure: 0.0 });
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
        assert_eq!(follower.follow(Some(Light { sky: 1.0, exposure: 0.0 }), 5.0).glare, 1.0);
    }
}
