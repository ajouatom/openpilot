//! 카메라 장면마다 화면에 머무는 시간을 고르게 한다.
//!
//! 60 Hz 화면에 20 Hz 카메라를 오는 대로 걸면 장면마다 33 · 50 · 67 ms 로 들쭉날쭉 머물러 움직임이 떨려 보인다.
//! 한 vblank 일찍 온 그림만 그만큼 붙들고, 늦은 그림은 바로 내보낸다.

/// 이만큼 잇달아 붙들었으면 화면이 줄곧 한 vblank 늦게 가고 있는 것이다. 한 번 그냥 보내 늦어진 것을 되돌린다.
const MAX_HELD: u32 = 20;

/// 카메라가 1초에 보내는 장면의 수.
const CAMERA_FPS: u32 = 20;

#[derive(Debug)]
pub(super) struct Pace {
    /// 한 장이 머물 vblank 수
    every: u32,
    /// 앞 그림을 건 vblank
    last: Option<u32>,
    held: u32,
    /// 거짓이면 붙들지 않고 재기만 한다
    pub even: bool,
    /// 고르게 머물지 못한 그림의 수
    pub uneven: u64,
}

impl Pace {
    /// `refresh`는 화면이 1초에 바뀌는 수다.
    pub fn new(refresh: u32) -> Self {
        let every = (refresh + CAMERA_FPS / 2) / CAMERA_FPS;
        Self { every, last: None, held: 0, even: false, uneven: 0 }
    }

    /// `now`번째 vblank 에 다 그린 그림을 걸 vblank. 바로 걸어도 되면 없다.
    pub fn hold(&mut self, now: u32) -> Option<u32> {
        if !self.even {
            return None;
        }
        let goal = self.last?.wrapping_add(self.every);
        if goal.wrapping_sub(now) != 1 || self.held == MAX_HELD {
            self.held = 0;
            return None;
        }
        self.held += 1;
        Some(goal)
    }

    pub fn flipped(&mut self, at: u32) {
        let last = self.last.replace(at);
        self.uneven += u64::from(last.is_some_and(|last| at.wrapping_sub(last) != self.every));
    }

    /// 화면을 돌려준다. 다시 쥐고 거는 첫 그림은 앞 그림과 견주지 않는다.
    pub fn stop(&mut self) {
        self.last = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 다 그린 때의 vblank 를 차례로 주면 그림마다 머문 vblank 수를 준다.
    fn stays(ready: impl IntoIterator<Item = u32>) -> Vec<u32> {
        let mut pace = Pace { even: true, ..Pace::new(60) };
        let shown: Vec<u32> = ready
            .into_iter()
            .map(|now| {
                let at = pace.hold(now).unwrap_or(now);
                pace.flipped(at);
                at
            })
            .collect();
        shown.windows(2).map(|pair| pair[1].wrapping_sub(pair[0])).collect()
    }

    #[test]
    fn an_early_picture_waits_for_one_vblank() {
        assert_eq!(stays([0, 2, 6, 9]), [3, 3, 3]);
    }

    #[test]
    fn a_late_picture_goes_out_at_once() {
        assert_eq!(stays([0, 4, 7, 12]), [4, 3, 5]);
        assert_eq!(stays([0, 1, 4]), [1, 3], "한 vblank 넘게는 붙들지 않는다");
    }

    #[test]
    fn a_lasting_delay_is_given_back() {
        // 한 번 늦은 뒤로 그림이 계속 한 vblank 일찍 온다.
        let ready = [0, 4].into_iter().chain((2..60).map(|i| i * 3));
        let stays = stays(ready);
        assert_eq!(stays.iter().filter(|stay| **stay == 2).count(), 1);
        assert_eq!(stays.last(), Some(&3));
        assert_eq!(stays.iter().sum::<u32>(), 59 * 3, "처음 자리로 돌아온다");
    }

    #[test]
    fn the_count_may_wrap_around() {
        assert_eq!(stays([u32::MAX - 1, 0, 4]), [3, 3]);
    }

    #[test]
    fn a_slow_panel_never_waits() {
        let mut pace = Pace { even: true, ..Pace::new(30) };
        pace.flipped(10);
        assert_eq!(pace.hold(12), None);
    }

    #[test]
    fn uneven_pictures_are_counted_without_holding() {
        let mut pace = Pace::new(60);
        for now in [0, 3, 5, 9] {
            assert_eq!(pace.hold(now), None);
            pace.flipped(now);
        }
        pace.stop();
        pace.flipped(500);
        assert_eq!(pace.uneven, 2);
    }
}
