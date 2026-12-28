//! 앞길에서 몸이 쏠릴 커브와 끼어들 차.

use model::{Curve, CutIn};

use super::lead::RADAR_TO_CAMERA;
use super::line::lateral_at;
use crate::decode::Lean;
use crate::derive::{Frame, road};

/// 앞으로 몇 m 까지 보나. [`Curve::lateral`]의 자리 수와 같다.
const CELLS: usize = 80;
/// 같은 자리를 다시 볼 때 새 값을 믿는 몫.
const LEARN: f32 = 0.12;

/// 달린 거리 1 m 칸마다의 쏠림. 도로에 붙은 값이라 달려도 자리가 바뀌지 않는다.
#[derive(Debug)]
pub(super) struct Bends {
    /// 오래 달려도 칸이 흔들리지 않게 배정밀도로 더한다
    travelled: f64,
    /// 칸 번호를 `CELLS`로 나눈 나머지 자리에 둔다. 아직 모르는 칸은 비어 있다
    cells: [Option<f32>; CELLS],
}

impl Default for Bends {
    fn default() -> Self {
        Self { travelled: 0.0, cells: [None; CELLS] }
    }
}

impl Bends {
    /// `moved`만큼 더 나아간 자리와 그 자리의 칸.
    fn place(&self, moved: f32) -> (f32, usize) {
        let travelled = (self.travelled + f64::from(moved)) as f32;
        (travelled, travelled as usize)
    }

    /// 나아가며 지나친 칸을 비운다. 그 자리는 80 m 앞의 새 칸이 된다.
    pub fn advance(&mut self, meters: f32) {
        let (_, before) = self.place(0.0);
        self.travelled += f64::from(meters);
        let (_, now) = self.place(0.0);
        for cell in (before..now).take(CELLS) {
            self.cells[cell % CELLS] = None;
        }
    }

    pub fn learn(&mut self, leans: &[Lean]) {
        let [_, .., last] = leans else { return };
        let (travelled, first) = self.place(0.0);
        let mut at = 1;
        for cell in first..first + CELLS {
            let x = cell as f32 - travelled;
            if x > last.x {
                break;
            }
            while at + 1 < leans.len() && leans[at].x < x {
                at += 1;
            }
            let (a, b) = (leans[at - 1], leans[at]);
            let share = ((x - a.x) / (b.x - a.x).max(0.01)).clamp(0.0, 1.0);
            let seen = a.lateral + (b.lateral - a.lateral) * share;
            let known = &mut self.cells[cell % CELLS];
            *known = Some(known.map_or(seen, |known| known + (seen - known) * LEARN));
        }
    }

    pub fn fill(&self, out: &mut Curve, moved: f32) {
        let (travelled, first) = self.place(moved);
        let end = self.place(0.0).1 + CELLS;
        out.travelled = travelled;
        out.lateral.clear();
        if self.cells.iter().all(Option::is_none) {
            return;
        }
        let read = |cell: usize| self.cells[cell % CELLS].filter(|_| cell < end).unwrap_or(0.0);
        out.lateral.extend((first..first + CELLS).map(read));
    }
}

/// 켜고 끄기 전에 이어져야 하는 시간(초).
const APPEAR: f32 = 0.1;
const VANISH: f32 = 0.3;
/// 프레임 간격이 조금 짧아도 한 장 더 기다리지 않는다.
const SLACK: f32 = 0.02;

/// 끼어들기 예고를 깜박이지 않게 켜고 끈다.
#[derive(Debug, Default)]
pub(super) struct Merge {
    last: Option<CutIn>,
    on: bool,
    /// 지금과 다른 상태가 이어진 시간(초)
    run: f32,
}

impl Merge {
    pub fn shown(&self) -> Option<CutIn> {
        self.last.filter(|_| self.on)
    }

    pub fn follow(&mut self, now: Option<CutIn>, seconds: f32) {
        if let Some(now) = now {
            // 지난번 끼어들기의 거리를 이어받지 않는다.
            let same = self.last.filter(|last| last.from_right == now.from_right);
            let same = same.filter(|_| self.on || self.run > 0.0);
            let before = same.map_or(now.distance, |last| last.distance);
            self.last = Some(CutIn { distance: before + (now.distance - before) * 0.06, ..now });
        }
        self.run = if now.is_some() == self.on { 0.0 } else { self.run + seconds };
        let wait = if self.on { VANISH } else { APPEAR };
        if self.run >= wait - SLACK {
            self.on = !self.on;
            self.run = 0.0;
        }
    }
}

/// 지금은 앞차가 아닌데 2초 뒤에는 앞차일 차. 앞차보다 확실히 가까이 들어올 차도 알린다.
///
/// 내가 차선을 옮기면 들어갈 차로의 차가 곧 앞차가 된다. 그 차가 끼어드는 것이 아니라 알리지 않는다.
/// 옆차가 어디 있는지는 모른다. 앞차가 있으면 모델이 앞차와 옆차의 가운데를 주므로 쪽과 거리만 쓴다.
pub(super) fn cut_in(frame: &Frame) -> Option<CutIn> {
    let model = &frame.msg.model;
    let [now, soon] = model.leads;
    let (now, soon) = (now?, soon?);
    let distance = soon.x - RADAR_TO_CAMERA;
    let aside = soon.y - lateral_at(&model.path, soon.x)?;
    let sure = distance < 45.0 && soon.x_std < 16.0 && aside.abs() > 0.5;
    if !sure || frame.msg.car.v_ego < 4.0 {
        return None;
    }
    let (from_right, blinker) = (aside > 0.0, frame.msg.car.blinker);
    let entering = blinker.left != blinker.right && blinker.right == from_right;
    if model.moving_lanes || entering {
        return None;
    }
    let lead = road::radar_lead(frame, &frame.msg.radar.lead_one);
    let cuts_ahead = lead.is_none_or(|lead| lead.distance - distance > 3.5);
    let enters = (now.probability < 0.5 && soon.probability > 0.5) || (cuts_ahead && soon.probability > 0.8);
    enters.then_some(CutIn { from_right, distance })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn curve(bends: &Bends, moved: f32) -> Curve {
        let mut out = Curve::default();
        bends.fill(&mut out, moved);
        out
    }

    #[test]
    fn a_bend_stays_on_the_road() {
        let mut bends = Bends::default();
        assert!(curve(&bends, 0.0).lateral.is_empty());
        // 출발한 자리에서 50 m 앞부터 오른쪽으로 굽은 길
        for travelled in 0..30 {
            let leans = (0..33).map(|i| i as f32 * 2.0).map(|x| {
                let lateral = if x + travelled as f32 >= 50.0 { 2.0 } else { 0.0 };
                Lean { x, lateral }
            });
            bends.learn(&leans.collect::<Vec<_>>());
            let curve = curve(&bends, 0.0);
            assert_eq!((curve.travelled, curve.lateral.len()), (travelled as f32, 80));
            let at = |cell: usize| curve.lateral[cell - travelled];
            assert!(at(47) < 0.01 && at(52) > 1.99, "{travelled}");
            assert_eq!(curve.lateral[70], 0.0, "보지 못한 곳은 0 이다");
            bends.advance(1.0);
        }
        // 화면의 장면이 더 나아갔으면 칸도 그만큼 옮긴다.
        let (now, later) = (curve(&bends, 0.0), curve(&bends, 1.5));
        assert_eq!(later.travelled, now.travelled + 1.5);
        assert_eq!(later.lateral[..79], now.lateral[1..]);
        bends.advance(500.0);
        assert!(curve(&bends, 0.0).lateral.is_empty());
    }

    #[test]
    fn new_values_are_learned_slowly() {
        let lean = |lateral| [Lean { x: 0.0, lateral }, Lean { x: 40.0, lateral }];
        let mut bends = Bends::default();
        bends.learn(&lean(1.0));
        bends.learn(&lean(2.0));
        assert!((curve(&bends, 0.0).lateral[10] - 1.12).abs() < 0.001);
        bends.learn(&[]);
        assert!((curve(&bends, 0.0).lateral[10] - 1.12).abs() < 0.001);
    }

    #[test]
    fn a_merge_waits_before_it_changes() {
        let car = |distance| Some(CutIn { from_right: false, distance });
        let mut merge = Merge::default();
        merge.follow(car(30.0), 0.05);
        assert_eq!(merge.shown(), None);
        merge.follow(None, 0.05);
        merge.follow(car(30.0), 0.05);
        assert_eq!(merge.shown(), None, "한 장짜리는 켜지 않는다");
        merge.follow(car(20.0), 0.05);
        assert!((merge.shown().unwrap().distance - 29.4).abs() < 0.001);
        for _ in 0..5 {
            merge.follow(None, 0.05);
            assert!(merge.shown().is_some());
        }
        merge.follow(None, 0.05);
        assert_eq!(merge.shown(), None);
        merge.follow(car(10.0), 0.05);
        merge.follow(car(10.0), 0.05);
        assert_eq!(merge.shown(), car(10.0), "앞의 끼어들기와 섞이지 않는다");
    }
}
