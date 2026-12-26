//! 길·차선·도로 끝. 앞 장면의 선을 내 차가 움직이고 기운 만큼 옮겨 새 선과 섞는다.
//! 도로에 붙은 채로 떨림만 줄고, 진짜로 달라졌을 때(차선 변경, 회전)는 스스로 빨리 따라간다.

use model::{Line, Point3, between};

use crate::decode::finite;
use crate::derive::motion::Step;

/// 새 선을 믿는 몫. 낮을수록 잔잔하다.
const CALM: f32 = 0.28;
/// 한쪽으로 이만큼(m) 계속 벗어나면 떨림이 아니라 진짜 변화로 본다.
const REAL: [f32; 2] = [0.12, 0.5];
/// 이만큼(m) 다르면 다른 차선이다. 섞으면 미끄러져 보인다.
const OTHER_LANE: f32 = 1.4;
/// 옮긴 선이 이보다(m) 짧게 남으면 이어 볼 것이 없다.
const SHORTEST: f32 = 5.0;

/// 차선이 나타나거나 사라지는 시간(초)
const LANE_FADE: f32 = 0.35;
/// 도로 끝이 나타나거나 사라지는 시간(초)
const EDGE_FADE: f32 = 0.25;
/// 도로 끝이 이만큼(m) 다르면 튄 것이다.
const EDGE_JUMP: f32 = 0.45;

pub(super) fn smooth(share: f32) -> f32 {
    let share = share.clamp(0.0, 1.0);
    share * share * (3.0 - 2.0 * share)
}

/// 선을 앞에서 뒤로 한 번만 훑으며 읽는다. `x`는 커지는 순서로만 묻고, 끝에서는 마지막 기울기로 잇는다.
pub(super) struct Walk<'a> {
    /// 두 점 넘게 있어야 한다
    line: &'a [Point3],
    at: usize,
}

impl<'a> Walk<'a> {
    pub const fn new(line: &'a [Point3]) -> Self {
        Self { line, at: 0 }
    }

    fn read(&mut self, x: f32) -> Point3 {
        while self.at + 2 < self.line.len() && self.line[self.at + 1].x < x {
            self.at += 1;
        }
        let (a, b) = (self.line[self.at], self.line[self.at + 1]);
        let share = if b.x > a.x { (x - a.x) / (b.x - a.x) } else { 0.0 };
        Point3 { x, ..between(self.line, self.at, share) }
    }

    /// 선 밖이면 끝의 자리다.
    pub fn read_within(&mut self, x: f32) -> Point3 {
        let last = self.line[self.line.len() - 1].x;
        self.read(x.max(self.line[0].x).min(last))
    }
}

/// 선 위 `x` 앞의 좌우 자리. 선 밖이면 끝의 자리이고, 선이 없으면 없다.
pub(super) fn lateral_at(line: &Line, x: f32) -> Option<f32> {
    if line.len() < 3 {
        return None;
    }
    finite(Walk::new(line).read_within(x).y)
}

/// 앞 장면의 선을 지금 자리로 옮기고 그 끝까지의 거리를 준다. 이어 볼 만큼 남지 않았으면 없다.
fn carry(line: &mut Line, step: &Step) -> Option<f32> {
    if line.len() < 3 {
        return None;
    }
    step.apply(line);
    line.last().map(|point| point.x).filter(|reach| *reach > SHORTEST)
}

/// 굽어서 화면 옆으로 벗어난 정도. 1이면 보이지 않는 자리다.
/// 크게 굽은 길의 먼 점은 모델도 어림한 것이라 이어 보지 않는다.
fn unseen(line: &Line, i: usize) -> f32 {
    smooth(((line[i].y - line[0].y).abs() / line[i].x.max(1.0) - 0.45) / 0.15)
}

/// `i`번째 점에서 옆으로 잰 거리를 직각으로 잰 거리로 바꾸는 배수.
fn upright(line: &Line, i: usize) -> f32 {
    let (a, b) = (line[i.saturating_sub(1)], line[(i + 1).min(line.len() - 1)]);
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    if dx > 0.0 { dx / dx.hypot(dy) } else { 1.0 }
}

/// 먼 곳만 휘는 회전도 놓치지 않게 새 선을 더 믿는 몫. 선에서 직각으로 잰 차이로 본다.
fn bending(line: &Line, i: usize, gap: f32) -> f32 {
    smooth((gap.abs() * upright(line, i) / (line[i].x * 0.05).max(1.0) - 0.4) / 0.8)
}

/// `from`과 `to` 사이에서 새 선이 옮긴 선보다 평균 얼마나 오른쪽에 있나.
/// 선에서 직각으로 잰다. 옆으로 재면 크게 굽은 곳의 작은 차이가 부풀려진다.
fn mean_gap(new: &Line, guess: &Line, from: f32, to: f32) -> f32 {
    let (mut sum, mut count) = (0.0, 0.0_f32);
    for (i, (point, guess)) in new.iter().zip(guess).enumerate() {
        if point.x > from && point.x < to && unseen(new, i) < 1.0 {
            sum += (point.y - guess.y) * upright(new, i);
            count += 1.0;
        }
    }
    sum / count.max(1.0)
}

/// 큰 수끼리 셈하다 넘친 선은 쓰지 않는다.
pub(super) fn is_sound(line: &Line) -> bool {
    line.iter().all(|point| [point.x, point.y, point.z].iter().all(|value| value.is_finite()))
}

/// 이어 보는 길이나 차선 하나.
#[derive(Debug, Default)]
pub(super) struct Strand {
    line: Line,
    /// 새 선이 요즘 어느 쪽으로 얼마나 벗어나 있나(m)
    drift: f32,
}

impl Strand {
    pub const fn line(&self) -> &Line {
        &self.line
    }

    /// `step`이 없으면 이어지지 않는 장면이다. 갈 길(`plan`)은 튀어도 미끄러지듯 옮겨 간다.
    pub fn follow(&mut self, new: &Line, step: Option<&Step>, plan: bool) {
        match step.and_then(|step| self.blend(new, step, plan)) {
            Some(next) => *self = next,
            None => {
                self.line.clone_from(new);
                self.drift = 0.0;
            }
        }
    }

    fn blend(&mut self, new: &Line, step: &Step, plan: bool) -> Option<Self> {
        let reach = carry(&mut self.line, step).filter(|_| new.len() > 2)?;
        let mut before = Walk::new(&self.line);
        let guess: Line = new.iter().map(|point| before.read(point.x)).collect();
        let off = mean_gap(new, &guess, 3.0, 20.0);
        if !plan && off.abs() > OTHER_LANE {
            return None;
        }
        let drift = self.drift * 0.7 + off * 0.3;
        let most = if plan { 0.38 } else { 0.75 };
        let gain = CALM + (most - CALM) * smooth((drift.abs() - REAL[0]) / (REAL[1] - REAL[0]));
        let mix = |(i, (point, guess)): (usize, (&Point3, &Point3))| {
            let gap = point.y - guess.y;
            let beyond = if point.x > reach { 0.6 } else { 0.0 };
            let share = gain.max(beyond).max(most * bending(new, i, gap)).max(unseen(new, i));
            let rise = (point.z - guess.z) * (share * 0.6).max(CALM);
            Point3 { x: point.x, y: guess.y + gap * share, z: guess.z + rise }
        };
        let line: Line = new.iter().zip(&guess).enumerate().map(mix).collect();
        (drift.is_finite() && is_sound(&line)).then_some(Self { line, drift })
    }
}

/// 이어 보는 도로 끝 하나. 모델이 연석과 가드레일 사이를 오가며 크게 튀는 일이 많아 차선보다 훨씬 천천히 믿는다.
/// 튄 자리에 0.4초 머물면 진짜 바뀐 것이라 흐려졌다가 새 자리에서 나타난다.
#[derive(Debug, Default)]
pub(super) struct Edge {
    line: Line,
    /// 천천히 따라가는 표준편차
    std: f32,
    show: f32,
    /// 튄 자리와, 그 한자리에 머문 시간(초)
    other: f32,
    away: f32,
    /// 자리가 바뀌더라도 어긋나 있던 시간(초)
    lost: f32,
}

impl Edge {
    pub const fn line(&self) -> &Line {
        &self.line
    }

    /// 지금 보일 정도 0 ~ 1. 모델도 모르는 자리는 그리지 않는다.
    pub fn show(&self) -> f32 {
        self.show * (1.0 - smooth((self.std - 1.5) / 0.9))
    }

    pub fn follow(&mut self, new: &Line, std: f32, step: Option<&Step>) {
        let start = |show: f32| Self { line: new.clone(), std, show, ..Self::default() };
        *self = match step.filter(|_| new.len() > 2) {
            Some(step) => self.blend(new, std, step).unwrap_or_else(|| start(0.0)),
            None => start(if new.len() > 2 { 1.0 } else { 0.0 }),
        };
    }

    fn blend(&mut self, new: &Line, std: f32, step: &Step) -> Option<Self> {
        let reach = carry(&mut self.line, step)?.min(new.last()?.x) - 0.01;
        // 앞 장면에 없던 먼 끝은 새 선의 모양을 쓰고, 이어지는 자리의 차이만 물려받는다.
        let (old_end, new_end) = (Walk::new(&self.line).read(reach), Walk::new(new).read(reach));
        let seam = [old_end.y - new_end.y, old_end.z - new_end.z];
        let mut before = Walk::new(&self.line);
        let guess: Line = new
            .iter()
            .map(|point| {
                if point.x <= reach {
                    before.read(point.x)
                } else {
                    Point3 { x: point.x, y: point.y + seam[0], z: point.z + seam[1] }
                }
            })
            .collect();
        let std = self.std + (std - self.std) * 0.04;
        let off = mean_gap(new, &guess, 4.0, 25.0);
        if !std.is_finite() || !off.is_finite() {
            return None;
        }

        let seconds = step.seconds;
        let jumped = off.abs() > EDGE_JUMP;
        let same = jumped && (off - self.other).abs() < 0.35;
        let away = if same { self.away + seconds } else { 0.0 };
        let lost = if jumped { self.lost + seconds } else { (self.lost - seconds).max(0.0) };
        let other = match (jumped, same) {
            (false, _) => 0.0,
            (true, true) => self.other + (off - self.other) * 0.2,
            (true, false) => off,
        };
        let leaving = away > 0.4 || lost > 1.0 || off.abs() > 3.0;
        let toward = if leaving { -seconds } else { seconds };
        let show = (self.show + toward / EDGE_FADE).clamp(0.0, 1.0);
        if leaving && show <= 0.0 {
            return Some(Self { line: new.clone(), std, ..Self::default() });
        }
        let gain = if jumped { 0.03 } else { (0.16 * (0.6 / std.max(0.2))).clamp(0.06, 0.25) };
        let mix = |(i, (point, guess)): (usize, (&Point3, &Point3))| {
            // 한 번에 믿는 차이
            let most = (0.25 + point.x.max(0.0) * 0.02) / upright(new, i);
            let gap = point.y - guess.y;
            let bent = if jumped { 0.0 } else { 0.75 * bending(new, i, gap) };
            let share = bent.max(unseen(new, i));
            let calm = gap.clamp(-most, most) * gain;
            let rise = (point.z - guess.z).clamp(-0.3, 0.3) * CALM;
            Point3 { x: point.x, y: guess.y + calm + (gap - calm) * share, z: guess.z + rise }
        };
        let line: Line = new.iter().zip(&guess).enumerate().map(mix).collect();
        is_sound(&line).then_some(Self { line, std, show, other, away, lost })
    }
}

/// 차선 하나가 보이는 정도. 확실해지면 켜고 많이 흐려져야 끄므로 깜박이지 않는다.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct LaneShow {
    pub probability: f32,
    /// 지금 보일 정도 0 ~ 1
    pub show: f32,
    on: bool,
}

impl LaneShow {
    pub fn follow(&mut self, probability: f32, step: Option<&Step>) {
        let probability = probability.clamp(0.0, 1.0);
        let Some(step) = step else {
            let on = probability >= 0.25;
            *self = Self { probability, on, show: f32::from(u8::from(on)) };
            return;
        };
        self.probability += (probability - self.probability) * 0.2;
        let enough = if self.on { 0.15 } else { 0.32 };
        self.on = self.probability > enough;
        let toward = if self.on { step.seconds } else { -step.seconds };
        self.show = (self.show + toward / LANE_FADE).clamp(0.0, 1.0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 72 km/h 로 곧게 한 프레임. 1 m 나아간다.
    fn step() -> Step {
        Step::over([20.0, 0.0, 0.0], [0.0; 3], 0.05)
    }

    fn line(y: impl Fn(f32) -> f32) -> Line {
        (0..33).map(|i| i as f32 * 2.5).map(|x| Point3 { x, y: y(x), z: 1.2 }).collect()
    }

    /// 10 m 앞의 좌우 자리.
    fn near(line: &Line) -> f32 {
        lateral_at(line, 10.0).unwrap()
    }

    #[test]
    fn jitter_shrinks_and_a_steady_road_stays_put() {
        let mut lane = Strand::default();
        lane.follow(&line(|_| 1.8), None, false);
        let mut widest = 0.0_f32;
        for i in 0..40 {
            let shake = if i % 2 == 0 { 0.05 } else { -0.05 };
            lane.follow(&line(|_| 1.8 + shake), Some(&step()), false);
            widest = widest.max((near(lane.line()) - 1.8).abs());
        }
        assert!(widest < 0.02, "{widest}");

        // 비스듬한 길은 달리는 만큼 옆으로 다가온다. 늦게 따라가면 안 된다.
        let mut path = Strand::default();
        for i in 0..40 {
            path.follow(&line(|x| 0.1 * (x + i as f32)), Some(&step()), true);
            assert!((near(path.line()) - 0.1 * (10.0 + i as f32)).abs() < 0.001, "{i}");
        }
    }

    #[test]
    fn real_changes_are_followed() {
        let mut lane = Strand::default();
        lane.follow(&line(|_| 1.8), None, false);
        for _ in 0..8 {
            lane.follow(&line(|_| 2.4), Some(&step()), false);
        }
        assert!((near(lane.line()) - 2.4).abs() < 0.1, "0.4초 안에 옮겨 간다");
        lane.follow(&line(|_| -1.2), Some(&step()), false);
        assert_eq!(near(lane.line()), -1.2, "다른 차선으로 바뀌면 바로 옮긴다");
    }

    /// 반지름 45 m 나들목을 40 km/h 로 돌아도 선이 도로에서 밀리지 않는다.
    #[test]
    fn a_tight_ramp_keeps_its_shape() {
        const RADIUS: f32 = 45.0;
        let speed = 40.0 / 3.6;
        let turning = Step::over([speed, 0.0, 0.0], [0.0, 0.0, speed / RADIUS], 0.05);
        // 차에서 오른쪽으로 `side` 떨어져 같은 중심을 도는 선. 모델처럼 멀수록 성기다.
        let ramp = |side: f32| -> Line {
            let own = RADIUS - side;
            let on = |x: f32| Point3 { x, y: RADIUS - (own * own - x * x).sqrt(), z: 1.2 };
            (0..14).map(|i| on(192.0 * (i as f32 / 32.0).powi(2))).collect()
        };
        let (mut lane, mut edge) = (Strand::default(), Edge::default());
        let (lane_now, edge_now) = (ramp(-1.8), ramp(-5.0));
        lane.follow(&lane_now, None, false);
        edge.follow(&edge_now, 0.3, None);
        for _ in 0..60 {
            lane.follow(&lane_now, Some(&turning), false);
            edge.follow(&edge_now, 0.3, Some(&turning));
        }
        for (steady, now) in [(lane.line(), &lane_now), (edge.line(), &edge_now)] {
            for (i, (a, b)) in steady.iter().zip(now).enumerate().filter(|(_, (_, b))| b.x > 3.0) {
                let off = (a.y - b.y).abs() * upright(now, i);
                assert!(off < 0.12, "{} m 앞에서 {off} m", b.x);
            }
        }
        assert_eq!(edge.show(), 1.0);
    }

    #[test]
    fn an_edge_ignores_a_jump_until_it_stays() {
        let (here, there) = (line(|_| 5.0), line(|_| 5.8));
        let mut edge = Edge::default();
        edge.follow(&here, 0.3, None);
        for i in 0..8 {
            edge.follow(if i == 3 { &here } else { &there }, 0.3, Some(&step()));
        }
        assert!((near(edge.line()) - 5.0).abs() < 0.2 && edge.show() > 0.99);
        for _ in 0..25 {
            edge.follow(&there, 0.3, Some(&step()));
        }
        assert!((near(edge.line()) - 5.8).abs() < 0.01 && edge.show() > 0.9);
    }

    #[test]
    fn an_unsure_edge_fades() {
        let mut edge = Edge::default();
        edge.follow(&line(|_| 5.0), 0.3, None);
        assert_eq!(edge.show(), 1.0);
        for _ in 0..200 {
            edge.follow(&line(|_| 5.0), 3.0, Some(&step()));
        }
        assert_eq!(edge.show(), 0.0);
        edge.follow(&Line::new(), 0.3, Some(&step()));
        assert_eq!((edge.line().len(), edge.show()), (0, 0.0));
    }

    #[test]
    fn a_lane_does_not_blink() {
        let mut lane = LaneShow::default();
        lane.follow(0.9, None);
        assert_eq!(lane.show, 1.0);
        for i in 0..40 {
            lane.follow(if i % 2 == 0 { 0.1 } else { 0.6 }, Some(&step()));
            assert_eq!(lane.show, 1.0);
        }
        for _ in 0..30 {
            lane.follow(0.0, Some(&step()));
        }
        assert_eq!(lane.show, 0.0);
    }

    #[test]
    fn huge_numbers_start_over() {
        let mut lane = Strand::default();
        let mut edge = Edge::default();
        for y in [f32::MAX, f32::MIN, 1.8, f32::MAX] {
            lane.follow(&line(|_| y), Some(&step()), true);
            edge.follow(&line(|_| y), y, Some(&step()));
            assert!(is_sound(lane.line()) && is_sound(edge.line()) && edge.show().is_finite());
        }
    }
}
