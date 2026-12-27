//! 경로. 차가 갈 길이다. 당근이 운전하면 당근색으로 물들고, 꺼져도 길 모양은 남는다.

use core::f32::consts::PI;

use arrayvec::ArrayVec;
use scene::{At, Painter, Point, Rgba, Ribbon};

use super::path_tint::Paint;
use super::{PathSurface, PathTint, RoadScene};
use crate::tokens::lane_line;
use crate::tokens::path::{self, Tokens};
use crate::{Ui, aside, ease_out, lerp, smooth_line, within_reach};

/// 한쪽 가장자리에서 나누는 자리 수
const SIDE: usize = 8;

/// 색이 자리마다 다를 때 길을 나누는 줄 수
const TINT_ROWS: usize = 24;

/// 가까운 곳·가운데·먼 곳의 진하기.
#[derive(Clone, Copy)]
struct Fill {
    color: Rgba,
    levels: [f32; 3],
}

impl Fill {
    /// `u`는 가까운 쪽 0, 먼 쪽 1.
    fn at(&self, u: f32) -> Paint {
        let [near, mid, far] = self.levels;
        let fill = if u < 0.55 { lerp(near, mid, u / 0.55) } else { lerp(mid, far, (u - 0.55) / 0.45) };
        Paint { color: self.color, fill }
    }
}

/// 길의 자리마다 드는 색.
struct Ink {
    /// 당근이 몰 때. 켜지고 꺼지는 만큼 섞여 있다
    base: Fill,
    /// 운전자가 개입했을 때
    held: Fill,
    tint: PathTint,
    t: &'static Tokens,
}

impl Ink {
    fn new(ui: &Ui<'_>, scene: &RoadScene<'_>) -> Self {
        let (t, on) = (path::get(ui.device), scene.driving.k);
        let base = Fill {
            color: t.off.mix(t.on, on),
            levels: [
                lerp(t.fill_off_near, t.fill_on_near, on),
                lerp(t.fill_off_mid, t.fill_on_mid, on),
                lerp(t.fill_off_far, t.fill_on_far, on),
            ],
        };
        let held = Fill { color: t.override_, levels: [t.fill_hold_near, t.fill_hold_mid, t.fill_hold_far] };
        Self { base, held, tint: scene.tint, t }
    }

    fn at(&self, u: f32) -> Paint {
        if !self.tint.is_flat() {
            self.tint.at(u, self.base.at(u), self.held.at(u), self.t)
        } else if self.tint.own > 0.0 {
            self.base.at(u)
        } else {
            self.held.at(u)
        }
    }
}

/// 가장자리로 갈수록 진해지는 띠. 같은 색을 여러 겹 겹친 것과 같은 진하기를 한 번에 셈한다.
fn draw_fill(
    ui: &Ui<'_>,
    surface: &PathSurface,
    rows: &[[Point; 2]],
    ink: &Ink,
    // 줄마다 한쪽 가장자리가 띠 폭에서 차지하는 비율
    edge: impl Fn(usize) -> f32,
    p: &mut Painter<'_>,
) {
    let t = path::get(ui.device);
    let layers = t.edge_steps as f32;
    let reach = edge(0).min(0.5);
    let left = (0..=SIDE).map(|i| reach * i as f32 / SIDE as f32);
    let columns: ArrayVec<f32, { SIDE * 2 + 2 }> = left.clone().chain(left.rev().map(|u| 1.0 - u)).collect();
    let height = (surface.bottom - surface.top).max(1.0);
    p.ribbon(Ribbon::new(rows).columns(&columns).ends(false, true), |At { row, u, point, .. }| {
        let Paint { color, fill: alpha } = ink.at(((surface.bottom - point.y) / height).clamp(0.0, 1.0));
        let covered = |from_edge: f32| (layers * (1.0 - from_edge / edge(row)) + 0.5).clamp(0.0, layers);
        let clear = (1.0 - alpha * t.edge_alpha).powf(covered(u) + covered(1.0 - u));
        color.alpha(1.0 - (1.0 - alpha) * clear)
    });
}

/// lanemode: 채움이 양쪽 차선까지 닿는다. 차선을 하나라도 놓치면 `None`
fn lane_rows(ui: &Ui<'_>, scene: &RoadScene<'_>, surface: &PathSurface) -> Option<LaneRows> {
    let road = scene.road;
    let seen = |index: usize| road.lane_probs[index] >= lane_line::get(ui.device).min_probability;
    if !scene.lane_mode || scene.leaving >= 1.0 || !seen(1) || !seen(2) {
        return None;
    }
    let inset = path::get(ui.device).lane_inset;
    let mut out = LaneRows::default();
    let [left, right] =
        [1, 2].map(|index| smooth_line(&within_reach(&road.lanes[index], surface.max_distance)));
    for i in 0..left.len().min(right.len()) {
        let ([a, b], width) = ([aside(&left, i, inset), aside(&right, i, -inset)], right[i].y - left[i].y);
        let ends = [scene.projection.visible(a.x, a.y, a.z), scene.projection.visible(b.x, b.y, b.z)];
        if let [Some(a), Some(b)] = ends {
            out.rows.push([a, b]);
            out.widths.push((width - inset * 2.0).max(0.5));
        }
    }
    (out.rows.len() >= 2).then_some(out)
}

#[derive(Default)]
struct LaneRows {
    rows: Vec<[Point; 2]>,
    /// 줄마다 채움의 폭(m)
    widths: Vec<f32>,
}

impl LaneRows {
    fn finely(&self, gap: f32) -> Self {
        let mut widths: Vec<f32> = self.widths.first().copied().into_iter().collect();
        widths.extend(splits(&self.rows, gap).map(|(i, k)| lerp(self.widths[i - 1], self.widths[i], k)));
        Self { rows: finely(&self.rows, gap), widths }
    }
}

/// 켜지면 빛 한 덩어리가 내 차에서 앞으로 나아가고, 꺼지면 앞에서 돌아온다.
fn draw_sweep(ui: &Ui<'_>, scene: &RoadScene<'_>, surface: &PathSurface, p: &mut Painter<'_>) {
    let t = path::get(ui.device);
    let PathSurface { top, bottom, .. } = *surface;
    // 개입을 놓으면 켤 때와 같은 빛이 차오르는 색의 앞머리를 이끈다.
    let retaken = (scene.tint.rising && !ui.calm).then_some((true, scene.tint.own));
    let running = scene.driving.flow.map(|flow| (scene.driving.on, flow)).or(retaken);
    let Some((on, flow)) = running.filter(|_| bottom - top > 20.0) else { return };
    let u = if on { ease_out(flow) } else { 1.0 - ease_out(flow) };
    let y = lerp(bottom, top, u);
    let reach = (y - top) * t.sweep_reach + t.sweep_pad;
    let strength = t.sweep_alpha * (PI * (flow * 0.92 + 0.08).min(1.0)).sin();
    let color = if on { t.sweep } else { t.sweep_off };
    p.ribbon(Ribbon::new(&finely(&surface.rows, reach / 6.0)).ends(false, true), |at| {
        let k = (((at.point.y - y) / reach + 1.0) / 2.0).clamp(0.0, 1.0);
        color.alpha(strength * (PI * k).sin().powi(2))
    });
}

/// 줄 사이가 `gap` px 보다 벌어지지 않게 나눈다. 새 줄마다 다음 줄의 번호와 그 줄까지 간 몫을 준다.
fn splits(rows: &[[Point; 2]], gap: f32) -> impl Iterator<Item = (usize, f32)> {
    rows.windows(2).enumerate().flat_map(move |(row, pair)| {
        let parts = ((pair[0][0].y - pair[1][0].y).abs() / gap.max(4.0)).ceil().clamp(1.0, 40.0);
        (1..=parts as usize).map(move |i| (row + 1, i as f32 / parts))
    })
}

/// 색이 매끄럽게 바뀌도록 더 나눈 줄.
fn finely(rows: &[[Point; 2]], gap: f32) -> Vec<[Point; 2]> {
    let mut out = Vec::with_capacity(128);
    out.extend(rows.first());
    out.extend(splits(rows, gap).map(|(next, k)| {
        let [a, b] = [rows[next - 1], rows[next]];
        [a[0].mix(b[0], k), a[1].mix(b[1], k)]
    }));
    out
}

/// 도로 점 40개를 [`TINT_ROWS`]만큼 더 나누고 사라지기 시작하는 자리를 더한 것.
const RAIL_ROWS: usize = 41 + TINT_ROWS * 2;

/// 가장자리 선 위의 한 자리.
#[derive(Clone, Copy, Debug)]
struct Spot {
    at: Point,
    /// 선의 반폭 px
    half: f32,
    /// 먼 끝까지 화면에서 남은 길이 px
    rest: f32,
}

impl Spot {
    fn mix(self, to: Self, k: f32) -> Self {
        Self {
            at: self.at.mix(to.at, k),
            half: lerp(self.half, to.half, k),
            rest: lerp(self.rest, to.rest, k),
        }
    }
}

/// 가장자리 선 하나의 줄과 줄마다 보이는 정도.
#[derive(Debug, Default)]
struct Rail {
    rows: ArrayVec<[Point; 2], RAIL_ROWS>,
    seen: ArrayVec<f32, RAIL_ROWS>,
}

impl Rail {
    /// 멀수록 가늘어지고 먼 끝에서 사라진다. 굵기가 같으면 먼 끝에서 두 선이 붙어 뭉툭하다.
    fn new(rows: &[[Point; 2]], side: usize, t: &Tokens) -> Self {
        let length: f32 = rows.windows(2).map(|pair| (pair[1][side] - pair[0][side]).length()).sum();
        let vanish = t.rail_vanish.min(length).max(1.0);
        let mut spots = ArrayVec::<Spot, RAIL_ROWS>::new();
        let mut rest = length;
        for row in rows {
            let gap = (row[1] - row[0]).length();
            let half = (gap * t.rail_slope).max(t.rail_min).min(t.rail) / 2.0;
            if let Some(last) = spots.last() {
                rest -= (row[side] - last.at).length();
            }
            let spot = Spot { at: row[side], half, rest };
            // 사라지기 시작하는 자리에 줄을 하나 넣는다.
            if let Some(last) = spots.last().copied().filter(|last| last.rest > vanish && rest < vanish) {
                let _ = spots.try_push(last.mix(spot, (last.rest - vanish) / (last.rest - rest)));
            }
            let _ = spots.try_push(spot);
        }
        let mut out = Self::default();
        for (i, spot) in spots.iter().enumerate() {
            let (before, after) = (spots[i.saturating_sub(1)], spots[(i + 1).min(spots.len() - 1)]);
            let across = (after.at - before.at).unit().unwrap_or_default().turned() * spot.half;
            out.rows.push([spot.at + across, spot.at - across]);
            out.seen.push((spot.rest / vanish).clamp(0.0, 1.0));
        }
        out
    }
}

pub fn draw(ui: &Ui<'_>, scene: &RoadScene<'_>, p: &mut Painter<'_>) {
    let Some(surface) = &scene.surface else { return };
    let t = path::get(ui.device);
    let ink = &Ink::new(ui, scene);
    let layers = t.edge_steps as f32;
    let height = (surface.bottom - surface.top).max(1.0);
    // 색의 앞머리가 매끄럽도록 자리마다 색이 다를 때만 줄을 더 나눈다.
    let gap = (!scene.tint.is_flat()).then_some(height / TINT_ROWS as f32);
    let lanes = lane_rows(ui, scene, surface).map(|lanes| match gap {
        Some(gap) => lanes.finely(gap),
        None => lanes,
    });
    // 스스로 차선을 옮기는 동안에는 넘어가는 차선까지 채우지 않고 갈 길만 보인다.
    let own = if lanes.is_some() { scene.leaving } else { 1.0 };
    let finer = gap.map(|gap| finely(&surface.rows, gap));
    let own_rows = finer.as_deref().unwrap_or(&surface.rows);
    if let Some(LaneRows { rows, widths }) = &lanes {
        let p = &mut p.faded(1.0 - own);
        draw_fill(ui, surface, rows, ink, |row| layers * t.lane_step / widths[row], p);
    }
    if own > 0.0 {
        draw_fill(ui, surface, own_rows, ink, |_| layers * t.edge_step, &mut p.faded(own));
    }
    draw_sweep(ui, scene, surface, p);
    if own <= 0.0 {
        return; // lanemode 에서는 차선이 가장자리 선을 대신한다.
    }
    let p = &mut p.faded(own);
    let strength = if ui.drive.is_driving() { 1.0 } else { t.rail_off };
    for side in 0..2 {
        let line = Rail::new(own_rows, side, t);
        p.even_ribbon(Ribbon::new(&line.rows), |row| {
            let y = line.rows[row][0].mix(line.rows[row][1], 0.5).y;
            let u = ((surface.bottom - y) / height).clamp(0.0, 1.0);
            let alpha = if u < 0.75 {
                strength * lerp(1.0, t.rail_mid, u / 0.75)
            } else {
                lerp(strength * t.rail_mid, t.rail_far, (u - 0.75) / 0.25)
            };
            let rail = if ui.now.car.brake_lights { t.brake } else { ink.at(u).color };
            rail.alpha(alpha * line.seen[row])
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_rail_gets_thinner_and_vanishes_at_the_far_end() {
        let t = &path::C3;
        // 위로 갈수록 좁아지는 길. 왼쪽 변은 똑바로 선다.
        let rows: Vec<[Point; 2]> = (0..=6u8)
            .map(|i| f32::from(i) * 50.0)
            .map(|up| [Point::new(0.0, 300.0 - up), Point::new(310.0 - up, 300.0 - up)])
            .collect();
        let rail = Rail::new(&rows, 0, t);
        assert_eq!(rail.rows.len(), rows.len() + 1);
        let width = |row: usize| (rail.rows[row][0] - rail.rows[row][1]).length();
        assert!((width(0) - t.rail).abs() < 1e-3);
        assert!((width(rows.len()) - t.rail_min).abs() < 1e-3);
        let solid = rail.seen.iter().filter(|seen| **seen > 0.999).count();
        assert_eq!((solid, rail.seen.last().copied()), (rail.seen.len() - 2, Some(0.0)));
    }

    #[test]
    fn a_rail_shorter_than_the_vanishing_part_still_starts_solid() {
        let rows = [310.0, 290.0].map(|y| [Point::new(0.0, y), Point::new(100.0, y)]);
        let rail = Rail::new(&rows, 1, &path::C3);
        assert_eq!(rail.seen[..], [1.0, 0.0]);
    }
}
