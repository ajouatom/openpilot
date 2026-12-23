//! 경로. 차가 갈 길이다. 당근이 운전하면 당근색으로 물들고, 꺼져도 길 모양은 남는다.

use core::f32::consts::PI;

use arrayvec::ArrayVec;
use scene::{At, Painter, Point, Rgba, Ribbon, StrokeStyle};

use super::{PathSurface, RoadScene};
use crate::state::DriveState;
use crate::tokens::{lane_line, path};
use crate::{Ui, ease_out, lerp};

/// 한쪽 가장자리에서 나누는 자리 수
const SIDE: usize = 8;

/// 가까운 곳·가운데·먼 곳의 진하기.
#[derive(Clone, Copy)]
struct Fill {
    color: Rgba,
    near: f32,
    mid: f32,
    far: f32,
}

impl Fill {
    fn new(ui: &Ui<'_>, on: f32) -> Self {
        let t = path::get(ui.device);
        if ui.drive == DriveState::Override {
            return Self {
                color: t.override_,
                near: t.fill_hold_near,
                mid: t.fill_hold_mid,
                far: t.fill_hold_far,
            };
        }
        Self {
            color: t.off.mix(t.on, on),
            near: lerp(t.fill_off_near, t.fill_on_near, on),
            mid: lerp(t.fill_off_mid, t.fill_on_mid, on),
            far: lerp(t.fill_off_far, t.fill_on_far, on),
        }
    }

    /// `u`는 가까운 쪽 0, 먼 쪽 1.
    fn alpha(&self, u: f32) -> f32 {
        if u < 0.55 {
            lerp(self.near, self.mid, u / 0.55)
        } else {
            lerp(self.mid, self.far, (u - 0.55) / 0.45)
        }
    }
}

/// 가장자리로 갈수록 진해지는 띠. 같은 색을 여러 겹 겹친 것과 같은 진하기를 한 번에 셈한다.
fn draw_fill(
    ui: &Ui<'_>,
    surface: &PathSurface,
    rows: &[[Point; 2]],
    fill: Fill,
    // 줄마다 한쪽 가장자리가 띠 폭에서 차지하는 비율
    edge: impl Fn(usize) -> f32,
    p: &mut Painter<'_>,
) {
    let t = path::get(ui.device);
    let layers = t.edge_steps as f32;
    let reach = edge(0).min(0.5);
    let columns: ArrayVec<f32, { SIDE * 2 + 2 }> = (0..=SIDE)
        .map(|i| reach * i as f32 / SIDE as f32)
        .chain((0..=SIDE).rev().map(|i| 1.0 - reach * i as f32 / SIDE as f32))
        .collect();
    let height = (surface.bottom - surface.top).max(1.0);
    p.ribbon(Ribbon::new(rows).columns(&columns).ends(false, true), |At { row, u, point }| {
        let alpha = fill.alpha(((surface.bottom - point.y) / height).clamp(0.0, 1.0));
        let covered = |from_edge: f32| (layers * (1.0 - from_edge / edge(row)) + 0.5).clamp(0.0, layers);
        let clear = (1.0 - alpha * t.edge_alpha).powf(covered(u) + covered(1.0 - u));
        fill.color.alpha(1.0 - (1.0 - alpha) * clear)
    });
}

/// lanemode: 채움이 양쪽 차선까지 닿는다. 차선을 하나라도 놓치면 `None`
fn lane_rows(ui: &Ui<'_>, scene: &RoadScene<'_>, surface: &PathSurface) -> Option<LaneRows> {
    let road = scene.road;
    let seen = |index: usize| road.lane_probs[index] >= lane_line::get(ui.device).min_probability;
    if !scene.lane_mode || !seen(1) || !seen(2) {
        return None;
    }
    let inset = path::get(ui.device).lane_inset;
    let mut out = LaneRows::default();
    for (left, right) in road.lanes[1].iter().zip(&road.lanes[2]) {
        if left.x < 0.0 || left.x > surface.max_distance {
            continue;
        }
        let ends = [
            scene.projection.visible(left.x, left.y + inset, left.z),
            scene.projection.visible(right.x, right.y - inset, right.z),
        ];
        if let [Some(a), Some(b)] = ends {
            out.rows.push([a, b]);
            out.widths.push((right.y - left.y - inset * 2.0).max(0.5));
        }
    }
    (out.rows.len() >= 2).then_some(out)
}

#[derive(Default)]
struct LaneRows {
    rows: ArrayVec<[Point; 2], 40>,
    /// 줄마다 채움의 폭(m)
    widths: ArrayVec<f32, 40>,
}

/// 켜지면 빛 한 덩어리가 내 차에서 앞으로 나아가고, 꺼지면 앞에서 돌아온다.
fn draw_sweep(ui: &Ui<'_>, scene: &RoadScene<'_>, surface: &PathSurface, p: &mut Painter<'_>) {
    let t = path::get(ui.device);
    let PathSurface { top, bottom, .. } = *surface;
    let Some(flow) = scene.driving.flow.filter(|_| bottom - top > 20.0) else { return };
    let u = if scene.driving.on { ease_out(flow) } else { 1.0 - ease_out(flow) };
    let y = lerp(bottom, top, u);
    let reach = (y - top) * t.sweep_reach + t.sweep_pad;
    let strength = t.sweep_alpha * (PI * (flow * 0.92 + 0.08).min(1.0)).sin();
    let color = if scene.driving.on { t.sweep } else { t.sweep_off };
    p.ribbon(Ribbon::new(&finely(&surface.rows, reach / 6.0)).ends(false, true), |at| {
        let k = (((at.point.y - y) / reach + 1.0) / 2.0).clamp(0.0, 1.0);
        color.alpha(strength * (PI * k).sin().powi(2))
    });
}

/// 빛이 매끄럽게 지나가도록 줄 사이가 `gap` px 보다 벌어지지 않게 나눈다.
fn finely(rows: &[[Point; 2]], gap: f32) -> Vec<[Point; 2]> {
    let mut out = Vec::with_capacity(96);
    out.extend(rows.first());
    for pair in rows.windows(2) {
        let [a, b] = [pair[0], pair[1]];
        let parts = ((a[0].y - b[0].y).abs() / gap.max(4.0)).ceil().clamp(1.0, 40.0);
        out.extend((1..=parts as usize).map(|i| {
            let k = i as f32 / parts;
            [a[0].mix(b[0], k), a[1].mix(b[1], k)]
        }));
    }
    out
}

pub fn draw(ui: &Ui<'_>, scene: &RoadScene<'_>, p: &mut Painter<'_>) {
    let Some(surface) = &scene.surface else { return };
    let t = path::get(ui.device);
    let fill = Fill::new(ui, scene.driving.k);
    let layers = t.edge_steps as f32;
    let lanes = lane_rows(ui, scene, surface);
    match &lanes {
        Some(lanes) => {
            draw_fill(ui, surface, &lanes.rows, fill, |row| layers * t.lane_step / lanes.widths[row], p)
        }
        None => draw_fill(ui, surface, &surface.rows, fill, |_| layers * t.edge_step, p),
    }
    draw_sweep(ui, scene, surface, p);
    if lanes.is_some() {
        return; // lanemode 에서는 차선이 가장자리 선을 대신한다.
    }
    let rail = if ui.now.car.brake_lights { t.brake } else { fill.color };
    let strength = if ui.drive.is_driving() { 1.0 } else { t.rail_off };
    let height = (surface.bottom - surface.top).max(1.0);
    for side in 0..2 {
        let points: ArrayVec<Point, 40> = surface.rows.iter().map(|row| row[side]).collect();
        p.stroke(&points, StrokeStyle::round(t.rail), |point| {
            let u = ((surface.bottom - point.y) / height).clamp(0.0, 1.0);
            let near = strength * lerp(1.0, t.rail_mid, u / 0.75);
            rail.alpha(if u < 0.75 {
                near
            } else {
                lerp(strength * t.rail_mid, t.rail_far, (u - 0.75) / 0.25)
            })
        });
    }
}
