//! The way the car will take: carrot orange while openpilot drives, gray when
//! it does not. After `road/path.rs` of `onroad_native` (by jominki354).
use super::{
    line::{aside, point_at, smooth, Line},
    mesh::{lerp, Ink, Painter, Point, Ribbon, Row},
    motion::ease_out,
    Scene,
};
use crate::state::Status;
use std::f32::consts::PI;

pub const ON: Ink = Ink::hex(0xF58A45);
pub const OFF: Ink = Ink::hex(0xD4CFC5);
pub const OVERRIDE: Ink = Ink::hex(0xF3B285);
pub const BRAKE: Ink = Ink::hex(0xF0384E);
const SWEEP_OFF: Ink = Ink::hex(0xE6E2DA);

const WIDTH: f32 = 0.98;
/// The path stops this far before the lead, m.
const LEAD_GAP: f32 = 0.35;
/// Lane mode: from the lane line to the filling, m.
const LANE_INSET: f32 = 0.16;
/// Layers that make the filling stronger towards its sides.
const LAYERS: f32 = 14.;

pub struct Surface {
    pub far: f32,
    rows: Vec<Row>,
    top: f32,
    bottom: f32,
}
impl Surface {
    pub fn new(scene: &Scene<'_>, reach: f32) -> Option<Self> {
        let line = &scene.path;
        if line.len() < 2 {
            return None;
        }
        let farthest = line[line.len() - 1].x.clamp(10., 95.) - 2.;
        let far = (reach - LEAD_GAP).max(3.).min(farthest);
        let near: Line = line.iter().filter(|p| p.x <= far).copied().collect();
        let mut middle = smooth(&near);
        if middle.last().is_some_and(|p| p.x < far) {
            middle.push(point_at(line, far));
        }
        let band = |width: f32| -> Vec<Row> {
            let half = (scene.lift.abs().min(3.) / 3. + 0.5) * width;
            let side = |mut p: super::line::Spot, by: f32| {
                p.y += by;
                p.z += scene.lift;
                scene.view.visible(p)
            };
            middle
                .iter()
                .filter_map(|p| Some([side(*p, -half)?, side(*p, half)?]))
                .collect()
        };
        let (rows, outer) = (band(WIDTH), band(1.14));
        if rows.len() < 2 || outer.len() < 2 {
            return None;
        }
        let [bottom, top] = super::line::heights(&outer);
        Some(Self {
            far,
            rows,
            top,
            bottom,
        })
    }
}

/// Opacity near, in the middle and far away.
struct Fill {
    ink: Ink,
    near: f32,
    mid: f32,
    far: f32,
}
impl Fill {
    fn new(scene: &Scene<'_>) -> Self {
        let on = scene.driving.k;
        if scene.drive == Status::Override {
            return Self {
                ink: OVERRIDE,
                near: 0.2,
                mid: 0.15,
                far: 0.06,
            };
        }
        Self {
            ink: OFF.mix(ON, on),
            near: lerp(0.12, 0.24, on),
            mid: lerp(0.09, 0.18, on),
            far: lerp(0.03, 0.07, on),
        }
    }
    fn alpha(&self, u: f32) -> f32 {
        if u < 0.55 {
            lerp(self.near, self.mid, u / 0.55)
        } else {
            lerp(self.mid, self.far, (u - 0.55) / 0.45)
        }
    }
}

/// `edge` is the share of the width that one side takes, row by row.
fn draw_fill(
    p: &mut Painter<'_>,
    surface: &Surface,
    rows: &[Row],
    fill: &Fill,
    edge: impl Fn(usize) -> f32,
) {
    let reach = edge(0).min(0.5);
    let left: Vec<f32> = (0..=8).map(|i| reach * i as f32 / 8.).collect();
    let right = left.iter().rev().map(|u| 1. - u);
    let columns: Vec<f32> = left.iter().copied().chain(right).collect();
    let height = (surface.bottom - surface.top).max(1.);
    p.ribbon(
        Ribbon::new(rows).columns(&columns).ends(false, true),
        |at| {
            let alpha = fill.alpha(((surface.bottom - at.point.y) / height).clamp(0., 1.));
            let covered = |u: f32| (LAYERS * (1. - u / edge(at.row)) + 0.5).clamp(0., LAYERS);
            let clear = (1. - alpha * 0.15).powf(covered(at.u) + covered(1. - at.u));
            fill.ink.alpha(1. - (1. - alpha) * clear)
        },
    );
}

/// Lane mode: the filling reaches both lane lines. Also the width per row, m.
fn lane_rows(scene: &Scene<'_>, surface: &Surface) -> Option<(Vec<Row>, Vec<f32>)> {
    let seen = |i: usize| scene.probabilities[i] >= 0.25;
    if !scene.lane_mode || scene.leaving >= 1. || !seen(1) || !seen(2) {
        return None;
    }
    let [left, right] = [1, 2].map(|i| {
        let near = scene.lanes[i].iter().filter(|p| p.x <= surface.far);
        smooth(&near.copied().collect::<Line>())
    });
    let (rows, widths): (Vec<_>, Vec<_>) = (0..left.len().min(right.len()))
        .filter_map(|i| {
            let row = [
                scene.view.visible(aside(&left, i, LANE_INSET))?,
                scene.view.visible(aside(&right, i, -LANE_INSET))?,
            ];
            let width = (right[i].y - left[i].y - LANE_INSET * 2.).max(0.5);
            Some((row, width))
        })
        .unzip();
    (rows.len() >= 2).then_some((rows, widths))
}

/// A light runs ahead when openpilot takes over and comes back when it stops.
fn draw_sweep(p: &mut Painter<'_>, scene: &Scene<'_>, surface: &Surface) {
    let (top, bottom, on) = (surface.top, surface.bottom, scene.driving.on);
    let Some(flow) = scene.driving.flow.filter(|_| bottom - top > 20.) else {
        return;
    };
    let u = if on {
        ease_out(flow)
    } else {
        1. - ease_out(flow)
    };
    let y = lerp(bottom, top, u);
    let reach = (y - top) * 0.34 + 10.;
    let strength = 0.72 * (PI * (flow * 0.92 + 0.08).min(1.)).sin();
    let ink = if on { OVERRIDE } else { SWEEP_OFF };
    let mut rows: Vec<Row> = surface.rows.first().copied().into_iter().collect();
    for pair in surface.rows.windows(2) {
        let gap = (pair[0][0].y - pair[1][0].y).abs();
        let parts = (gap / (reach / 6.).max(4.)).ceil().clamp(1., 40.);
        rows.extend(
            (1..=parts as usize)
                .map(|i| [0, 1].map(|side| pair[0][side].mix(pair[1][side], i as f32 / parts))),
        );
    }
    p.ribbon(Ribbon::new(&rows).ends(false, true), |at| {
        let k = (((at.point.y - y) / reach + 1.) / 2.).clamp(0., 1.);
        ink.alpha(strength * (PI * k).sin().powi(2))
    });
}

/// One thin line at the side: finer with distance, gone at the far end.
fn rail(rows: &[Row], side: usize) -> (Vec<Row>, Vec<f32>) {
    const VANISH: f32 = 34.;
    let length: f32 = rows
        .windows(2)
        .map(|pair| (pair[1][side] - pair[0][side]).length())
        .sum();
    let vanish = VANISH.min(length).max(1.);
    let mut spots: Vec<(Point, f32, f32)> = Vec::with_capacity(rows.len() + 1);
    let mut rest = length;
    for row in rows {
        let half = ((row[1] - row[0]).length() * 0.055).clamp(1.2, 4.86) / 2.;
        if let Some(&(at, before, last)) = spots.last() {
            rest -= (row[side] - at).length();
            if last > vanish && rest < vanish {
                let k = (last - vanish) / (last - rest);
                spots.push((at.mix(row[side], k), lerp(before, half, k), vanish));
            }
        }
        spots.push((row[side], half, rest));
    }
    (0..spots.len())
        .map(|i| {
            let (before, after) = (
                spots[i.saturating_sub(1)],
                spots[(i + 1).min(spots.len() - 1)],
            );
            let (at, half, rest) = spots[i];
            let across = (after.0 - before.0).unit().unwrap_or_default().turned() * half;
            ([at + across, at - across], (rest / vanish).clamp(0., 1.))
        })
        .unzip()
}

pub fn draw(p: &mut Painter<'_>, scene: &Scene<'_>) {
    let Some(surface) = &scene.surface else {
        return;
    };
    let fill = Fill::new(scene);
    let lanes = lane_rows(scene, surface);
    // Leaving the lane, only the own way shows, not the lane next to it.
    let own = if lanes.is_some() { scene.leaving } else { 1. };
    if let Some((rows, widths)) = &lanes {
        p.alpha = 1. - own;
        draw_fill(p, surface, rows, &fill, |row| LAYERS * 0.047 / widths[row]);
    }
    p.alpha = own;
    if own > 0. {
        draw_fill(p, surface, &surface.rows, &fill, |_| LAYERS * 0.021);
    }
    p.alpha = 1.;
    draw_sweep(p, scene, surface);
    p.alpha = own;
    let ink = if scene.braking { BRAKE } else { fill.ink };
    let strength = if scene.driving.on { 1. } else { 0.72 };
    let height = (surface.bottom - surface.top).max(1.);
    for side in 0..2 {
        let (rows, seen) = rail(&surface.rows, side);
        p.ribbon(Ribbon::new(&rows), |at| {
            let y = rows[at.row][0].mix(rows[at.row][1], 0.5).y;
            let u = ((surface.bottom - y) / height).clamp(0., 1.);
            let alpha = if u < 0.75 {
                strength * lerp(1., 0.84, u / 0.75)
            } else {
                lerp(strength * 0.84, 0.34, (u - 0.75) / 0.25)
            };
            ink.alpha(alpha * seen[at.row])
        });
    }
    p.alpha = 1.;
}
