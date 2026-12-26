//! Lines on the road: metres ahead, to the right and down, from near to far.
//! After `line.rs` and `road/band.rs` of `onroad_native` (by jominki354).
use super::mesh::{lerp, Point, Row};
use crate::onroad::model_renderer::{
    points::{ModelPoint, ScreenPoint},
    projection::Projection,
};
use openpilot_ui_framework::geometry::Rect;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Spot {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}
pub type Line = Vec<Spot>;

pub fn within(raw: &[ModelPoint], near: f32, far: f32) -> Line {
    raw.iter()
        .map(|p| Spot {
            x: p.0[0],
            y: p.0[1],
            z: p.0[2],
        })
        .filter(|p| p.x >= near && p.x <= far)
        .collect()
}

/// `t` of the way from point `i` to the next, bent by the points around: the
/// model's points lie far apart and straight pieces show corners in a curve.
fn between(line: &[Spot], i: usize, t: f32) -> Spot {
    const BULGE: f32 = 0.1;
    let (a, b) = (line[i], line[i + 1]);
    let run = b.x - a.x;
    let mut out = Spot {
        x: lerp(a.x, b.x, t),
        y: lerp(a.y, b.y, t),
        z: lerp(a.z, b.z, t),
    };
    if run <= 0. || t <= 0. || t >= 1. {
        return out;
    }
    let ends = [slope(line, i), slope(line, i + 1)];
    let bulge = |axis: usize, chord: f32| {
        let [from, to] = ends.map(|slope| slope[axis] - chord);
        (t * (1. - t) * run * ((1. - t) * from - t * to)).clamp(-BULGE * run, BULGE * run)
    };
    out.y += bulge(0, (b.y - a.y) / run);
    out.z += bulge(1, (b.z - a.z) / run);
    out
}
fn slope(line: &[Spot], i: usize) -> [f32; 2] {
    let piece = |k: usize| {
        let (a, b) = (line[k], *line.get(k + 1)?);
        let run = b.x - a.x;
        (run > 0.).then(|| (run, [(b.y - a.y) / run, (b.z - a.z) / run]))
    };
    match (i.checked_sub(1).and_then(piece), piece(i)) {
        (Some((h0, d0)), Some((h1, d1))) => {
            [0, 1].map(|axis| (h1 * d0[axis] + h0 * d1[axis]) / (h0 + h1))
        }
        (Some((_, slope)), None) | (None, Some((_, slope))) => slope,
        (None, None) => [0.; 2],
    }
}

/// The point `distance` ahead; past an end, the place of that end.
pub fn point_at(line: &[Spot], distance: f32) -> Spot {
    let (Some(first), Some(last)) = (line.first(), line.last()) else {
        return Spot {
            x: distance,
            ..Spot::default()
        };
    };
    let at = if distance <= first.x {
        *first
    } else {
        line.windows(2)
            .position(|w| distance <= w[1].x && w[1].x > w[0].x)
            .map_or(*last, |i| {
                between(
                    line,
                    i,
                    (distance - line[i].x) / (line[i + 1].x - line[i].x),
                )
            })
    };
    Spot { x: distance, ..at }
}

/// More points where a bend shows on the screen.
pub fn smooth(line: &[Spot]) -> Line {
    let mut out = Line::with_capacity(line.len() * 2);
    for (i, p) in line.iter().enumerate() {
        out.push(*p);
        let parts = match p.x {
            x if (9. ..32.).contains(&x) => 3,
            x if (6. ..9.).contains(&x) => 2,
            _ => 1,
        };
        if line.get(i + 1).is_some_and(|next| next.x > p.x) {
            out.extend((1..parts).map(|k| between(line, i, k as f32 / parts as f32)));
        }
    }
    out
}

/// `by` metres to the right of point `i`, square to the line.
pub fn aside(line: &[Spot], i: usize, by: f32) -> Spot {
    let (a, b) = (line[i.saturating_sub(1)], line[(i + 1).min(line.len() - 1)]);
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let [ahead, right] = if dx > 0. {
        let length = dx.hypot(dy);
        [-dy / length, dx / length]
    } else {
        [0., 1.]
    };
    let p = line[i];
    Spot {
        x: p.x + ahead * by,
        y: p.y + right * by,
        z: p.z,
    }
}

/// The painted pieces of a broken line, measured along it from its near end.
pub fn dashes(line: &[Spot], dash: f32, gap: f32) -> Vec<Line> {
    let Some(first) = line.first() else {
        return Vec::new();
    };
    let mut end = first.x;
    let mut before = *first;
    let along: Vec<f32> = line
        .iter()
        .map(|p| {
            end += (p.x - before.x).hypot(p.y - before.y);
            before = *p;
            end
        })
        .collect();
    let start = along[0];
    let at = |s: f32| {
        let i = along
            .iter()
            .position(|v| *v >= s)
            .unwrap_or(line.len() - 1)
            .max(1);
        let (a, b) = (line[i - 1], line[i]);
        let k = (s - along[i - 1]) / (along[i] - along[i - 1]).max(1e-6);
        Spot {
            x: lerp(a.x, b.x, k),
            y: lerp(a.y, b.y, k),
            z: lerp(a.z, b.z, k),
        }
    };
    let mut out = Vec::new();
    let mut cursor = 0.;
    while line.len() > 1 && cursor < end {
        let (from, to) = (cursor.max(start), (cursor + dash).min(end));
        cursor += dash + gap;
        if to > from {
            let inside = line.iter().zip(&along);
            let inside = inside.filter(|(_, s)| **s > from && **s < to);
            let mut piece = vec![at(from)];
            piece.extend(inside.map(|(p, _)| *p));
            piece.push(at(to));
            out.push(piece);
        }
    }
    out
}

/// From the road to the camera picture, whose upper left corner is 0, 0.
#[derive(Clone, Copy)]
pub struct View<'a> {
    pub projection: &'a Projection,
    pub rect: Rect,
}
impl View<'_> {
    /// `None` only behind the camera.
    pub fn project(&self, p: Spot) -> Option<Point> {
        let [x, y, depth] = self
            .projection
            .transform
            .map(|[a, b, c]| a * p.x + b * p.y + c * p.z);
        (depth.is_finite() && depth >= 1e-6)
            .then(|| Point::new(x / depth - self.rect.x, y / depth - self.rect.y))
    }
    /// `None` also when far outside the picture.
    pub fn visible(&self, p: Spot) -> Option<Point> {
        self.project(p).filter(|at| {
            self.projection.contains(ScreenPoint([
                f64::from(at.x + self.rect.x),
                f64::from(at.y + self.rect.y),
            ]))
        })
    }
    /// A band of even width along the line; `sides` are square to it.
    pub fn stripe(&self, line: &[Spot], sides: [f32; 2]) -> Vec<Row> {
        let seen = |i, by| self.visible(aside(line, i, by));
        (0..line.len())
            .filter_map(|i| Some([seen(i, sides[0])?, seen(i, sides[1])?]))
            .collect()
    }
}

/// Rows of which one side may be missing take the nearest point of that side.
pub fn joined(pairs: &[[Option<Point>; 2]]) -> Vec<Row> {
    let nearest = |row: usize, side: usize| {
        let after = pairs[row..].iter().find_map(|pair| pair[side]);
        after.or_else(|| pairs[..row].iter().rev().find_map(|pair| pair[side]))
    };
    (0..pairs.len())
        .filter(|row| pairs[*row] != [None, None])
        .filter_map(|row| Some([nearest(row, 0)?, nearest(row, 1)?]))
        .collect()
}

/// Opacity that follows the height on the screen; stops run from near to far.
#[derive(Clone, Copy, Debug)]
pub struct Fade<const N: usize> {
    pub near: f32,
    pub far: f32,
    pub stops: [(f32, f32); N],
}
impl<const N: usize> Fade<N> {
    pub fn at(&self, y: f32) -> f32 {
        let height = self.far - self.near;
        if height.abs() < 1e-3 {
            return 0.;
        }
        stops_at(&self.stops, (y - self.near) / height)
    }
    /// More rows where the opacity bends.
    pub fn split(&self, rows: &[Row]) -> Vec<Row> {
        let bends = self.stops.map(|(at, _)| lerp(self.near, self.far, at));
        let mut out: Vec<Row> = rows.first().copied().into_iter().collect();
        for pair in rows.windows(2) {
            let [from, to] = [pair[0], pair[1]].map(|[a, b]| (a.y + b.y) / 2.);
            let mut inside: Vec<f32> = bends
                .iter()
                .map(|y| (y - from) / (to - from))
                .filter(|k| (0.01..0.99).contains(k))
                .collect();
            inside.sort_unstable_by(f32::total_cmp);
            out.extend(
                inside
                    .iter()
                    .map(|k| [0, 1].map(|side| pair[0][side].mix(pair[1][side], *k))),
            );
            out.push(pair[1]);
        }
        out
    }
}
pub fn stops_at(stops: &[(f32, f32)], u: f32) -> f32 {
    match stops.iter().position(|(at, _)| u < *at) {
        None => stops.last().map_or(0., |stop| stop.1),
        Some(0) => stops[0].1,
        Some(i) => {
            let ((from, a), (to, b)) = (stops[i - 1], stops[i]);
            lerp(a, b, ((u - from) / (to - from)).clamp(0., 1.))
        }
    }
}

/// The lowest and the highest place of a band on the screen.
pub fn heights(rows: &[Row]) -> [f32; 2] {
    rows.iter()
        .flatten()
        .fold([f32::NEG_INFINITY, f32::INFINITY], |[bottom, top], p| {
            [bottom.max(p.y), top.min(p.y)]
        })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dashes_keep_their_length_and_gap() {
        let line: Line = [2., 10., 20.].map(|x| Spot { x, y: 1., z: 0. }).into();
        let ends: Vec<_> = dashes(&line, 5.2, 4.2)
            .iter()
            .map(|d| [d[0].x, d[d.len() - 1].x])
            .collect();
        let want = [[2., 5.2], [9.4, 14.6], [18.8, 20.]];
        assert_eq!(ends.len(), 3);
        for (a, b) in ends.iter().flatten().zip(want.iter().flatten()) {
            assert!((a - b).abs() < 1e-4, "{ends:?}");
        }
    }
}
