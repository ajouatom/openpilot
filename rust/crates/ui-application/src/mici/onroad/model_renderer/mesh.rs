//! Ribbons with a colour at every corner and edges that fade over one pixel,
//! after the `scene` crate of `onroad_native` (by jominki354), painted as
//! plain raylib triangles. Coordinates are relative to the camera picture.
use openpilot_startup_ui::renderer::Vector3;
use openpilot_ui_framework::{
    draw::{Draw, ImageDraw},
    geometry::{Point as Corner, Rect},
    Error,
};
use std::f32::consts::FRAC_PI_2;
use std::ops::{Add, Mul, Sub};

pub fn lerp(a: f32, b: f32, k: f32) -> f32 {
    a + (b - a) * k
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Point {
    pub x: f32,
    pub y: f32,
}
impl Point {
    pub const fn new(x: f32, y: f32) -> Self {
        Self { x, y }
    }
    pub fn mix(self, to: Self, k: f32) -> Self {
        self + (to - self) * k
    }
    pub fn length(self) -> f32 {
        self.x.hypot(self.y)
    }
    pub fn dot(self, other: Self) -> f32 {
        self.x * other.x + self.y * other.y
    }
    pub fn turned(self) -> Self {
        Self::new(-self.y, self.x)
    }
    pub fn unit(self) -> Option<Self> {
        let length = self.length();
        (length > 1e-6).then(|| self * (1. / length))
    }
}
impl Add for Point {
    type Output = Self;
    fn add(self, other: Self) -> Self {
        Self::new(self.x + other.x, self.y + other.y)
    }
}
impl Sub for Point {
    type Output = Self;
    fn sub(self, other: Self) -> Self {
        Self::new(self.x - other.x, self.y - other.y)
    }
}
impl Mul<f32> for Point {
    type Output = Self;
    fn mul(self, k: f32) -> Self {
        Self::new(self.x * k, self.y * k)
    }
}

/// Red, green, blue and opacity, 0 to 1.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ink(pub [f32; 4]);
impl Ink {
    pub const fn hex(rgb: u32) -> Self {
        let [b, g, r, _] = rgb.to_le_bytes();
        Self([r as f32 / 255., g as f32 / 255., b as f32 / 255., 1.])
    }
    pub const fn alpha(self, a: f32) -> Self {
        let [r, g, b, _] = self.0;
        Self([r, g, b, a])
    }
    pub fn mix(self, to: Self, k: f32) -> Self {
        Self(std::array::from_fn(|i| lerp(self.0[i], to.0[i], k)))
    }
    pub fn packed(self) -> u32 {
        u32::from_le_bytes(self.0.map(|v| (v.clamp(0., 1.) * 255.).round() as u8))
    }
}

pub type Row = [Point; 2];

/// Where a colour is asked for.
pub struct At {
    pub row: usize,
    pub column: usize,
    /// 0 at the left side, 1 at the right.
    pub u: f32,
    pub point: Point,
}

/// A band between a left and a right side, row by row.
#[derive(Clone, Copy)]
pub struct Ribbon<'a> {
    pub rows: &'a [Row],
    /// Places across the band where the colour changes, from 0 to 1.
    pub columns: &'a [f32],
    pub closed: bool,
    /// Soften the left and right side.
    pub sides: [bool; 2],
    /// Soften the first and last row.
    pub ends: [bool; 2],
}
impl<'a> Ribbon<'a> {
    pub fn new(rows: &'a [Row]) -> Self {
        Self {
            rows,
            columns: &[0., 1.],
            closed: false,
            sides: [true; 2],
            ends: [true; 2],
        }
    }
    pub fn columns(self, columns: &'a [f32]) -> Self {
        Self { columns, ..self }
    }
    pub fn closed(self) -> Self {
        Self {
            closed: true,
            ends: [false; 2],
            ..self
        }
    }
    pub fn hard_sides(self) -> Self {
        Self {
            sides: [false; 2],
            ..self
        }
    }
    pub fn ends(self, first: bool, last: bool) -> Self {
        Self {
            ends: [first, last],
            ..self
        }
    }
}

const FEATHER: f32 = 0.5;
const MITER_LIMIT: f32 = 2.;

/// Direction between two joined edges, longer at a corner.
fn joint(before: Option<Point>, after: Option<Point>) -> Option<Point> {
    let (a, b) = match (before, after) {
        (Some(a), Some(b)) => (a.turned(), b.turned()),
        (Some(a), None) | (None, Some(a)) => return Some(a.turned()),
        (None, None) => return None,
    };
    let Some(middle) = (a + b).unit() else {
        return Some(b);
    };
    Some(middle * (1. / middle.dot(a).max(1. / MITER_LIMIT)))
}

struct Mesher<'a> {
    ribbon: Ribbon<'a>,
    /// Which way the left side lies.
    turn: f32,
    coverage: f32,
}
impl<'a> Mesher<'a> {
    fn new(ribbon: Ribbon<'a>) -> Self {
        let rows = ribbon.rows;
        let middle = |row: &Row| row[0].mix(row[1], 0.5);
        let sum: f32 = rows
            .windows(2)
            .map(|pair| {
                let across = (pair[0][0] - pair[0][1]) + (pair[1][0] - pair[1][1]);
                (middle(&pair[1]) - middle(&pair[0])).turned().dot(across)
            })
            .sum();
        // A piece shorter than a pixel gets lighter by what its soft ends add.
        let mut coverage = 1.;
        if ribbon.ends == [true; 2] {
            let (first, last) = (rows[0], rows[rows.len() - 1]);
            if let Some(along) = (first[0] - first[1]).unit() {
                let length = (middle(&last) - middle(&first)).dot(along.turned()).abs();
                if length < 1. {
                    coverage = 2. * length / (length + 1.);
                }
            }
        }
        Self {
            ribbon,
            turn: if sum < 0. { -1. } else { 1. },
            coverage,
        }
    }
    /// Direction of one side next to `row`, passing over repeated points.
    fn direction(&self, row: usize, side: usize, back: bool) -> Option<Point> {
        let rows = self.ribbon.rows;
        let (count, here) = (rows.len(), rows[row][side]);
        let reach = match (self.ribbon.closed, back) {
            (true, _) => count - 1,
            (false, true) => row,
            (false, false) => count - 1 - row,
        };
        (1..=reach).find_map(|k| {
            let index = if back { row + count - k } else { row + k } % count;
            let there = rows[index][side];
            (if back { here - there } else { there - here }).unit()
        })
    }
    /// The solid and the clear place of both sides, and how strong the row is.
    fn strip(&self, row: usize, shift: Point) -> ([Row; 2], f32) {
        let [left, right] = self.ribbon.rows[row];
        let normal = [0, 1].map(|side| {
            if !self.ribbon.sides[side] {
                return Point::default();
            }
            let sign = if side == 0 { self.turn } else { -self.turn };
            joint(
                self.direction(row, side, true),
                self.direction(row, side, false),
            )
            .unwrap_or_default()
                * sign
        });
        // Below one pixel the solid part closes and the colour gets lighter.
        let width = normal
            .iter()
            .filter_map(|n| n.unit())
            .map(|n| n.dot(left - right).abs())
            .fold(f32::INFINITY, f32::min);
        let (inset, coverage) = if width >= 1. {
            (FEATHER, self.coverage)
        } else {
            (width / 2., self.coverage * 2. * width / (width + 1.))
        };
        let place = |by: f32| {
            [
                left + corner(normal[0], by, shift),
                right + corner(normal[1], by, shift),
            ]
        };
        ([place(-inset), place(FEATHER)], coverage)
    }
    /// How far a soft end row moves out and in.
    fn end(&self, row: usize) -> Option<[Point; 2]> {
        let rows = self.ribbon.rows;
        let last = rows.len() - 1;
        let next = match row {
            0 if self.ribbon.ends[0] => 1,
            row if row == last && self.ribbon.ends[1] => last - 1,
            _ => return None,
        };
        let inward = (rows[row][0] - rows[row][1]).unit()?.turned();
        let step = rows[next][0].mix(rows[next][1], 0.5) - rows[row][0].mix(rows[row][1], 0.5);
        let reach = step.dot(inward);
        let inward = inward * reach.signum();
        Some([inward * -FEATHER, inward * (reach.abs() / 2.).min(FEATHER)])
    }
}
/// Where a side moved by `by` meets an end row moved by `end`.
fn corner(normal: Point, by: f32, end: Point) -> Point {
    let (Some(across), Some(along)) = (normal.unit(), end.unit()) else {
        return normal * by + end;
    };
    let (slant, end) = (across.dot(along), end.length());
    let spread = (1. - slant * slant).max(0.03);
    across * ((by - slant * end) / spread) + along * ((end - slant * by) / spread)
}

type Vertex = (Point, Ink);

/// All corners of a ribbon, `stride` in a row.
fn vertices(ribbon: Ribbon<'_>, color: &dyn Fn(At) -> Ink) -> (Vec<Vertex>, usize) {
    let mesher = Mesher::new(ribbon);
    let sides = ribbon.sides;
    let stride = ribbon.columns.len() + sides.iter().filter(|on| **on).count();
    let mut out: Vec<Vertex> = Vec::with_capacity((ribbon.rows.len() + 3) * stride);
    let last = ribbon.rows.len() - 1;
    for row in 0..=last {
        let [a, b] = ribbon.rows[row];
        let end = mesher.end(row);
        let ([inner, outer], coverage) = mesher.strip(row, end.map_or(Point::default(), |e| e[1]));
        let inks: Vec<Ink> = ribbon
            .columns
            .iter()
            .enumerate()
            .map(|(column, &u)| {
                let ink = color(At {
                    row,
                    column,
                    u,
                    point: a.mix(b, u),
                });
                ink.alpha(ink.0[3] * coverage)
            })
            .collect();
        // What fades out keeps its colour, or it would darken on the way.
        let line = |out: &mut Vec<Vertex>, inner: Row, outer: Row, shown: f32| {
            if sides[0] {
                out.push((outer[0], inks[0].alpha(0.)));
            }
            out.extend(
                ribbon
                    .columns
                    .iter()
                    .zip(&inks)
                    .map(|(&u, ink)| (inner[0].mix(inner[1], u), ink.alpha(ink.0[3] * shown))),
            );
            if sides[1] {
                out.push((outer[1], inks[inks.len() - 1].alpha(0.)));
            }
        };
        let clear = end.map(|shift| mesher.strip(row, shift[0]).0);
        if let (Some([inner, outer]), 0) = (clear, row) {
            line(&mut out, inner, outer, 0.);
        }
        line(&mut out, inner, outer, 1.);
        if let (Some([inner, outer]), true) = (clear, row == last) {
            line(&mut out, inner, outer, 0.);
        }
    }
    if ribbon.closed {
        out.extend_from_within(..stride);
    }
    (out, stride)
}

/// Turns a line into rows `width` wide, with round ends unless closed.
fn stroke_rows(points: &[Point], width: f32, closed: bool) -> Vec<Row> {
    let mut points = points.to_vec();
    points.dedup_by(|b, a| (*b - *a).length() < 0.01);
    if closed && points.len() > 1 && (points[0] - points[points.len() - 1]).length() < 0.01 {
        points.pop();
    }
    let (count, half) = (points.len(), width / 2.);
    if count < 2 {
        return Vec::new();
    }
    let way = |from: usize, to: usize| (points[to] - points[from]).unit();
    let steps = (half.sqrt() * 1.6).ceil().clamp(3., 14.) as usize;
    let cap = |end: Point, way: Option<Point>, sign: f32, k: usize| {
        let way = way.unwrap_or_default();
        let angle = FRAC_PI_2 * k as f32 / steps as f32;
        let at = end + way * (sign * half * angle.sin());
        let side = way.turned() * (half * angle.cos().max(0.));
        [at + side, at - side]
    };
    let closing = closed.then(|| way(count - 1, 0)).flatten();
    let mut rows = Vec::with_capacity(count + 2 * steps);
    if !closed {
        rows.extend((1..=steps).rev().map(|k| cap(points[0], way(0, 1), -1., k)));
    }
    rows.extend((0..count).filter_map(|i| {
        let before = if i > 0 { way(i - 1, i) } else { closing };
        let after = if i + 1 < count {
            way(i, i + 1)
        } else {
            closing
        };
        let normal = joint(before, after)? * half;
        Some([points[i] + normal, points[i] - normal])
    }));
    if !closed {
        let end = count - 1;
        rows.extend((1..=steps).map(|k| cap(points[end], way(end - 1, end), 1., k)));
    }
    rows
}

/// Paints inside the camera picture whose upper left corner is `origin`.
pub struct Painter<'a> {
    pub draw: &'a mut dyn Draw,
    pub origin: Corner,
    /// Opacity of all that follows.
    pub alpha: f32,
}
impl Painter<'_> {
    pub fn ribbon(&mut self, ribbon: Ribbon<'_>, color: impl Fn(At) -> Ink) {
        const TRIANGLES: i32 = 4;
        let alpha = self.alpha;
        let Some(renderer) = self.draw.native_renderer() else {
            return;
        };
        if ribbon.rows.len() < 2 || alpha <= 0. {
            return;
        }
        let (all, stride) = vertices(ribbon, &color);
        // Up to six triangles share a corner: its colour is packed once, when first drawn.
        let mut packed = vec![None; all.len()];
        renderer.begin_vertices(TRIANGLES);
        for row in 0..all.len() / stride - 1 {
            for a in row * stride..(row + 1) * stride - 1 {
                let b = a + stride;
                for corners in [[a, a + 1, b], [a + 1, b + 1, b]] {
                    if corners.iter().all(|&i| all[i].1 .0[3] <= 0.) {
                        continue;
                    }
                    let [p, q, r] = corners.map(|i| all[i].0);
                    let area = (q - p).turned().dot(r - p);
                    if area == 0. || !area.is_finite() {
                        continue;
                    }
                    // raylib drops triangles that run clockwise on the screen.
                    let [i, j, k] = corners;
                    for i in if area > 0. { [i, k, j] } else { [i, j, k] } {
                        let (at, ink) = all[i];
                        renderer.color4(
                            *packed[i].get_or_insert_with(|| ink.alpha(ink.0[3] * alpha).packed()),
                        );
                        renderer.vertex3(Vector3 {
                            x: self.origin.x + at.x,
                            y: self.origin.y + at.y,
                            z: 0.,
                        });
                    }
                }
            }
        }
        renderer.end_vertices();
    }
    pub fn stroke(
        &mut self,
        points: &[Point],
        width: f32,
        closed: bool,
        color: impl Fn(Point) -> Ink,
    ) {
        let rows = stroke_rows(points, width, closed);
        let ribbon = Ribbon::new(&rows);
        let ribbon = if closed { ribbon.closed() } else { ribbon };
        self.ribbon(ribbon, |at| {
            color(rows[at.row][0].mix(rows[at.row][1], 0.5))
        });
    }
    /// An oval light, strongest in the middle.
    pub fn glow(&mut self, center: Point, reach: [f32; 2], ink: Ink) {
        const STEPS: usize = 32;
        const COLUMNS: [f32; 13] = [
            0., 0.08, 0.16, 0.24, 0.32, 0.4, 0.5, 0.6, 0.68, 0.76, 0.84, 0.92, 1.,
        ];
        let edge = (-4.5_f32).exp();
        let rows: Vec<Row> = (0..=STEPS)
            .map(|i| {
                let y = i as f32 / STEPS as f32 * 2. - 1.;
                [-1., 1.].map(|x| center + Point::new(x * reach[0], y * reach[1]))
            })
            .collect();
        self.ribbon(
            Ribbon::new(&rows)
                .columns(&COLUMNS)
                .hard_sides()
                .ends(false, false),
            |at| {
                let u = (at.point.x - center.x) / reach[0];
                let v = (at.point.y - center.y) / reach[1];
                let light = ((-4.5 * (u * u + v * v)).exp() - edge) / (1. - edge);
                ink.alpha(ink.0[3] * light.max(0.))
            },
        );
    }
    pub fn number(
        &mut self,
        sheet: u32,
        text: &str,
        [x, y]: [f32; 2],
        size: f32,
        ink: Ink,
        rim: bool,
    ) -> Result<(), Error> {
        let (top, em) = sheet_row(size);
        let (cell, scale) = (em + 2. * PAD, size / em);
        let mut left = x - number_width(text, size) / 2.;
        let mut places = Vec::with_capacity(text.len());
        for letter in text.chars() {
            let width = number_width(letter.encode_utf8(&mut [0; 4]), size);
            if let Some(column) = LETTERS.find(letter) {
                places.push((column as f32 * cell, left + width / 2.));
            }
            left += width;
        }
        // All rims first: a later one must not darken the letter before it.
        for (row, color) in [(0., Ink::hex(0x050504)), (1., ink)] {
            if row == 0. && !rim {
                continue;
            }
            for &(column, middle) in &places {
                self.draw.image(ImageDraw {
                    id: sheet,
                    source: Rect {
                        x: column,
                        y: top + row * cell,
                        width: cell,
                        height: cell,
                    },
                    destination: Rect {
                        x: self.origin.x + middle - cell * scale / 2.,
                        y: self.origin.y + y - (PAD + 0.8 * em) * scale,
                        width: cell * scale,
                        height: cell * scale,
                    },
                    origin: Corner::default(),
                    rotation: 0.,
                    tint: color.alpha(color.0[3] * self.alpha).packed(),
                })?;
            }
        }
        Ok(())
    }
}

/// `road_digits.png`: per size a row of dark rims and a row of letters.
const LETTERS: &str = "0123456789.-*mkfti";
const PAD: f32 = 16.;
const ADVANCE: [f32; 18] = [
    0.703, 0.489, 0.626, 0.655, 0.68, 0.647, 0.663, 0.592, 0.668, 0.663, 0.3, 0.459, 0.584, 0.909,
    0.587, 0.388, 0.391, 0.284,
];
fn sheet_row(size: f32) -> (f32, f32) {
    match size {
        s if s > 27. => (0., 68.),
        s if s > 16. => (200., 42.),
        _ => (348., 28.),
    }
}
/// Width of a number; every digit takes the same room.
pub fn number_width(text: &str, size: f32) -> f32 {
    let widest = ADVANCE[..10].iter().copied().fold(0., f32::max);
    text.chars()
        .map(|letter| match LETTERS.find(letter) {
            Some(i) if i < 10 => widest,
            Some(i) => ADVANCE[i],
            None => 0.,
        })
        .sum::<f32>()
        * size
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_ribbon_fades_out_over_one_pixel_and_keeps_its_colour() {
        let rows: Vec<Row> = [0., 5., 10.]
            .map(|y| [Point::new(2., y), Point::new(6., y)])
            .into();
        let ink = Ink::hex(0xF58A45);
        let (all, stride) = vertices(Ribbon::new(&rows), &|_| ink);
        assert_eq!((stride, all.len()), (4, 5 * 4));
        let row = &all[2 * 4..3 * 4];
        let xs: Vec<_> = row.iter().map(|v| v.0.x).collect();
        assert_eq!(xs, [1.5, 2.5, 5.5, 6.5]);
        let alphas: Vec<_> = row.iter().map(|v| v.1 .0[3]).collect();
        assert_eq!(alphas, [0., 1., 1., 0.]);
        assert!(all.iter().all(|v| v.1 .0[..3] == ink.0[..3]));
        assert_eq!((all[0].0.y, all[19].0.y), (-0.5, 10.5));
    }

    #[test]
    fn a_hair_line_gets_lighter_instead_of_thicker() {
        let rows: Vec<Row> = [0., 10.]
            .map(|y| [Point::new(2., y), Point::new(2.25, y)])
            .into();
        let (all, stride) = vertices(Ribbon::new(&rows), &|_| Ink::hex(0));
        assert!((all[stride + 1].1 .0[3] - 0.4).abs() < 1e-6);
    }

    #[test]
    fn digits_do_not_move_when_the_number_changes() {
        assert_eq!(number_width("11m", 34.), number_width("88m", 34.));
        assert!(number_width("9.9m", 34.) < 100.);
    }
}
