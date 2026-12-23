use arrayvec::ArrayVec;

use crate::ribbon::joint_normal;
use crate::{Cap, Point};

/// 선 하나에 담는 줄의 한계. 도로 선은 40점, 둥근 테두리는 100줄 안팎이다.
pub(crate) const MAX_ROWS: usize = 192;
/// 반원 끝 하나의 줄 수
const MAX_CAP_ROWS: usize = 14;
pub(crate) type Rows = ArrayVec<[Point; 2], MAX_ROWS>;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StrokeStyle {
    pub width: f32,
    pub cap: Cap,
    pub closed: bool,
    /// 색이 자리에 따라 바뀌면 이 간격마다 줄을 넣는다
    pub step: Option<f32>,
}

impl StrokeStyle {
    pub fn round(width: f32) -> Self {
        Self { width, cap: Cap::Round, closed: false, step: None }
    }

    pub fn butt(width: f32) -> Self {
        Self { cap: Cap::Butt, ..Self::round(width) }
    }

    pub fn closed(self) -> Self {
        Self { closed: true, ..self }
    }

    pub fn step(self, step: f32) -> Self {
        Self { step: Some(step), ..self }
    }
}

/// 꺾은선을 폭이 있는 띠로 바꾼다. 원래 어느 점이었는지는 `At::point`로 알 수 있다.
pub(crate) fn stroke_rows(points: &[Point], style: StrokeStyle) -> Rows {
    let points = spaced(points, style);
    let mut rows = Rows::new();
    let count = points.len();
    if count < 2 {
        return rows;
    }
    let half = style.width / 2.0;
    let direction = |from: usize, to: usize| (points[to] - points[from]).unit();
    if !style.closed && style.cap == Cap::Round {
        push_cap(&mut rows, points[0], direction(0, 1), half, true);
    }
    for i in 0..count {
        let before =
            if i > 0 { direction(i - 1, i) } else { style.closed.then(|| direction(count - 1, 0)).flatten() };
        let after = if i + 1 < count {
            direction(i, i + 1)
        } else {
            style.closed.then(|| direction(count - 1, 0)).flatten()
        };
        let Some(normal) = joint_normal(before, after) else { continue };
        let _ = rows.try_push([points[i] + normal * half, points[i] - normal * half]);
    }
    if !style.closed && style.cap == Cap::Round {
        push_cap(&mut rows, points[count - 1], direction(count - 2, count - 1), half, false);
    }
    rows
}

/// 겹친 점을 버리고, 정한 간격보다 긴 변에는 점을 더 넣는다.
fn spaced(points: &[Point], style: StrokeStyle) -> ArrayVec<Point, MAX_ROWS> {
    let mut out = ArrayVec::<Point, MAX_ROWS>::new();
    let closing = style.closed.then(|| points.first().copied()).flatten();
    // 담을 수 있는 줄보다 잘게 나누면 선의 끝이 잘린다. 그때는 간격을 넓힌다.
    let length: f32 = points.windows(2).map(|pair| (pair[1] - pair[0]).length()).sum();
    let length = length + closing.zip(points.last()).map_or(0.0, |(first, last)| (first - *last).length());
    let room = MAX_ROWS.saturating_sub(points.len() + closing.iter().len() + 2 * MAX_CAP_ROWS);
    let step = style.step.map(|step| step.max(length / room as f32));
    for &point in points.iter().chain(closing.iter()) {
        let Some(&last) = out.last() else {
            out.push(point);
            continue;
        };
        let length = (point - last).length();
        if length < 0.01 {
            continue;
        }
        let parts = step.map_or(1, |step| (length / step).ceil().max(1.0) as usize);
        for k in 1..=parts {
            let _ = out.try_push(last.mix(point, k as f32 / parts as f32));
        }
    }
    if style.closed && out.len() > 1 && (out[0] - out[out.len() - 1]).length() < 0.01 {
        out.pop();
    }
    out
}

/// 반원 끝. 끝점에서 바깥으로 갈수록 좁아지는 줄들이다.
fn push_cap(rows: &mut Rows, end: Point, direction: Option<Point>, half: f32, first: bool) {
    let Some(direction) = direction else { return };
    let outward = if first { direction * -1.0 } else { direction };
    let normal = direction.turned();
    let steps = (half.sqrt() * 1.6).ceil().clamp(3.0, MAX_CAP_ROWS as f32) as usize;
    for i in 0..steps {
        let k = if first { steps - i } else { i + 1 };
        let angle = core::f32::consts::FRAC_PI_2 * k as f32 / steps as f32;
        let at = end + outward * (half * angle.sin());
        let side = normal * (half * angle.cos().max(0.0));
        let _ = rows.try_push([at + side, at - side]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn straight_line_keeps_its_width() {
        let rows = stroke_rows(&[Point::new(0.0, 0.0), Point::new(30.0, 0.0)], StrokeStyle::butt(6.0));
        assert_eq!(rows.len(), 2);
        for [a, b] in rows {
            assert!(((a - b).length() - 6.0).abs() < 1e-4);
        }
    }

    #[test]
    fn round_caps_end_in_a_point() {
        let rows = stroke_rows(&[Point::new(0.0, 0.0), Point::new(30.0, 0.0)], StrokeStyle::round(8.0));
        let width = |row: [Point; 2]| (row[0] - row[1]).length();
        assert!(width(rows[0]) < 0.01 && width(rows[rows.len() - 1]) < 0.01);
        assert!((rows[0][0].x + 4.0).abs() < 1e-3);
    }

    #[test]
    fn a_fine_step_never_cuts_the_line_short() {
        for length in [500.0, 1e9] {
            let points = [Point::new(0.0, 0.0), Point::new(90.0, 0.0), Point::new(length, 0.0)];
            let rows = stroke_rows(&points, StrokeStyle::round(200.0).step(0.5));
            assert!(rows.len() < MAX_ROWS);
            assert!((rows[rows.len() - 1][0].x - length - 100.0).abs() < 1e-3 * length);
        }
        let near = [Point::new(0.0, 0.0), Point::new(30.0, 0.0)];
        assert_eq!(stroke_rows(&near, StrokeStyle::butt(6.0).step(10.0)).len(), 4);
    }

    #[test]
    fn closed_square_has_four_miters() {
        let square = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)].map(|(x, y)| Point::new(x, y));
        let rows = stroke_rows(&square, StrokeStyle::butt(2.0).closed());
        assert_eq!(rows.len(), 4);
        for [a, b] in rows {
            assert!(((a - b).length() - 2.0 * 2f32.sqrt()).abs() < 1e-3);
        }
    }
}
