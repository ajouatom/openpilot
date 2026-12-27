//! 차로 화살표 모양. 방향마다 줄기와 촉을 굵게 그려 작은 칸에서도 뭉개지지 않는다.
//! 좌표는 칸 가운데가 0, 위가 -1 이고 왼쪽 화살표는 오른쪽 것을 뒤집어 쓴다.

use scene::{Cap, IconBuilder, Painter, Point, Rgba};

const UTURN: i32 = 1;
const LEFT: i32 = 2;
const HALF_LEFT: i32 = 4;
const STRAIGHT: i32 = 8;
const HALF_RIGHT: i32 = 16;
const RIGHT: i32 = 32;
const EVERY: [i32; 6] = [UTURN, LEFT, HALF_LEFT, STRAIGHT, HALF_RIGHT, RIGHT];
const LEFTWARD: i32 = UTURN | LEFT | HALF_LEFT;
const RIGHTWARD: i32 = HALF_RIGHT | RIGHT;
const UTURN_AND_LEFT: i32 = UTURN | LEFT;

/// 촉 둘레를 살짝 둥글리는 선
const TIP_EDGE: f32 = 2.0;
/// 줄기와 촉 사이가 벌어져 보이지 않게 겹치는 길이
const OVERLAP: f32 = 1.0;

struct Shape {
    stem: &'static [Point],
    tip: Point,
}

const fn at(x: f32, y: f32) -> Point {
    Point::new(x, y)
}

const ALONE_UTURN: Shape = Shape {
    stem: &[
        at(0.4, 1.0),
        at(0.4, -0.3),
        at(0.3, -0.56),
        at(0.0, -0.68),
        at(-0.3, -0.56),
        at(-0.4, -0.3),
        at(-0.4, 0.06),
    ],
    tip: at(-0.4, 0.58),
};
const ALONE_STRAIGHT: Shape = Shape { stem: &[at(0.0, 1.0), at(0.0, -0.42)], tip: at(0.0, -1.0) };
const ALONE_HALF: Shape =
    Shape { stem: &[at(0.0, 1.0), at(0.0, 0.34), at(0.36, -0.28)], tip: at(0.66, -0.8) };
const ALONE_SIDE: Shape = Shape {
    stem: &[at(0.0, 1.0), at(0.0, 0.1), at(0.05, -0.06), at(0.2, -0.12), at(0.34, -0.12)],
    tip: at(0.88, -0.12),
};
// 직진과 함께일 때는 곁가지를 직진 촉 아래로 내려 서로 붙지 않게 한다.
const BESIDE_HALF: Shape =
    Shape { stem: &[at(0.0, 1.0), at(0.0, 0.52), at(0.52, 0.02)], tip: at(0.92, -0.36) };
const BESIDE_SIDE: Shape =
    Shape { stem: &[at(0.0, 1.0), at(0.0, 0.16), at(0.42, 0.16)], tip: at(0.94, 0.16) };
// 유턴과 좌회전이 함께면 한 줄기에서 위는 좌회전, 아래는 유턴이다.
const PAIRED_UTURN: Shape =
    Shape { stem: &[at(0.48, 0.08), at(-0.3, 0.08), at(-0.3, 0.4)], tip: at(-0.3, 0.94) };
const PAIRED_LEFT: Shape =
    Shape { stem: &[at(0.48, 1.0), at(0.48, -0.56), at(-0.02, -0.56)], tip: at(-0.56, -0.56) };

/// 방향 하나의 모양과 좌우(-1 이면 뒤집는다).
fn shape(code: i32, way: i32) -> (&'static Shape, f32) {
    let beside = code & STRAIGHT != 0;
    match way {
        UTURN if code == UTURN_AND_LEFT => (&PAIRED_UTURN, 1.0),
        LEFT if code == UTURN_AND_LEFT => (&PAIRED_LEFT, 1.0),
        UTURN => (&ALONE_UTURN, 1.0),
        STRAIGHT => (&ALONE_STRAIGHT, 1.0),
        HALF_LEFT | HALF_RIGHT => {
            (if beside { &BESIDE_HALF } else { &ALONE_HALF }, if way == HALF_LEFT { -1.0 } else { 1.0 })
        }
        _ => (if beside { &BESIDE_SIDE } else { &ALONE_SIDE }, if way == LEFT { -1.0 } else { 1.0 }),
    }
}

/// 한쪽으로만 꺾이는 화살표는 줄기를 반대쪽으로 밀어 칸 가운데에 온다.
fn shift(code: i32) -> f32 {
    match (code & LEFTWARD != 0, code & RIGHTWARD != 0) {
        _ if code == UTURN || code == UTURN_AND_LEFT => 0.0,
        (true, false) => 0.24,
        (false, true) => -0.24,
        _ => 0.0,
    }
}

/// 아는 방향만으로 이루어진 값인지.
pub(super) fn is_known(code: i32) -> bool {
    (1..=0x3f).contains(&code)
}

pub(super) fn draw(p: &mut Painter<'_>, code: i32, center: Point, height: f32, color: Rgba) {
    let unit = height / 2.0;
    if !is_known(code) {
        // 방향을 모르는 차로는 짧은 가로줄로 남긴다.
        p.icon(center, color, None, |icon| {
            icon.stroke(unit * 0.2, Cap::Round, |path| {
                path.move_to(unit * -0.2, 0.0);
                path.line_to(unit * 0.2, 0.0);
            });
        });
        return;
    }
    p.icon(center, color, None, |icon| {
        for way in EVERY.into_iter().filter(|way| code & way != 0) {
            trace_way(icon, code, way, unit);
        }
    });
}

fn trace_way(icon: &mut IconBuilder<'_>, code: i32, way: i32, unit: f32) {
    let (shape, side) = shape(code, way);
    let several = code.count_ones() > 1;
    let both_sides = code & LEFTWARD != 0 && code & RIGHTWARD != 0;
    let reach = if both_sides { 0.86 } else { 1.0 };
    let place = |at: Point, reach: f32| Point::new((shift(code) + at.x * side * reach) * unit, at.y * unit);
    let [.., before, end] = shape.stem else { return };
    let (before, end) = (place(*before, 1.0), place(*end, 1.0));
    let tip = place(shape.tip, reach);
    let along = |from: Point, to: Point| (to - from).unit().unwrap_or_default();
    let joined = end + along(before, end) * OVERLAP;
    let half = along(end, tip).turned() * (unit * if several { 0.32 } else { 0.4 });

    icon.stroke(unit * if several { 0.25 } else { 0.3 }, Cap::Butt, |path| {
        for (i, point) in shape.stem.iter().enumerate() {
            let point = place(*point, 1.0);
            if i == 0 { path.move_to(point.x, point.y) } else { path.line_to(point.x, point.y) }
        }
        path.line_to(joined.x, joined.y);
    });
    let head = |path: &mut IconBuilder<'_>| {
        path.move_to(tip.x, tip.y);
        path.line_to(end.x + half.x, end.y + half.y);
        path.line_to(end.x - half.x, end.y - half.y);
        path.close();
    };
    icon.fill(head);
    icon.stroke(TIP_EDGE, Cap::Butt, head);
}

#[cfg(test)]
mod tests {
    use super::*;
    use scene::{Item, PathOp, Scene};

    fn drawn(code: i32) -> Scene {
        let mut scene = Scene::default();
        draw(&mut Painter::new(&mut scene), code, Point::new(50.0, 50.0), 100.0, Rgba::hex(0xffffff));
        scene
    }

    /// 그림이 좌우로 얼마나 뻗는지.
    fn reach(scene: &Scene) -> (f32, f32) {
        let xs = scene.icon_ops.iter().filter_map(|op| match op {
            PathOp::Move(p) | PathOp::Line(p) => Some(p.x),
            _ => None,
        });
        xs.fold((f32::MAX, f32::MIN), |(low, high), x| (low.min(x), high.max(x)))
    }

    #[test]
    fn left_mirrors_right() {
        for (left, right) in [(LEFT, RIGHT), (HALF_LEFT, HALF_RIGHT), (STRAIGHT | LEFT, STRAIGHT | RIGHT)] {
            let ((a, b), (c, d)) = (reach(&drawn(left)), reach(&drawn(right)));
            assert!((a + d).abs() < 1e-3 && (b + c).abs() < 1e-3, "{left} {right}");
        }
    }

    #[test]
    fn every_direction_of_a_lane_is_drawn() {
        // 방향마다 줄기, 촉, 촉 둘레 세 조각이다.
        for code in 1..=0x3f_i32 {
            assert_eq!(drawn(code).icon_parts.len(), code.count_ones() as usize * 3, "{code}");
        }
    }

    #[test]
    fn an_unknown_code_is_a_short_dash() {
        for code in [-1, 0, 0x40, 0x48] {
            let scene = drawn(code);
            assert!(matches!(&scene.items[..], [Item::Icon(_)]) && scene.icon_ops.len() == 2, "{code}");
            assert_eq!(reach(&scene), (-10.0, 10.0));
        }
    }
}
