//! DM 과 알림 카드가 함께 쓰는 그림. 같은 뜻은 어디서나 같은 그림이다. 원점은 그림 가운데, `r`은 반지름이다.

use core::f32::consts::{PI, TAU};

use scene::{Cap, IconBuilder, Painter, Point, Rgba};

/// 말이 달라도 뜻을 알 수 있게 카드에 붙이는 그림.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CardFigure {
    Info,
    /// 켤 수 없음
    No,
    Warn,
    /// 앞을 보지 않음
    Eye,
    /// 핸들을 잡아야 함
    Wheel,
    Left,
    Right,
}

/// 카드 그림의 선 굵기. DM 그림과 같다
const LINE: f32 = 0.2;

pub fn draw(p: &mut Painter<'_>, figure: CardFigure, at: Point, r: f32, color: Rgba) {
    // 납작한 눈은 속눈썹까지 넣은 가운데에 맞춘다.
    let lift = if figure == CardFigure::Eye { r * 0.3 } else { 0.0 };
    // 구운 그림은 px 격자에 놓인다.
    let at = Point::new(at.x.round(), (at.y - lift).round());
    p.icon(at, color, None, |icon| match figure {
        CardFigure::Info => {
            trace_ring(icon, r);
            trace_line(icon, r * LINE, [(0.0, -r * 0.04), (0.0, r * 0.38)]);
            icon.fill(|path| path.circle(0.0, -r * 0.37, r * 0.13));
        }
        CardFigure::No => {
            trace_ring(icon, r);
            trace_line(icon, r * LINE, [(-r * 0.54, -r * 0.54), (r * 0.54, r * 0.54)]);
        }
        CardFigure::Warn => {
            icon.stroke(r * LINE, Cap::Round, |path| {
                path.move_to(0.0, -r * 0.8);
                path.line_to(r * 0.88, r * 0.74);
                path.line_to(-r * 0.88, r * 0.74);
                path.close();
            });
            trace_line(icon, r * LINE, [(0.0, -r * 0.22), (0.0, r * 0.2)]);
            icon.fill(|path| path.circle(0.0, r * 0.49, r * 0.12));
        }
        CardFigure::Eye => trace_closed_eye(icon, r * 1.15, 0.0),
        CardFigure::Wheel => {
            trace_wheel(icon, r, 0.0);
            trace_hands(icon, r, 0.0);
        }
        CardFigure::Left => trace_chevron(icon, r, -1.0),
        CardFigure::Right => trace_chevron(icon, r, 1.0),
    });
}

fn trace_ring(icon: &mut IconBuilder<'_>, r: f32) {
    icon.stroke(r * LINE, Cap::Round, |path| path.circle(0.0, 0.0, r * 0.8));
}

fn trace_line(icon: &mut IconBuilder<'_>, width: f32, [from, to]: [(f32, f32); 2]) {
    icon.stroke(width, Cap::Round, |path| {
        path.move_to(from.0, from.1);
        path.line_to(to.0, to.1);
    });
}

fn trace_chevron(icon: &mut IconBuilder<'_>, r: f32, way: f32) {
    icon.stroke(r * 0.26, Cap::Round, |path| {
        path.move_to(-way * r * 0.26, -r * 0.6);
        path.line_to(way * r * 0.34, 0.0);
        path.line_to(-way * r * 0.26, r * 0.6);
    });
}

/// 핸들 테두리와 살. `grow`는 외곽선으로 깔 때 사방으로 넓히는 폭이다.
pub(super) fn trace_wheel(icon: &mut IconBuilder<'_>, r: f32, grow: f32) {
    icon.stroke(r * 0.22 + grow * 2.0, Cap::Round, |path| path.circle(0.0, 0.0, r * 0.7));
    icon.stroke(r * 0.18 + grow * 2.0, Cap::Round, |path| {
        path.move_to(-r * 0.66, r * 0.02);
        path.line_to(r * 0.66, r * 0.02);
        path.move_to(0.0, 0.0);
        path.line_to(0.0, r * 0.66);
    });
    icon.fill(|path| path.circle(0.0, r * 0.02, r * 0.22 + grow));
}

pub(super) fn trace_hands(icon: &mut IconBuilder<'_>, r: f32, grow: f32) {
    for side in [PI, TAU] {
        icon.stroke(r * 0.36 + grow * 2.0, Cap::Round, |path| {
            path.arc(0.0, 0.0, r * 0.72, side - 0.3, 0.6);
        });
    }
}

/// 감긴 눈꺼풀과 속눈썹 세 가닥.
pub(super) fn trace_closed_eye(icon: &mut IconBuilder<'_>, r: f32, grow: f32) {
    const LASHES: [[f32; 4]; 3] =
        [[-0.58, 0.22, -0.78, 0.52], [0.0, 0.32, 0.0, 0.68], [0.58, 0.22, 0.78, 0.52]];
    icon.stroke(r * 0.2 + grow * 2.0, Cap::Round, |path| {
        path.move_to(-r * 0.9, -r * 0.12);
        path.quad_to(0.0, r * 0.66, r * 0.9, -r * 0.12);
    });
    for [x, y, to_x, to_y] in LASHES {
        icon.stroke(r * 0.17 + grow * 2.0, Cap::Round, |path| {
            path.move_to(r * x, r * y);
            path.line_to(r * to_x, r * to_y);
        });
    }
}
