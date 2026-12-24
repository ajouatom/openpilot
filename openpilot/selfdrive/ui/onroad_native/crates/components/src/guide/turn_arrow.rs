//! 회전 안내 그림. 좌표는 그림 크기를 1 로 본 값이고 왼쪽 화살표는 오른쪽 것을 뒤집어 쓴다.

use core::f32::consts::PI;

use scene::{Cap, IconBuilder, Painter, Point, Rgba, Under};

use crate::tokens::font::weight;
use crate::{Look, Ui, Words};

const TOLLGATE: i32 = 6;
const DESTINATION: i32 = 8;

struct Arrow {
    line: Line,
    tip: Point,
    /// 촉이 향하는 방향
    toward: Point,
    /// 촉의 길이와 반폭
    head: (f32, f32),
}

enum Line {
    Bent(&'static [Point]),
    /// 되돌아 내려오는 유턴
    Uturn,
}

const fn at(x: f32, y: f32) -> Point {
    Point::new(x, y)
}

const TURN: Arrow = Arrow {
    line: Line::Bent(&[at(-0.28, 0.46), at(-0.28, 0.04), at(-0.245, -0.045), at(-0.16, -0.08), at(0.08, -0.08)]),
    tip: at(0.42, -0.08),
    toward: at(1.0, 0.0),
    head: (0.4, 0.3),
};
/// 옆으로 비켜 그대로 나아간다. 꺾는 회전과 한눈에 갈리게 촉이 위를 본다
const LANE: Arrow = Arrow {
    line: Line::Bent(&[at(-0.24, 0.46), at(-0.24, 0.24), at(0.1, 0.0), at(0.1, -0.18)]),
    tip: at(0.1, -0.5),
    toward: at(0.0, -1.0),
    head: (0.38, 0.29),
};
const UTURN: Arrow =
    Arrow { line: Line::Uturn, tip: at(-0.22, 0.46), toward: at(0.0, 1.0), head: (0.34, 0.27) };

/// 그림 크기 대비 줄기 굵기. 멀리서도 방향이 먼저 읽히게 도로 표지만큼 굵다
const STEM: f32 = 0.2;

/// 회전 번호의 화살표와 좌우(-1 이면 뒤집는다).
fn arrow(turn: i32) -> Option<(&'static Arrow, f32)> {
    match turn {
        1 => Some((&TURN, -1.0)),
        2 => Some((&TURN, 1.0)),
        3 => Some((&LANE, -1.0)),
        4 => Some((&LANE, 1.0)),
        7 => Some((&UTURN, 1.0)),
        _ => None,
    }
}

/// 화살표가 없을 때 적는 글자. 회전교차로처럼 방향을 모르는 번호는 직진으로 보이지 않게
/// 기존 UI 처럼 감속한다는 것만 알린다.
fn word(turn: i32, words: &Words) -> &'static str {
    match turn {
        TOLLGATE => "TG",
        DESTINATION => words.destination,
        _ => words.slow,
    }
}

/// 화살표 대신 적는 글자의 크기와 넘지 않을 폭.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct WordFit {
    pub size: f32,
    pub width: f32,
}

pub(super) fn draw(
    ui: &Ui<'_>,
    p: &mut Painter<'_>,
    turn: i32,
    center: Point,
    size: f32,
    color: Rgba,
    fit: WordFit,
) {
    if turn <= 0 {
        return;
    }
    let Some((arrow, side)) = arrow(turn) else {
        let word = word(turn, ui.words);
        let size = fit.size * (fit.width / ui.text_width(word, fit.size, weight::VALUE)).min(1.0);
        ui.text(p, word, center.x, center.y + size * 0.35, Look::value(size, color).centered());
        return;
    };
    // 그림에는 외곽선만 두르고 그림자는 드리우지 않는다.
    let under = Under { shadow_alpha: 0.0, ..ui.under(size) };
    p.icon(center, ui.ink(color), Some(under), |icon| trace(icon, arrow, side, size));
}

fn trace(icon: &mut IconBuilder<'_>, arrow: &Arrow, side: f32, size: f32) {
    icon.stroke(size * STEM, Cap::Butt, |path| match arrow.line {
        Line::Bent(points) => {
            for (i, point) in points.iter().enumerate() {
                let (x, y) = (point.x * side * size, point.y * size);
                if i == 0 { path.move_to(x, y) } else { path.line_to(x, y) }
            }
        }
        Line::Uturn => {
            path.move_to(0.3 * size, 0.46 * size);
            path.arc(0.04 * size, -0.12 * size, 0.26 * size, 0.0, -PI);
            path.line_to(-0.22 * size, 0.18 * size);
        }
    });
    let place = |at: Point| Point::new(at.x * side, at.y) * size;
    let (length, half) = arrow.head;
    let tip = place(arrow.tip);
    let base = tip - place(arrow.toward) * length;
    let across = place(arrow.toward).turned() * half;
    icon.fill(|path| {
        path.move_to(tip.x, tip.y);
        path.line_to(base.x + across.x, base.y + across.y);
        path.line_to(base.x - across.x, base.y - across.y);
        path.close();
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tollgate_and_destination_are_words() {
        let words = |turn| ["ko", "en", "zh"].map(|language| word(turn, Words::for_language(language)));
        assert_eq!(words(TOLLGATE), ["TG"; 3]);
        assert_eq!(words(DESTINATION), ["도착", "DEST", "到达"]);
    }

    #[test]
    fn left_and_right_never_swap() {
        for (turn, side) in [(1, -1.0), (2, 1.0), (3, -1.0), (4, 1.0)] {
            assert_eq!(arrow(turn).unwrap().1, side, "{turn}");
        }
    }

    #[test]
    fn an_unknown_turn_is_never_an_arrow() {
        for turn in [5, 9, 50] {
            assert!(arrow(turn).is_none(), "{turn}");
            assert_eq!(word(turn, Words::for_language("ko")), "감속");
        }
    }
}
