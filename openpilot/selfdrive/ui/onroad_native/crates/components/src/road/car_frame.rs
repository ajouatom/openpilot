//! 차를 감싸는 네 변짜리 테두리. 앞차와 앞앞차가 함께 쓴다.

use core::f32::consts::FRAC_1_SQRT_2;

use arrayvec::ArrayVec;
use scene::{Painter, Point, Rect, Rgba, Ribbon, StrokeStyle};

use super::band;
use crate::lerp;

/// 가까운 쪽(아래)에서 먼 쪽(위)으로 옅어지는 진하기.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Fade {
    pub near: f32,
    pub mid: f32,
    /// 가운데 진하기가 놓이는 높이 0 ~ 1
    pub mid_at: f32,
    pub far: f32,
}

impl Fade {
    fn at(&self, u: f32) -> f32 {
        if u < self.mid_at {
            lerp(self.near, self.mid, u.max(0.0) / self.mid_at)
        } else {
            lerp(self.mid, self.far, (u.min(1.0) - self.mid_at) / (1.0 - self.mid_at))
        }
    }
}

/// 테두리가 드리우는 그림자. canvas 처럼 화면 px 이고 도로 배율을 따르지 않는다.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Shadow {
    pub color: Rgba,
    pub blur: f32,
    pub shift: f32,
}

/// 네 변 안쪽에 깔리는 옅은 색.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Inside {
    pub color: Rgba,
    /// 아래 0, 위 1 인 자리와 그 진하기
    pub stops: [(f32, f32); 4],
}

/// 테두리 둘레의 옅은 빛. 테두리 밑에 한 겹 더 그은 선이 바깥으로 번진다.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Halo {
    pub width: f32,
    /// 선의 진하기
    pub line: f32,
    /// 선에서 번지는 빛의 비율
    pub glow: f32,
    /// canvas 의 shadowBlur 처럼 화면 px 다
    pub blur: f32,
}

/// 아래 변의 모양.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Bottom {
    Plain,
    /// 아래 변 위에 겹친 굵은 선
    Bar(f32),
    /// 숫자가 들어갈 폭만큼 가운데를 비우고 어두운 선을 밑에 깐다
    Slot {
        width: f32,
        under: Rgba,
        grow: f32,
    },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct CarFrame {
    pub rect: Rect,
    /// 테두리 아래쪽과 위쪽의 색
    pub color: Rgba,
    pub light: Rgba,
    pub stroke: f32,
    pub radius: f32,
    pub inside: Inside,
    pub ink: Fade,
    pub halo: Option<Halo>,
    pub shadow: Shadow,
    pub bottom: Bottom,
}

/// 모서리 하나를 나누는 수
const CORNER_STEPS: usize = 8;
/// 그림자가 이 표준편차 밖에서는 보이지 않는다
const SHADOW_REACH: f32 = 2.6;
/// 끊긴 끝 밖으로 그림자를 나누는 수
const TAIL: usize = 4;
const SHADOW_COLUMNS: [f32; 11] = [0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0];
const HALO_COLUMNS: [f32; 7] = [0.0, 0.18, 0.34, 0.5, 0.66, 0.82, 1.0];

/// 모서리가 휘는 정도. 원본 canvas 의 `arcTo`와 `quadraticCurveTo`다.
#[derive(Clone, Copy)]
enum Bend {
    Arc,
    Quad,
}

/// 테두리 가운데 선 위의 점과 안쪽 방향.
#[derive(Clone, Copy)]
struct Spine {
    at: Point,
    inward: Point,
}

const MAX_SPINES: usize = (CORNER_STEPS + 1) * 4 + 4;
type Outline = ArrayVec<Spine, MAX_SPINES>;

fn push_corner(out: &mut Outline, from: Point, via: Point, to: Point, bend: Bend) {
    // 유리 2차 곡선은 가운데 무게만 바꿔 정확한 원호도 된다.
    let weight = match bend {
        Bend::Arc => FRAC_1_SQRT_2,
        Bend::Quad => 1.0,
    };
    for i in 0..=CORNER_STEPS {
        let t = i as f32 / CORNER_STEPS as f32;
        let (a, b, c) = ((1.0 - t).powi(2), t * (1.0 - t), t * t);
        let at = (from * a + via * (2.0 * weight * b) + to * c) * (1.0 / (a + 2.0 * weight * b + c));
        let along = (via - from) * (weight * a) + (to - from) * b + (to - via) * (weight * c);
        out.push(Spine { at, inward: along.unit().unwrap_or_default().turned() });
    }
}

impl CarFrame {
    fn height_share(&self, y: f32) -> f32 {
        (self.rect.bottom() - y) / self.rect.h
    }

    fn ink_at(&self, y: f32) -> f32 {
        self.ink.at(self.height_share(y))
    }

    /// 아래 변에서 시작해 왼쪽·위·오른쪽을 돌아 아래 변으로 온다. 이어진 테두리면 참을 함께 준다.
    fn outline(&self) -> (Outline, bool) {
        let Rect { x: left, y: top, w, h } = self.rect;
        let (right, bottom, middle) = (left + w, top + h, left + w / 2.0);
        let (slot, r, bend) = match self.bottom {
            Bottom::Slot { width, .. } => (width / 2.0, self.radius.min(w * 0.2), Bend::Arc),
            Bottom::Plain | Bottom::Bar(_) => (0.0, self.radius.min(w / 2.0).min(h / 2.0), Bend::Quad),
        };
        let closed = slot < 1.0;
        // 비운 폭이 박스보다 넓어지는 순간에도 모서리는 남긴다.
        let slot = if closed { 0.0 } else { slot.min(w / 2.0 - r) };
        let p = Point::new;
        let up = p(0.0, -1.0);
        let knot = bottom - h * self.ink.mid_at;
        let mut out = Outline::new();
        out.push(Spine { at: p(middle - slot, bottom), inward: up });
        push_corner(&mut out, p(left + r, bottom), p(left, bottom), p(left, bottom - r), bend);
        out.push(Spine { at: p(left, knot), inward: p(1.0, 0.0) });
        push_corner(&mut out, p(left, top + r), p(left, top), p(left + r, top), bend);
        push_corner(&mut out, p(right - r, top), p(right, top), p(right, top + r), bend);
        out.push(Spine { at: p(right, knot), inward: p(-1.0, 0.0) });
        push_corner(&mut out, p(right, bottom - r), p(right, bottom), p(right - r, bottom), bend);
        if !closed {
            out.push(Spine { at: p(middle + slot, bottom), inward: up });
        }
        (out, closed)
    }

    fn color_at(&self, y: f32) -> Rgba {
        self.color.mix(self.light, self.height_share(y).clamp(0.0, 1.0)).alpha(self.ink_at(y))
    }

    fn draw_inside(&self, p: &mut Painter<'_>) {
        let Rect { x: left, y: top, w, h } = self.rect;
        let (bottom, r) = (top + h, self.radius.min(w / 2.0).min(h / 2.0));
        let mut side = Outline::new();
        let at = Point::new;
        push_corner(&mut side, at(left + r, top), at(left, top), at(left, top + r), Bend::Quad);
        push_corner(&mut side, at(left, bottom - r), at(left, bottom), at(left + r, bottom), Bend::Quad);
        let mirrored = |point: Point| Point::new(left * 2.0 + w - point.x, point.y);
        let rows: ArrayVec<[Point; 2], MAX_SPINES> =
            side.iter().map(|spine| [spine.at, mirrored(spine.at)]).collect();
        let fade = band::Fade { near: bottom, far: top, stops: self.inside.stops };
        let rows = fade.split(&rows);
        p.even_ribbon(Ribbon::new(&rows), |row| self.inside.color.alpha(fade.at(rows[row][0].y)));
    }

    /// 아래 변을 비웠어도 빛은 끊기지 않고 한 바퀴 돈다.
    fn draw_halo(&self, halo: &Halo, p: &mut Painter<'_>) {
        let bottom = match self.bottom {
            Bottom::Slot { under, grow, .. } => Bottom::Slot { width: 0.0, under, grow },
            other => other,
        };
        let (outline, _) = Self { bottom, ..*self }.outline();
        let sigma = halo.blur / 2.0 / p.transform().scale;
        let reach = (halo.width / 2.0 + sigma * SHADOW_REACH).min(self.radius);
        let rows: ArrayVec<[Point; 2], MAX_SPINES> = outline
            .iter()
            .map(|Spine { at, inward }| [*at - *inward * reach, *at + *inward * reach])
            .collect();
        let glow = HALO_COLUMNS.map(|u| {
            let far = (u - 0.5).abs() * 2.0 * reach;
            self.color.alpha(halo.line * halo.glow * blurred(far, halo.width, sigma))
        });
        let ribbon = Ribbon::new(&rows).columns(&HALO_COLUMNS).sides(false, false).closed();
        p.ribbon(ribbon, |at| glow[at.column]);
        let points: ArrayVec<Point, MAX_SPINES> = outline.iter().map(|spine| spine.at).collect();
        p.stroke(&points, StrokeStyle::round(halo.width).closed(), |_| self.color.alpha(halo.line));
    }

    /// 테두리 선만의 그림자. 안쪽을 채우지 않아 차가 어두워지지 않는다.
    fn draw_shadow(&self, outline: &Outline, closed: bool, p: &mut Painter<'_>) {
        let scale = p.transform().scale;
        let sigma = self.shadow.blur / 2.0 / scale;
        let shift = Point::new(0.0, self.shadow.shift / scale);
        let (under_width, under_alpha) = match self.bottom {
            Bottom::Slot { under, grow, .. } => (self.stroke + grow, under.a),
            Bottom::Plain | Bottom::Bar(_) => (self.stroke, 0.0),
        };
        let reach = (under_width / 2.0 + sigma * SHADOW_REACH).min(self.radius);

        let mut rows = ArrayVec::<[Point; 2], { MAX_SPINES + TAIL * 2 }>::new();
        // 줄마다 그 자리 선의 진하기와 끊긴 끝에서 벗어난 정도 0 ~ TAIL
        let mut spots = ArrayVec::<(f32, usize), { MAX_SPINES + TAIL * 2 }>::new();
        let tail = |k: usize| reach * k as f32 / TAIL as f32;
        let mut push = |spine: &Spine, outward: f32, k: usize| {
            let at = spine.at + shift + Point::new(outward * tail(k), 0.0);
            rows.push([at - spine.inward * reach, at + spine.inward * reach]);
            spots.push((self.ink_at(spine.at.y), k));
        };
        let ends = outline.first().zip(outline.last()).filter(|_| !closed);
        if let Some((first, _)) = ends {
            (1..=TAIL).rev().for_each(|k| push(first, 1.0, k));
        }
        outline.iter().for_each(|spine| push(spine, 0.0, 0));
        if let Some((_, last)) = ends {
            (1..=TAIL).for_each(|k| push(last, -1.0, k));
        }

        let ribbon = Ribbon::new(&rows).columns(&SHADOW_COLUMNS).sides(false, false).ends(false, false);
        let ribbon = if closed { ribbon.closed() } else { ribbon };
        let dark = self.shadow.color;
        // 흐림은 선에서 떨어진 거리에만 달려 있어 줄마다 다시 셈하지 않는다.
        let used = if closed { 0..1 } else { 0..TAIL + 1 };
        let blurs: ArrayVec<[(f32, f32); SHADOW_COLUMNS.len()], { TAIL + 1 }> = used
            .map(|k| {
                SHADOW_COLUMNS.map(|u| {
                    let far = Point::new(tail(k), (u - 0.5) * 2.0 * reach).length();
                    let under = if under_alpha > 0.0 { blurred(far, under_width, sigma) } else { 0.0 };
                    (blurred(far, self.stroke, sigma), dark.a * under_alpha * under)
                })
            })
            .collect();
        p.ribbon(ribbon, |at| {
            let (ink, tail) = spots[at.row];
            let (blur, under) = blurs[tail][at.column];
            dark.alpha(1.0 - (1.0 - dark.a * ink * blur) * (1.0 - under))
        });
    }

    pub fn draw(&self, p: &mut Painter<'_>) {
        self.draw_inside(p);
        if let Some(halo) = &self.halo {
            self.draw_halo(halo, p);
        }
        let (outline, closed) = self.outline();
        self.draw_shadow(&outline, closed, p);
        let points: ArrayVec<Point, MAX_SPINES> = outline.iter().map(|spine| spine.at).collect();
        let style = |width: f32| {
            let style = StrokeStyle::round(width);
            if closed { style.closed() } else { style }
        };
        if let Bottom::Slot { under, grow, .. } = self.bottom {
            p.stroke(&points, style(self.stroke + grow), |_| under);
        }
        p.stroke(&points, style(self.stroke), |at| self.color_at(at.y));
        if let Bottom::Bar(thick) = self.bottom {
            self.draw_bar(thick, p);
        }
    }

    fn draw_bar(&self, thick: f32, p: &mut Painter<'_>) {
        let (w, center) = (self.rect.w, self.rect.center().x);
        let half = ((w * 0.74).max(w - self.radius * 2.2) - thick) / 2.0;
        let ends = [center - half, center + half].map(|x| Point::new(x, self.rect.bottom()));
        p.stroke(&ends, StrokeStyle::round(thick), |_| self.color.alpha(0.98));
    }
}

/// 폭이 `width`인 선을 흐리게 했을 때 가운데에서 `far` 떨어진 곳의 진하기.
fn blurred(far: f32, width: f32, sigma: f32) -> f32 {
    // 정규분포의 누적값과 0.01 안에서 같은 로지스틱 곡선
    let below = |z: f32| 1.0 / (1.0 + (-1.702 * z).exp());
    below((far + width / 2.0) / sigma) - below((far - width / 2.0) / sigma)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(bottom: Bottom) -> CarFrame {
        let fade = Fade { near: 1.0, mid: 0.5, mid_at: 0.5, far: 0.0 };
        CarFrame {
            rect: Rect::new(100.0, 100.0, 300.0, 200.0),
            color: Rgba::hex(0xffffff),
            light: Rgba::hex(0),
            stroke: 6.0,
            radius: 20.0,
            inside: Inside { color: Rgba::hex(0), stops: [(0.0, 0.2), (0.4, 0.1), (0.6, 0.1), (1.0, 0.2)] },
            ink: fade,
            halo: None,
            shadow: Shadow { color: Rgba::hex(0), blur: 8.0, shift: 2.0 },
            bottom,
        }
    }

    fn slot(width: f32) -> Bottom {
        Bottom::Slot { width, under: Rgba::hex(0), grow: 5.0 }
    }

    #[test]
    fn a_slot_opens_the_bottom_edge() {
        let (outline, closed) = frame(slot(120.0)).outline();
        assert!(!closed);
        assert_eq!(outline[0].at, Point::new(190.0, 300.0));
        assert_eq!(outline[outline.len() - 1].at, Point::new(310.0, 300.0));
        assert!(frame(slot(0.0)).outline().1);
        assert!(frame(Bottom::Plain).outline().1);
    }

    #[test]
    fn a_slot_wider_than_the_box_keeps_the_corners() {
        let (outline, _) = frame(slot(900.0)).outline();
        assert_eq!(outline[0].at.x, 120.0);
    }

    #[test]
    fn inward_always_points_into_the_box() {
        for bottom in [Bottom::Plain, slot(120.0)] {
            let frame = frame(bottom);
            for spine in frame.outline().0 {
                let inner = spine.at + spine.inward * 4.0;
                let Rect { x, y, .. } = frame.rect;
                assert!(inner.x > x && inner.x < frame.rect.right());
                assert!(inner.y > y && inner.y < frame.rect.bottom());
            }
        }
    }

    #[test]
    fn the_line_changes_color_from_the_bottom_to_the_top() {
        let frame = frame(Bottom::Plain);
        let ink = [300.0, 200.0, 100.0].map(|y| frame.color_at(y)).map(|color| (color.r, color.a));
        assert_eq!(ink, [(1.0, 1.0), (0.5, 0.5), (0.0, 0.0)]);
    }

    #[test]
    fn arcs_keep_their_radius() {
        let mut out = Outline::new();
        let p = Point::new;
        push_corner(&mut out, p(20.0, 0.0), p(0.0, 0.0), p(0.0, 20.0), Bend::Arc);
        for spine in out {
            assert!(((spine.at - p(20.0, 20.0)).length() - 20.0).abs() < 1e-3);
        }
    }

    #[test]
    fn a_blurred_line_is_strongest_in_the_middle() {
        assert!(blurred(0.0, 40.0, 4.0) > 0.99);
        assert!((blurred(20.0, 40.0, 4.0) - 0.5).abs() < 0.01);
        assert!(blurred(20.0, 6.0, 4.0) < 0.01);
    }
}
