//! 정지 콘. 멈춰 있는 물체를 잡았을 때 그 자리에 받침 달린 콘을 세운다.

use core::f32::consts::PI;

use scene::{Painter, Point, Rect, Rgba, Ribbon};

use super::RoadScene;
use super::lead_place::bound;
use super::lead_tight::between_words;
use crate::tokens::path;
use crate::tokens::stop_cone::{self, Tokens};
use crate::{Ui, lerp, point_at, share};

// 콘 모양. 폭 1, 바닥 가운데가 원점인 비율이다.
/// 꼭대기 반폭
const TOP: f32 = 0.075;
/// 받침에 닿는 곳의 반폭
const FOOT: f32 = 0.33;
/// 몸통이 둥글게 보이는 정도 (반폭 대비)
const CURVE: f32 = 0.3;
/// 받침 두께
const PLATE: f32 = 0.13;
/// 흰 띠. 몸통 아래에서 위로
const BANDS: [[f32; 2]; 2] = [[0.2, 0.42], [0.6, 0.76]];

/// 둥근 변을 나누는 수
const ARC: usize = 28;
type ArcRows = [[Point; 2]; ARC + 1];

/// 왼쪽 끝에서 오른쪽 끝까지 반 바퀴 도는 줄들. `row`는 옆으로 -1 ~ 1, 불룩한 정도 0 ~ 1 을 받는다.
///
/// 양 끝이 부드럽게 사라지려면 첫 줄과 다음 줄이 1px 은 떨어져야 하므로 `half`(반폭 px)로 첫 각을 정한다.
fn arc_rows(half: f32, row: impl Fn(f32, f32) -> [Point; 2]) -> ArcRows {
    let tip = (1.0 - 1.0 / half.max(2.0)).acos();
    core::array::from_fn(|i| {
        let angle = match i {
            0 => PI,
            ARC => 0.0,
            _ => lerp(PI - tip, tip, (i - 1) as f32 / (ARC - 2) as f32),
        };
        row(angle.cos(), angle.sin())
    })
}

/// 원뿔의 몸통.
struct Body {
    x: f32,
    foot: f32,
    height: f32,
    width: f32,
}

impl Body {
    /// 아래 `from` ~ `to` 높이만큼. 위아래 변이 둥글게 휘어 원뿔로 보인다.
    fn slice(&self, [from, to]: [f32; 2]) -> ArcRows {
        let half = |u: f32| lerp(FOOT, TOP, u) * self.width;
        let y = |u: f32| self.foot - self.height * u;
        // 꼭대기만 위로 볼록하다.
        let bulge = if to == 1.0 { -CURVE } else { CURVE };
        arc_rows((half(from) + half(to)) / 2.0, |across, round| {
            [
                Point::new(self.x + half(to) * across, y(to) + half(to) * bulge * round),
                Point::new(self.x + half(from) * across, y(from) + half(from) * CURVE * round),
            ]
        })
    }

    /// 왼쪽은 밝고 오른쪽은 그늘진 면.
    fn light(&self, base: Rgba, x: f32, t: &Tokens) -> Rgba {
        let edge = t.shade.alpha(t.shade_alpha * 0.35);
        let bright = t.stripe.alpha(t.shine);
        let u = share(x, self.x - self.width * FOOT, self.x + self.width * FOOT);
        base.under(match u {
            _ if u < 0.3 => edge.mix(bright, u / 0.3),
            _ if u < 0.52 => bright.faded(1.0 - share(u, 0.3, 0.52)),
            _ => t.shade.alpha(t.shade_alpha * share(u, 0.53, 1.0)),
        })
    }

    fn paint(&self, part: [f32; 2], color: Rgba, t: &Tokens, p: &mut Painter<'_>) {
        let rows = self.slice(part);
        let ribbon = Ribbon::new(&rows).columns(&[0.0, 0.25, 0.5, 0.75, 1.0]);
        p.ribbon(ribbon, |at| self.light(color, at.point.x, t));
    }
}

/// `base`는 바닥 가운데, `w` × `h`는 받침까지 넣은 크기다.
fn draw_cone(base: Point, w: f32, h: f32, t: &Tokens, p: &mut Painter<'_>) {
    let Point { x, y } = base;
    let plate = w * PLATE;
    let shadow = arc_rows(w * 0.58, |across, round| {
        let (at, reach) = (x + w * 0.58 * across, plate * 0.75 * round);
        [Point::new(at, y - plate * 0.2 - reach), Point::new(at, y - plate * 0.2 + reach)]
    });
    p.ribbon(Ribbon::new(&shadow), |_| t.shade.alpha(t.contact_alpha));

    // 받침: 앞면과 뒤가 좁은 윗면
    let front = Rect::new(x - w / 2.0, y - plate, w, plate);
    p.fill_rounded(front, plate * 0.4, t.color.under(t.shade.alpha(t.shade_alpha)));
    let across = |half: f32, y: f32| [Point::new(x - w * half, y), Point::new(x + w * half, y)];
    let face = [across(0.4, y - plate * 1.9), across(0.49, y - plate * 0.75)];
    p.ribbon(Ribbon::new(&face), |_| t.color);

    let foot = y - plate * 1.15;
    let body = Body { x, foot, height: h - plate * 1.15 - TOP * w * CURVE, width: w };
    body.paint([0.0, 1.0], t.color, t, p);
    for band in BANDS {
        body.paint(band, t.stripe, t, p);
    }
}

/// 콘이 설 자리. 바닥 가운데와 받침 폭. 늘 3m 앞이라 바닥이 화면 아래로 나갈 수 있고, 그때는 아래 끝에 세운다.
fn place(ui: &Ui<'_>, scene: &RoadScene<'_>, distance: f32) -> Option<(Point, f32)> {
    let (t, view) = (stop_cone::get(ui.device), scene.view);
    let distance = distance.clamp(2.0, 30.0);
    let on_path = point_at(&scene.road.path, distance);
    let base = scene.projection.project(distance, on_path.y, on_path.z + path::get(ui.device).lift)?;
    let w = lerp(t.width, t.width_far, share(distance, t.near_at, t.far_at));
    let (top, bottom) = if ui.is_c3() { (180.0, 160.0) } else { (76.0, 48.0) };
    let lowest = (view.h - bottom).min(scene.picture().bottom());
    let base = Point::new(base.x.clamp(w, view.w - w), bound(base.y, top, lowest));
    // 좁은 화면에서는 속도와 회전 안내 사이에 세운다.
    let room = between_words(ui, scene).filter(|room| ui.is_tight() && base.y > room.y && room.w > w);
    let x = room.map_or(base.x, |room| bound(base.x, room.x + w / 2.0, room.right() - w / 2.0));
    Some((Point::new(x, base.y), w))
}

pub fn draw(ui: &Ui<'_>, scene: &mut RoadScene<'_>, p: &mut Painter<'_>) {
    let Some((base, w)) = scene.road.stop_object.and_then(|distance| place(ui, scene, distance)) else {
        return;
    };
    let t = stop_cone::get(ui.device);
    let h = w * t.ratio;
    scene.taken.add(Rect::new(base.x - w / 2.0, base.y - h, w, h));
    scene.cone = Some(Rect::new(base.x - w / 2.0 - 12.0, base.y - h, w + 24.0, h + 8.0));
    draw_cone(base, w, h, t, p);
}

#[cfg(test)]
mod tests {
    use super::*;

    const BODY: Body = Body { x: 50.0, foot: 100.0, height: 80.0, width: 100.0 };

    #[test]
    fn the_body_narrows_upward_and_bulges_at_both_ends() {
        let rows = BODY.slice([0.0, 1.0]);
        let [top, bottom] = rows[ARC / 2];
        assert!((top.y - (20.0 - 7.5 * CURVE)).abs() < 1e-3);
        assert!((bottom.y - (100.0 + 33.0 * CURVE)).abs() < 1e-3);
        assert!((rows[0][0].x - 42.5).abs() < 1e-3 && (rows[0][1].x - 17.0).abs() < 1e-3);
        // 흰 띠는 위아래 변이 나란히 아래로 휜다.
        let [side, middle] = [0, ARC / 2].map(|row| BODY.slice(BANDS[0])[row]);
        assert!(middle[0].y > side[0].y && middle[1].y > side[1].y);
    }

    #[test]
    fn light_falls_from_the_left() {
        let t = &stop_cone::C3;
        let brightness = |across: f32| {
            let color = BODY.light(t.color, 50.0 + 33.0 * across, t);
            color.r + color.g + color.b
        };
        assert!(brightness(-0.4) > brightness(0.05) && brightness(0.05) > brightness(0.9));
        assert!(brightness(-0.4) > brightness(-1.0));
    }
}
