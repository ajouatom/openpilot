//! 알림 카드 한 장. 신호등과 같은 판에 그림과 글자를 올린다.

use scene::{Painter, Point, Rgba, Transform};

use super::figures::{self, CardFigure};
use crate::layout::{Card, Pose};
use crate::tokens::{color, notice_card};
use crate::{Look, Ui, lerp};

/// 줄 가운데에서 기준선까지. 글자 크기 대비
const TO_BASELINE: f32 = 0.364;

pub fn draw(ui: &Ui<'_>, card: &Card, pose: &Pose, p: &mut Painter<'_>) {
    let t = notice_card::get(ui.device);
    let area = pose.area;
    let up = (1.0 - pose.slide) * (area.bottom() + t.shadow_blur);
    let p = &mut p.transformed(Transform { dy: -up, ..Transform::default() });

    let plate = |danger: bool| if danger { (t.danger, t.danger_alpha) } else { (t.body, t.body_alpha) };
    let ((from, from_alpha), (to, to_alpha)) = (plate(pose.was_danger), plate(card.is_danger()));
    let body: Rgba = from.mix(to, pose.fresh).alpha(lerp(from_alpha, to_alpha, pose.fresh));
    let radius = t.radius.min(area.h / 2.0);
    // canvas 의 그림자는 그리는 것만큼 옅어진다.
    p.soft_shadow(area, radius, t.shadow_y, t.shadow_blur, color::SCRIM.alpha(t.shadow_alpha * body.a));
    p.fill_rounded(area, radius, body);
    p.stroke_rounded(area, radius, t.rim_width, t.rim.alpha(t.rim_alpha));

    let p = &mut p.faded(pose.ink);
    // 꺾쇠는 가려는 쪽에 붙는다.
    let way = if card.figure() == Some(CardFigure::Right) { -1.0 } else { 1.0 };
    let middle = area.center();
    if let Some(figure) = card.figure() {
        let from_middle = card.rect.w / 2.0 - card.pad - card.picture / 2.0;
        let at = Point::new(middle.x - way * from_middle, middle.y);
        figures::draw(p, figure, at, card.picture / 2.0, ui.ink(card.color()));
    }
    let x = middle.x + way * card.side / 2.0;
    let mut top = middle.y - card.tall / 2.0;
    for line in &card.lines {
        let height = line.size * t.line;
        let look = Look { weight: line.weight, ..Look::text(line.size, line.color) };
        let y = top + height / 2.0 + line.size * TO_BASELINE;
        ui.text(p, &line.text, x, y, look.centered().plain());
        top += height;
    }
}
