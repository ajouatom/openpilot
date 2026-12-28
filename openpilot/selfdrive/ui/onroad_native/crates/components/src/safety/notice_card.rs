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
    let p = &mut p.faded(pose.alpha);

    let body: Rgba = t.body.mix(t.danger, pose.danger).alpha(lerp(t.body_alpha, t.danger_alpha, pose.danger));
    let radius = t.radius.min(area.h / 2.0);
    // canvas 의 그림자는 그리는 것만큼 옅어진다.
    p.soft_shadow(area, radius, t.shadow_y, t.shadow_blur, color::SCRIM.alpha(t.shadow_alpha * body.a));
    p.fill_rounded(area, radius, body);
    let rim = t.rim.alpha(ui.night(t.rim_alpha, t.night_rim_alpha));
    p.stroke_rounded(area, radius, t.rim_width, rim);

    let p = &mut p.faded(pose.ink);
    // 꺾쇠는 가려는 쪽에 붙는다.
    let way = if card.figure() == Some(CardFigure::Right) { -1.0 } else { 1.0 };
    let middle = area.center();
    if let Some(figure) = card.figure() {
        let from_middle = (card.inner - card.picture) / 2.0;
        let at = Point::new(middle.x - way * from_middle, middle.y);
        figures::draw(p, figure, at, card.picture / 2.0, ui.ink(card.color()));
    }
    let x = middle.x + way * card.side / 2.0;
    let mut top = middle.y - card.tall / 2.0;
    for line in &card.lines {
        let height = line.size * t.line;
        let look = Look { weight: line.weight, ..Look::text(line.size, line.color) };
        let y = top + height / 2.0 + line.size * TO_BASELINE;
        // 숫자의 폭이 바뀌어도 앞 글자가 밀리지 않게 왼쪽을 붙인다.
        ui.text(p, &line.text, x - line.width / 2.0, y, look.plain());
        top += height;
    }
}
