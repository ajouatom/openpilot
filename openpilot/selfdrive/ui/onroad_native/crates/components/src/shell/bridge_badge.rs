//! B1/S3 장치가 이어져 있는지 알리는 작은 표. 장치를 등록했을 때만 보인다. `b1_badge.py`

use model::BridgeLink;
use scene::{Painter, Point, Rect, Rgba};

use super::Language;
use super::type_match::Line;
use crate::Ui;

const PLATE: Rgba = Rgba::hex(0x0A1219).alpha(220.0 / 255.0);
const INK: Rgba = Rgba::hex(0xffffff);
const SIZE_C3: f32 = 24.0;
const SIZE_C4: f32 = 16.0;
/// C3 에서 도로 화면 폭의 이만큼 자리에 가운데가 온다
const CENTER_C3: f32 = 0.72;
/// C4 에서는 제한속도와 DM 아래, 회전 안내 위. 기존 자리에는 이제 제한속도가 있다
const TOP_C4: f32 = 112.0;
const RIGHT_C4: f32 = 8.0;

// 글자 크기에 곱하는 값
const WIDTH: f32 = 8.0;
const HEIGHT: f32 = 1.55;
const TOP_C3: f32 = 0.55;
const ROUNDNESS: f32 = 0.7;
const DOT: (Point, f32) = (Point::new(0.62, 0.77), 0.19);
const TEXT: Point = Point::new(1.05, 0.24);

/// 문구와 점의 색. 문구는 번역하지 않는다.
fn resolve(link: BridgeLink) -> (&'static str, Rgba) {
    match link {
        BridgeLink::Updating => ("S3 · 업데이트", Rgba::hex(0x60DAF3)),
        BridgeLink::Offline => ("S3 · 연결 대기", Rgba::hex(0xAAB2BC)),
        BridgeLink::Auth => ("S3 · 인증 중", Rgba::hex(0xFFC559)),
        BridgeLink::Missing => ("S3 · CAN 대기", Rgba::hex(0xCA93FF)),
        BridgeLink::Ready | BridgeLink::Waiting => ("S3 · CAN 연결", Rgba::hex(0x60E8A2)),
        BridgeLink::Sending => ("S3 · 송신", Rgba::hex(0x60DAF3)),
        BridgeLink::DriverOverride => ("S3 · 레버 우선", Rgba::hex(0xFFC559)),
        BridgeLink::Error => ("S3 · CAN 오류", Rgba::hex(0xFC806E)),
    }
}

/// `road`는 도로 화면이 놓인 자리다. C3 에서 사이드바가 열리면 그만큼 오른쪽으로 좁아진다.
/// `cards`는 도로 화면에서 알림 카드가 덮은 자리다. 겹치면 자리를 내준다.
pub fn draw(ui: &Ui<'_>, road: Rect, mut cards: impl Iterator<Item = Rect>, p: &mut Painter<'_>) {
    let Some(link) = ui.now.shell.bridge.filter(|_| !ui.is_tight()) else { return };
    let (text, color) = resolve(link);
    let size = if ui.is_c3() { SIZE_C3 } else { SIZE_C4 };
    let width = size * WIDTH;
    let at = if ui.is_c3() {
        Point::new(road.x + road.w * CENTER_C3 - width / 2.0, road.y + size * TOP_C3)
    } else {
        // `ui.width()`는 오른쪽 열을 뺀 폭이다.
        Point::new(ui.width() - RIGHT_C4 - width, TOP_C4)
    };
    let height = size * HEIGHT;
    let plate = Rect::new(at.x, at.y, width, height);
    if cards.any(|card| Rect { x: card.x + road.x, ..card }.overlaps(&plate)) {
        return;
    }
    p.fill_rounded(plate, height * ROUNDNESS / 2.0, PLATE);
    let (dot, radius) = DOT;
    p.fill_circle(at + dot * size, radius * size, color);
    let area = Rect::new(at.x + TEXT.x * size, at.y + TEXT.y * size, (WIDTH - TEXT.x - 0.5) * size, 0.0);
    // 문구에 늘 한글이 있어 언어와 굵기는 쓰이지 않는다.
    Line { text, size, weight: 700, color: INK }.draw_left(ui, Language::default(), area, p);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, UiSnapshot};
    use scene::{Item, Scene};

    fn plate(link: Option<BridgeLink>, device: Device, road: Rect, card: Option<Rect>) -> Option<Rect> {
        let (mut now, fonts, mut scene) = (UiSnapshot::default(), fonts(), Scene::default());
        now.shell.bridge = link;
        draw(&ui(&now, device, 0.0, &fonts), road, card.into_iter(), &mut Painter::new(&mut scene));
        scene.items.first().map(|item| match item {
            Item::Shape(shape) => shape.rect,
            _ => panic!("바탕이 먼저다"),
        })
    }

    #[test]
    fn the_badge_follows_the_road() {
        let whole = Rect::new(0.0, 0.0, 2160.0, 1080.0);
        let beside = Rect::new(300.0, 0.0, 1860.0, 1080.0);
        let x = |road| plate(Some(BridgeLink::Ready), Device::C3, road, None).unwrap().x;
        assert!((x(whole) - 1459.2).abs() < 0.01);
        assert!((x(beside) - 1543.2).abs() < 0.01);
        assert_eq!(plate(None, Device::C3, whole, None), None);
        let card = Some(Rect::new(410.0, 22.0, 1340.0, 180.0));
        assert_eq!(plate(Some(BridgeLink::Ready), Device::C3, whole, card), None);
        let compact = Rect::new(0.0, 0.0, 476.0, 240.0);
        let compact = plate(Some(BridgeLink::Error), Device::C4, compact, None).unwrap();
        assert_eq!((compact.x, compact.y, compact.w), (340.0, 112.0, 128.0));
    }
}
