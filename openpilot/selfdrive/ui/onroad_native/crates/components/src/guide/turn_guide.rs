//! 회전 안내. 다음 회전의 방향과 남은 거리, 길 이름, 도착까지 남은 시간·거리와 ATC 상태다.

use scene::{Painter, Point, Rgba};

use super::turn_arrow::{self, WordFit};
use crate::layout::{GuideBlock, Layout, TurnBlock, atc_status};
use crate::tokens::turn_guide::{self, c3, c4};
use crate::{Look, Phase, Ui};

#[derive(Debug, Default)]
pub struct TurnGuide {
    phase: Phase,
}

impl TurnGuide {
    pub fn draw(&mut self, ui: &Ui<'_>, layout: &Layout, p: &mut Painter<'_>) {
        let Some(block) = &layout.guide else {
            draw_compact(ui, p);
            return;
        };
        // 나타날 때만 스르르 뜬다. 지난 안내가 남으면 길을 잘못 들 수 있어 끝나면 바로 지운다.
        let shown = self.phase.follow(ui, block.turn.is_some());
        if let Some(turn) = &block.turn {
            draw_wide(ui, block, turn, &mut p.faded(shown.presence()));
        }
    }
}

fn draw_wide(ui: &Ui<'_>, block: &GuideBlock, turn: &TurnBlock, p: &mut Painter<'_>) {
    let t = turn_guide::C3;
    let base = block.base_y;
    if !turn.distance.is_empty() {
        let look = Look::value(t.distance_size * turn.scale, t.color).right();
        ui.number(p, &turn.distance, turn.right, base - c3::DISTANCE_LIFT, look);
    }
    if turn.turn > 0 {
        let gap = c3::GLYPH_GAP * turn.scale;
        let center = Point::new(turn.right - turn.distance_w - gap / 2.0, base - c3::GLYPH_LIFT);
        let fit = WordFit { size: t.arrive_size * turn.scale, width: gap - 16.0 };
        turn_arrow::draw(ui, p, turn.turn, center, t.glyph * turn.scale, turn.eta_color, fit);
    }
    let line = |size: f32, color: Rgba| Look::text(size, color).right().within(turn.max_width);
    if !turn.road.is_empty() {
        ui.text(p, &turn.road, turn.right, base - c3::ROAD_LIFT, line(c3::ROAD_SIZE, t.color));
    }
    if !turn.eta.text.is_empty() {
        let color = if turn.eta_color == t.caution { t.caution } else { t.sub };
        ui.text(p, &turn.eta.text, turn.right, base - c3::ETA_LIFT, line(turn.eta.size, color));
    }
}

/// C4 는 자리가 좁아 방향과 거리만 보인다.
fn draw_compact(ui: &Ui<'_>, p: &mut Painter<'_>) {
    let Some(guide) = ui.now.navigation.turn.as_ref().filter(|guide| guide.turn_distance > 0.0) else {
        return;
    };
    let t = turn_guide::C4;
    let right = ui.width();
    let color = atc_status(guide).1;
    let fit = WordFit { size: t.arrive_size, width: c4::INSET_X * 2.0 - 12.0 };
    let center = Point::new(right - c4::INSET_X, c4::GLYPH_Y);
    turn_arrow::draw(ui, p, guide.turn, center, t.glyph, color, fit);
    let look = Look::value(t.distance_size, t.color).right().within(t.max_width);
    ui.text(p, &ui.distance(guide.turn_distance), right - c4::TEXT_INSET, c4::DISTANCE_Y, look);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::Memory;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, TurnGuide as Guide, UiSnapshot};
    use scene::{Item, Scene};

    fn draw(guide: &mut TurnGuide, device: Device, time: f64, turn: Option<Guide>) -> Vec<Item> {
        let (fonts, mut now) = (fonts(), UiSnapshot::default());
        now.navigation.turn = turn;
        let ui = ui(&now, device, time, &fonts);
        let layout = Layout::new(&ui, &mut Memory::default());
        let mut scene = Scene::default();
        guide.draw(&ui, &layout, &mut Painter::new(&mut scene));
        scene.items
    }

    fn right_turn() -> Guide {
        Guide { turn: 2, turn_distance: 230.0, main_text: "우회전".into(), ..Guide::default() }
    }

    #[test]
    fn a_finished_guide_leaves_at_once() {
        let mut guide = TurnGuide::default();
        assert!(!draw(&mut guide, Device::C3, 0.0, Some(right_turn())).is_empty());
        assert!(draw(&mut guide, Device::C3, 0.05, None).is_empty());
    }

    #[test]
    fn the_small_screen_needs_a_distance() {
        let mut guide = TurnGuide::default();
        assert_eq!(draw(&mut guide, Device::C4, 0.0, Some(right_turn())).len(), 2);
        let passed = Guide { turn_distance: 0.0, ..right_turn() };
        assert!(draw(&mut guide, Device::C4, 0.05, Some(passed)).is_empty());
    }

    #[test]
    fn a_cancelled_guide_has_the_same_color_on_both_devices() {
        for (atc, cancelled) in
            [("", false), ("none", false), ("turn left prepare", false), ("Turn right CANCELED", true)]
        {
            let turn = Guide { atc: atc.into(), ..right_turn() };
            let color = |device| {
                let items = draw(&mut TurnGuide::default(), device, 0.0, Some(turn.clone()));
                items.iter().find_map(|item| match item {
                    Item::Icon(icon) => Some(icon.color),
                    _ => None,
                })
            };
            assert_eq!(color(Device::C3), color(Device::C4), "{atc}");
            assert_eq!(color(Device::C4) == Some(turn_guide::C4.caution), cancelled, "{atc}");
        }
    }
}
