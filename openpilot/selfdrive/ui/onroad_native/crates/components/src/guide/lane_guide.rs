//! 차로 안내. 어느 차로로 가야 하는지를 길 위에 누운 차선과 화살표로 보여주고 가야 할 차로만 길 색으로 물들인다.

use model::LaneGuide as Lanes;
use scene::{Lay, Painter, Point, Rgba, Ribbon};

use super::lane_arrow::{self, is_known};
use crate::layout::{LaneDock, Layout};
use crate::tokens::lane_guide::C3 as T;
use crate::{Stay, Ui};

/// 안내가 고른 차로를 뜻하는 비트
const PICKED: i32 = 0x80;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Lane {
    /// 갈 수 없거나 알 수 없는 차로
    Closed,
    Open,
    /// 가야 할 차로
    Picked,
}

/// 차로 한 칸의 화살표와 상태.
fn resolve(lanes: &Lanes, index: usize) -> (i32, Lane) {
    let value = |list: &[i32]| list.get(index).copied().unwrap_or(0);
    let (code, open) = (value(&lanes.turns), value(&lanes.open));
    // 차로에 없는 방향이 열려 있다면 서로 맞지 않는 값이므로 믿지 않는다.
    let available = is_known(code) && is_known(open) && open & !code == 0;
    let lane = match value(&lanes.flags) & PICKED != 0 {
        _ if !available => Lane::Closed,
        true => Lane::Picked,
        false => Lane::Open,
    };
    (code, lane)
}

#[derive(Debug, Default)]
pub struct LaneGuide {
    /// 사라지는 동안에도 제자리에 남도록 자리도 함께 붙잡는다
    shown: Stay<(Lanes, LaneDock)>,
}

impl LaneGuide {
    /// `ink`는 지금 길 색, `shift`는 길을 따라 옆으로 옮길 px 이다.
    pub fn draw(&mut self, ui: &Ui<'_>, layout: &Layout, ink: Rgba, shift: f32, p: &mut Painter<'_>) {
        let lanes = ui.now.navigation.lanes.as_ref().filter(|_| layout.dock.count > 0);
        let now = lanes.map(|lanes| (lanes.clone(), layout.dock));
        let Some(((lanes, dock), shown)) = self.shown.follow(ui, now) else { return };
        let lay = Lay {
            middle: (ui.width() / 2.0 + shift).round(),
            top: ui.height() - T.height,
            depth: T.depth,
            height: T.flat,
            far: T.far,
            near: T.near,
        };
        let mut p = p.faded(shown.presence());
        draw_lanes(&mut p.laid(lay), dock, ink, |index| resolve(lanes, index));
    }
}

/// 판 위의 세로 막대. 색은 위 끝과 아래 끝이다.
fn draw_bar(p: &mut Painter<'_>, x: f32, width: f32, colors: [Rgba; 2]) {
    let rows = [T.inset, T.depth - T.inset].map(|y| [Point::new(x, y), Point::new(x + width, y)]);
    p.even_ribbon(Ribbon::new(&rows), |row| colors[row]);
}

fn draw_lanes(p: &mut Painter<'_>, dock: &LaneDock, ink: Rgba, lane: impl Fn(usize) -> (i32, Lane)) {
    let line = |index: usize| (index as f32 - dock.count as f32 / 2.0) * dock.step;
    // 선과 면은 이어서 그려야 한 번에 칠해진다. 화살표는 그 위에 얹는다.
    for x in (0..=dock.count).map(line) {
        draw_bar(p, x - 3.5, 7.0, [T.under.alpha(T.under_alpha); 2]);
        draw_bar(p, x - 1.5, 3.0, [T.line_far, T.line_near].map(|alpha| T.ink.alpha(alpha)));
    }
    for index in (0..dock.count).filter(|index| lane(*index).1 == Lane::Picked) {
        draw_bar(p, line(index), dock.step, [T.pick_far, T.pick_near].map(|alpha| ink.alpha(alpha)));
        for x in [line(index), line(index + 1)] {
            draw_bar(p, x - 3.0, 6.0, [ink.mix(T.ink, T.pick_edge); 2]);
        }
    }
    for index in 0..dock.count {
        let (code, lane) = lane(index);
        let (height, alpha) = match lane {
            Lane::Picked => (T.arrow_picked, 1.0),
            Lane::Open => (T.arrow, T.open_alpha),
            Lane::Closed => (T.arrow, T.closed_alpha),
        };
        let height = height.min(dock.step * 1.02);
        let center = Point::new(line(index) + dock.step / 2.0, T.depth / 2.0);
        let shade = T.under.alpha(T.shade_alpha);
        lane_arrow::draw(p, code, center + Point::new(1.0, 3.0), height + 6.0, shade);
        lane_arrow::draw(p, code, center, height, T.ink.alpha(alpha));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::SpeedMemory;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, UiSnapshot};
    use scene::Scene;

    fn lanes(turns: &[i32], open: &[i32], flags: &[i32]) -> Lanes {
        let list = |values: &[i32]| values.iter().copied().collect();
        Lanes { count: turns.len() as u8, turns: list(turns), open: list(open), flags: list(flags) }
    }

    #[test]
    fn only_a_lane_that_can_be_used_is_picked() {
        let of = |turn, open, flag| resolve(&lanes(&[turn], &[open], &[flag]), 0).1;
        assert_eq!(of(16, 16, 128), Lane::Picked);
        assert_eq!(of(16, 16, 0), Lane::Open);
        assert_eq!(of(8 | 16, 16, 0), Lane::Open);
        // 닫힌 차로, 차로에 없는 방향, 모르는 방향은 골랐다고 해도 고르지 않은 것이다.
        assert_eq!(of(16, 0, 128), Lane::Closed);
        assert_eq!(of(8, 16, 128), Lane::Closed);
        assert_eq!(of(0x40, 0x40, 128), Lane::Closed);
    }

    #[test]
    fn missing_values_are_closed_lanes() {
        let lanes = Lanes { count: 3, ..lanes(&[8], &[8], &[]) };
        assert_eq!(resolve(&lanes, 0), (8, Lane::Open));
        assert_eq!(resolve(&lanes, 2), (0, Lane::Closed));
    }

    #[test]
    fn a_leaving_guide_stays_in_its_place() {
        let fonts = fonts();
        let mut now = UiSnapshot::default();
        now.navigation.lanes = Some(lanes(&[8, 8, 16], &[8, 8, 16], &[0, 0, 128]));
        let mut guide = LaneGuide::default();
        let mut draw = |now: &UiSnapshot, time| {
            let ui = ui(now, Device::C3, time, &fonts);
            let layout = Layout::new(&ui, &mut SpeedMemory::default());
            let mut scene = Scene::default();
            guide.draw(&ui, &layout, T.ink, 0.0, &mut Painter::new(&mut scene));
            scene.items
        };
        let before = draw(&now, 0.0);
        now.navigation.lanes = None;
        assert_eq!(draw(&now, 0.05).len(), before.len());
        assert!(draw(&now, 0.6).is_empty());
    }

    #[test]
    fn only_the_picked_lane_takes_the_color_of_the_path() {
        let ink = Rgba::hex(0x00ff00);
        let lanes = lanes(&[8, 8, 16], &[8, 8, 16], &[0, 0, 128]);
        let dock = LaneDock { count: 3, step: 98.0, ..LaneDock::default() };
        let mut scene = Scene::default();
        draw_lanes(&mut Painter::new(&mut scene), &dock, ink, |index| resolve(&lanes, index));
        // 배경이 없는 판에서 길 색만 빨강이 없다.
        let green = scene.vertices.iter().filter(|v| v.color[1] > 0 && v.color[0] == 0);
        assert!(green.clone().count() > 0 && green.clone().all(|v| v.x > 49.0 && v.x < 147.0));
        // 막대는 모두 한 덩어리로 그린다.
        assert_eq!(scene.items.len(), 1 + 3 * 2);
    }
}
