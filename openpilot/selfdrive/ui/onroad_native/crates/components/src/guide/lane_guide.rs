//! 차로 안내. 어느 차로로 가야 하는지를 화살표 칸으로 보여주고 가야 할 차로만 밝은 바탕으로 뒤집는다.

use model::LaneGuide as Lanes;
use scene::{Painter, Point, Rect};

use super::lane_arrow::{self, is_known};
use crate::layout::{LaneDock, Layout};
use crate::tokens::lane_guide;
use crate::{Stay, Ui};

/// 안내가 고른 차로를 뜻하는 비트
const PICKED: i32 = 0x80;
/// 칸이 이보다 넓을 때만 사이를 넉넉히 띄운다
const WIDE_STEP: f32 = 50.0;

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
    pub fn draw(&mut self, ui: &Ui<'_>, layout: &Layout, p: &mut Painter<'_>) {
        let lanes = ui.now.navigation.lanes.as_ref().filter(|_| layout.dock.count > 0);
        let now = lanes.map(|lanes| (lanes.clone(), layout.dock));
        let Some(((lanes, dock), shown)) = self.shown.follow(ui, now) else { return };
        let p = &mut p.faded(shown.presence());
        for index in 0..dock.count {
            draw_lane(ui, p, dock, index, resolve(lanes, index));
        }
    }
}

fn draw_lane(ui: &Ui<'_>, p: &mut Painter<'_>, dock: &LaneDock, index: usize, (code, lane): (i32, Lane)) {
    let t = lane_guide::C3;
    let gap = if dock.step > WIDE_STEP { t.gap } else { t.gap_tight };
    let x = (ui.width() - dock.width) / 2.0 + index as f32 * dock.step + gap / 2.0;
    let cell = Rect::new(x, dock.center_y - t.height / 2.0, dock.step - gap, t.height);
    if lane == Lane::Picked {
        p.fill_rounded(cell.grown(t.border), t.radius + t.border, t.outline.alpha(t.outline_alpha));
        p.fill_rounded(cell, t.radius, ui.ink(t.pick));
    } else {
        p.fill_rounded(cell, t.radius, t.cell.alpha(t.cell_alpha));
    }
    let color = match lane {
        Lane::Picked => t.pick_ink,
        Lane::Open => ui.ink(t.open),
        Lane::Closed => t.closed,
    };
    let height = (t.height * t.arrow).min(dock.step * 1.02);
    lane_arrow::draw(p, code, Point::new(cell.center().x, dock.center_y), height, color);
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
            guide.draw(&ui, &layout, &mut Painter::new(&mut scene));
            scene.items
        };
        let before = draw(&now, 0.0);
        now.navigation.lanes = None;
        assert_eq!(draw(&now, 0.05).len(), before.len());
        assert!(draw(&now, 0.6).is_empty());
    }
}
