//! 차간 네 단계를 칸으로 보여준다. C3 는 위로 갈수록, C4 는 오른쪽으로 갈수록 멀다.

use scene::{Painter, Rect};

use crate::layout::{GapPlace, SpeedBlock};
use crate::tokens::gap_bar;
use crate::{Phase, Ui};

const COUNT: usize = gap_bar::C3.count;

#[derive(Debug, Default)]
pub struct GapBar {
    /// 칸이 하나씩 차고 빠지도록 단계마다 따로 기억한다
    levels: [Phase; COUNT],
}

/// 가까운 단계부터 칸 네 개의 자리.
fn cells(place: &GapPlace) -> [Rect; COUNT] {
    let r = place.rect;
    let count = COUNT as f32;
    core::array::from_fn(|i| match place.vertical {
        true => {
            let space = r.h * gap_bar::c3::GAP_RATIO;
            let height = (r.h - space * (count - 1.0)) / count;
            Rect::new(r.x, r.y + (count - 1.0 - i as f32) * (height + space), r.w, height)
        }
        false => {
            let width = gap_bar::C4.width;
            Rect::new(r.x + i as f32 * (width + gap_bar::c4::GAP), r.y, width, r.h)
        }
    })
}

impl GapBar {
    pub fn draw(&mut self, ui: &Ui<'_>, block: &SpeedBlock, p: &mut Painter<'_>) {
        let t = gap_bar::get(ui.device);
        let gap = usize::from(ui.now.car.gap.unwrap_or(0));
        let levels: [f32; COUNT] = core::array::from_fn(|i| self.levels[i].follow(ui, i < gap).k);
        let Some(place) = &block.gap else { return };
        let cells = cells(place);
        for cell in cells {
            p.fill_rounded(cell.grown(t.grow), t.radius + t.grow, ui.outline_color(t.under_alpha));
        }
        let empty = t.empty.alpha(ui.night(t.empty_alpha, t.night_empty_alpha));
        for (cell, level) in cells.into_iter().zip(levels) {
            p.fill_rounded(cell, t.radius, empty);
            if level > 0.01 {
                p.faded(level).fill_rounded(cell, t.radius, ui.drive.color());
            }
        }
    }
}
