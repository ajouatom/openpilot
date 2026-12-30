//! 디버그 그래프. 설정 `ShowPlotMode`로 고른 세 값을 흐르는 선으로 그린다. `onroad/hud_renderer.py` `PlotRenderer`
//!
//! 판을 깔지 않는다. 글자와 선에 어두운 테두리만 둘러 도로가 그대로 비친다.

use core::fmt::Write;

use arrayvec::{ArrayString, ArrayVec};
use scene::{Painter, Point, Rgba, StrokeStyle};

use super::plot_trace::{Trace, length};
use crate::layout::{Layout, PlotBlock};
use crate::tokens::color::{road, status, text};
use crate::tokens::{metric, outline};
use crate::{Look, Ui};

/// 첫째 · 둘째 · 셋째 줄. 색을 가리지 못해도 밝기로 갈린다. 노랑 · 주황 · 빨강은 경고의 색이라 쓰지 않는다.
const COLORS: [Rgba; 3] = [text::PRIMARY, status::GO, Rgba::hex(0x4A86E8)];
/// 엇갈린 이름표는 이만큼(줄 간격 대비) 벌어진 뒤에 자리를 바꾼다. 붙어 떨리는 두 값이 글자를 흔들지 않는다.
const SWAP: f32 = 0.5;

#[derive(Debug, Default)]
pub struct Plot {
    trace: Trace,
    /// 위에서부터 놓인 이름표의 줄 번호
    order: [usize; 3],
}

impl Plot {
    /// 가려져 있는 동안에도 부른다. 다시 보일 때 그사이의 값이 이어져 있다.
    pub fn follow(&mut self, ui: &Ui<'_>) {
        if self.trace.follow(ui) {
            self.order = [0, 1, 2];
        }
    }

    pub fn draw(&mut self, ui: &Ui<'_>, layout: &Layout, p: &mut Painter<'_>) {
        let Some(block) = &layout.plot else { return };
        let (curve, trace) = (block.curve, &self.trace);
        let per_unit = curve.h / (trace.above + trace.below).max(1.0);
        let zero = curve.y + trace.above * per_unit;
        let y = |value: f32| zero - value * per_unit;
        draw_scale(ui, block, trace, zero, p);

        let per_slot = curve.w / (length(ui.device) - 1) as f32;
        let place = |(age, value): (f32, f32)| Point::new(curve.right() - age * per_slot, y(value));
        let lines: ArrayVec<_, 3> = block.words.lines.iter().filter(|name| !name.is_empty()).collect();
        let points: ArrayVec<_, 3> = (0..lines.len()).map(|line| trace.points(line, ui.device)).collect();
        let (width, dot) = if ui.is_c3() { (6.0, 8.0) } else { (2.0, 2.6) };
        let rim = ui.outline_width(block.size);
        // 테두리를 모두 먼저 깔아 겹친 선이 서로를 지우지 않게 한다. 첫째 줄이 맨 위다.
        for under in [true, false] {
            for (line, points) in points.iter().enumerate().rev() {
                let color = if under { ui.outline_color(outline::ALPHA) } else { ui.ink(COLORS[line]) };
                let grow = if under { rim } else { 0.0 };
                for run in points.split(Option::is_none) {
                    let run: ArrayVec<Point, 160> = run.iter().flatten().copied().map(place).collect();
                    p.stroke(&run, StrokeStyle::round(width + grow * 2.0), |_| color);
                }
                if let Some(now) = points.last().copied().flatten() {
                    p.fill_circle(place(now), dot + grow, color);
                }
            }
        }

        let now = trace.last();
        let row = block.size * 1.1;
        let wanted: ArrayVec<f32, 3> = (0..lines.len()).map(|line| now[line].map_or(zero, y)).collect();
        reorder(&mut self.order[..lines.len()], &wanted, row * SWAP);
        let sorted: ArrayVec<f32, 3> = self.order[..lines.len()].iter().map(|line| wanted[*line]).collect();
        let half = block.size * metric::CAP_RATIO / 2.0;
        let rows = spread(&sorted, row, curve.y + half, curve.bottom() - half);
        for (&line, center) in self.order.iter().zip(rows) {
            let (color, y) = (COLORS[line], center + half);
            let look = Look::value(block.size, color).right();
            ui.number(p, &value_text(now[line]), block.value_right, y, look);
            ui.text(p, lines[line], block.name_x, y, Look::text(block.size, color));
        }
    }
}

/// 제목과 위아래 눈금 값, 0 의 자리.
fn draw_scale(ui: &Ui<'_>, block: &PlotBlock, trace: &Trace, zero: f32, p: &mut Painter<'_>) {
    let PlotBlock { area, curve, size, .. } = *block;
    let look = Look::text(size, text::SECONDARY);
    let top = area.y + size * metric::CAP_RATIO;
    ui.text(p, block.words.title, area.right(), top, look.right());
    for (value, y) in [(trace.above, top), (-trace.below, area.bottom())] {
        let mut text = ArrayString::<16>::new();
        let _ = write!(text, "{value}");
        ui.number(p, &text, curve.x, y, look);
    }
    let width = if ui.is_c3() { 3.0 } else { 1.0 };
    // 1px 선이 두 줄로 번지지 않게 px 가운데에 놓는다.
    let zero = zero.floor() + 0.5;
    let ends = [Point::new(curve.x, zero), Point::new(curve.right(), zero)];
    let under = ui.outline_color(outline::ALPHA * 0.6);
    p.stroke(&ends, StrokeStyle::butt(width * 2.6), |_| under);
    p.stroke(&ends, StrokeStyle::butt(width), |_| road::EDGE);
}

/// 다섯 자리를 넘지 않게 적는다. 모르는 값은 0 이 아니라 `--`다.
fn value_text(value: Option<f32>) -> ArrayString<16> {
    let mut out = ArrayString::new();
    let _ = match value {
        None => write!(out, "--"),
        // `-0.00`으로 적지 않는다.
        Some(value) if value.abs() < 0.005 => write!(out, "0.00"),
        Some(value) if value.abs() < 9.995 => write!(out, "{value:.2}"),
        Some(value) if value.abs() < 99.95 => write!(out, "{value:.1}"),
        Some(value) => write!(out, "{value:.0}"),
    };
    out
}

/// 위아래로 놓인 차례를 고친다. `margin`보다 적게 엇갈린 이웃은 그대로 둔다.
fn reorder(order: &mut [usize], y: &[f32], margin: f32) {
    for _ in 1..order.len() {
        for at in 1..order.len() {
            if y[order[at - 1]] > y[order[at]] + margin {
                order.swap(at - 1, at);
            }
        }
    }
}

/// 위에서부터 놓인 이름표를 `gap`씩 벌린다. 되도록 바라는 자리에 두고, 부딪힌 것끼리는 함께 물러난다.
fn spread(wanted: &[f32], gap: f32, low: f32, high: f32) -> ArrayVec<f32, 3> {
    let count = wanted.len();
    let shift = |at: usize| gap * at as f32;
    let mean = |from: usize, to: usize| {
        (from..=to).map(|at| wanted[at] - shift(at)).sum::<f32>() / (to - from + 1) as f32
    };
    let last = (high - shift(count.saturating_sub(1))).max(low);
    (0..count)
        .map(|at| {
            let least = |from| (at..count).map(|to| mean(from, to)).fold(f32::INFINITY, f32::min);
            (0..=at).map(least).fold(f32::NEG_INFINITY, f32::max).clamp(low, last) + shift(at)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::testing::fonts;
    use crate::{Frame, Layer, Layers, Screen};
    use model::{Alert, AlertSize, Device, Lead, PlotSample, Point3, UiSnapshot};
    use scene::{Fonts, Scene};

    #[test]
    fn labels_never_touch_and_stay_inside() {
        for wanted in [[0.0; 3], [50.0; 3], [100.0; 3], [10.0, 12.0, 90.0], [48.0, 40.0, 45.0]] {
            let rows = spread(&wanted, 20.0, 0.0, 100.0);
            assert!(rows.windows(2).all(|pair| pair[1] - pair[0] >= 19.99), "{wanted:?} {rows:?}");
            assert!(rows[0] >= 0.0 && rows[2] <= 100.0, "{wanted:?} {rows:?}");
        }
        assert_eq!(spread(&[10.0, 50.0, 90.0], 20.0, 0.0, 100.0)[..], [10.0, 50.0, 90.0]);
        assert_eq!(spread(&[70.0], 20.0, 0.0, 100.0)[..], [70.0]);
    }

    #[test]
    fn close_values_do_not_swap_their_labels() {
        let mut order = [0, 1, 2];
        reorder(&mut order, &[52.0, 50.0, 51.0], 10.0);
        assert_eq!(order, [0, 1, 2]);
        reorder(&mut order, &[90.0, 50.0, 10.0], 10.0);
        assert_eq!(order, [2, 1, 0]);
    }

    #[test]
    fn values_keep_to_five_places() {
        for (value, text) in [
            (None, "--"),
            (Some(-0.001), "0.00"),
            (Some(-1.234), "-1.23"),
            (Some(9.996), "10.0"),
            (Some(-33.33), "-33.3"),
            (Some(99.97), "100"),
            (Some(-412.7), "-413"),
        ] {
            assert_eq!(value_text(value).as_str(), text);
        }
    }

    fn drawn(screen: &mut Screen, fonts: &Fonts, now: &UiSnapshot, time: f64, layers: Layers) -> Scene {
        let mut scene = Scene::default();
        screen.compose(Frame { snapshot: now, time, video: None, layers }, fonts, &mut scene);
        scene
    }

    /// 도로 그림은 비어 있어도 오려 낼 자리를 남긴다.
    fn is_blank(scene: &Scene) -> bool {
        scene.vertices.is_empty() && scene.glyphs.is_empty()
    }

    #[test]
    fn a_graph_that_is_off_draws_nothing() {
        let fonts = fonts();
        for device in [Device::C3, Device::C4] {
            let mut now = UiSnapshot::default();
            now.drive.started = true;
            let draw =
                |now: &UiSnapshot, layers| drawn(&mut Screen::new(device, "ko"), &fonts, now, 1.0, layers);
            assert!(is_blank(&draw(&now, Layers::only([Layer::Plot]))));
            let all = Layers::default();
            assert_eq!(draw(&now, all).items, draw(&now, all.without([Layer::Plot])).items);
            now.plot = Some(PlotSample { mode: 1, values: [Some(0.5), None, Some(-1.0)] });
            assert!(!is_blank(&draw(&now, Layers::only([Layer::Plot]))));
        }
    }

    #[test]
    fn the_lead_distance_steps_aside_on_the_small_screen() {
        let fonts = fonts();
        let mut now = UiSnapshot::default();
        now.drive.started = true;
        now.road.path = (0..33).map(|i| Point3 { x: i as f32 * 3.0, y: 0.0, z: 1.2 }).collect();
        let mut right = |lateral, plot| {
            now.road.lead = Some(Lead { distance: 32.0, lateral, ..Lead::default() });
            now.plot = plot;
            let layers = Layers::only([Layer::LeadBox]);
            let scene = drawn(&mut Screen::new(Device::C4, "ko"), &fonts, &now, 1.0, layers);
            scene.glyphs.iter().map(|glyph| glyph.x).fold(0.0, f32::max)
        };
        let graph = Some(PlotSample { mode: 1, ..PlotSample::default() });
        // 짧은 "32m"는 중앙에 그대로 들어가고 오른쪽으로 치우친 앞차에서만 그래프를 피한다.
        assert_eq!(right(0.0, None), right(0.0, graph));
        let alone = right(-1.0, None);
        let beside = right(-1.0, graph);
        assert!(alone > 0.0 && beside < alone, "{alone} {beside}");
    }

    #[test]
    fn values_keep_coming_behind_an_alert() {
        let fonts = fonts();
        let layers = Layers::only([Layer::Plot]);
        for device in [Device::C3, Device::C4] {
            let mut screen = Screen::new(device, "ko");
            let mut now = UiSnapshot::default();
            now.drive.started = true;
            now.plot = Some(PlotSample { mode: 1, values: [Some(1.0); 3] });
            now.drive.alert =
                Some(Alert {
                    text1: "핸들을 잡으세요".into(), size: AlertSize::Full, ..Alert::default()
                });
            for frame in 0..40 {
                let time = f64::from(frame) * 0.05;
                assert!(is_blank(&drawn(&mut screen, &fonts, &now, time, layers)));
            }
            now.drive.alert = None;
            // 카드가 올라간 뒤에 돌아온다.
            for frame in 40..70 {
                drawn(&mut screen, &fonts, &now, f64::from(frame) * 0.05, layers);
            }
            let shown = drawn(&mut screen, &fonts, &now, 3.5, layers);
            let fresh = drawn(&mut Screen::new(device, "ko"), &fonts, &now, 3.5, layers);
            assert!(!is_blank(&shown), "{device:?}");
            assert!(shown.vertices.len() > fresh.vertices.len(), "{device:?}");
        }
    }
}
