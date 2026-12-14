//! CPU-core + GPU usage bars next to the C4 CPU / SR debug lines, from
//! joongyu01/carrot-wip-dev `mici/onroad/hud_renderer.py`
//! (`usage_bar_layout`, `usage_level`, `_draw_usage_bars`).
use super::*;
use crate::{onroad::model_renderer::math, paint::color};
use openpilot_ui_framework::geometry::{Point, Rect};

/// px: box padding, gap between CPU bars, CPU | GPU gap, widest bar.
const PAD: f64 = 3.0;
const GAP: f64 = 1.0;
const SEP: f64 = 4.0;
const BAR_MAX: f64 = 10.0;

/// Fill colours: normal (translucent white), busy (amber), saturated (red).
const COLORS: [u32; 3] = [
    color(255, 255, 255, 150),
    color(250, 199, 117, 190),
    color(255, 80, 80, 190),
];

/// Where the bars may go: from `x` to `right`, as tall as the two lines.
pub(super) struct Area {
    pub x: f64,
    pub top: f64,
    pub height: f64,
    pub right: f64,
}

#[derive(Debug, PartialEq)]
pub(super) struct Layout {
    /// Left x of each bar: the CPU bars, then the GPU bar.
    pub bars: Vec<f64>,
    pub bar_width: f64,
    /// x of the thin line between the CPU bars and the GPU bar.
    pub separator: f64,
    /// Width of the box around the bars.
    pub width: f64,
}

/// Bars stretched to fill [x, right]: as close to the CPU text and to the
/// right badge as possible. None when the space cannot hold 3 px bars. Bars
/// never get wider than BAR_MAX, so without a badge the box ends earlier.
pub(super) fn layout(x: f64, right: f64, cpus: u32) -> Option<Layout> {
    if cpus < 1 {
        return None;
    }
    let count = f64::from(cpus);
    let bar_width =
        BAR_MAX.min((right - x - 2.0 * PAD - (count - 1.0) * GAP - SEP) / (count + 1.0));
    if bar_width < 3.0 {
        return None;
    }
    let mut bars: Vec<f64> = (0..cpus)
        .map(|index| x + PAD + f64::from(index) * (bar_width + GAP))
        .collect();
    let cpu_end = x + PAD + (count - 1.0) * (bar_width + GAP) + bar_width;
    let gpu = cpu_end + SEP;
    bars.push(gpu);
    Some(Layout {
        bars,
        bar_width,
        separator: cpu_end + SEP / 2.0,
        width: gpu + bar_width + PAD - x,
    })
}

/// 0 normal, 1 busy (85 % and more), 2 saturated (95 % and more).
pub(super) fn level(percent: i32) -> usize {
    if percent >= 95 {
        2
    } else if percent >= 85 {
        1
    } else {
        0
    }
}

impl Hud {
    /// A translucent box: one bar per CPU core (deviceState.cpuUsagePercent),
    /// a thin line, then the GPU bar (gpuUsagePercent). Fill height = usage.
    /// Skipped when it would not fit.
    pub(super) fn usage_bars(&self, draw: &mut dyn Draw, area: Area) -> Result<(), Error> {
        let messages = self.context.messages.borrow();
        let device = messages::device_state(&messages.state)?;
        let mut usage: Vec<i32> = device
            .get_cpu_usage_percent()
            .map_err(crate::Error::from)?
            .iter()
            .map(|percent| i32::from(percent).clamp(0, 100))
            .collect();
        let cpus = u32::try_from(usage.len()).map_err(|_| Error::Contract("CPU core count"))?;
        let Some(layout) = layout(area.x, area.right, cpus) else {
            return Ok(());
        };
        if area.height < 12.0 {
            return Ok(());
        }
        usage.push(i32::from(device.get_gpu_usage_percent()).clamp(0, 100));
        draw.rounded_segments(
            Rect {
                x: math::float(area.x),
                y: math::float(area.top),
                width: math::float(layout.width),
                height: math::float(area.height),
            },
            0.2,
            6,
            color(0, 0, 0, 110),
            false,
        )?;
        let (top, height) = (area.top + 4.0, area.height - 8.0);
        for (x, percent) in layout.bars.iter().zip(usage) {
            draw.rectangle_lines_ex(
                Rect {
                    x: math::float(*x),
                    y: math::float(top),
                    width: math::float(layout.bar_width),
                    height: math::float(height),
                },
                1.0,
                color(255, 255, 255, 70),
            )?;
            let fill = (height - 2.0) * f64::from(percent) / 100.0;
            if fill > 0.0 {
                draw.rounded(
                    Rect {
                        x: math::float(x + 1.0),
                        y: math::float(top + height - 1.0 - fill),
                        width: math::float(layout.bar_width - 2.0),
                        height: math::float(fill),
                    },
                    0.0,
                    COLORS[level(percent)],
                )?;
            }
        }
        draw.line(
            Point {
                x: math::float(layout.separator),
                y: math::float(top),
            },
            Point {
                x: math::float(layout.separator),
                y: math::float(top + height),
            },
            1.0,
            color(255, 255, 255, 110),
        )
    }
}

#[cfg(test)]
mod tests {
    //! selfdrive/ui/tests/test_usage_bars.py.
    use super::{layout, level};

    #[test]
    fn bars_fill_the_space_between_the_text_and_the_jetson_badge() {
        // C4: "SR: 15.8" ends at x 178 (+3), "jetSON 사용 중" starts at x 259 (-3)
        let bars = layout(181.0, 256.0, 8).unwrap();
        // the box reaches the badge gap exactly
        assert!((181.0 + bars.width - 256.0).abs() < 1e-6);
        assert!(6.0 < bars.bar_width && bars.bar_width < 7.0);
        assert_eq!(bars.bars.len(), 9);
        // 1 px apart, 4 px to the GPU bar
        assert!((bars.bars[1] - bars.bars[0] - (bars.bar_width + 1.0)).abs() < 1e-6);
        assert!((bars.bars[8] - (bars.bars[7] + bars.bar_width) - 4.0).abs() < 1e-6);
        assert!(bars.bars[7] + bars.bar_width < bars.separator && bars.separator < bars.bars[8]);
    }

    #[test]
    fn bars_are_capped_without_a_badge_and_skipped_when_tight() {
        // no badge: up to the status column (316) - 3
        let bars = layout(181.0, 313.0, 8).unwrap();
        // capped bars, the box just ends earlier
        assert_eq!(bars.bar_width, 10.0);
        assert!(181.0 + bars.width < 313.0);
        // under 3 px bars: not drawn
        assert_eq!(layout(181.0, 205.0, 8), None);
        // no cores reported: not drawn
        assert_eq!(layout(181.0, 313.0, 0), None);
    }

    #[test]
    fn colour_levels() {
        assert_eq!([0, 84, 85, 94, 95, 100].map(level), [0, 0, 1, 1, 2, 2]);
    }
}
