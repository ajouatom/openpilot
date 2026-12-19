//! DeviceState CPU usage, then GPU usage. Only the bar widths adapt to free space.
use super::*;
use crate::{onroad::model_renderer::math, paint::color};
use openpilot_ui_framework::geometry::Rect;

const GAP: f64 = 2.0;
const GPU_EXTRA: f64 = 4.0;
const MIN_BAR: f64 = 3.0;
const MAX_BAR: f64 = 10.0;
const HEIGHT: f64 = 18.0;

pub(super) fn min_width(cpus: u32) -> f64 {
    if cpus == 0 {
        return 0.;
    }
    f64::from(cpus) * (MIN_BAR + GAP) + MIN_BAR + GPU_EXTRA
}

fn bar_width(space: f64, cpus: u32) -> Option<f64> {
    if cpus == 0 || space < min_width(cpus) {
        return None;
    }
    let count = f64::from(cpus);
    Some(((space - count * GAP - GPU_EXTRA) / (count + 1.)).min(MAX_BAR))
}

fn ink(percent: i8, gpu: bool) -> u32 {
    match percent {
        95.. => color(255, 80, 80, 255),
        85.. => color(250, 199, 117, 255),
        _ if gpu => color(105, 226, 188, 255),
        _ => color(189, 202, 211, 255),
    }
}

pub(super) fn paint(
    draw: &mut dyn Draw,
    [mut x, top]: [f64; 2],
    right: f64,
    cpu: capnp::primitive_list::Reader<'_, i8>,
    gpu: i8,
) -> Result<(), Error> {
    let Some(width) = bar_width(right - x, cpu.len()) else {
        return Ok(());
    };
    let cores = cpu.iter().map(|value| (value, false));
    for (value, is_gpu) in cores.chain(std::iter::once((gpu, true))) {
        if is_gpu {
            x += GPU_EXTRA;
        }
        let track = Rect {
            x: math::float(x),
            y: math::float(top),
            width: math::float(width),
            height: math::float(HEIGHT),
        };
        draw.rounded(track, 0.0, color(52, 71, 85, 255))?;
        let fill = (HEIGHT * f64::from(value.clamp(0, 100)) / 100.0).round();
        if fill > 0.0 {
            draw.rounded(
                Rect {
                    y: math::float(top + HEIGHT - fill),
                    height: math::float(fill),
                    ..track
                },
                0.0,
                ink(value, is_gpu),
            )?;
        }
        x += width + GAP;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn c4_nine_bars_fill_up_to_the_badges_with_and_without_clock() {
        for (right, expected) in [(381., 6.), (390., 7.), (408., 9.), (417., 10.)] {
            assert_eq!(bar_width(right - 307., 8), Some(expected));
            assert_eq!(bar_width(right - 334., 8), Some(expected - 3.));
        }
    }

    #[test]
    fn respect_limits_and_missing_cpu_samples() {
        assert_eq!(min_width(8), 47.);
        assert_eq!(bar_width(46., 8), None);
        assert_eq!(bar_width(200., 8), Some(10.));
        assert_eq!(bar_width(200., 0), None);
        assert_eq!(bar_width(42., 4), Some(6.));
    }

    #[test]
    fn thresholds_override_normal_gpu_tint() {
        assert_ne!(ink(84, true), ink(84, false));
        for gpu in [false, true] {
            assert_ne!(ink(84, gpu), ink(85, gpu));
            assert_eq!(ink(85, gpu), ink(94, gpu));
            assert_ne!(ink(94, gpu), ink(95, gpu));
        }
    }
}
