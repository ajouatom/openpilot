//! C4 CPU and GPU load. Align each edge independently to keep the gaps crisp.
use crate::paint::color;
use openpilot_ui_framework::{
    draw::Draw,
    geometry::{Point, Rect},
    Error,
};

const GAP: f32 = 2.;
const GPU_EXTRA: f32 = 4.;
const MIN_BAR: f32 = 3.;
const HEIGHT: f32 = 38.;

pub(super) fn min_width(cpus: u32) -> f32 {
    if cpus == 0 {
        return 0.;
    }
    cpus as f32 * (MIN_BAR + GAP) + MIN_BAR + GPU_EXTRA
}

fn bar_width(space: f32, cpus: u32) -> Option<f32> {
    if cpus == 0 || space < min_width(cpus) {
        return None;
    }
    let count = cpus as f32;
    Some(((space - count * GAP - GPU_EXTRA) / (count + 1.)).min(21.))
}

fn track(x: f32, top: f32, width: f32) -> Rect {
    Rect {
        x: x.round(),
        y: top,
        width: (x + width).round() - x.round(),
        height: HEIGHT,
    }
}

fn fill_height(percent: i8) -> f32 {
    (HEIGHT * f32::from(percent.clamp(0, 100)) / 100.).round()
}

fn ink(percent: i8, gpu: bool) -> u32 {
    match percent {
        95.. => color(255, 80, 80, 255),
        85.. => color(250, 199, 117, 255),
        _ if gpu => color(100, 228, 190, 255),
        _ => color(239, 247, 255, 255),
    }
}

pub(super) fn paint(
    draw: &mut dyn Draw,
    [mut x, top]: [f32; 2],
    right: f32,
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
        let bar = track(x, top, width);
        let base = if is_gpu {
            color(35, 100, 87, 255)
        } else {
            color(61, 83, 98, 255)
        };
        draw.rounded(bar, 2. / bar.width, base)?;
        let fill = fill_height(value);
        if fill > 0. {
            draw.rounded(
                Rect {
                    y: top + HEIGHT - fill,
                    height: fill,
                    ..bar
                },
                0.,
                ink(value, is_gpu),
            )?;
        }
        for quarter in [0.25, 0.5, 0.75] {
            let y = top + HEIGHT * quarter + 0.5;
            draw.line(
                Point { x: bar.x, y },
                Point {
                    x: bar.x + bar.width,
                    y,
                },
                1.,
                color(6, 17, 24, 98),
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
    fn nine_bars_fill_the_space_up_to_the_status_icons() {
        for start in [238., 298., 301., 329.] {
            for right in [406., 410., 415., 419., 435., 439.] {
                let width = bar_width(right - start, 8).unwrap();
                let mut x = start;
                let mut end = start;
                for i in 0..9 {
                    if i == 8 {
                        x += GPU_EXTRA;
                    }
                    let bar = track(x, 4., width);
                    if i > 0 {
                        assert_eq!(bar.x - end, if i == 8 { 6. } else { 2. });
                    }
                    assert!((bar.width - width).abs() < 1.);
                    assert_eq!(bar.y + bar.height, 42.);
                    end = bar.x + bar.width;
                    x += width + GAP;
                }
                assert_eq!(end, right);
            }
        }
    }

    #[test]
    fn no_minimum_load_or_missing_samples() {
        assert_eq!(min_width(8), 47.);
        assert_eq!(bar_width(46., 8), None);
        assert_eq!(bar_width(200., 0), None);
        assert_eq!(bar_width(42., 4), Some(6.));
        assert_eq!(
            [-1, 0, 1, 2, 50, 100, 127].map(fill_height),
            [0., 0., 0., 1., 19., 38., 38.]
        );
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
