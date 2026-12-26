//! 지어낸 값으로 디버그 그래프를 끝까지 그린다. `CARROT_TEST_IMAGES`가 있으면 눈으로 볼 그림을 남긴다.

mod driving;

use std::path::Path;

use components::{Eye, Layers};
use driving::{camera, drive};
use model::{Device, PlotSample};
use raster::cpu::Canvas;
use replay::studio::{Library, Studio, save_png};

/// 실제 값처럼 서로 붙었다 벌어지는 세 줄. 앞차는 잠시 사라진다.
fn sample(mode: i32, time: f32) -> PlotSample {
    let wave = |period: f32, shift: f32| ((time / period + shift) * std::f32::consts::TAU).sin();
    let shake = wave(0.31, 0.0) * 0.06;
    let base = wave(9.0, 0.0) * 0.9 + wave(3.7, 0.3) * 0.35;
    let lead = |value: f32| (!(6.0..8.5).contains(&time)).then_some(value);
    let values = match mode {
        1 => [Some(base + shake), Some(base + wave(7.0, 0.2) * 0.3), Some(base * 1.1 + 0.1)],
        2 => [Some(18.4 + base), Some(18.0 + base * 0.8), Some(base + shake)],
        4 => [Some(base * 0.6), lead(base * 1.4 - 0.5 + shake), lead(-2.0 + wave(12.0, 0.1) * 1.8)],
        7 => [Some(-24.0 + base * 9.0), Some(-23.0 + base * 9.5), Some(-4.2)],
        _ => [Some(base * 32.0), None, None],
    };
    PlotSample { mode, values }
}

#[test]
fn a_full_graph_is_drawn_on_both_screens() {
    let library = Library::open(Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets"))).unwrap();
    let folder = std::env::var("CARROT_TEST_IMAGES");
    for device in [Device::C3, Device::C4] {
        for (mode, bright, turning, locale) in [
            (1, true, false, "ko"),
            (1, false, true, "ko"),
            (2, false, false, "ko"),
            (4, true, true, "en"),
            (7, true, false, "zh-CHS"),
            (8, false, false, "ko"),
        ] {
            let mut studio = Studio::new(&library, None, device, locale).unwrap();
            let mut now = drive(bright, turning);
            for frame in 0..430 {
                let time = f64::from(frame) * 0.05;
                now.plot = Some(sample(mode, time as f32));
                studio.compose(&now, time, Some(Eye::Road), Layers::default());
            }
            let mut canvas = Canvas::default();
            let camera = if bright { camera(238, 150) } else { camera(22, 34) };
            studio.paint_cpu(Some(&camera), &mut canvas);
            assert_eq!(studio.missing(), 0, "{device:?} {mode}");
            if let Ok(folder) = &folder {
                let ground = if bright { "bright" } else { "dark" };
                let turn = if turning { "-turn" } else { "" };
                let name = format!("plot-{device:?}-{mode}-{ground}{turn}-{locale}.png").to_lowercase();
                save_png(&Path::new(folder).join(name), &canvas).unwrap();
            }
        }
    }
}
