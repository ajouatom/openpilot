//! 지어낸 값으로 길 안내와 바뀐 설정속도를 끝까지 그린다. `CARROT_TEST_IMAGES`가 있으면 눈으로 볼 그림을 남긴다.

mod driving;

use std::path::Path;

use components::{Eye, Layers};
use driving::{camera, drive};
use model::{
    Compute, ComputeState, Device, DeviceStatus, LaneGuide, MonitorState, Sides, SpeedLimits, SpeedOverride,
    SpeedOverrideKind, TirePressure,
};
use raster::cpu::Canvas;
use replay::studio::{Library, Studio, save_png};

struct Case {
    name: &'static str,
    bright: bool,
    /// 회전 번호
    turn: i32,
    lead: f32,
    /// 설정속도가 바뀐 뒤 지난 화면 수
    after: Option<u32>,
}

const CASES: [Case; 6] = [
    Case { name: "right", bright: true, turn: 2, lead: 34.1, after: None },
    Case { name: "near", bright: false, turn: 4, lead: 9.0, after: None },
    Case { name: "uturn", bright: false, turn: 7, lead: 16.0, after: None },
    Case { name: "speed-0", bright: true, turn: 1, lead: 34.1, after: Some(0) },
    Case { name: "speed-7", bright: true, turn: 3, lead: 34.1, after: Some(7) },
    Case { name: "speed-12", bright: false, turn: 2, lead: 34.1, after: Some(12) },
];

#[test]
fn guides_and_a_new_speed_are_drawn_on_both_screens() {
    let library = Library::open(Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets"))).unwrap();
    let folder = std::env::var("CARROT_TEST_IMAGES");
    for device in [Device::C3, Device::C4] {
        for case in &CASES {
            let mut studio = Studio::new(&library, None, device, "ko").unwrap();
            let mut now = drive(case.bright, true);
            now.road.lead.as_mut().unwrap().distance = case.lead;
            let turn = now.navigation.turn.as_mut().unwrap();
            (turn.turn, turn.turn_distance, turn.main_text) = (case.turn, 306.0, "삼성역 우회전".into());
            (turn.goal_seconds, turn.goal_distance, turn.atc) = (480.0, 4100.0, "turn prepare".into());
            let list = |values: [i32; 5]| values.into_iter().collect();
            now.navigation.lanes = Some(LaneGuide {
                count: 5,
                turns: list([2, 8, 8, 8, 16]),
                open: list([0, 8, 8, 8, 16]),
                flags: list([0, 0, 0, 0, 128]),
            });
            let changed = 40;
            for frame in 0..=changed + case.after.unwrap_or(0) {
                if frame == changed && case.after.is_some() {
                    now.car.set_speed_kph = Some(90.0);
                }
                studio.compose(&now, f64::from(frame) * 0.05, Some(Eye::Road), Layers::default());
            }
            let mut canvas = Canvas::default();
            let camera = if case.bright { camera(238, 150) } else { camera(22, 34) };
            studio.paint_cpu(Some(&camera), &mut canvas);
            assert_eq!(studio.missing(), 0, "{device:?} {}", case.name);
            if let Ok(folder) = &folder {
                let name = format!("guide-{device:?}-{}.png", case.name).to_lowercase();
                save_png(&Path::new(folder).join(name), &canvas).unwrap();
            }
        }
    }
}

/// 위험한 작은 값이 모두 빨간 판에 적힌 화면.
#[test]
fn small_dangers_are_drawn_on_both_screens() {
    let library = Library::open(Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets"))).unwrap();
    let folder = std::env::var("CARROT_TEST_IMAGES");
    for device in [Device::C3, Device::C4] {
        for (name, bright) in [("bright", true), ("dark", false)] {
            let mut studio = Studio::new(&library, None, device, "ko").unwrap();
            let mut now = drive(bright, true);
            now.car.speed_kph = 128.0;
            now.car.tires =
                Some(TirePressure { front: Sides::new(36.0, 28.0), rear: Sides::new(27.0, 35.0) });
            now.device = Some(DeviceStatus {
                cpu_temp_c: Some(97.0),
                memory_pct: Some(93.0),
                free_space_pct: Some(4.0),
                voltage: Some(11.2),
            });
            now.monitor.state = MonitorState::Warning;
            now.compute = Some(Compute { label: "eGPU".into(), state: ComputeState::Error });
            now.navigation.speed_limits = SpeedLimits { camera_kph: 110.0, camera_kind: 1, road_kph: 110.0 };
            now.navigation.speed_override = Some(SpeedOverride {
                label: "vturn".into(),
                speed_kph: Some(110.0),
                kind: SpeedOverrideKind::Slowdown,
            });
            for frame in 0..=40 {
                studio.compose(&now, f64::from(frame) * 0.05, Some(Eye::Road), Layers::default());
            }
            let mut canvas = Canvas::default();
            let camera = if bright { camera(238, 150) } else { camera(22, 34) };
            studio.paint_cpu(Some(&camera), &mut canvas);
            assert_eq!(studio.missing(), 0, "{device:?} {name}");
            if let Ok(folder) = &folder {
                let name = format!("danger-{device:?}-{name}.png").to_lowercase();
                save_png(&Path::new(folder).join(name), &canvas).unwrap();
            }
        }
    }
}
