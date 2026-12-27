//! 글자가 가장 많은 화면도 글자를 모으는 판에 모두 들어가는지 본다. 모자라면 두 그리기가 똑같이 빠뜨려
//! 서로 견주는 것으로는 알 수 없다.

use std::path::Path;

use components::{Frame, Layers, Press, Screen};
use model::{
    Alert, AlertSize, AlertStatus, Clock, Compute, ComputeState, Device, DeviceStatus, DrivingMode,
    ImpactNotice, Lead, Line, Point3, Sides, Signal, SpeedLimits, SpeedOverride, SpeedOverrideKind,
    TirePressure, TurnGuide, UiSnapshot,
};
use raster::{Assets, Stage};
use replay::studio::Library;
use scene::{Point, Scene};

fn crowded() -> UiSnapshot {
    let mut now = UiSnapshot::default();
    (now.drive.started, now.drive.engaged) = (true, true);
    now.drive.alert = Some(Alert {
        text1: "openpilot 사용 불가".into(),
        text2: "카메라 장면을 받지 못했습니다. 잠시 뒤 다시 시도하세요".into(),
        size: AlertSize::Mid,
        status: AlertStatus::Critical,
        ..Alert::default()
    });
    now.car.driving_mode = Some(DrivingMode::Normal);
    now.car.gear.push_str("D8");
    now.compute = Some(Compute { state: ComputeState::Ready, ..Compute::default() });
    let navigation = &mut now.navigation;
    navigation.signal = Signal::Red;
    navigation.speed_limits = SpeedLimits { camera_kph: 110.0, camera_kind: 1, road_kph: 80.0 };
    navigation.speed_override = Some(SpeedOverride {
        label: "vturn".into(),
        speed_kph: Some(67.0),
        kind: SpeedOverrideKind::Slowdown,
    });
    navigation.road_name = "서울양양고속도로".into();
    navigation.turn = Some(TurnGuide {
        turn: 12,
        turn_distance: 1890.0,
        main_text: "춘천분기점에서 오른쪽 방향".into(),
        goal_distance: 123_400.0,
        goal_seconds: 5430.0,
        ..TurnGuide::default()
    });
    let line = |y: f32| (0..33).map(|i| Point3 { x: i as f32 * 3.0, y, z: 1.2 }).collect::<Line>();
    now.road.path = line(0.0);
    now.road.lanes = [line(-5.4), line(-1.8), line(1.8), line(5.4)];
    (now.road.lane_probs, now.road.lane_show) = ([1.0; 4], [1.0; 4]);
    now.road.lead = Some(Lead { distance: 34.5, ..Lead::default() });
    now.device = Some(DeviceStatus {
        cpu_temp_c: Some(63.7),
        memory_pct: Some(69.0),
        free_space_pct: Some(46.5),
        voltage: Some(13.9),
    });
    now.car.tires = Some(TirePressure { front: Sides::new(35.0, 36.0), rear: Sides::new(34.0, 37.0) });
    now.clock = Clock { hour: 14, minute: 59, month: 12, day: 30, weekday: 3 };
    now
}

/// 붐비는 화면 위에 더 얹거나 바꿔 띄우는 것.
#[derive(Clone, Copy, Debug)]
enum Extra {
    Nothing,
    Sidebar,
    FullAlert,
    Impact,
}

#[test]
fn every_letter_of_a_crowded_screen_has_a_place() {
    for (device, locale) in
        [(Device::C3, "ko"), (Device::C3, "zh-CHS"), (Device::C4, "ko"), (Device::C4, "zh-CHS")]
    {
        fits(device, locale, 1.0);
    }
}

/// 브라우저는 창 크기에 맞춰 키우거나 줄여 그린다. 그때도 빠지는 글자가 없어야 한다.
#[test]
fn every_letter_has_a_place_at_other_sizes() {
    let widths = [(Device::C3, [650.0, 1688.0, 3024.0]), (Device::C4, [390.0, 1170.0, 1608.0])];
    for (device, widths) in widths {
        for width in widths {
            fits(device, "ko", width / components::size(device).0);
        }
    }
}

fn fits(device: Device, locale: &str, k: f32) {
    let assets = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets"));
    let library = Library::open(assets).unwrap();
    let images = Assets::load(&assets.join("images")).unwrap();
    let mut stage = Stage::enlarged(images, components::size(device).0, k);
    let mut plain = 0;
    for extra in [Extra::Nothing, Extra::Sidebar, Extra::FullAlert, Extra::Impact] {
        let mut screen = Screen::new(device, locale);
        let (mut scene, mut now) = (Scene::default(), crowded());
        scene.enlarge(k);
        match extra {
            Extra::Nothing => {}
            // C4 에는 사이드바가 없다.
            Extra::Sidebar if device == Device::C4 => continue,
            Extra::Sidebar => {
                let road = Point::new(1080.0, 700.0);
                screen.touch(&now, Press::Down, road);
                screen.touch(&now, Press::Up, road);
            }
            Extra::FullAlert => now.drive.alert.as_mut().unwrap().size = AlertSize::Full,
            Extra::Impact => now.shell.impact = Some(ImpactNotice::default()),
        }
        let mut most = 0;
        for kph in 0..200 {
            now.car.speed_kph = kph as f32;
            now.car.set_speed_kph = Some((200 - kph) as f32);
            now.road.lead.as_mut().unwrap().distance = 10.0 + kph as f32 * 0.7;
            let time = f64::from(kph) * 0.05;
            let frame = Frame { snapshot: &now, time, video: None, layers: Layers::default() };
            screen.compose(frame, library.fonts(), &mut scene);
            stage.prepare(&scene, library.fonts());
            assert_eq!(stage.missing(), 0, "{device:?} {locale} {k} {extra:?} {kph} km/h");
            most = most.max(scene.glyphs.len() + scene.items.len());
        }
        match extra {
            Extra::Nothing => {
                assert!(most > 60, "화면이 붐비지 않는다: {device:?} {locale} {most}");
                plain = most;
            }
            _ => assert_ne!(most, plain, "{device:?} {locale} {extra:?}: 화면이 바뀌지 않았다"),
        }
    }
}
