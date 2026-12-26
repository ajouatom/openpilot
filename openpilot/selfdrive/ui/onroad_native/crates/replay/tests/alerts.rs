//! 지어낸 값으로 알림 카드를 끝까지 그린다. `CARROT_TEST_IMAGES`가 있으면 눈으로 볼 그림을 남긴다.

mod driving;

use std::path::Path;

use components::{Eye, Layers};
use driving::{camera, drive};
use model::{Alert, AlertSize, AlertStatus, Device, Indicator, UiSnapshot};
use raster::cpu::Canvas;
use replay::studio::{Library, Studio, save_png};

struct Case {
    name: &'static str,
    bright: bool,
    words: [&'static str; 2],
    size: AlertSize,
    status: AlertStatus,
    kind: &'static str,
    signal: bool,
    /// 뜬 뒤 지난 화면 수
    after: u32,
}

const CASES: [Case; 7] = [
    Case {
        name: "notice",
        bright: true,
        words: ["보정 중: 42%", "24 km/h 이상으로 주행하세요"],
        size: AlertSize::Mid,
        status: AlertStatus::Normal,
        kind: "calibrationIncomplete/permanent",
        signal: false,
        after: 20,
    },
    Case {
        name: "folded",
        bright: false,
        words: ["보정 중: 42%", "24 km/h 이상으로 주행하세요"],
        size: AlertSize::Mid,
        status: AlertStatus::Normal,
        kind: "calibrationIncomplete/permanent",
        signal: false,
        after: 180,
    },
    Case {
        name: "caution",
        bright: true,
        words: ["핸들을 잡아주세요", "조향제어가 불가능한 속도입니다"],
        size: AlertSize::Mid,
        status: AlertStatus::UserPrompt,
        kind: "steerSaturated/warning",
        signal: true,
        after: 20,
    },
    Case {
        name: "coming",
        bright: true,
        words: ["전방을 주시하세요", ""],
        size: AlertSize::Small,
        status: AlertStatus::UserPrompt,
        kind: "driverDistracted1/warning",
        signal: false,
        after: 1,
    },
    Case {
        name: "danger",
        bright: false,
        words: ["핸들을 즉시 잡아주세요", "카메라 프레임 레이트가 낮습니다"],
        size: AlertSize::Full,
        status: AlertStatus::Critical,
        kind: "cameraFrameRate/immediateDisable",
        signal: false,
        after: 20,
    },
    Case {
        name: "long",
        bright: true,
        words: [
            "Calibration Invalid: Remount Device & Recalibrate",
            "Remount Device (Pitch: -12.3°, Yaw: 10.4°)",
        ],
        size: AlertSize::Mid,
        status: AlertStatus::Normal,
        kind: "calibrationInvalid/permanent",
        signal: false,
        after: 20,
    },
    Case {
        name: "signal",
        bright: true,
        words: ["", ""],
        size: AlertSize::Small,
        status: AlertStatus::Normal,
        kind: "",
        signal: true,
        after: 20,
    },
];

fn told(case: &Case, now: &UiSnapshot) -> UiSnapshot {
    let mut now = now.clone();
    let [text1, text2] = case.words.map(str::to_owned);
    if !text1.is_empty() {
        let (size, status, kind) = (case.size, case.status, case.kind.to_owned());
        now.drive.alert = Some(Alert { text1, text2, size, status, kind, ..Alert::default() });
    }
    if case.signal {
        let text1 = "우 · ATC 차선변경 · 준비".into();
        now.navigation.indicator = Some(Indicator { text1, ..Indicator::default() });
    }
    now
}

#[test]
fn cards_are_drawn_on_both_screens() {
    let library = Library::open(Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets"))).unwrap();
    let folder = std::env::var("CARROT_TEST_IMAGES");
    for device in [Device::C3, Device::C4] {
        for case in &CASES {
            let mut studio = Studio::new(&library, None, device, "ko").unwrap();
            let plain = drive(case.bright, true);
            let told = told(case, &plain);
            let start = 20;
            for frame in 0..=start + case.after {
                let now = if frame < start { &plain } else { &told };
                studio.compose(now, f64::from(frame) * 0.05, Some(Eye::Road), Layers::default());
            }
            let mut canvas = Canvas::default();
            let camera = if case.bright { camera(238, 150) } else { camera(22, 34) };
            studio.paint_cpu(Some(&camera), &mut canvas);
            assert_eq!(studio.missing(), 0, "{device:?} {}", case.name);
            if let Ok(folder) = &folder {
                let name = format!("alert-{device:?}-{}.png", case.name).to_lowercase();
                save_png(&Path::new(folder).join(name), &canvas).unwrap();
            }
        }
    }
}
