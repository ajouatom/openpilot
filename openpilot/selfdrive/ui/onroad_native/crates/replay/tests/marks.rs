//! 도로 위 새 표시를 지어낸 값으로 끝까지 그린다. `CARROT_TEST_IMAGES`가 있으면 눈으로 볼 그림과 그리는 데 든 것을 남긴다.

mod driving;

use std::fmt::Write;
use std::path::Path;
use std::time::Instant;

use components::{Eye, Layer, Layers};
use driving::{camera, drive};
use model::{ControlState, CutIn, Device, LeadSource, Line, Point3, Signal, UiSnapshot};
use raster::cpu::Canvas;
use replay::studio::{Library, Studio, save_png};

/// 새 표시들. 이것을 뺀 그림과 견준다.
const MARKS: [Layer; 3] = [Layer::CurveWall, Layer::CutIn, Layer::FollowLine];
const FRAMES: u32 = 60;

struct Case {
    name: &'static str,
    bright: bool,
    change: fn(&mut UiSnapshot, f32),
}

const CASES: [Case; 9] = [
    Case { name: "curve", bright: false, change: curve },
    Case { name: "cut-in", bright: true, change: cut_in },
    Case { name: "signal", bright: false, change: signal },
    Case { name: "follow", bright: true, change: follow },
    Case { name: "close", bright: true, change: close },
    Case { name: "ramp", bright: false, change: ramp },
    Case { name: "lane-change", bright: true, change: lane_change },
    Case { name: "slowdown", bright: true, change: slowdown },
    Case { name: "retake", bright: false, change: retake },
];

/// 반지름 `radius`(m)로 굽은 길. 오른쪽으로 굽으면 양수다.
fn bend(line: &mut Line, radius: f32) {
    for point in line {
        point.y += point.x * point.x / (2.0 * radius);
    }
}

fn curve(now: &mut UiSnapshot, travelled: f32) {
    let road = &mut now.road;
    bend(&mut road.path, 130.0);
    road.lanes.iter_mut().for_each(|lane| bend(lane, 130.0));
    (road.lead, road.lane_kinds) = (None, [24, 10]);
    road.curve.travelled = travelled;
    road.curve.lateral = std::iter::repeat_n(2.4, 80).collect();
}

fn cut_in(now: &mut UiSnapshot, _: f32) {
    let road = &mut now.road;
    (road.cut_in, road.lane_kinds) = (Some(CutIn { from_right: false, distance: 27.0 }), [10, 31]);
    let lead = road.lead.as_mut().unwrap();
    (lead.distance, lead.source) = (52.0, LeadSource::Track);
}

fn signal(now: &mut UiSnapshot, _: f32) {
    now.navigation.signal = Signal::Red;
    (now.car.speed_kph, now.road.lane_mode, now.road.lane_kinds) = (81.0, true, [21, 17]);
    now.road.lead.as_mut().unwrap().source = LeadSource::Scc;
}

fn follow(now: &mut UiSnapshot, _: f32) {
    now.plan.follow_distance = Some(24.0);
    now.road.lead.as_mut().unwrap().distance = 58.0;
}

fn close(now: &mut UiSnapshot, _: f32) {
    let lead = now.road.lead.as_mut().unwrap();
    (lead.distance, lead.source) = (5.2, LeadSource::Scc);
}

/// 녹화하며 반지름 60 m 나들목을 돈다. 막 설정속도를 올렸다. 선의 점은 모델처럼 멀수록 성기다.
fn ramp(now: &mut UiSnapshot, travelled: f32) {
    let road = &mut now.road;
    for line in core::iter::once(&mut road.path).chain(&mut road.lanes).chain(&mut road.edges) {
        let Some(Point3 { y, z, .. }) = line.first().copied() else { continue };
        let own = 60.0 - y;
        let on = |x: f32| Point3 { x, y: 60.0 - (own * own - x * x).sqrt(), z };
        *line = (0..16).map(|i| on(192.0 * (i as f32 / 32.0).powi(2))).collect();
    }
    (road.lead, road.lane_kinds) = (None, [24, 10]);
    now.settings.show_tire_trajectory = true;
    now.recording = true;
    let raised = travelled > (f64::from(FRAMES) * 0.05 - 0.6) as f32 * now.car.v_ego_mps;
    now.car.set_speed_kph = Some(if raised { 110.0 } else { 80.0 });
}

/// 옆 차가 있는 왼쪽으로 차선을 넘는 중이다. 막 설정속도를 내렸다.
fn lane_change(now: &mut UiSnapshot, travelled: f32) {
    let road = &mut now.road;
    for point in &mut road.path {
        let k = (point.x / 60.0).min(1.0);
        point.y -= 2.4 * k * k * (3.0 - 2.0 * k);
    }
    road.lanes.iter_mut().flatten().for_each(|point| point.y += 1.2);
    (road.lead, road.lane_mode, road.lane_kinds) = (None, true, [10, 10]);
    road.curve.travelled = travelled;
    road.curve.lateral = std::iter::repeat_n(-1.4, 80).collect();
    now.settings.show_tire_trajectory = true;
    (now.car.blinker.left, now.car.lane_changing, now.car.blindspot.left.oem) = (true, true, true);
    let lowered = travelled > (f64::from(FRAMES) * 0.05 - 0.08) as f32 * now.car.v_ego_mps;
    now.car.set_speed_kph = Some(if lowered { 70.0 } else { 80.0 });
}

/// 당근이 곧 속도를 줄인다.
fn slowdown(now: &mut UiSnapshot, _: f32) {
    now.plan.slowdown_kph = Some(12.0);
}

/// 운전자가 밟던 가속 페달을 막 놓았다.
fn retake(now: &mut UiSnapshot, travelled: f32) {
    if travelled < (f64::from(FRAMES) * 0.05 - 0.25) as f32 * now.car.v_ego_mps {
        now.drive.state = ControlState::Override;
    }
}

#[test]
fn new_marks_are_drawn_on_both_screens() {
    let library = Library::open(Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets"))).unwrap();
    let folder = std::env::var("CARROT_TEST_IMAGES");
    let mut costs = String::from("그림\t화면\t조각\t꼭짓점\t셈(us)\n");
    for device in [Device::C3, Device::C4] {
        for case in &CASES {
            let mut shapes = [0; 2];
            for (i, layers) in [Layers::default(), Layers::default().without(MARKS)].into_iter().enumerate() {
                let mut studio = Studio::new(&library, None, device, "ko").unwrap();
                let mut spent = 0.0;
                for frame in 0..=FRAMES {
                    let time = f64::from(frame) * 0.05;
                    let mut now = drive(case.bright, false);
                    let travelled = time as f32 * now.car.v_ego_mps;
                    (case.change)(&mut now, travelled);
                    let start = Instant::now();
                    studio.compose(&now, time, Some(Eye::Road), layers);
                    // 처음 몇 장은 자리를 잡느라 느리다.
                    spent += if frame > 10 { start.elapsed().as_secs_f64() } else { 0.0 };
                }
                let scene = studio.scene();
                shapes[i] = scene.vertices.len();
                let each = spent * 1e6 / f64::from(FRAMES - 10);
                let kind = if i == 0 { "" } else { " (새 표시 없이)" };
                let (items, vertices) = (scene.items.len(), scene.vertices.len());
                writeln!(costs, "{}{kind}\t{device:?}\t{items}\t{vertices}\t{each:.0}", case.name).unwrap();
                if i == 1 {
                    continue;
                }
                let mut canvas = Canvas::default();
                let camera = if case.bright { camera(238, 150) } else { camera(22, 34) };
                studio.paint_cpu(Some(&camera), &mut canvas);
                assert_eq!(studio.missing(), 0, "{device:?} {}", case.name);
                if let Ok(folder) = &folder {
                    let name = format!("marks-{device:?}-{}.png", case.name).to_lowercase();
                    save_png(&Path::new(folder).join(name), &canvas).unwrap();
                }
            }
            let has_marks = matches!(case.name, "curve" | "cut-in" | "follow");
            // C4 는 좁아 앞차 거리와 TF 를 함께 두지 못할 때가 있다.
            if has_marks && (device == Device::C3 || case.name != "follow") {
                assert!(shapes[0] > shapes[1], "{device:?} {}", case.name);
            }
        }
    }
    if let Ok(folder) = &folder {
        std::fs::write(Path::new(folder).join("marks.txt"), costs).unwrap();
    }
}
