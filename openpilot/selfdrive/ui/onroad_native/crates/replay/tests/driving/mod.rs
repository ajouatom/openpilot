//! 지어낸 주행 장면. 실제 주행의 영상과 위치는 저장소에 넣지 않는다.

use model::{Clock, DeviceStatus, DrivingMode, Lead, Light, Line, Point3, TurnGuide, UiSnapshot};
use replay::CameraFrame;

/// 위는 하늘, 아래는 도로처럼 밝기만 다른 장면.
pub fn camera(sky: u8, ground: u8) -> CameraFrame {
    let (width, height) = (1928, 1208);
    let y = (0..height).flat_map(|row| {
        let k = ((row as f32 / height as f32 - 0.42) / 0.06).clamp(0.0, 1.0);
        let level = f32::from(sky) + (f32::from(ground) - f32::from(sky)) * k;
        std::iter::repeat_n(level as u8, width)
    });
    CameraFrame { width, height, y: y.collect(), uv: vec![128; width * height / 2] }
}

pub fn drive(bright: bool, turning: bool) -> UiSnapshot {
    let mut now = UiSnapshot::default();
    (now.drive.started, now.drive.engaged, now.drive.lat_active) = (true, true, true);
    (now.car.v_ego_mps, now.car.speed_kph, now.car.set_speed_kph) = (18.0, 66.0, Some(80.0));
    now.car.driving_mode = Some(DrivingMode::Normal);
    now.car.gear.push('D');
    let line = |y: f32| (0..33).map(|i| Point3 { x: i as f32 * 3.0, y, z: 1.2 }).collect::<Line>();
    now.road.path = line(0.0);
    now.road.lanes = [line(-5.4), line(-1.8), line(1.8), line(5.4)];
    (now.road.lane_probs, now.road.lane_show) = ([1.0; 4], [1.0; 4]);
    now.road.lead = Some(Lead { distance: 32.0, ..Lead::default() });
    now.device = Some(DeviceStatus {
        cpu_temp_c: Some(56.0),
        memory_pct: Some(74.0),
        free_space_pct: Some(46.0),
        voltage: Some(13.9),
    });
    now.clock = Clock { hour: 14, minute: 32, month: 12, day: 23, weekday: 3 };
    now.navigation.speed_limits.road_kph = 70.0;
    if turning {
        now.navigation.turn = Some(TurnGuide { turn: 2, turn_distance: 230.0, ..TurnGuide::default() });
        now.navigation.junction = "삼성역 분기".into();
    }
    let (sky, ground, exposure) = if bright { (0.92, 0.62, 10.0) } else { (0.08, 0.1, 90.0) };
    now.light = Some(Light { sky, ground, exposure });
    now
}
