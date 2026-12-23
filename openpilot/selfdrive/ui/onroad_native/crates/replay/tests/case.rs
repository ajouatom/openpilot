//! 비교 케이스 읽기. 모두 지어낸 값이다.

use std::{fs, path::Path};

use model::{
    CarrotCruiseState, Clock, ComputeState, Device, IndicatorStatus, MonitorState, Sides, SystemAlert,
    UiSnapshot,
};
use replay::Case;
use serde_json::{Value, json};

fn case(changes: Value) -> Value {
    let mut file = json!({
        "schema": "carrot-hmi.case.v1",
        "device": "c4",
        "locale": "en",
        "fps": 20,
        "vehicle": {},
        "params": {},
        "clock": null,
        "camera": null,
        "frames": [{ "t": 3.0 }],
    });
    for (key, value) in changes.as_object().unwrap() {
        file[key] = value.clone();
    }
    file
}

fn read(changes: Value) -> replay::Result<Case> {
    Case::parse(&case(changes).to_string(), Path::new(""))
}

fn read_frame(frame: Value) -> UiSnapshot {
    read(json!({ "frames": [frame] })).unwrap().frames.remove(0).snapshot
}

#[test]
fn reads_what_to_draw() {
    let case = read(json!({ "only": ["clock", "speed"] })).unwrap();
    assert_eq!((case.device, case.locale.as_str()), (Device::C4, "en"));
    assert_eq!(case.only.unwrap(), ["clock", "speed"]);
    assert_eq!(case.frames[0].time, 3.0);
    assert_eq!(case.camera, None);
    assert!(read(json!({ "device": "c5" })).is_err());
    assert!(read(json!({ "only": [1] })).is_err());
}

#[test]
fn reads_the_clock_in_every_language() {
    let clock = |raw: Value| read(json!({ "clock": raw })).map(|case| case.frames[0].snapshot.clock);
    let design = Clock { hour: 14, minute: 32, month: 12, day: 23, weekday: 3 };
    assert_eq!(clock(json!(null)).unwrap(), design);
    assert_eq!(clock(json!({ "hm": "9:05" })).unwrap(), Clock { hour: 9, minute: 5, ..design });
    for date in ["1-4(일)", "01-04(Sun)", "1-4(日)"] {
        let sunday = Clock { month: 1, day: 4, weekday: 0, ..design };
        assert_eq!(clock(json!({ "date": date })).unwrap(), sunday, "{date}");
    }
    for wrong in [json!({ "hm": "25:00" }), json!({ "hm": "noon" }), json!({ "date": "13-1(일)" })] {
        assert!(clock(wrong.clone()).is_err(), "{wrong}");
    }
}

#[test]
fn scene_values_stay_as_drawn() {
    let snapshot = read_frame(json!({
        "engaged": true,
        "state": "override",
        "tbt": { "xTurnInfo": 2, "roadName": "가로수길", "mainText": "우회전" },
        "indicator": { "text1": "우", "text2": "대기", "status": "confirmed" },
        "vEgoMps": 11.0,
        "tFollowM": 20.0,
    }));
    assert!(snapshot.drive.engaged);
    let turn = snapshot.navigation.turn.unwrap();
    assert_eq!((turn.road_name.as_str(), turn.main_text.as_str()), ("가로수길", "우회전"));
    assert_eq!(snapshot.navigation.indicator.unwrap().status, IndicatorStatus::Confirmed);
    assert_eq!((snapshot.car.v_ego_mps, snapshot.plan.follow_distance), (11.0, Some(20.0)));
}

#[test]
fn values_only_the_device_knows_can_be_given() {
    let snapshot = read_frame(json!({
        "carLost": true,
        "carrotCruise": true,
        "carrotCruiseState": "waiting",
        "laneChangeAssist": { "right": true },
        "dm": { "state": "eyes_unknown" },
        "alert": { "size": 3, "status": 2, "system": "take_control" },
    }));
    assert!(snapshot.car.lost && snapshot.settings.metric);
    assert_eq!(snapshot.car.carrot_cruise_state, CarrotCruiseState::Waiting);
    assert_eq!(snapshot.car.lane_change_assist, Sides::new(false, true));
    assert_eq!(snapshot.car.driving_mode, None);
    assert_eq!(snapshot.monitor.state, MonitorState::EyesUnknown);
    assert_eq!(snapshot.drive.alert.unwrap().system, Some(SystemAlert::TakeControl));

    let snapshot = read_frame(json!({ "carrotCruise": true, "dm": "lockout" }));
    assert_eq!(snapshot.car.carrot_cruise_state, CarrotCruiseState::Active);
    assert_eq!(snapshot.monitor.state, MonitorState::Lockout);
    let imperial = read(json!({ "params": { "IsMetric": false } })).unwrap();
    assert!(!imperial.frames[0].snapshot.settings.metric);
}

#[test]
fn compute_unit_comes_as_name_or_object() {
    let unit = |frame: Value| read_frame(frame).compute.map(|unit| (unit.label, unit.state));
    let named = unit(json!({ "egpu": "eGPU", "egpuState": "ready" }));
    assert_eq!(named, Some(("eGPU".to_owned(), ComputeState::Ready)));
    let object =
        unit(json!({ "egpu": { "label": "jetSON", "state": "compile_pending" }, "egpuState": "ready" }));
    assert_eq!(object, Some(("jetSON".to_owned(), ComputeState::CompilePending)));
    assert_eq!(unit(json!({ "egpu": null, "egpuState": "" })), None);
}

#[test]
fn camera_file_sits_next_to_the_case() {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("case");
    fs::create_dir_all(&folder).unwrap();
    fs::write(folder.join("camera.nv12"), [1, 2, 3, 4, 5, 6, 7, 8, 128, 129, 130, 131]).unwrap();
    let load = |width: u32, height: u32| {
        let camera = json!({ "file": "camera.nv12", "width": width, "height": height });
        fs::write(folder.join("case.json"), case(json!({ "camera": camera })).to_string()).unwrap();
        Case::load(folder.join("case.json"))
    };
    let camera = load(4, 2).unwrap().camera.unwrap();
    assert_eq!((camera.y, camera.uv), (vec![1, 2, 3, 4, 5, 6, 7, 8], vec![128, 129, 130, 131]));
    assert!(load(4, 4).is_err());
    assert!(load(3, 2).is_err());
}
