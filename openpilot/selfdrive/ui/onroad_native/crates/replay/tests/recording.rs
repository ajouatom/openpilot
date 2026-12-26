//! 주행 기록 읽기. 모두 지어낸 값이다.

use model::{ControlState, CutIn, DrivingMode, LeadSource, MonitorState, RoadSensor};
use replay::{Frame, Recording};
use serde_json::{Value, json};

fn read(params: Value, frames: Value) -> Recording {
    let file = json!({
        "schema": "carrot.replay.v1",
        "fps": 20,
        "vehicle": { "roadSensor": "ox03c10", "maxLateralAccel": 2.5 },
        "params": params,
        "frames": frames,
    });
    Recording::parse(&file.to_string()).unwrap()
}

fn read_one(frame: Value) -> Frame {
    read(json!({}), json!([frame])).frames.remove(0)
}

#[test]
fn rejects_other_files() {
    assert!(Recording::parse(r#"{"schema":"other","frames":[{}]}"#).is_err());
    assert!(Recording::parse(r#"{"schema":"carrot.replay.v1","frames":[]}"#).is_err());
    assert!(Recording::parse(r#"{"schema":"carrot.replay.v1","frames":[1]}"#).is_err());
}

#[test]
fn empty_frame_uses_defaults() {
    let recording = read(json!({ "ShowDebugUI": "1" }), json!([{}]));
    let Frame { time, snapshot } = &recording.frames[0];
    assert_eq!((recording.fps, *time), (20.0, 0.05));
    assert!(snapshot.drive.started && snapshot.drive.ignition && snapshot.drive.engaged);
    assert_eq!(snapshot.drive.state, ControlState::Engaged);
    assert_eq!(snapshot.car.gear.as_str(), "D");
    assert_eq!(snapshot.road.lane_kinds, [-1, -1]);
    assert_eq!(snapshot.vehicle.road_sensor, RoadSensor::Ox03c10);
    assert!(snapshot.settings.show_debug_ui);
    assert_eq!(snapshot.clock.hm().as_str(), "14:32");
    assert_eq!(snapshot.device, None);
}

#[test]
fn time_always_moves_forward() {
    let recording = read(json!({}), json!([{ "t": 1.0 }, { "t": 1.0 }, { "t": 0.5 }, { "t": 1.2 }]));
    let times: Vec<f64> = recording.frames.iter().map(|frame| (frame.time * 100.0).round()).collect();
    assert_eq!(times, [100.0, 105.0, 110.0, 120.0]);
}

#[test]
fn params_fill_only_missing_settings() {
    let recording = read(
        json!({ "ShowDateTime": "2", "ShowTpms": "0", "ShareData": "1" }),
        json!([{ "showTpms": 3 }, { "showDateTime": null }]),
    );
    let [first, second] = [0, 1].map(|index| recording.frames[index].snapshot.settings);
    assert_eq!((first.show_date_time, first.show_tpms, first.share_data), (2, 3, true));
    assert_eq!((second.show_date_time, second.show_tpms), (1, 0));
}

#[test]
fn first_values_fill_leading_frames() {
    let late = json!({
        "path": [[0, 0, 0], [5, 0, 0]],
        "drivingMode": "safe",
        "device": { "cpuTempC": 60, "voltage": 13.5 },
        "borderInfo": { "steerRatio": 15.0 },
        "leadOne": { "dRel": 30, "status": true },
    });
    let recording = read(json!({}), json!([{ "device": { "cpuTempC": 0 } }, {}, late]));
    let first = &recording.frames[0].snapshot;
    assert_eq!(first.road.path.len(), 2);
    assert_eq!(first.car.driving_mode, Some(DrivingMode::Safe));
    assert_eq!(first.device.and_then(|device| device.cpu_temp_c), Some(60.0));
    assert_eq!(first.device.and_then(|device| device.voltage), Some(13.5));
    assert_eq!(first.lateral.steer_ratio, Some(15.0));
    assert_eq!(first.road.lead.map(|lead| lead.distance), Some(30.0));
}

#[test]
fn late_values_do_not_reach_past_the_limit() {
    let mut frames = vec![json!({}); 7];
    frames.push(json!({ "drivingMode": "eco" }));
    let recording = read(json!({}), json!(frames));
    assert_eq!(recording.frames[0].snapshot.car.driving_mode, Some(DrivingMode::Normal));
}

#[test]
fn far_points_are_cut_after_the_limit() {
    let points: Vec<_> = (0..12).map(|step| json!([step * 20, 0.5, 1])).collect();
    let road = read_one(json!({ "path": points, "laneLines": [[], points] })).snapshot.road;
    assert_eq!(road.path.last().map(|point| point.x), Some(120.0));
    assert_eq!(road.path.len(), 7);
    assert_eq!(road.lanes.each_ref().map(|lane| lane.len()), [0, 7, 0, 0]);
}

#[test]
fn lines_say_how_much_to_show() {
    let road = read_one(json!({ "laneLineProbs": [0.1, 0.9, 0.25, null] })).snapshot.road;
    assert_eq!((road.lane_show, road.edge_show), ([0.0, 1.0, 1.0, 1.0], [1.0; 2]));
    let road = read_one(json!({
        "laneLineProbs": [0.1, 0.9, 0.9, 0.9], "laneShow": [0.5, 0, 7, null], "edgeShow": [0.25, -1],
    }));
    let road = road.snapshot.road;
    assert_eq!((road.lane_show, road.edge_show), ([0.5, 0.0, 1.0, 1.0], [0.25, 0.0]));
}

#[test]
fn the_road_ahead_is_read() {
    let road = read_one(json!({
        "curve": { "travelled": 12.5, "lateral": vec![1.5; 200] }, "cutIn": { "side": 1, "distance": 24 },
    }));
    let road = road.snapshot.road;
    assert_eq!((road.curve.travelled, road.curve.lateral.len(), road.curve.lateral[79]), (12.5, 80, 1.5));
    assert_eq!(road.cut_in, Some(CutIn { from_right: true, distance: 24.0 }));
    for nothing in [json!(null), json!({ "side": 0, "distance": 9 }), json!({ "side": -1 })] {
        let road = read_one(json!({ "cutIn": nothing })).snapshot.road;
        assert!(road.cut_in.is_none() && road.curve.lateral.is_empty());
    }
}

#[test]
fn a_lead_says_who_measured_it() {
    let source = |radar: bool, id: Value| {
        let lead = json!({ "dRel": 30, "radar": radar, "radarTrackId": id });
        read_one(json!({ "leadOne": lead })).snapshot.road.lead.unwrap().source
    };
    assert_eq!(source(true, json!(null)), LeadSource::Scc);
    assert_eq!(source(true, json!(0)), LeadSource::Scc);
    assert_eq!(source(true, json!(12)), LeadSource::Track);
    assert_eq!(source(false, json!(12)), LeadSource::Vision);
    assert_eq!(source(true, json!(-1)), LeadSource::Vision);
}

#[test]
fn steering_by_hand_is_an_override() {
    let drive = read_one(json!({ "engaged": true, "steeringPressed": true })).snapshot.drive;
    assert_eq!((drive.state, drive.engaged), (ControlState::Override, false));
    let parked = read_one(json!({ "started": false, "state": "engaged" })).snapshot.drive;
    assert_eq!((parked.state, parked.ignition), (ControlState::Disengaged, false));
}

#[test]
fn placeholders_become_nothing() {
    let snapshot = read_one(json!({
        "tbt": { "xTurnInfo": -1, "nGoPosDist": 0, "nGoPosTime": 0, "roadName": "route=1" },
        "signalAssist": { "color": 0, "action": 0, "stale": false },
        "alert": { "text1": "", "text2": "", "size": 2 },
        "override": { "active": false, "label": "MAX", "speedKph": 80 },
        "leadOne": { "dRel": 20, "status": false },
        "tpms": { "fl": 30, "fr": null, "rl": 30, "rr": 30 },
        "calib": { "rpy": [0, 0.1, 0], "status": 0 },
    }))
    .snapshot;
    assert_eq!(snapshot.navigation.turn, None);
    assert_eq!(snapshot.navigation.signal_assist, None);
    assert_eq!(snapshot.navigation.speed_override, None);
    assert_eq!(snapshot.drive.alert, None);
    assert_eq!(snapshot.road.lead, None);
    assert_eq!(snapshot.road.calibration.rpy, None);
    assert_eq!(snapshot.car.tires, None);
}

#[test]
fn recorded_guide_forgets_real_names() {
    let guide = json!({ "xTurnInfo": 2, "xDistToTurn": 120, "roadName": "가로수길", "mainText": "우회전" });
    let turn = read_one(json!({ "tbt": guide })).snapshot.navigation.turn.unwrap();
    assert_eq!((turn.turn, turn.turn_distance), (2, 120.0));
    assert!(turn.road_name.is_empty() && turn.main_text.is_empty());
}

#[test]
fn stop_object_needs_every_condition() {
    let ready = json!({
        "carControlEnabled": true, "carControlLongActive": true, "stopObjectActive": true, "signalStopObject": true,
    });
    assert_eq!(read_one(ready.clone()).snapshot.road.stop_object, Some(3.0));
    for (key, value) in [
        ("gasPressed", json!(true)),
        ("canTimeout", json!(true)),
        ("canValid", json!(false)),
        ("leadTwo", json!({ "status": true, "dRel": 9 })),
    ] {
        let mut frame = ready.clone();
        frame[key] = value;
        assert_eq!(read_one(frame).snapshot.road.stop_object, None, "{key}");
    }
}

#[test]
fn old_names_still_work() {
    let snapshot = read_one(json!({
        "vEgo": 12.5, "desiredDistance": 24.5, "drivingMode": 4, "gear": "reverse", "dm": "hands", "rightBlindspot": 1,
    }))
    .snapshot;
    assert_eq!(snapshot.car.v_ego_mps, 12.5);
    assert_eq!(snapshot.plan.follow_distance, Some(24.5));
    assert_eq!(snapshot.car.driving_mode, Some(DrivingMode::High));
    assert_eq!(snapshot.car.gear.as_str(), "R");
    assert_eq!(snapshot.monitor.state, MonitorState::Wheel);
    assert!(snapshot.car.blindspot.right.oem && !snapshot.car.blindspot.left.any());
}
