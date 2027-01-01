use model::{Blindspot, LeadSource, Light, RoadSensor};

use super::Bench;
use crate::car_capnp::radar_data::radar_point::RadarSource;
use crate::log_capnp::frame_data::ImageSensor;
use crate::log_capnp::{LaneChangeState, model_data_v2, x_y_z_t_data};
use crate::{Brightness, Service};

const X: [f32; 4] = [0.0, 10.0, 20.0, 60.0];

/// 차선은 칠한 선의 가운데로 조금 옮겨 그린다.
fn near(shown: f32, seen: f32) -> bool {
    (shown - seen).abs() < 0.1
}

fn model(bench: &mut Bench, fill: impl FnOnce(model_data_v2::Builder)) {
    bench.send(Service::ModelV2, |e| {
        let mut m = e.init_model_v2();
        let mut path = m.reborrow().init_position();
        path.set_x(&X[..]).unwrap();
        path.set_y(&[0.0; 4][..]).unwrap();
        path.set_z(&[1.2; 4][..]).unwrap();
        let mut lanes = m.reborrow().init_lane_lines(4);
        for i in 0..4 {
            lanes.reborrow().get(i).set_x(&X[..]).unwrap();
            lanes.reborrow().get(i).set_y(&[i as f32; 4][..]).unwrap();
        }
        let mut edges = m.reborrow().init_road_edges(2);
        for i in 0..2 {
            edges.reborrow().get(i).set_x(&X[..]).unwrap();
        }
        m.set_lane_line_probs(&[0.1, 0.9, 0.8, 0.2][..]).unwrap();
        m.set_road_edge_stds(&[0.3, 0.4][..]).unwrap();
        fill(m);
    });
}

#[test]
fn geometry_needs_calibration_and_a_valid_car() {
    let mut bench = Bench::driving();
    model(&mut bench, |_| {});
    let road = &bench.next().road;
    assert_eq!((road.path.len(), road.lane_probs[1]), (4, 0.9));
    assert!(near(road.lanes[3][1].y, 3.0));
    // 차선의 바닥에 놓인다. 화면은 길을 카메라 높이만큼 내려 그린다.
    assert!(road.path.iter().all(|point| (point.z + 1.22).abs() < 0.001));
    assert_eq!(road.calibration.rpy, Some([0.0, 0.01, 0.02]));
    bench.send_marked(Service::CarState, false, |e| {
        e.init_car_state();
    });
    assert!(bench.next().road.path.is_empty());
}

#[test]
fn lane_mode_draws_the_lateral_plan() {
    let mut bench = Bench::driving();
    model(&mut bench, |_| {});
    bench.send(Service::ControlsState, |e| e.init_controls_state().set_active_lane_line(true));
    let road = &bench.next().road;
    assert!(road.lane_mode);
    assert_eq!(road.path.len(), 4);
    bench.send(Service::LateralPlan, |e| {
        let mut path = e.init_lateral_plan().init_position();
        path.set_x(&[0.0, 5.0][..]).unwrap();
    });
    // 선은 모델이 새로 올 때만 바뀐다.
    model(&mut bench, |_| {});
    assert_eq!(bench.next().road.path.len(), 2);
}

#[test]
fn lines_follow_the_scene_on_the_screen() {
    let mut bench = Bench::driving();
    let seen_ns = bench.now_ns;
    let drive = |mut m: model_data_v2::Builder, speed: f32| {
        m.set_timestamp_eof(seen_ns);
        let start = |mut axes: x_y_z_t_data::Builder, x: f32| {
            axes.set_x(&[x][..]).unwrap();
            axes.set_y(&[0.0][..]).unwrap();
            axes.set_z(&[0.0][..]).unwrap();
        };
        start(m.reborrow().init_velocity(), speed);
        start(m.init_orientation_rate(), 0.0);
    };
    model(&mut bench, |m| drive(m, 20.0));
    let mut far_ends = |shown_ns| {
        bench.builder.inputs_mut().shown_ns = shown_ns;
        let road = &bench.next().road;
        [&road.path, &road.lanes[2], &road.edges[1]].map(|line| line[3].x)
    };
    assert_eq!(far_ends(None), [60.0; 3]);
    assert_eq!(far_ends(Some(seen_ns)), [60.0; 3]);
    // 같은 모델로 여러 번 그려도 처음 자리에서 옮긴다.
    for _ in 0..3 {
        assert_eq!(far_ends(Some(seen_ns + 50_000_000)), [59.0; 3]);
    }
    model(&mut bench, |m| drive(m, 1e9));
    bench.builder.inputs_mut().shown_ns = Some(seen_ns + 50_000_000);
    assert_eq!(bench.next().road.path[3].x, 60.0, "차가 낼 수 없는 속도다");
}

#[test]
fn parallax_scene_moves_lines_sideways_only() {
    let mut bench = Bench::driving();
    let scene = |m: model_data_v2::Builder, x: &[f32]| {
        let mut scene = m.init_parallax_scene();
        scene.set_x(x).unwrap();
        scene.set_lane_lines_y(&[7.0; 20][..]).unwrap();
        scene.set_road_edges_y(&[9.0; 10][..]).unwrap();
        scene.set_lane_line_probs(&[1.0, 0.5, 0.5, 1.0][..]).unwrap();
        scene.set_road_edge_stds(&[0.1, 0.1, 0.1, 0.1, 0.1, 0.2, 0.2, 0.2, 0.2, 0.2][..]).unwrap();
    };
    model(&mut bench, |m| scene(m, &[5.0, 10.0, 20.0, 30.0, 40.0]));
    let road = &bench.next().road;
    assert!(road.lanes[1].iter().zip([1.0, 7.0, 7.0, 1.0]).all(|(point, y)| near(point.y, y)));
    assert_eq!((road.edges[0][1].y, road.lane_probs[0], road.edge_stds), (9.0, 1.0, [0.1, 0.2]));
    model(&mut bench, |m| scene(m, &[5.0, 10.0, 20.0, 30.0]));
    assert!(near(bench.next().road.lanes[1][1].y, 1.0), "덜 온 값은 쓰지 않는다");
    model(&mut bench, |m| scene(m, &[5.0, 10.0, 20.0, 30.0, 40.0]));
    assert!(near(bench.next().road.lanes[1][1].y, 7.0));
    model(&mut bench, |_| {});
    assert!(near(bench.next().road.lanes[1][1].y, 1.0), "앞서 온 값이 남으면 안 된다");
}

#[test]
fn leads_need_a_valid_radar() {
    let mut bench = Bench::driving();
    let radar = |bench: &mut Bench, valid| {
        bench.send_marked(Service::RadarState, valid, |e| {
            let mut lead = e.init_radar_state().init_lead_one();
            lead.set_status(true);
            lead.set_d_rel(30.0);
            lead.set_v_lead_k(18.0);
            lead.set_radar(true);
            lead.set_radar_track_id(0);
        });
    };
    radar(&mut bench, true);
    let road = &bench.next().road;
    let lead = road.lead.unwrap();
    assert_eq!((lead.distance, lead.speed, lead.source), (30.0, Some(18.0), LeadSource::Scc));
    assert_eq!(road.second_lead, None);
    radar(&mut bench, false);
    assert_eq!(bench.next().road.lead, None);
}

fn tracks(bench: &mut Bench, ids: &[u64]) {
    bench.send(Service::RadarState, |e| {
        e.init_radar_state().init_leads_left(1).get(0).set_d_rel(12.0);
    });
    bench.send(Service::LiveTracks, |e| {
        let mut m = e.init_live_tracks();
        m.set_has_display_data(true);
        let mut points = m.init_display_points(ids.len() as u32);
        for (i, id) in ids.iter().enumerate() {
            let mut point = points.reborrow().get(i as u32);
            point.set_track_id(*id);
            point.set_d_rel(40.0);
            point.set_measured(true);
            point.set_radar_source(RadarSource::FrontRadar);
        }
    });
}

#[test]
fn display_points_replace_the_grouped_cars() {
    let mut bench = Bench::driving();
    model(&mut bench, |_| {});
    bench.builder.inputs_mut().files.settings.show_radar_info = 1;
    tracks(&mut bench, &[1, 2]);
    assert_eq!(bench.next().road.radar[0].distance, 12.0);
    bench.builder.inputs_mut().files.settings.show_radar_info = 3;
    assert_eq!(bench.next().road.radar.len(), 2);
    assert!(bench.after(150_000_000).road.radar.is_empty(), "오래된 점은 지운다");
    tracks(&mut bench, &[1, 1]);
    assert!(bench.next().road.radar.is_empty(), "번호가 겹치면 전부 버린다");
    bench.builder.inputs_mut().files.settings.show_radar_info = 0;
    assert!(bench.next().road.radar.is_empty());
}

#[test]
fn corner_requires_fresh_drive_data_and_never_creates_bsd() {
    use crate::car_capnp::car_state::GearShifter;
    let mut bench = Bench::driving();
    let send = |bench: &mut Bench, gear, left, right| {
        bench.car_state(|mut m| m.set_gear_shifter(gear));
        bench.send(Service::RadarState, |e| e.init_radar_state().init_lead_two().set_status(false));
        model(bench, |m| {
            let mut meta = m.init_meta();
            meta.set_corner_blocked_left(left);
            meta.set_corner_blocked_right(right);
        });
        let car = &bench.next().car;
        assert!(!car.blindspot.left.any() && !car.blindspot.right.any());
        car.corner_blocked
    };
    for (left, right) in [(true, false), (false, true), (false, false), (true, true)] {
        assert_eq!(send(&mut bench, GearShifter::Drive, left, right), [left, right]);
    }
    assert_eq!(bench.after(350_000_000).car.corner_blocked, [false; 2]);
    assert_eq!(send(&mut bench, GearShifter::Park, true, true), [false; 2]);
}

#[test]
fn blindspot_names_its_source() {
    let mut bench = Bench::driving();
    model(&mut bench, |_| {});
    let left = |bench: &mut Bench| bench.next().car.blindspot.left;
    bench.car_state(|mut m| m.set_left_blindspot(true));
    assert_eq!(left(&mut bench), Blindspot { oem: true, vision: false });
    bench.car_state(|mut m| m.set_left_blindspot(true));
    let packet = format!(
        r#"{{"type":"xiaogeBlindspotSources","version":1,"receivedMonoTimeNanos":{},
            "left":{{"oem":false,"vision":true}},"right":{{"oem":false,"vision":true}}}}"#,
        bench.now_ns
    );
    bench.send(Service::BlindspotSources, |mut e| e.set_custom_reserved_raw_data1(packet.as_bytes()));
    let sides = bench.next().car.blindspot;
    assert_eq!(sides.left, Blindspot { oem: false, vision: true });
    assert_eq!(sides.right, Blindspot::default(), "잡히지 않은 쪽은 켜지 않는다");
    bench.car_state(|mut m| {
        m.set_left_blindspot(true);
        m.set_blindspot_split_sources_valid(true);
        m.set_left_blindspot_oem(true);
        m.set_left_blindspot_onnx(true);
    });
    assert_eq!(left(&mut bench), Blindspot { oem: true, vision: true });
    assert_eq!(bench.after(600_000_000).car.blindspot.left, Blindspot::default());
}

#[test]
fn waiting_to_change_lanes_is_not_changing_lanes() {
    use LaneChangeState::*;
    let mut bench = Bench::driving();
    for (state, changing) in
        [(Off, false), (PreLaneChange, false), (LaneChangeStarting, true), (LaneChangeFinishing, true)]
    {
        model(&mut bench, |m| m.init_meta().set_lane_change_state(state));
        assert_eq!(bench.next().car.lane_changing, changing, "{state:?}");
    }
    bench.send_marked(Service::ModelV2, false, |e| {
        e.init_model_v2().init_meta().set_lane_change_state(LaneChangeStarting);
    });
    assert!(!bench.next().car.lane_changing);
}

#[test]
fn stop_object_needs_every_condition() {
    let mut bench = Bench::driving();
    let send = |bench: &mut Bench, gas: bool, lead: bool| {
        bench.car_state(|mut m| m.set_gas_pressed(gas));
        bench.send(Service::CarControl, |e| {
            let mut m = e.init_car_control();
            m.set_enabled(true);
            m.set_long_active(true);
            m.init_hud_control().set_signal_stop_object(true);
        });
        bench.send(Service::CarOutput, |e| {
            e.init_car_output().init_actuators_output().set_stop_object_active(true);
        });
        bench.send(Service::RadarState, |e| e.init_radar_state().init_lead_two().set_status(lead));
        bench.next().road.stop_object
    };
    assert_eq!(send(&mut bench, false, false), Some(3.0));
    assert_eq!(send(&mut bench, true, false), None);
    assert_eq!(send(&mut bench, false, true), None);
    assert_eq!(send(&mut bench, false, false), Some(3.0));
    assert_eq!(bench.after(200_000_000).road.stop_object, None);
}

#[test]
fn light_and_sensor_come_from_the_cameras() {
    let mut bench = Bench::driving();
    bench.send(Service::RoadCameraState, |e| {
        e.init_road_camera_state().set_sensor(ImageSensor::Os04c10);
    });
    bench.send(Service::WideRoadCameraState, |e| {
        e.init_wide_road_camera_state().set_exposure_val_percent(35.0);
    });
    let snapshot = bench.next();
    assert_eq!((snapshot.vehicle.road_sensor, snapshot.light), (RoadSensor::Os04c10, None));
    bench.builder.inputs_mut().brightness = Some(Brightness { sky: 0.4, ground: 0.3 });
    assert_eq!(bench.next().light, Some(Light { sky: 0.4, ground: 0.3, exposure: 35.0 }));
    assert_eq!(bench.after(600_000_000).light, None);
}
