use model::{ActiveCarrot, AssistAction, AssistColor, Signal};

use super::Bench;
use crate::Service;
use crate::custom_capnp::carrot_navi_state;

fn navi(bench: &mut Bench, count: i16, turns: &[i16]) {
    bench.send(Service::CarrotNavi, |e| {
        let mut m: carrot_navi_state::Builder = e.init_carrot_navi();
        m.set_connected(true);
        let mut lane = m.init_lane_current();
        lane.reborrow().init_meta().set_present(true);
        lane.set_visible(true);
        lane.set_count(count);
        lane.set_turn_info(turns).unwrap();
        lane.set_available(&[0, 1][..]).unwrap();
    });
}

#[test]
fn lane_guide_expires_and_rejects_bad_counts() {
    let mut bench = Bench::driving();
    navi(&mut bench, 2, &[2, 8]);
    let lanes = bench.next().navigation.lanes.clone().unwrap();
    assert_eq!((lanes.count, lanes.turns.as_slice(), lanes.open.as_slice()), (2, &[2, 8][..], &[0, 1][..]));
    assert!(bench.after(4_900_000_000).navigation.lanes.is_some());
    assert!(bench.after(200_000_000).navigation.lanes.is_none());
    navi(&mut bench, 2, &[2, 8, 8]);
    assert!(bench.next().navigation.lanes.is_none());
}

#[test]
fn navi_source_prefers_the_phone() {
    let mut bench = Bench::driving();
    bench.send(Service::CarrotMan, |e| e.init_carrot_man().set_vehicle_navi_available(true));
    assert_eq!(bench.next().navigation.source, "vNAVI");
    navi(&mut bench, 1, &[]);
    assert_eq!(bench.next().navigation.source, "NAVI");
    // 두 번 더 올 시간이 넘게 끊기면 연결이 끝난 것으로 본다.
    assert_eq!(bench.after(6_000_000_000).navigation.source, "vNAVI");
}

#[test]
fn developer_text_after_the_road_name_is_not_shown() {
    let mut bench = Bench::driving();
    for (sent, shown) in [
        ("강남대로 route=54.3", "강남대로"),
        ("Main St 60,turn,slight left route=54.3", "Main St"),
        ("60,turn,left", ""),
        ("3.1만세로 1,2길", "3.1만세로 1,2길"),
    ] {
        bench.send(Service::CarrotMan, |e| e.init_carrot_man().set_sz_pos_road_name(sent));
        assert_eq!(bench.next().navigation.road_name, shown);
    }
}

#[test]
fn turn_guide_needs_a_turn_or_a_goal() {
    let mut bench = Bench::driving();
    bench.send(Service::CarrotMan, |e| {
        let mut m = e.init_carrot_man();
        m.set_sz_pos_road_name("시험로");
        m.set_n_go_pos_dist(1200);
        m.set_active_carrot(3);
        m.set_vehicle_navi_curve_current_speed(42.0);
        m.set_vehicle_navi_curve_is_ramp(true);
    });
    let guide = &bench.next().navigation;
    assert_eq!((guide.turn.as_ref(), guide.road_name.as_str()), (None, "시험로"));
    assert_eq!(guide.active_carrot, ActiveCarrot::Apn);
    assert_eq!((guide.curve_speed_kph, guide.curve_is_ramp), (Some(42.0), true));
    bench.send(Service::CarrotMan, |e| {
        let mut m = e.init_carrot_man();
        m.set_x_turn_info(2);
        m.set_x_dist_to_turn(180);
        m.set_atc_type("turn right");
    });
    let turn = bench.next().navigation.turn.clone().unwrap();
    assert_eq!((turn.turn, turn.turn_distance, turn.atc.as_str()), (2, 180.0, "turn right"));
}

#[test]
fn junction_reads_like_the_legacy_badge() {
    let mut bench = Bench::driving();
    for (kind, side, distance, text) in
        [(1, 1, 350, "<- FORK 350m"), (1, 2, 0, "FORK -> NOW"), (2, 0, 90, "MERGE 90m"), (0, 1, 90, "")]
    {
        bench.send(Service::CarrotMan, |e| {
            let mut m = e.init_carrot_man();
            m.set_vehicle_navi_junction_type(kind);
            m.set_vehicle_navi_junction_side(side);
            m.set_vehicle_navi_junction_distance(distance);
        });
        assert_eq!(bench.next().navigation.junction, text);
    }
}

#[test]
fn signal_assist_stops_with_the_planner() {
    let mut bench = Bench::driving();
    let light = &mut bench.builder.inputs_mut().files.signal_light;
    (light.wanted, light.color, light.held) = (true, AssistColor::Red, true);
    bench.send(Service::CarrotMan, |e| e.init_carrot_man().set_traffic_state(1));
    bench.send(Service::LongitudinalPlan, |e| e.init_longitudinal_plan().set_signal_assist_action(2));
    let guide = &bench.next().navigation;
    let assist = guide.signal_assist.unwrap();
    assert_eq!(guide.signal, Signal::Red);
    assert_eq!((assist.color, assist.action, assist.stale), (AssistColor::Red, AssistAction::Caution, true));

    bench.send(Service::LongitudinalPlan, |e| {
        let mut m = e.init_longitudinal_plan();
        m.set_signal_assist_action(2);
        m.set_signal_detection_suspended(true);
    });
    let guide = &bench.next().navigation;
    assert!(guide.signal_paused);
    assert_eq!(guide.signal_assist.unwrap().action, AssistAction::None);
    // 계획이 끊기면 멈춤 표시도 믿지 않는다.
    assert!(!bench.after(600_000_000).navigation.signal_paused);
    bench.builder.inputs_mut().files.signal_light.wanted = false;
    assert_eq!(bench.next().navigation.signal_assist, None);
}
