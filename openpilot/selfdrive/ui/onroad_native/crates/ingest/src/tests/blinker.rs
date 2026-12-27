//! 패럴랙스가 조향하는 동안의 방향지시등 안내. 조건은 레거시 시험 `tests/test_parallax_blinker.py`와 같다.

use model::{AlertSize, AlertStatus, Device, Indicator, SystemAlert, UiSnapshot};

use super::Bench;
use crate::Service;
use crate::car_capnp::car_control::h_u_d_control::{AudibleAlert, VisualAlert};
use crate::log_capnp::LaneChangeState;

/// 안내가 뜨는 상태. 시험마다 하나씩만 어긋나게 한다.
#[derive(Clone, Copy)]
struct Case {
    blinker: [bool; 2],
    blindspot: [bool; 2],
    speed: f32,
    active: bool,
    kind: &'static str,
    visual: VisualAlert,
    sound: AudibleAlert,
    steering: bool,
    head: &'static str,
    mode: u8,
    section: u8,
    lane_change: LaneChangeState,
    /// 유효하지 않다고 적어 보낼 서비스
    broken: Option<Service>,
}

const SHOWN: Case = Case {
    blinker: [true, false],
    blindspot: [false; 2],
    speed: 20.0,
    active: true,
    kind: "",
    visual: VisualAlert::None,
    sound: AudibleAlert::None,
    steering: true,
    head: "V4.2.14",
    mode: 2,
    section: 0,
    lane_change: LaneChangeState::Off,
    broken: None,
};

fn c4() -> Bench {
    let mut bench = Bench::driving();
    bench.builder.inputs_mut().device = Device::C4;
    bench
}

fn send(bench: &mut Bench, case: Case) {
    let valid = |service| case.broken != Some(service);
    bench.send_marked(Service::SelfdriveState, valid(Service::SelfdriveState), |e| {
        let mut m = e.init_selfdrive_state();
        m.set_enabled(true);
        m.set_active(case.active);
        m.set_alert_type(case.kind);
        m.set_alert_hud_visual(case.visual);
        m.set_alert_sound(case.sound);
    });
    bench.send_marked(Service::ControlsState, valid(Service::ControlsState), |e| {
        e.init_controls_state().set_parallax_steering_active(case.steering);
    });
    bench.send_marked(Service::CarState, valid(Service::CarState), |e| {
        let mut m = e.init_car_state();
        m.set_v_ego(case.speed);
        m.set_left_blinker(case.blinker[0]);
        m.set_right_blinker(case.blinker[1]);
        m.set_left_blindspot(case.blindspot[0]);
        m.set_right_blindspot(case.blindspot[1]);
    });
    bench.send_marked(Service::ModelV2, valid(Service::ModelV2), |e| {
        let mut m = e.init_model_v2();
        m.reborrow().init_parallax().set_head(case.head);
        m.reborrow().init_meta().set_lane_change_state(case.lane_change);
        let mut action = m.init_action();
        action.set_parallax_mode(case.mode);
        action.set_parallax_section(case.section);
    });
}

fn seen(now: &UiSnapshot) -> bool {
    now.navigation.indicator.as_ref().is_some_and(|shown| shown.text1 == "Blinker seen")
}

fn blocked(now: &UiSnapshot) -> bool {
    now.drive.alert.as_ref().is_some_and(|alert| alert.system == Some(SystemAlert::Blindspot))
}

fn shown(case: Case) -> (bool, bool) {
    let mut bench = c4();
    send(&mut bench, case);
    let now = bench.next();
    (seen(now), blocked(now))
}

#[test]
fn a_blinker_is_answered_without_an_alert() {
    for (mode, section) in [(2, 0), (3, 1), (3, 3)] {
        for blinker in [[true, false], [false, true]] {
            assert_eq!(shown(Case { blinker, mode, section, ..SHOWN }), (true, false));
        }
    }
    let mut bench = c4();
    send(&mut bench, SHOWN);
    assert_eq!(bench.next().drive.alert, None);
    send(&mut bench, Case { blinker: [false; 2], ..SHOWN });
    assert_eq!(bench.next().navigation.indicator, None);
}

#[test]
fn a_car_on_that_side_is_an_alert_at_speed() {
    let limit = 30.0 / 3.6;
    let both = |blindspot, speed| shown(Case { blindspot, speed, ..SHOWN });
    assert_eq!(both([true, false], limit + 0.01), (false, true));
    assert_eq!(both([true, false], limit - 0.01), (true, false));
    assert_eq!(both([false, true], 20.0), (true, false), "반대쪽 차는 막지 않는다");
    let mut bench = c4();
    send(&mut bench, Case { blindspot: [true, false], ..SHOWN });
    let alert = bench.next().drive.alert.clone().unwrap();
    assert_eq!((alert.size, alert.status), (AlertSize::Small, AlertStatus::UserPrompt));
}

#[test]
fn every_condition_is_needed() {
    for (why, case) in [
        ("양쪽", Case { blinker: [true; 2], ..SHOWN }),
        ("켜지 않음", Case { active: false, ..SHOWN }),
        ("다른 경고", Case { kind: "preLaneChangeLeft/warning", ..SHOWN }),
        ("계기판 경고", Case { visual: VisualAlert::SteerRequired, ..SHOWN }),
        ("소리", Case { sound: AudibleAlert::Prompt, ..SHOWN }),
        ("조향하지 않음", Case { steering: false, ..SHOWN }),
        ("모델 없음", Case { head: "", ..SHOWN }),
        ("속도만 맡음", Case { mode: 1, ..SHOWN }),
        ("커브 구간", Case { mode: 3, section: 4, ..SHOWN }),
        ("차선 변경 준비", Case { lane_change: LaneChangeState::PreLaneChange, ..SHOWN }),
        ("차선 변경 중", Case { lane_change: LaneChangeState::LaneChangeStarting, ..SHOWN }),
    ] {
        assert_eq!(shown(case), (false, false), "{why}");
    }
    for service in [Service::SelfdriveState, Service::ControlsState, Service::CarState, Service::ModelV2] {
        assert_eq!(shown(Case { broken: Some(service), ..SHOWN }), (false, false), "{service:?}");
    }
}

#[test]
fn old_news_and_the_wide_screen_say_nothing() {
    let mut bench = c4();
    send(&mut bench, SHOWN);
    assert!(seen(bench.after(90_000_000)));
    assert!(!seen(bench.after(70_000_000)));
    let mut bench = Bench::driving();
    send(&mut bench, SHOWN);
    assert!(!seen(bench.next()));
}

#[test]
fn the_automatic_blinker_speaks_first() {
    let mut bench = c4();
    let auto = Indicator { text1: "좌 · 준비".into(), ..Indicator::default() };
    bench.builder.inputs_mut().files.indicator = Some(auto.clone());
    send(&mut bench, SHOWN);
    assert_eq!(bench.next().navigation.indicator, Some(auto));
}
