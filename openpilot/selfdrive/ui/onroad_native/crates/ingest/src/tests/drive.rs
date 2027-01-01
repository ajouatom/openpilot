use model::{
    AlertSize, AlertStatus, CarrotCruiseState, ControlState, Device, DrivingMode, ObdProfile,
    SpeedOverrideKind, SystemAlert,
};

use super::{Bench, FRAME_NS, encode};
use crate::car_capnp::car_control::h_u_d_control::VisualAlert;
use crate::log_capnp::LongitudinalPersonality;
use crate::log_capnp::selfdrive_state as ss;
use crate::{DecodeError, Service};

fn selfdrive(bench: &mut Bench, state: ss::OpenpilotState, enabled: bool) {
    bench.send(Service::SelfdriveState, |e| {
        let mut m = e.init_selfdrive_state();
        m.set_state(state);
        m.set_enabled(enabled);
        m.set_personality(LongitudinalPersonality::Relaxed);
    });
}

#[test]
fn starts_only_with_ignition() {
    let mut bench = Bench::new();
    bench.send(Service::DeviceState, |e| e.init_device_state().set_started(true));
    assert!(!bench.next().drive.started);
    bench.start();
    let drive = &bench.next().drive;
    assert!(drive.started && drive.ignition && !drive.engaged);
}

#[test]
fn control_state_follows_selfdrive() {
    let mut bench = Bench::driving();
    for (state, enabled, shown) in [
        (ss::OpenpilotState::Disabled, false, ControlState::Disengaged),
        (ss::OpenpilotState::PreEnabled, true, ControlState::Override),
        (ss::OpenpilotState::Enabled, true, ControlState::Engaged),
        (ss::OpenpilotState::Overriding, true, ControlState::Override),
        (ss::OpenpilotState::SoftDisabling, true, ControlState::Engaged),
    ] {
        selfdrive(&mut bench, state, enabled);
        let snapshot = bench.next();
        assert_eq!(snapshot.drive.state, shown);
        assert_eq!(snapshot.drive.engaged, enabled);
        assert_eq!(snapshot.car.gap, Some(3));
    }
}

#[test]
fn old_drive_values_do_not_return() {
    let mut bench = Bench::driving();
    assert_eq!(bench.next().car.set_speed_kph, Some(80.0));
    bench.send(Service::DeviceState, |e| e.init_device_state().set_started(false));
    bench.next();
    bench.start();
    let car = &bench.next().car;
    assert_eq!((car.set_speed_kph, car.speed_kph), (None, 0.0));
}

#[test]
fn cluster_speed_wins_once_seen() {
    let mut bench = Bench::driving();
    assert_eq!(bench.next().car.speed_kph, 72.0);
    bench.car_state(|mut m| m.set_v_ego_cluster(10.0));
    assert_eq!(bench.next().car.speed_kph, 36.0);
    bench.car_state(|_| {});
    assert_eq!(bench.next().car.speed_kph, 0.0);
}

#[test]
fn set_speed_falls_back_and_hides_na() {
    let mut bench = Bench::driving();
    bench.car_state(|mut m| m.set_v_cruise_cluster(0.0));
    bench.send(Service::ControlsState, |e| e.init_controls_state().init_deprecated().set_v_cruise(65.0));
    assert_eq!(bench.next().car.set_speed_kph, Some(65.0));
    for hidden in [255.0, -1.0] {
        bench.car_state(|mut m| m.set_v_cruise_cluster(hidden));
        assert_eq!(bench.next().car.set_speed_kph, None);
    }
}

#[test]
fn gear_shows_the_step_when_the_car_tells() {
    let mut bench = Bench::driving();
    assert_eq!(bench.next().car.gear.as_str(), "D");
    bench.car_state(|mut m| m.set_gear_step(6));
    assert_eq!(bench.next().car.gear.as_str(), "6");
}

#[test]
fn speed_override_prefers_eco_over_slowdown() {
    let mut bench = Bench::driving();
    bench.send(Service::CarrotMan, |e| {
        let mut m = e.init_carrot_man();
        m.set_desired_speed(50);
        m.set_desired_source("hda_curve");
    });
    let shown = bench.next().navigation.speed_override.clone().unwrap();
    assert_eq!((shown.label.as_str(), shown.speed_kph), ("curve", Some(50.0)));
    assert_eq!(shown.kind, SpeedOverrideKind::VehicleNavi);

    bench.send(Service::LongitudinalPlan, |e| {
        let mut m = e.init_longitudinal_plan();
        m.set_cruise_target(84.0);
        m.set_my_driving_mode(4);
    });
    let snapshot = bench.next();
    let shown = snapshot.navigation.speed_override.as_ref().unwrap();
    assert_eq!((shown.label.as_str(), shown.kind), ("eco", SpeedOverrideKind::Eco));
    assert_eq!(snapshot.car.driving_mode, Some(DrivingMode::High));

    bench.car_state(|mut m| m.set_v_cruise_cluster(255.0));
    assert_eq!(bench.next().navigation.speed_override, None);
}

#[test]
fn an_unset_driving_mode_is_unknown() {
    let mut bench = Bench::driving();
    assert_eq!(bench.next().car.driving_mode, None);
    for (raw, shown) in [(3, Some(DrivingMode::Normal)), (1, Some(DrivingMode::Eco)), (0, None), (5, None)] {
        bench.send(Service::LongitudinalPlan, |e| e.init_longitudinal_plan().set_my_driving_mode(raw));
        assert_eq!(bench.next().car.driving_mode, shown);
    }
}

#[test]
fn a_silent_car_is_lost() {
    let mut bench = Bench::driving();
    bench.car_state(|mut m| m.set_carrot_cruise(1));
    let car = &bench.next().car;
    assert_eq!((car.lost, car.carrot_cruise_state), (false, CarrotCruiseState::Active));
    let car = &bench.after(200_000_000).car;
    assert_eq!((car.lost, car.carrot_cruise_state), (true, CarrotCruiseState::None));
    bench.car_state(|_| {});
    assert!(!bench.next().car.lost);
}

#[test]
fn carrot_cruise_is_active_only_when_the_controller_uses_it() {
    use CarrotCruiseState::{Active, None as Nothing, Waiting};
    let mut bench = Bench::driving();
    for (section, cruise, applied, shown) in [
        (0, 0, true, Nothing),
        (0, 1, false, Active),
        (1, 0, false, Waiting),
        (1, 1, false, Waiting),
        (1, 0, true, Active),
        (2, 1, true, Nothing),
        (3, 0, true, Active),
        (4, 0, true, Active),
        (5, 0, false, Waiting),
        (6, 1, true, Waiting),
        (7, 0, true, Active),
        (8, 0, false, Waiting),
    ] {
        bench.car_state(|mut m| {
            m.set_parallax_auto_state(section);
            m.set_carrot_cruise(cruise);
        });
        bench.send(Service::CarControl, |e| {
            e.init_car_control().init_actuators().set_parallax_active(applied);
        });
        let state = bench.next().car.carrot_cruise_state;
        assert_eq!(state, shown, "구간 {section}, 켬 {cruise}, 적용 {applied}");
    }
    bench.car_state(|mut m| {
        m.set_parallax_auto_state(6);
        m.set_brake_hold_active(true);
    });
    assert_eq!(bench.next().car.carrot_cruise_state, Nothing);
}

#[test]
fn carrot_plus_needs_applied_steering() {
    use CarrotCruiseState::{Active, Steering, Waiting};
    let mut bench = Bench::driving();
    for (section, applied, lateral, steering, shown) in [
        (1, true, true, true, Steering),
        (3, true, true, true, Steering),
        (3, true, false, true, Active),
        (1, true, true, false, Active),
        (1, false, true, true, Waiting),
        (7, true, true, true, Active),
        (8, true, true, true, Active),
    ] {
        bench.car_state(|mut m| m.set_parallax_auto_state(section));
        bench.send(Service::CarControl, |e| {
            let mut control = e.init_car_control();
            control.set_lat_active(lateral);
            control.init_actuators().set_parallax_active(applied);
        });
        bench.send(Service::ControlsState, |e| {
            e.init_controls_state().set_parallax_steering_active(steering);
        });
        assert_eq!(bench.next().car.carrot_cruise_state, shown);
    }
}

#[test]
fn alert_carries_text_and_grade() {
    let mut bench = Bench::driving();
    bench.send(Service::SelfdriveState, |e| {
        let mut m = e.init_selfdrive_state();
        m.set_alert_size(ss::AlertSize::Mid);
        m.set_alert_status(ss::AlertStatus::UserPrompt);
        m.set_alert_text2("둘째 줄만");
        m.set_alert_type("steerSaturated/warning");
        m.set_alert_hud_visual(VisualAlert::SteerRequired);
    });
    let alert = bench.next().drive.alert.clone().unwrap();
    assert_eq!((alert.text1.as_str(), alert.text2.as_str()), ("둘째 줄만", ""));
    assert_eq!((alert.size, alert.status), (AlertSize::Mid, AlertStatus::UserPrompt));
    assert_eq!(alert.kind, "steerSaturated/warning");
    assert!(alert.steer_required && alert.system.is_none());
    selfdrive(&mut bench, ss::OpenpilotState::Enabled, true);
    assert_eq!(bench.next().drive.alert, None);
}

#[test]
fn silence_asks_the_driver_to_take_over() {
    let mut bench = Bench::driving();
    assert_eq!(bench.after(4_000_000_000).drive.alert, None);
    let pending = bench.after(2_000_000_000).drive.alert.clone().unwrap();
    assert_eq!((pending.size, pending.status), (AlertSize::Mid, AlertStatus::Normal));
    assert_eq!(pending.system, Some(SystemAlert::StartupPending));

    selfdrive(&mut bench, ss::OpenpilotState::Enabled, true);
    assert_eq!(bench.next().drive.alert, None);
    let urgent = bench.after(5_100_000_000).drive.alert.clone().unwrap();
    assert_eq!((urgent.size, urgent.status), (AlertSize::Full, AlertStatus::Critical));
    assert_eq!((urgent.system, urgent.text1.as_str()), (Some(SystemAlert::TakeControl), ""));
    let dead = bench.after(10_000_000_000).drive.alert.clone().unwrap();
    assert_eq!(dead.system, Some(SystemAlert::Unresponsive));
    assert_eq!((dead.size, dead.status), (AlertSize::Mid, AlertStatus::Normal));
    bench.builder.inputs_mut().device = Device::C4;
    let dead = bench.next().drive.alert.clone().unwrap();
    assert_eq!((dead.size, dead.status), (AlertSize::Full, AlertStatus::Critical));
}

#[test]
fn steering_needs_word_from_openpilot() {
    let mut bench = Bench::driving();
    bench.send(Service::CarControl, |e| e.init_car_control().set_lat_active(true));
    assert!(!bench.next().drive.lat_active);
    selfdrive(&mut bench, ss::OpenpilotState::Enabled, true);
    assert!(bench.next().drive.lat_active);
}

#[test]
fn obd_values_need_a_paired_electric_car() {
    let mut bench = Bench::driving();
    let read = |bench: &mut Bench| {
        let now = bench.now_ns;
        bench.send(Service::ObdData, |e| {
            let mut m = e.init_obd_data();
            m.set_profile("ev");
            m.set_pack_voltage(700.0);
            m.set_pack_power(f32::NAN);
            m.set_tires_mono_time(now);
            let mut tires = m.init_tires(4);
            tires.reborrow().get(0).set_pressure_psi(36.0);
            tires.get(1).set_temperature_c(f32::NAN);
        });
    };
    read(&mut bench);
    assert_eq!(bench.next().car.obd, None);
    bench.builder.inputs_mut().files.settings.obd_paired = true;
    let obd = bench.next().car.obd.clone().unwrap();
    assert_eq!((obd.profile, obd.pack_voltage, obd.pack_power_kw), (ObdProfile::Electric, Some(700.0), None));
    assert_eq!((obd.tires[0].pressure_psi, obd.tires[1].temperature_c), (Some(36.0), None));

    let quiet = bench.after(29_000_000_000).car.obd.clone().unwrap();
    assert_eq!((quiet.profile, quiet.tires[0].pressure_psi), (ObdProfile::Other, Some(36.0)));
    assert_eq!(bench.after(2_000_000_000).car.obd.clone().unwrap().tires[0].pressure_psi, None);
}

#[test]
fn rejects_the_wrong_message() {
    let mut bench = Bench::new();
    let bytes = encode(FRAME_NS, true, |e| {
        e.init_car_state();
    });
    let wrong = bench.builder.apply(Service::ModelV2, &bytes, FRAME_NS);
    assert!(matches!(wrong, Err(DecodeError::WrongService)));
    let cut = bench.builder.apply(Service::CarState, &bytes[..bytes.len() / 2], FRAME_NS);
    assert!(matches!(cut, Err(DecodeError::Malformed(_))));
}

/// 그리지 않고 쉬는 동안. 값을 쓰지 않아도 셈은 이어 간다.
fn rest(bench: &mut Bench, frames: usize) {
    for _ in 0..frames {
        bench.next();
    }
}

/// 앞 주행이 남긴 것이 하나라도 보이면 안 된다.
fn assert_nothing_is_left(bench: &mut Bench) {
    bench.start();
    for _ in 0..2 {
        let now = bench.next();
        assert!(now.drive.started && !now.drive.engaged);
        assert_eq!((now.drive.state, &now.drive.alert), (ControlState::Disengaged, &None));
        assert_eq!((now.car.speed_kph, now.car.set_speed_kph), (0.0, None));
        assert_eq!((now.road.path.len(), now.road.lead), (0, None));
    }
    let waited = bench.after(6_000_000_000).drive.alert.clone().unwrap();
    assert_eq!(waited.system, Some(SystemAlert::StartupPending));
}

/// 멈추라는 말을 듣기 전에 프로세스들이 마지막으로 보내는 것.
fn last_words(bench: &mut Bench) {
    selfdrive(bench, ss::OpenpilotState::Enabled, true);
    bench.car_state(|_| {});
    bench.send(Service::LiveCalibration, |e| {
        e.init_live_calibration();
    });
    bench.send(Service::ModelV2, |e| {
        e.init_model_v2().init_position().set_x(&[0.0, 50.0][..]).unwrap();
    });
    bench.send(Service::RadarState, |e| {
        let mut lead = e.init_radar_state().init_lead_one();
        lead.set_status(true);
        lead.set_d_rel(20.0);
    });
}

#[test]
fn words_sent_after_a_drive_do_not_reach_the_next() {
    let mut bench = Bench::driving();
    last_words(&mut bench);
    assert!(bench.next().road.lead.is_some());
    bench.send(Service::DeviceState, |e| e.init_device_state().set_started(false));
    assert!(!bench.next().drive.started);
    rest(&mut bench, 2);
    last_words(&mut bench);
    rest(&mut bench, 2);
    assert_nothing_is_left(&mut bench);
}

#[test]
fn a_drive_that_ends_unseen_is_still_over() {
    let mut bench = Bench::driving();
    last_words(&mut bench);
    assert!(bench.next().drive.engaged);
    // 화면을 놓은 뒤에 주행이 끝나고, 조금 있다 새 주행이 시작한다.
    rest(&mut bench, 3);
    bench.send(Service::DeviceState, |e| e.init_device_state().set_started(false));
    rest(&mut bench, 100);
    assert_nothing_is_left(&mut bench);
}

#[test]
fn a_coming_slowdown_is_told_only_while_carrot_drives() {
    let mut bench = Bench::driving();
    let mut told = |long_active: bool, v_ego: f32, speeds: &[f32]| {
        bench.car_state(|mut m| m.set_v_ego(v_ego));
        bench.send(Service::CarControl, |e| e.init_car_control().set_long_active(long_active));
        bench.send(Service::LongitudinalPlan, |e| e.init_longitudinal_plan().set_speeds(speeds).unwrap());
        bench.next().plan.slowdown_kph
    };
    let to = |last: f32| {
        let mut speeds = [20.0; 17];
        speeds[16] = last;
        speeds
    };
    assert_eq!(told(false, 20.0, &to(17.5)), None);
    assert_eq!(told(true, 20.0, &to(17.5)), Some(9.0));
    assert_eq!(told(true, 20.0, &to(25.0)), Some(0.0));
    // 짧은 계획, 모르는 값, 거의 멈춘 차.
    assert_eq!(told(true, 20.0, &to(17.5)[..4]), None);
    assert_eq!(told(true, 20.0, &to(f32::NAN)), None);
    assert_eq!(told(true, 2.0, &to(0.0)), None);
}
