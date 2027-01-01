use super::*;
use crate::{
    alerts::Alert,
    callbacks::{self, AlertParams},
    car_specific::CarSpecificParams,
    controller::{
        config::{Config, Mode},
        effects::Personality,
    },
    state::EventType,
};
use openpilot_cereal::car_capnp::car_params;
use openpilot_logging::Fields;
use openpilot_messaging::state::Options;
use openpilot_msgq::VisionStream;

#[derive(Default)]
struct Params {
    model: bool,
    reads: usize,
    fail: bool,
    fail_text: bool,
}
impl AlertParams for Params {
    fn text(&mut self, _: &str) -> Result<Option<String>, callbacks::Error> {
        if self.fail_text {
            return Err(callbacks::Error::MissingText("NNFFModelName"));
        }
        Ok(self.model.then(|| "test model".into()))
    }
    fn integer(&mut self, _: &str) -> Result<i32, callbacks::Error> {
        Ok(0)
    }
    fn boolean(&mut self, _: &str) -> Result<bool, callbacks::Error> {
        Ok(false)
    }
}
impl CarSpecificParams for Params {
    type Error = callbacks::Error;
    fn get_bool(&mut self, _: &str) -> Result<bool, Self::Error> {
        Ok(false)
    }
    fn put_bool(&mut self, _: &str, _: bool) -> Result<(), Self::Error> {
        Ok(())
    }
}
impl Effects for Params {
    fn presence(&mut self, key: &str) -> Result<bool, Error> {
        if key != "NNFFModelName" {
            return Ok(false);
        }
        self.reads += 1;
        if self.fail {
            return Err(Error::Contract("test read failure"));
        }
        Ok(self.model)
    }
    fn wide_camera(&mut self) -> Result<bool, Error> {
        Ok(false)
    }
    fn personality(&mut self) -> Result<Personality, Error> {
        Ok(Personality::standard())
    }
    fn remove(&mut self, _: &str) -> Result<(), Error> {
        Ok(())
    }
    fn offroad(&mut self, _: &str, _: Option<&str>) -> Result<(), Error> {
        Ok(())
    }
    fn event(&mut self, _: &str, _: Fields) -> Result<(), Error> {
        Ok(())
    }
    fn monotonic(&mut self) -> f64 {
        0.0
    }
    fn timestamp(&mut self) -> Result<u64, Error> {
        Ok(0)
    }
    fn available_streams(&mut self) -> Result<Vec<VisionStream>, Error> {
        Ok(Vec::new())
    }
}
fn fixture() -> (
    Controller,
    Params,
    State,
    capnp::message::Builder<capnp::message::HeapAllocator>,
) {
    let mut cp = capnp::message::Builder::new_default();
    cp.init_root::<car_params::Builder<'_>>();
    let config = Config::read(cp.get_root_as_reader().unwrap()).unwrap();
    let mode = Mode {
        replay: false,
        simulation: false,
        testing_closet: false,
        device_type: "tici".into(),
        nvme_present: false,
        branch: "dev-md".into(),
    };
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../../openpilot/selfdrive/ui/translations");
    let language = openpilot_ui_framework::multilang::Multilang::new(&root, Some("en")).unwrap();
    let mut params = Params {
        model: true,
        ..Params::default()
    };
    let mut controller = Controller::new(config, (mode, language), &mut params).unwrap();
    controller.initialized = true;
    controller.events.clear();
    let names = vec!["deviceState".to_owned()];
    let options = Options {
        ignore_alive: names.clone(),
        ignore_frequency: names.clone(),
        ignore_valid: names,
        ..Options::default()
    };
    let mut state = State::new(&["deviceState"], options).unwrap();
    let mut message = capnp::message::Builder::new_default();
    message
        .init_root::<log_capnp::event::Builder<'_>>()
        .init_device_state()
        .set_started(true);
    state
        .update(0.0, &[capnp::serialize::write_message_to_words(&message)])
        .unwrap();
    let mut car = capnp::message::Builder::new_default();
    car.init_root::<car_state::Builder<'_>>()
        .set_can_valid(true);
    (controller, params, state, car)
}
fn advance(state: &mut State, frame: i64) {
    while state.frame() < frame {
        state.update(state.frame() as f64 * 0.01, &[]).unwrap();
    }
}
fn poll(
    controller: &mut Controller,
    params: &mut Params,
    state: &mut State,
    car: &capnp::message::Builder<capnp::message::HeapAllocator>,
    frame: i64,
) -> Result<(), Error> {
    advance(state, frame);
    controller.update_nnff_alert(car.get_root_as_reader().unwrap(), state, params)
}
fn noticed(controller: &Controller) -> bool {
    controller.events.names().contains(&E::TorqueNNLoad)
}

#[test]
fn nnff_retries_after_late_readiness_and_delivers_selected_alert_once() {
    let (mut c, mut p, mut s, car) = fixture();
    c.initialized = false;
    poll(&mut c, &mut p, &mut s, &car, 550).unwrap();
    assert!(!noticed(&c));
    assert_eq!(p.reads, 0);
    c.initialized = true;
    poll(&mut c, &mut p, &mut s, &car, 600).unwrap();
    assert!(noticed(&c));
    assert_eq!(c.alerts.current().alert_type, "torqueNNLoad/permanent");
    c.events.clear();
    c.alerts.process_alerts(10000, &[]);
    poll(&mut c, &mut p, &mut s, &car, 650).unwrap();
    assert!(!noticed(&c));
    assert_eq!(p.reads, 1);
}
#[test]
fn nnff_absent_model_and_read_failure_remain_retryable_at_two_hz() {
    let (mut c, mut p, mut s, car) = fixture();
    p.model = false;
    for frame in [549, 550, 551, 599] {
        poll(&mut c, &mut p, &mut s, &car, frame).unwrap();
    }
    assert_eq!(p.reads, 1);
    assert!(!noticed(&c));
    p.model = true;
    p.fail = true;
    assert!(poll(&mut c, &mut p, &mut s, &car, 600).is_err());
    p.fail = false;
    poll(&mut c, &mut p, &mut s, &car, 650).unwrap();
    assert!(noticed(&c));
}
#[test]
fn nnff_preserves_existing_alert_and_no_entry_until_clear() {
    let (mut c, mut p, mut s, car) = fixture();
    c.alerts.add_many(
        550,
        [Alert {
            alert_type: "warning/warning".into(),
            duration: 10,
            ..Alert::default()
        }],
    );
    c.alerts.process_alerts(550, &[]);
    poll(&mut c, &mut p, &mut s, &car, 550).unwrap();
    assert!(!noticed(&c));
    c.alerts.process_alerts(600, &[]);
    c.events.add(E::DoorOpen, false);
    assert!(c.events.contains(EventType::NoEntry));
    poll(&mut c, &mut p, &mut s, &car, 600).unwrap();
    assert!(!noticed(&c));
    c.events.clear();
    poll(&mut c, &mut p, &mut s, &car, 650).unwrap();
    assert!(noticed(&c));
}
#[test]
fn nnff_rejects_passive_invalid_can_timeout_and_failed_health() {
    for gate in 0..4 {
        let (mut c, mut p, mut s, mut car) = fixture();
        match gate {
            0 => c.config.passive = true,
            1 => car
                .get_root::<car_state::Builder<'_>>()
                .unwrap()
                .set_can_valid(false),
            2 => car
                .get_root::<car_state::Builder<'_>>()
                .unwrap()
                .set_can_timeout(true),
            _ => {
                s = State::new(&["deviceState"], Options::default()).unwrap();
                let mut message = capnp::message::Builder::new_default();
                message
                    .init_root::<log_capnp::event::Builder<'_>>()
                    .init_device_state()
                    .set_started(true);
                s.update(0.0, &[capnp::serialize::write_message_to_words(&message)])
                    .unwrap();
            }
        }
        poll(&mut c, &mut p, &mut s, &car, 550).unwrap();
        assert!(!noticed(&c), "gate {gate}");
        assert_eq!(p.reads, 0);
    }
}

#[test]
fn nnff_alert_selection_failure_does_not_consume_one_shot() {
    let (mut c, mut p, mut s, car) = fixture();
    p.fail_text = true;
    assert!(poll(&mut c, &mut p, &mut s, &car, 550).is_err());
    c.events.clear();
    p.fail_text = false;
    poll(&mut c, &mut p, &mut s, &car, 600).unwrap();
    assert!(noticed(&c));
    assert_eq!(c.alerts.current().alert_type, "torqueNNLoad/permanent");
}

#[test]
fn nnff_offroad_does_not_poll_or_consume_notice() {
    let (mut c, mut p, mut s, car) = fixture();
    let mut message = capnp::message::Builder::new_default();
    message
        .init_root::<log_capnp::event::Builder<'_>>()
        .init_device_state()
        .set_started(false);
    s.update(0.01, &[capnp::serialize::write_message_to_words(&message)])
        .unwrap();
    poll(&mut c, &mut p, &mut s, &car, 550).unwrap();
    assert!(!noticed(&c));
    assert_eq!(p.reads, 0);
}

#[test]
fn system_ready_chime_requires_half_second_health_and_fires_once() {
    let (mut c, mut p, mut s, car) = fixture();
    let cs = car.get_root_as_reader().unwrap();
    c.update_system_ready_alert(cs, &s, &mut p).unwrap();
    advance(&mut s, 49);
    c.update_system_ready_alert(cs, &s, &mut p).unwrap();
    assert!(!c.system_ready_alerted);
    advance(&mut s, 50);
    c.update_system_ready_alert(cs, &s, &mut p).unwrap();
    assert!(c.system_ready_alerted);
    assert_eq!(c.alerts.current().alert_type, "systemReady/permanent");
    c.events.clear();
    c.alerts.process_alerts(10000, &[]);
    advance(&mut s, 200);
    c.update_system_ready_alert(cs, &s, &mut p).unwrap();
    assert!(!c.events.names().contains(&E::SystemReady));
}
#[test]
fn system_ready_health_loss_restarts_hold_and_waits_for_active_alert() {
    let (mut c, mut p, mut s, mut car) = fixture();
    c.update_system_ready_alert(car.get_root_as_reader().unwrap(), &s, &mut p)
        .unwrap();
    advance(&mut s, 40);
    car.get_root::<car_state::Builder>()
        .unwrap()
        .set_can_valid(false);
    c.update_system_ready_alert(car.get_root_as_reader().unwrap(), &s, &mut p)
        .unwrap();
    assert_eq!(c.system_ready_since, None);
    car.get_root::<car_state::Builder>()
        .unwrap()
        .set_can_valid(true);
    advance(&mut s, 50);
    c.update_system_ready_alert(car.get_root_as_reader().unwrap(), &s, &mut p)
        .unwrap();
    c.alerts.add_many(
        100,
        [Alert {
            alert_type: "warning/warning".into(),
            duration: 10,
            ..Alert::default()
        }],
    );
    c.alerts.process_alerts(100, &[]);
    advance(&mut s, 100);
    c.update_system_ready_alert(car.get_root_as_reader().unwrap(), &s, &mut p)
        .unwrap();
    assert!(!c.system_ready_alerted);
    c.alerts.process_alerts(111, &[]);
    advance(&mut s, 111);
    c.update_system_ready_alert(car.get_root_as_reader().unwrap(), &s, &mut p)
        .unwrap();
    assert!(c.system_ready_alerted);
}
#[test]
fn system_ready_is_suppressed_in_replay_simulation_passive_and_no_entry() {
    for gate in 0..4 {
        let (mut c, mut p, mut s, car) = fixture();
        match gate {
            0 => c.mode.replay = true,
            1 => c.mode.simulation = true,
            2 => c.config.passive = true,
            _ => c.events.add(E::DoorOpen, false),
        }
        c.update_system_ready_alert(car.get_root_as_reader().unwrap(), &s, &mut p)
            .unwrap();
        advance(&mut s, 100);
        c.update_system_ready_alert(car.get_root_as_reader().unwrap(), &s, &mut p)
            .unwrap();
        assert!(!c.system_ready_alerted, "gate {gate}");
    }
}

#[test]
fn brake_ends_when_its_sender_is_silent_and_never_before_its_two_seconds() {
    let packet = |model: bool| {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<log_capnp::event::Builder<'_>>();
        event.set_valid(true);
        if model {
            let mut meta = event.init_model_v2().init_meta();
            meta.set_hard_brake_predicted(true);
        } else {
            event.init_longitudinal_plan().set_fcw(true);
        }
        capnp::serialize::write_message_to_words(&message)
    };
    for model in [true, false] {
        let (mut c, mut p, _, car) = fixture();
        c.mode.simulation = true; // no GPS here
        c.enabled = true;
        let cs = car.get_root_as_reader::<car_state::Reader<'_>>().unwrap();
        let mut state = following_state(0., 0., 0., 0.);
        // Sent every 0.05 s for 1 s, then nothing.
        let shown: Vec<bool> = (0..500)
            .map(|tick| {
                let sent = tick <= 100 && tick % 5 == 0;
                let packets: Vec<_> = sent.then(|| packet(model)).into_iter().collect();
                state.update(3. + f64::from(tick) * 0.01, &packets).unwrap();
                c.events.clear();
                c.motion_events(cs, &state, &mut p).unwrap();
                c.update_alerts(cs, &state, &mut p).unwrap();
                c.alerts.current().alert_type == "fcw/permanent"
            })
            .collect();
        let end = shown.iter().rposition(|shown| *shown).unwrap();
        assert!((200..=201).contains(&end), "model {model}: {end}");
        assert!(shown[..end].iter().all(|shown| *shown));
    }
}

/// Two seconds of a car that refuses to steer from `from` to `to` (ticks), without cruise
/// (or with it), while the model asks for the brake in `brake`: the alert types in the
/// order they come, and the ticks of the first one.
fn refused(
    lat_active: bool,
    enabled: bool,
    ticks: std::ops::Range<usize>,
    event: E,
    brake: std::ops::Range<usize>,
) -> (Vec<String>, Option<usize>, usize) {
    let (mut c, mut p, _, mut car) = fixture();
    c.mode.simulation = true; // no GPS here
    c.enabled = enabled;
    let mut state = following_state(0., 0., 0., 0.);
    let packet = |fill: &dyn Fn(log_capnp::event::Builder<'_>)| {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<log_capnp::event::Builder<'_>>();
        event.set_valid(true);
        fill(event);
        capnp::serialize::write_message_to_words(&message)
    };
    let [model, braking] = [false, true].map(|on| {
        packet(&|event| {
            event
                .init_model_v2()
                .init_meta()
                .set_hard_brake_predicted(on);
        })
    });
    let output = packet(&|event| drop(event.init_car_output()));
    let [idle, steering] =
        [false, lat_active].map(|on| packet(&|event| event.init_car_control().set_lat_active(on)));
    let (mut kinds, mut first, mut shown) = (Vec::<String>::new(), None, 0);
    for tick in 0..1000 {
        let fault = ticks.contains(&tick);
        // controlsd answers one tick after the fault.
        let control = if fault && tick > ticks.start {
            &idle
        } else {
            &steering
        };
        let model = if brake.contains(&tick) {
            &braking
        } else {
            &model
        };
        state
            .update(
                3. + tick as f64 * 0.01,
                &[model.clone(), output.clone(), control.clone()],
            )
            .unwrap();
        car.get_root::<car_state::Builder<'_>>()
            .unwrap()
            .set_steer_fault_temporary(fault);
        let cs = car.get_root_as_reader::<car_state::Reader<'_>>().unwrap();
        c.events.clear();
        c.motion_events(cs, &state, &mut p).unwrap();
        if fault {
            c.events.add(event, false);
        }
        // Must stay unheard, as before: it is not about the steering.
        c.events.add(E::PreLaneChangeLeft, false);
        c.update_alerts(cs, &state, &mut p).unwrap();
        let alert = c.alerts.current();
        if !alert.alert_type.is_empty() {
            first.get_or_insert(tick);
            shown += 1;
            if kinds.last() != Some(&alert.alert_type) {
                kinds.push(alert.alert_type.clone());
            }
        }
    }
    (kinds, first, shown)
}

#[test]
fn steering_without_cruise_says_once_that_the_car_refuses_it() {
    let (loud, small) = (E::SteerTempUnavailable, E::SteerTempUnavailableSilent);
    for (event, kind, tick, time) in [
        (loud, "steerTempUnavailable/softDisable", 111, 400),
        (small, "steerTempUnavailableSilent/warning", 112, 180),
    ] {
        // A short refusal is over before it matters; a long one is said once.
        assert_eq!(
            refused(true, false, 100..tick, event, 0..0),
            (vec![], None, 0)
        );
        for long in [tick + 1, 700] {
            let (kinds, first, shown) = refused(true, false, 100..long, event, 0..0);
            assert_eq!((kinds, first), (vec![kind.to_owned()], Some(tick)));
            assert!(shown.abs_diff(time) <= 1, "{shown}");
        }
        // Nothing steered, or cruise speaks for itself.
        for (lat_active, enabled) in [(false, false), (true, true)] {
            let (kinds, ..) = refused(lat_active, enabled, 100..700, event, 0..0);
            assert_eq!(kinds.len(), 0);
        }
    }
}

#[test]
fn the_call_of_a_car_that_refuses_to_steer_does_not_cover_brake() {
    let (brake, call) = ("fcw/permanent", "steerTempUnavailable/softDisable");
    for (braking, kinds) in [
        (50..700, vec![brake]),
        (200..700, vec![call, brake]),
        // What is left of the call is heard when BRAKE! is over.
        (50..150, vec![brake, call]),
    ] {
        let (shown, ..) = refused(true, false, 100..700, E::SteerTempUnavailable, braking);
        assert_eq!(shown, kinds);
    }
}

fn following_state(request: f32, output: f32, wanted: f32, actual: f32) -> State {
    let names = [
        "modelV2",
        "longitudinalPlan",
        "controlsState",
        "carControl",
        "carOutput",
        "livePose",
        "liveParameters",
    ];
    let packets = [0, 1, 2, 3, 4].map(|index| {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<log_capnp::event::Builder<'_>>();
        event.set_valid(true);
        event.set_log_mono_time(1);
        match index {
            0 => event
                .init_model_v2()
                .init_action()
                .set_desired_curvature(wanted),
            1 => event.init_longitudinal_plan().set_fcw(false),
            2 => {
                let mut controls = event.init_controls_state();
                controls.set_curvature(actual);
                controls.set_desired_curvature(wanted);
                let mut angle = controls.init_lateral_control_state().init_angle_state();
                angle.set_active(true);
                angle.set_saturated(true);
            }
            3 => event
                .init_car_control()
                .init_actuators()
                .set_steering_angle_deg(request),
            _ => event
                .init_car_output()
                .init_actuators_output()
                .set_steering_angle_deg(output),
        }
        capnp::serialize::write_message_to_words(&message)
    });
    let mut state = State::new(&names, Options::default()).unwrap();
    state.update(0.0, &packets).unwrap();
    advance(&mut state, 300);
    state
}

/// Ticks until the first "Take Control" warning, over one second.
fn warned_after(pe: bool, kph: f32, wheel: f32, state: &State) -> Option<usize> {
    let (mut c, mut p, _, mut car) = fixture();
    c.config.ioniq5_pe_angle = pe;
    c.mode.simulation = true;
    let mut cs = car.get_root::<car_state::Builder<'_>>().unwrap();
    cs.set_v_ego(kph / 3.6);
    cs.set_steering_angle_deg(wheel);
    (1..=100).find(|_| {
        c.events.clear();
        c.motion_events(car.get_root_as_reader().unwrap(), state, &mut p)
            .unwrap();
        c.events.names().contains(&E::SteerSaturated)
    })
}

#[test]
fn take_control_needs_a_car_that_really_fails_to_follow() {
    // Drive 68 299.23: 3 deg over the threshold, 11 deg of lag in a normal turn.
    let lag = following_state(-111., -110., 0.018, 0.0145);
    assert_eq!(warned_after(true, 30., -99., &lag), None);
    // Other cars keep their warning.
    assert_eq!(warned_after(false, 30., -99., &lag), Some(1));
    // At the 175 deg cap on either side the car cannot give more.
    for side in [-1., 1.] {
        let cap = following_state(side * 178., side * 175., -side * 0.06, -side * 0.045);
        assert_eq!(warned_after(true, 20., side * 165., &cap), Some(1));
    }
    // The wheel is stuck 20 deg away for 0.5 s.
    let stuck = following_state(60., 60., -0.02, -0.013);
    assert_eq!(warned_after(true, 30., 40., &stuck), Some(50));
    assert_eq!(warned_after(true, 30., 40.1, &stuck), None);
    // 100 km/h: 10 deg of wheel is already 1.2 m/s² of missing turn.
    let fast = following_state(16., 16., -0.0026, -0.001);
    assert_eq!(warned_after(true, 100., 6., &fast), Some(50));
}

#[test]
fn unknown_steering_angles_keep_the_take_control_warning() {
    let mut state = following_state(-111., -110., 0.018, 0.0145);
    let mut message = capnp::message::Builder::new_default();
    let mut event = message.init_root::<log_capnp::event::Builder<'_>>();
    event.set_valid(false);
    event.set_log_mono_time(2);
    event.init_car_output();
    state
        .update(3.01, &[capnp::serialize::write_message_to_words(&message)])
        .unwrap();
    assert_eq!(warned_after(true, 30., -99., &state), Some(1));
}

/// carrot test_casper_diagnostics_do_not_disengage_but_a_panda_fault_still_does.
#[test]
fn the_diagnoses_of_a_casper_ev_raise_no_event() {
    let (mut c, mut p, _, mut car) = fixture();
    let (names, options) = c.subscription();
    let state = State::new(&names, options).unwrap();
    for step in 0..31 {
        let mut cs = car.get_root::<car_state::Builder<'_>>().unwrap();
        cs.set_stock_scc_fault(true);
        cs.set_stock_fca_fault(true);
        cs.init_radar_input()
            .set_receive_mono_time(1_000_000_000 + step * 50_000_000);
        c.events.clear();
        c.health_events(car.get_root_as_reader().unwrap(), &state, false, &mut p)
            .unwrap();
        assert!(!c.events.names().contains(&E::StockSccFault), "{step}");
    }
}
