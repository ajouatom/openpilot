//! Navigation left/right turn for the Kick lamp (`kick_pulse`): port of
//! joongyu01/carrot-wip-dev `openpilot/selfdrive/car/nav_turn.py` (3e3cf45e0).
//!
//! Why: the Kick of a car with a lever takes its lamp from `kick_pulse`, which
//! knew lane-line crossings, model lane changes and remote presses, but no
//! navigation turn. A Sorento MQ4 owner's parked test lit, his navigation
//! turns did not (owner report 2026-12-29, no log).
//!
//! The turn is not judged here: [`TurnJourney`] is the start / finish policy
//! of the USB and BLE adapters. It starts on selfdrived's turn cue
//! (carrotMan.atcType becoming "turn left/right", 43-60 m before the turn),
//! holds through a red light and ends when the wheel comes back after a
//! measured turn, on a driver counter-steer, or 30-60 m past a turn that was
//! never taken.
use crate::blink::{
    turn_journey::{JourneyInput, Travel, TurnJourney},
    Side,
};
use openpilot_cereal::{car_capnp::car_state, log_capnp::event};
use openpilot_messaging::state::State as Subscribers;

/// 20 Hz, as `card.py`. A gap over 0.35 s drops the running turn.
const PERIOD: f64 = 0.05;

/// One look at the services; `None` or false where one is not fresh.
#[derive(Clone, Debug, Default)]
struct View {
    /// carState, carControl and selfdriveState.
    ok: bool,
    /// Also D, steering allowed and nothing that takes the lamp away.
    valid: bool,
    cue: f64,
    direction: Option<Side>,
    atc_type: String,
    distance: f64,
    heading: Option<f64>,
    speed: f64,
    /// Standing in D.
    stopped: bool,
    angle: f64,
    pressed: bool,
    torque: f64,
}

#[derive(Debug)]
pub struct NavTurn {
    travel: Travel,
    journey: TurnJourney,
    next: f64,
    side: u8,
}

impl Default for NavTurn {
    fn default() -> Self {
        Self {
            travel: Travel::default(),
            journey: TurnJourney::new(),
            next: f64::NEG_INFINITY,
            side: 0,
        }
    }
}

impl NavTurn {
    /// 3 left, 4 right (`kick_pulse` sides), 0 no turn. Any call rate.
    pub fn update(
        &mut self,
        cs: car_state::Reader<'_>,
        subs: &Subscribers,
        now: f64,
        enabled: bool,
        always_lateral: bool,
    ) -> u8 {
        if now >= self.next {
            self.next = now + PERIOD;
            // carrotMan may pause for up to 1 s within a turn.
            let limit = if self.journey.active.is_some() {
                1.
            } else {
                0.35
            };
            let view = look(cs, subs, now, limit, always_lateral).unwrap_or_default();
            self.side = self.step(now, enabled, &view);
        }
        self.side
    }

    fn step(&mut self, now: f64, enabled: bool, view: &View) -> u8 {
        let travel = self
            .travel
            .update_stopped(now, view.speed, view.ok, view.stopped);
        let turn = self.journey.update(JourneyInput {
            now,
            mode: i32::from(enabled),
            valid: view.valid,
            cue: view.cue,
            direction: view.direction,
            atc_type: &view.atc_type,
            travel,
            distance: Some(view.distance),
            speed: view.speed,
            angle: view.angle,
            heading: view.heading,
            pressed: view.pressed,
            torque: view.torque,
        });
        match turn {
            Some(Side::Left) => 3,
            Some(Side::Right) => 4,
            None => 0,
        }
    }
}

/// `None`: a message that cannot be read, which ends the turn like a stale one.
fn look(
    cs: car_state::Reader<'_>,
    subs: &Subscribers,
    now: f64,
    carrot_limit: f64,
    always_lateral: bool,
) -> Option<View> {
    use openpilot_cereal::log_capnp::LaneChangeDirection;
    let fresh = |name: &str, limit: f64| {
        subs.topic(name)
            .ok()
            .filter(|t| t.valid && t.alive && (0. ..limit).contains(&(now - t.receive_time)))
            .and_then(|t| t.event().ok()?.which().ok())
    };
    let gear = cs.get_gear_shifter().ok()?;
    let drive = gear == car_state::GearShifter::Drive;
    let speed = f64::from(cs.get_v_ego());
    let mut view = View {
        speed,
        stopped: cs.get_standstill() && drive,
        angle: f64::from(cs.get_steering_angle_deg()),
        pressed: cs.get_steering_pressed(),
        torque: f64::from(cs.get_steering_torque()),
        ..View::default()
    };
    let (Some(event::Which::CarControl(Ok(control))), Some(event::Which::SelfdriveState(Ok(ss)))) =
        (fresh("carControl", 0.35), fresh("selfdriveState", 0.35))
    else {
        return Some(view);
    };
    view.ok = cs.get_can_valid() && speed.is_finite();
    view.cue = ss.get_atc_turn_start_mono_time() as f64 / 1e9;
    view.direction = match ss.get_atc_turn_direction().ok()? {
        LaneChangeDirection::Left => Some(Side::Left),
        LaneChangeDirection::Right => Some(Side::Right),
        LaneChangeDirection::None => None,
    };
    if let Some(event::Which::LivePose(Ok(pose))) = fresh("livePose", 0.35) {
        let ned = pose.get_orientation_n_e_d().ok()?;
        view.heading = (pose.get_inputs_o_k()
            && pose.get_sensors_o_k()
            && pose.get_posenet_o_k()
            && ned.get_valid())
        .then(|| f64::from(ned.get_z()));
    }
    let Some(event::Which::CarrotMan(Ok(carrot))) = fresh("carrotMan", carrot_limit) else {
        return Some(view);
    };
    view.atc_type = carrot.get_atc_type().ok()?.to_str().ok()?.to_owned();
    view.distance = f64::from(carrot.get_x_dist_to_turn());
    // The phone's route ended or the car left it (`navigation_cancelled`).
    let cancelled = match fresh("carrotNavi", 1.5) {
        Some(event::Which::CarrotNavi(Ok(navi))) => {
            let status = navi.get_navigation_status().ok()?;
            let meta = status.get_meta().ok()?;
            let age = now - meta.get_received_mono_time_nanos() as f64 / 1e9;
            navi.get_connected()
                && meta.get_present()
                && (0. ..2.).contains(&age)
                && (status.get_off_route() || !status.get_guidance_active())
        }
        _ => false,
    };
    // latActive drops at a stop, a turn does not end there.
    let lateral = control.get_lat_active()
        || (ss.get_active() || always_lateral)
            && cs.get_lat_enabled()
            && !cs.get_steer_fault_temporary()
            && !cs.get_steer_fault_permanent();
    view.valid = view.ok && drive && lateral && !cs.get_auto_blinker_paused() && !cancelled;
    Some(view)
}

#[cfg(test)]
mod tests {
    //! `openpilot/selfdrive/car/tests/test_nav_turn.py`.
    use super::*;

    struct Drive {
        nav: NavTurn,
        view: View,
        now: f64,
        enabled: bool,
    }

    impl Drive {
        fn new(enabled: bool) -> Self {
            let view = View {
                ok: true,
                valid: true,
                heading: Some(0.),
                speed: 10.,
                atc_type: "none".into(),
                ..View::default()
            };
            let mut drive = Self {
                nav: NavTurn::default(),
                view,
                now: 100.,
                enabled,
            };
            drive.run(1., 0.);
            drive
        }

        /// The sides seen; `yaw` in degrees a second.
        fn run(&mut self, seconds: f64, yaw: f64) -> Vec<u8> {
            (0..(seconds * 20.).round() as u32)
                .map(|_| {
                    self.now += PERIOD;
                    if let Some(heading) = &mut self.view.heading {
                        *heading += yaw.to_radians() * PERIOD;
                    }
                    self.nav.step(self.now, self.enabled, &self.view)
                })
                .collect()
        }

        fn all(&mut self, seconds: f64, yaw: f64, side: u8) {
            let sides = self.run(seconds, yaw);
            assert!(sides.iter().all(|&s| s == side), "{side}: {sides:?}");
        }

        fn announce(&mut self, side: Side) {
            self.view.atc_type = side.turn().into();
            self.view.distance = 50.;
            self.view.cue = self.now + 0.04;
            self.view.direction = Some(side);
        }
    }

    #[test]
    fn a_turn_is_held_through_a_red_light_and_ends_with_the_wheel() {
        for (side, out) in [(Side::Left, 3), (Side::Right, 4)] {
            let mut d = Drive::new(true);
            d.all(2., 0., 0);
            d.announce(side);
            d.all(3., 0., out); // 30 m closer
            (d.view.speed, d.view.stopped) = (0., true);
            d.all(90., 0., out); // red light
            (d.view.speed, d.view.stopped) = (5., false);
            d.all(2., 0., out);
            d.view.atc_type = "none".into(); // the navigation already moved on
            d.view.angle = 200. * side.sign();
            d.all(3., -30. * side.sign(), out);
            d.view.angle = 0.; // the wheel is back
            d.all(1., 0., 0);
        }
    }

    #[test]
    fn a_turn_never_taken_ends_by_distance() {
        let mut d = Drive::new(true);
        d.announce(Side::Right);
        d.all(7., 0., 4);
        d.view.atc_type = "none".into();
        assert_eq!(d.run(5., 0.).last(), Some(&0));
    }

    #[test]
    fn lost_inputs_or_the_driver_end_it() {
        type End = fn(&mut View);
        let ends: [(&str, End); 3] = [
            ("CANCEL, not D, not engaged, no navigation", |v| {
                v.valid = false
            }),
            ("no carState", |v| *v = View::default()),
            ("no pose", |v| v.heading = None),
        ];
        for (name, end) in ends {
            let mut d = Drive::new(true);
            d.announce(Side::Left);
            d.all(1., 0., 3);
            end(&mut d.view);
            d.all(1., 0., 0);
            assert!(d.nav.journey.active.is_none(), "{name}");
        }
    }

    #[test]
    fn switched_off_or_joined_late_does_nothing() {
        let mut d = Drive::new(false);
        d.announce(Side::Left);
        d.all(2., 0., 0);
        d.enabled = true; // a turn already announced is not joined
        d.all(2., 0., 0);
    }

    /// What the services say, one of them changed by `edit`, in `look`'s view.
    fn seen(edit: &str) -> View {
        use capnp::message::Builder as Message;
        use openpilot_cereal::log_capnp::LaneChangeDirection;
        let mut subs = Subscribers::new(
            &crate::core::SERVICES,
            openpilot_messaging::state::Options {
                simulation: true,
                ..Default::default()
            },
        )
        .unwrap();
        let packets: Vec<_> = [
            "carControl",
            "selfdriveState",
            "livePose",
            "carrotMan",
            "carrotNavi",
        ]
        .into_iter()
        .filter(|name| *name != edit)
        .map(|name| {
            let mut message = Message::new_default();
            let mut event = message.init_root::<event::Builder<'_>>();
            event.set_valid(true);
            event.set_log_mono_time(10_000_000_000);
            match name {
                "carControl" => event.init_car_control().set_lat_active(edit != "stop"),
                "selfdriveState" => {
                    let mut ss = event.init_selfdrive_state();
                    ss.set_active(edit != "disengaged");
                    ss.set_atc_turn_start_mono_time(9_900_000_000);
                    ss.set_atc_turn_direction(LaneChangeDirection::Right);
                }
                "livePose" => {
                    let mut pose = event.init_live_pose();
                    pose.set_inputs_o_k(true);
                    pose.set_sensors_o_k(edit != "sensors");
                    pose.set_posenet_o_k(true);
                    let mut ned = pose.init_orientation_n_e_d();
                    ned.set_valid(true);
                    ned.set_z(1.5);
                }
                "carrotMan" => {
                    let mut carrot = event.init_carrot_man();
                    carrot.set_atc_type("turn right");
                    carrot.set_x_dist_to_turn(55);
                }
                _ => {
                    let mut navi = event.init_carrot_navi();
                    navi.set_connected(true);
                    let mut status = navi.init_navigation_status();
                    status.set_guidance_active(true);
                    status.set_off_route(edit == "off route");
                    let mut meta = status.init_meta();
                    meta.set_present(true);
                    meta.set_received_mono_time_nanos(9_500_000_000);
                }
            }
            capnp::serialize::write_message_to_words(&message)
        })
        .collect();
        subs.update(10., &packets).unwrap();
        let mut message = Message::new_default();
        let mut cs = message.init_root::<car_state::Builder<'_>>();
        cs.set_can_valid(edit != "can");
        cs.set_v_ego(8.);
        cs.set_lat_enabled(!matches!(edit, "stop, steering off"));
        cs.set_standstill(edit == "stop");
        cs.set_steering_angle_deg(-12.);
        cs.set_steering_torque(30.);
        cs.set_auto_blinker_paused(edit == "cancel");
        cs.set_gear_shifter(if edit == "gear" {
            car_state::GearShifter::Neutral
        } else {
            car_state::GearShifter::Drive
        });
        let cs = message.get_root_as_reader().unwrap();
        look(cs, &subs, 10.1, 0.35, false).unwrap()
    }

    #[test]
    fn the_services_are_read_as_the_python_card_reads_them() {
        let view = seen("");
        assert!(view.ok && view.valid && !view.stopped && !view.pressed);
        assert_eq!((view.cue, view.direction), (9.9, Some(Side::Right)));
        assert_eq!((view.atc_type.as_str(), view.distance), ("turn right", 55.));
        assert_eq!((view.speed, view.angle, view.torque), (8., -12., 30.));
        assert_eq!(view.heading, Some(1.5));
        // latActive drops at a stop: the turn goes on
        let view = seen("stop");
        assert!(view.ok && view.valid && view.stopped);
        for edit in ["cancel", "gear", "off route", "carrotMan"] {
            let view = seen(edit);
            assert!(view.ok && !view.valid, "{edit}");
        }
        for edit in ["can", "carControl", "selfdriveState"] {
            let view = seen(edit);
            assert!(!view.ok && !view.valid, "{edit}");
        }
        for edit in ["livePose", "sensors"] {
            assert_eq!(seen(edit).heading, None, "{edit}");
        }
        assert!(
            seen("carrotNavi").valid,
            "the stock navigation has no phone route"
        );
    }

    /// Same answers as `nav_turn.py` on recorded corners: lines of
    /// `now,enabled,ok,valid,cue,side,turn,distance,heading,speed,stopped,angle,pressed,torque,out`
    /// written by the Python class; a blank line starts a new drive.
    #[test]
    #[ignore = "needs NAV_TURN_TICKS"]
    fn the_same_answers_as_python() {
        let path = std::env::var("NAV_TURN_TICKS").expect("NAV_TURN_TICKS");
        let (mut nav, mut ticks, mut lit) = (NavTurn::default(), 0, 0);
        for (number, line) in std::fs::read_to_string(path)
            .expect("ticks")
            .lines()
            .enumerate()
        {
            if line.is_empty() {
                nav = NavTurn::default();
                continue;
            }
            let f: Vec<&str> = line.split(',').collect();
            let float = |i: usize| f[i].parse::<f64>().expect("number");
            let view = View {
                ok: f[2] == "1",
                valid: f[3] == "1",
                cue: float(4),
                direction: Side::parse(f[5]),
                atc_type: f[6].into(),
                distance: float(7),
                heading: f[8].parse().ok(),
                speed: float(9),
                stopped: f[10] == "1",
                angle: float(11),
                pressed: f[12] == "1",
                torque: float(13),
            };
            let out = nav.step(float(0), f[1] == "1", &view);
            assert_eq!(out.to_string(), f[14], "line {}", number + 1);
            ticks += 1;
            lit += u32::from(out != 0);
        }
        println!("{ticks} ticks, {lit} lit");
        assert!(ticks > 1000 && lit > 100);
    }
}
