//! Paddle stops: what asks for one, hands it to a light and ends it. Port of
//! joongyu01/carrot-wip-dev cruise.py:
//! `_cancel_paddle_stop`, `_paddle_highway` (signal_road_policy
//! `signal_detection_suspended` as card calls it) and `_last_engaged_kph`.
use super::{pedals::CancelTimer, CruiseCarrot, Number};
use crate::core::Error;
use openpilot_cereal::{car_capnp::car_state::button_event::Type as Button, log_capnp::event};
use openpilot_messaging::state::State;

/// `signal_road_policy.navi_motorway`: `Some` only when carrotNavi can say
/// (alive, connected, on route, a fresh explicit road class). Categories 0
/// and 1 are motorways; an absent category reads as zero and proves nothing.
fn navi_motorway(sm: &State, now: f64) -> Result<Option<bool>, Error> {
    let Ok(topic) = sm.topic("carrotNavi") else {
        return Ok(None);
    };
    if !(topic.seen
        && topic.valid
        && topic.alive
        && (0. ..=2.).contains(&(now - topic.receive_time)))
    {
        return Ok(None);
    }
    let event::Which::CarrotNavi(navi) = topic.event()?.which()? else {
        return Ok(None);
    };
    let navi = navi?;
    let status = navi.get_navigation_status()?;
    let lane = navi.get_lane_current()?;
    let meta = lane.get_meta()?;
    let received = meta.get_received_mono_time_nanos();
    if navi.get_schema_version() != 1
        || !navi.get_connected()
        || navi.get_session_id()?.to_str()?.is_empty()
        || (status.get_meta()?.get_present() && status.get_off_route())
        || !(meta.get_present()
            && lane.get_road_category_valid()
            && received > 0
            && (0. ..=10.).contains(&(now - received as f64 / 1e9)))
    {
        return Ok(None);
    }
    Ok(Some(matches!(lane.get_road_category(), 0 | 1)))
}

/// `signal_detection_suspended(sm, car_state=CS)`: carrotNavi's road class
/// when it can say, else the stock HDA one. `hda` is canValid and
/// naviMotorway of the carState being built: card does not subscribe to its
/// own carState.
pub(super) fn motorway(sm: &State, now: f64, hda: bool) -> Result<bool, Error> {
    Ok(navi_motorway(sm, now)?.unwrap_or(hda))
}

impl CruiseCarrot {
    /// The driver takes over: no stop is asked for any more, and no set speed
    /// is kept for after one.
    pub(super) fn clear_paddle_stop(&mut self) {
        self.s._paddle_decel_active = false;
        self.s._paddle_resume_kph = 0.;
    }

    /// The paddles, by PaddleMode: 1 "Cruise off & Ready", 2 the same and a
    /// stop (-) or its end (+), 3 Carrot Cruise. The remote's paddleDecel is
    /// the - paddle of mode 2, its carrotCruise is mode 3.
    pub(super) fn press_paddle(
        &mut self,
        remote: Option<&str>,
        button: Button,
        enabled: bool,
        speed: Number,
    ) -> Number {
        let (mode, reason) = match (remote, button) {
            (Some("carrotCruise"), _) => (3, ""),
            (Some("paddleDecel"), _) => (2, "Cruise off & Ready (Bluetooth paddle)"),
            (_, Button::PaddleLeft | Button::PaddleRight) => {
                (self.s._paddle_mode, "Cruise off & Ready (paddle)")
            }
            _ => (0, ""),
        };
        match mode {
            // No paddle. A stop that was asked for needs the cruise.
            ..=0 => {
                if self.s._paddle_decel_active && !enabled {
                    self.control(
                        1,
                        CancelTimer::Bypass,
                        "Cruise on (paddle decel)",
                        false,
                        false,
                    );
                }
            }
            // Stop requests are for city lights, not motorways.
            2 if self.s.paddle_highway => self.add_log("Paddle stop ignored (highway)"),
            2 if button == Button::PaddleRight => return self.cancel_paddle_stop(enabled, speed),
            3 => self.s.carrot_cruise_active = true,
            _ => {
                self.control(-2, CancelTimer::Bypass, reason, false, false);
                self.s._paddle_decel_active |= mode == 2;
            }
        }
        speed
    }

    /// `_cancel_paddle_stop`, PaddleMode 2: the + (right) paddle undoes the
    /// stop the - paddle asked for; with nothing pending nothing happens.
    fn cancel_paddle_stop(&mut self, enabled: bool, mut speed: Number) -> Number {
        if !(self.s._paddle_decel_active || self.s._paddle_resume_kph > 0.) {
            return speed;
        }
        if self.s._paddle_resume_kph > 0. {
            // Already handed to a light: back to the set speed held for
            // after the stop.
            speed = speed.max(Number::float(self.s._paddle_resume_kph));
        }
        self.clear_paddle_stop();
        if !enabled {
            self.control(
                1,
                CancelTimer::Bypass,
                "Cruise on (paddle cancel)",
                false,
                true,
            );
        }
        self.add_log("Paddle stop canceled");
        speed
    }

    /// joongyu01: every paddle stop (any PaddleMode, the Bluetooth paddleDecel,
    /// SET- while ready) is handed to the traffic-light stop (xState 3 slowing,
    /// 5 stopped) or to a (nearly) stopped lead and keeps the driver's set
    /// speed; a moving lead must not cancel the driver's stop request.
    pub(super) fn hand_off_paddle_stop(&mut self, mut speed: Number, v: f64) -> Number {
        let light = matches!(self.s.x_state, 3 | 5);
        if self.s._paddle_decel_active {
            if light || (self.s.d_rel > 0. && v + self.s.v_rel < 1.) {
                self.s._paddle_decel_active = false;
                if v > 0.5 {
                    // Still rolling: hold the current speed into the stop; the
                    // set speed returns once stopped.
                    self.s._paddle_resume_kph = speed.value;
                    self.s._paddle_resume_cnt = 0;
                    speed = Number::int(self.s.v_ego_kph_set);
                }
            }
        } else if self.s._paddle_resume_kph > 0. {
            // Give the set speed back once stopped, or when the light has not
            // asked for a stop for 1 s (green before we stopped).
            self.s._paddle_resume_cnt = if light {
                0
            } else {
                self.s._paddle_resume_cnt + 1
            };
            if v < 0.1 || self.s._paddle_resume_cnt > 100 {
                if self.s._paddle_resume_kph > speed.value {
                    speed = Number::int(self.s._paddle_resume_kph);
                }
                self.s._paddle_resume_kph = 0.;
            }
        }
        speed
    }

    /// End of `update_v_cruise`: the set speed in use while engaged, for a
    /// later RES+ engage. A paddle stop holds a lower hand-off speed; its
    /// set speed is the one to come back to.
    pub(super) fn remember_engaged_speed(&mut self, enabled: bool) {
        if enabled && !self.s._paddle_decel_active {
            self.s.last_engaged_kph = if self.s._paddle_resume_kph > 0. {
                Number::float(self.s._paddle_resume_kph)
            } else {
                self.s.v_cruise_kph
            };
        }
    }
}

/// Scenarios of joongyu01/carrot-wip-dev test_carrot_cruise_buttons.py and
/// test_signal_road_policy.py, against the real button and pedal code (the
/// Python tests stub `_update_cruise_state`).
#[cfg(test)]
mod tests {
    use super::super::{pedals::tests::cruise, CruiseCarrot, Number};
    use super::motorway;
    use openpilot_cereal::{
        car_capnp::car_state::{self, button_event::Type as Button},
        log_capnp::event,
    };
    use openpilot_desire::command::CommandReader;
    use openpilot_messaging::state::State;

    type Message = capnp::message::Builder<capnp::message::HeapAllocator>;

    /// `make_cruise_helper`: cruise available, automatic engagement on, no
    /// pedal activity, nothing ahead, 70 km/h, no road limit.
    fn helper(paddle_mode: i32) -> CruiseCarrot {
        let mut c = cruise();
        c.s._cruise_available = true;
        c.s.auto_cruise_control = 1.;
        c.s._pause_auto_speed_up = true;
        c.s._cruise_speed_initialized = true;
        c.s._cruise_button_mode = 0;
        c.s._paddle_mode = paddle_mode;
        c.s.v_ego_kph_set = 70.;
        c.s.n_road_limit_speed = 0.;
        c.s.road_limit_live = true;
        c.s._brake_pressed_count = -2;
        c.s._gas_pressed_count = -2;
        c.s._gas_tok_timer = 100;
        c.s.x_state = 2;
        c
    }

    fn car(buttons: &[(Button, bool)], v_ego: f32) -> Message {
        let mut message = Message::new_default();
        let mut cs = message.init_root::<car_state::Builder<'_>>();
        cs.set_v_ego(v_ego);
        let mut events = cs.init_button_events(buttons.len() as u32);
        for (index, (kind, pressed)) in buttons.iter().enumerate() {
            let mut event = events.reborrow().get(index as u32);
            event.set_type(*kind);
            event.set_pressed(*pressed);
        }
        message
    }

    /// One press and release in a frame; returns the new set speed.
    fn press(c: &mut CruiseCarrot, button: Button, enabled: bool, speed: f64) -> f64 {
        press_with(c, button, enabled, speed, 0.)
    }

    /// `speed_limit`: the road limit the car reports this cycle (km/h).
    fn press_with(
        c: &mut CruiseCarrot,
        button: Button,
        enabled: bool,
        speed: f64,
        speed_limit: f32,
    ) -> f64 {
        let mut message = car(&[(button, true), (button, false)], 20.);
        message
            .get_root::<car_state::Builder<'_>>()
            .unwrap()
            .set_speed_limit(speed_limit);
        c.s._activate_cruise = 0;
        c.update_buttons(
            message
                .get_root_as_reader::<car_state::Reader<'_>>()
                .unwrap(),
            enabled,
            Number::int(speed),
            1.,
        )
        .unwrap()
        .value
    }

    #[test]
    fn the_minus_paddle_requests_a_stop_and_the_plus_paddle_cancels_it() {
        let mut c = helper(2);
        press(&mut c, Button::PaddleLeft, true, 70.);
        assert!(c.s._paddle_decel_active);
        assert_eq!(c.s._activate_cruise, -2);
        assert_eq!(press(&mut c, Button::PaddleRight, true, 70.), 70.);
        assert!(!c.s._paddle_decel_active);
        assert_eq!(c.s._paddle_resume_kph, 0.);
        assert_eq!(c.s._activate_cruise, 0, "still engaged: nothing to request");
        assert_eq!(c.s.log, "Paddle stop canceled");
    }

    #[test]
    fn the_plus_paddle_reengages_when_the_stop_had_disengaged() {
        // - paddle: "Cruise off & Ready"; + before "Cruise on (paddle decel)".
        let mut c = helper(2);
        c.s._paddle_decel_active = true;
        assert_eq!(press(&mut c, Button::PaddleRight, false, 70.), 70.);
        assert!(!c.s._paddle_decel_active);
        assert_eq!(c.s._activate_cruise, 1);
    }

    #[test]
    fn the_plus_paddle_after_a_hand_off_restores_the_set_speed() {
        let mut c = helper(2);
        c.s._paddle_resume_kph = 80.;
        assert_eq!(c.cancel_paddle_stop(false, Number::int(29.)).value, 80.);
        assert_eq!(c.s._paddle_resume_kph, 0.);
        assert_eq!(c.s._activate_cruise, 1);
        // Through the buttons while engaged and still slowing for the light.
        let mut c = helper(2);
        c.s._paddle_resume_kph = 80.;
        c.s.x_state = 3;
        assert_eq!(press(&mut c, Button::PaddleRight, true, 29.), 80.);
        assert_eq!(c.s._paddle_resume_kph, 0.);
        assert_eq!(c.s._activate_cruise, 0);
    }

    #[test]
    fn the_plus_paddle_without_a_stop_does_nothing() {
        let mut c = helper(2);
        assert_eq!(press(&mut c, Button::PaddleRight, true, 70.), 70.);
        assert!(!c.s._paddle_decel_active);
        assert_eq!(c.s._activate_cruise, 0);
        assert_eq!(c.s.log, "");
    }

    #[test]
    fn a_paddle_stop_is_ignored_on_a_motorway() {
        let mut c = helper(2);
        c.s.paddle_highway = true;
        press(&mut c, Button::PaddleLeft, true, 70.);
        assert!(!c.s._paddle_decel_active);
        assert_eq!(c.s._activate_cruise, 0);
        assert_eq!(c.s.log, "Paddle stop ignored (highway)");
        // PaddleMode 1 has no stop request: it stays "Cruise off & Ready".
        let mut c = helper(1);
        c.s.paddle_highway = true;
        press(&mut c, Button::PaddleLeft, true, 70.);
        assert_eq!(c.s._activate_cruise, -2);
    }

    fn navi(category: Option<i16>, received: f64) -> Vec<u8> {
        let mut message = Message::new_default();
        let mut event = message.init_root::<event::Builder<'_>>();
        event.set_valid(true);
        let mut navi = event.init_carrot_navi();
        navi.set_schema_version(1);
        navi.set_connected(true);
        navi.set_session_id("test");
        let mut lane = navi.init_lane_current();
        lane.set_road_category(category.unwrap_or(0));
        lane.set_road_category_valid(category.is_some());
        let mut meta = lane.init_meta();
        meta.set_present(category.is_some());
        meta.set_received_mono_time_nanos((received * 1e9) as u64);
        capnp::serialize::write_message_to_words(&message)
    }

    fn subscriptions(message: Option<Vec<u8>>) -> State {
        let mut sm = State::new(&crate::core::SERVICES, Default::default()).unwrap();
        if let Some(message) = message {
            sm.update(100., &[message]).unwrap();
        }
        sm
    }

    #[test]
    fn the_motorway_comes_from_hda_only_when_carrot_navi_cannot_say() {
        // (carrotNavi road category, stock HDA motorway, expected)
        for (category, hda, expected) in [
            (Some(8), true, false), // the app says a city road: it wins
            (Some(0), false, true),
            (Some(1), false, true),
            (None, true, true), // no explicit category: zero proves nothing
            (None, false, false),
        ] {
            let sm = subscriptions(Some(navi(category, 100.)));
            assert_eq!(
                motorway(&sm, 100.5, hda).unwrap(),
                expected,
                "{category:?} {hda}"
            );
        }
        // No navigation app at all.
        let sm = subscriptions(None);
        assert!(motorway(&sm, 100.5, true).unwrap());
        assert!(!motorway(&sm, 100.5, false).unwrap());
        // A message older than 2 s, or a road class older than 10 s.
        let sm = subscriptions(Some(navi(Some(8), 100.)));
        assert!(motorway(&sm, 102.5, true).unwrap());
        let sm = subscriptions(Some(navi(Some(8), 89.)));
        assert!(motorway(&sm, 100.5, true).unwrap());
    }

    #[test]
    fn update_at_takes_the_hda_road_class_from_the_state_it_is_building() {
        let sm = subscriptions(None);
        for (hda, can_valid, expected) in [
            (true, true, true),
            (false, true, false),
            (true, false, false),
        ] {
            let mut c = helper(2);
            let mut message = car(&[], 20.);
            {
                let mut cs = message.get_root::<car_state::Builder<'_>>().unwrap();
                cs.set_navi_motorway(hda);
                cs.set_can_valid(can_valid);
            }
            c.update_at(
                message
                    .get_root_as_reader::<car_state::Reader<'_>>()
                    .unwrap(),
                &sm,
                true,
                100.,
            )
            .unwrap();
            assert_eq!(c.s.paddle_highway, expected, "{hda} {can_valid}");
        }
    }

    /// `make_paddle_stop_helper`: engaged with a paddle stop pending, or
    /// with `resume` already handed over. PaddleMode 0: the hand-off does
    /// not depend on the mode.
    fn stop_helper(
        v_ego: f32,
        x_state: i32,
        lead: [f64; 2],
        resume: f64,
    ) -> (CruiseCarrot, Message) {
        let mut c = helper(0);
        c.s._paddle_decel_active = resume == 0.;
        c.s._paddle_resume_kph = resume;
        c.s.x_state = x_state;
        [c.s.d_rel, c.s.v_rel] = lead;
        c.s.v_ego_kph_set = (f64::from(v_ego) * 3.6).round();
        (c, car(&[], v_ego))
    }

    fn cruise_state(c: &mut CruiseCarrot, message: &Message, speed: f64) -> f64 {
        c.update_cruise_state(
            message
                .get_root_as_reader::<car_state::Reader<'_>>()
                .unwrap(),
            true,
            Number::int(speed),
        )
        .unwrap()
        .value
    }

    #[test]
    fn a_paddle_stop_hands_off_and_keeps_the_set_speed() {
        // (vEgo, xState, [dRel, vRel], still pending, set speed, held speed)
        for (v_ego, x_state, lead, active, speed, resume) in [
            (0.3, 5, [0., 0.], false, 30., 0.),   // stopped at the light
            (0.3, 2, [8., -0.3], false, 30., 0.), // stopped behind a stopped lead
            (0.3, 2, [0., 0.], true, 30., 0.),    // nothing to hand off to
            (8.0, 3, [0., 0.], false, 29., 30.),  // slowing for the light
            (8.0, 2, [30., 0.], true, 30., 0.),   // a moving lead does not cancel
        ] {
            let (mut c, message) = stop_helper(v_ego, x_state, lead, 0.);
            assert_eq!(cruise_state(&mut c, &message, 30.), speed, "{v_ego}");
            assert_eq!(
                (c.s._paddle_decel_active, c.s._paddle_resume_kph),
                (active, resume),
                "{v_ego} {x_state} {lead:?}"
            );
        }
    }

    #[test]
    fn a_paddle_stop_restores_the_set_speed_once_stopped() {
        let (mut c, message) = stop_helper(0., 5, [0., 0.], 30.);
        assert_eq!(cruise_state(&mut c, &message, 5.), 30.);
        assert_eq!(c.s._paddle_resume_kph, 0.);
    }

    #[test]
    fn a_paddle_stop_restores_the_set_speed_when_the_light_turns_green_first() {
        let (mut c, message) = stop_helper(8., 3, [0., 0.], 60.);
        assert_eq!(
            cruise_state(&mut c, &message, 29.),
            29.,
            "still asked to stop"
        );
        c.s.x_state = 2;
        for frame in 0..100 {
            assert_eq!(cruise_state(&mut c, &message, 29.), 29., "{frame}");
        }
        assert_eq!(cruise_state(&mut c, &message, 29.), 60.);
        assert_eq!(c.s._paddle_resume_kph, 0.);
    }

    /// From the paddle to standing at the light, as card runs it. The set speed
    /// was once lost on the way (85569e9c: 33 s at 5 km/h). The remote's
    /// paddleDecel is the same stop, whatever PaddleMode is.
    #[test]
    fn a_paddle_stop_at_a_light_keeps_the_set_speed_all_the_way() {
        for remote in [false, true] {
            let root = tempfile::tempdir().unwrap();
            let params = openpilot_params::Params::open(root.path(), "d").unwrap();
            let mut press = Vec::new();
            if remote {
                let command = r#"{"id":"1","time":10,"action":"paddleDecel"}"#;
                std::fs::write(root.path().join("cruise.json"), command).unwrap();
            } else {
                params.put("PaddleMode", b"2").unwrap();
                press.extend([(Button::PaddleLeft, true), (Button::PaddleLeft, false)]);
            }
            let mut c = CruiseCarrot {
                params,
                commands: CommandReader::new(root.path(), "cruise", 0.),
                ..helper(0)
            };
            c.s.cruise_state_available_last = true;
            c.s.v_cruise_kph = Number::int(100.);
            let mut sm = subscriptions(None);
            for (tick, v_ego, x_state, buttons, expected) in [
                (1., 20., 2, &press[..], (0., true)), // asked for
                (2., 20., 3, &[], (72., true)),       // handed to the light
                (3., 0., 5, &[], (100., false)),      // stands
            ] {
                let now = 10. + tick / 100.;
                let mut control = Message::new_default();
                let mut event = control.init_root::<event::Builder<'_>>();
                event.set_valid(true);
                event.init_car_control().set_enabled(true);
                let mut plan = Message::new_default();
                let event = plan.init_root::<event::Builder<'_>>();
                event.init_longitudinal_plan().set_x_state(x_state);
                let messages =
                    [control, plan].map(|m| capnp::serialize::write_message_to_words(&m));
                sm.update(now, &messages).unwrap();
                let mut message = car(buttons, v_ego);
                let mut cs = message.get_root::<car_state::Builder<'_>>().unwrap();
                cs.set_v_ego_cluster(v_ego);
                cs.set_can_valid(true);
                cs.set_gear_shifter(car_state::GearShifter::Drive);
                cs.reborrow().init_cruise_state().set_available(true);
                c.update_at(cs.reborrow_as_reader(), &sm, true, now)
                    .unwrap();
                c.project(cs.reborrow()).unwrap();
                let cs = cs.into_reader();
                let shown = (cs.get_v_cruise(), cs.get_paddle_stop_active());
                assert_eq!(shown, expected, "remote {remote}, {tick}");
            }
        }
    }

    #[test]
    fn a_resume_engage_returns_to_the_last_engaged_speed() {
        // (AutoRoadSpeedOnEngage, last engaged, road limit, expected)
        for (option, last, road_limit, expected) in [
            (false, 64., 60., 64.), // not the 5 a SET- at a stop left
            (false, 40., 60., 40.), // even below the road limit
            (true, 64., 60., 60.),  // the road limit instead
            (true, 40., 60., 60.),
            (true, 64., 0., 64.), // neither a limit nor a road class
        ] {
            let mut c = helper(0);
            c.s._cruise_speed_initialized = false;
            c.s.v_ego_kph_set = 0.;
            c.s.auto_road_speed_on_engage = option;
            c.s.n_road_limit_speed = road_limit;
            c.s.last_engaged_kph = Number::int(last);
            assert_eq!(press(&mut c, Button::AccelCruise, false, 5.), expected);
        }
        // Once engaged RES+ is a plain speed step again.
        let mut c = helper(0);
        c.s.last_engaged_kph = Number::int(64.);
        assert_eq!(press(&mut c, Button::AccelCruise, true, 80.), 81.);
    }

    /// A RES+ / SET- engage (not engaged). `limits`: AutoRoadSpeedOnEngage,
    /// the kept road limit, whether the navigation app / KISA is live, the
    /// limit the car reports this cycle, the cluster sign.
    fn engage(
        button: Button,
        from: [f64; 3],
        initialized: bool,
        limits: (bool, f64, bool, f32, f64),
    ) -> f64 {
        let [speed, v_ego_kph, last_engaged] = from;
        let (option, road_limit, live, car_limit, cluster) = limits;
        let mut c = helper(0);
        c.s._cruise_speed_initialized = initialized;
        c.s.v_ego_kph_set = v_ego_kph;
        c.s.last_engaged_kph = Number::int(last_engaged);
        c.s.auto_road_speed_on_engage = option;
        c.s.n_road_limit_speed = road_limit;
        c.s.road_limit_live = live;
        c.s.cluster_limit_kph = cluster;
        press_with(&mut c, button, false, speed, car_limit)
    }

    /// AutoRoadSpeedOnEngage (ported earlier) through the buttons:
    /// test_resume_engage_starts_at_the_road_limit, _ignores_a_stale_road_limit
    /// and _falls_back_to_the_cluster_sign.
    #[test]
    fn a_first_resume_engage_starts_at_the_live_road_limit() {
        // RES+ from 80 at a stop, nothing used yet this drive.
        for (limits, initialized, expected) in [
            ((true, 50., true, 0., 0.), false, 50.), // 5 -> the road limit
            ((true, 50., true, 0., 0.), true, 50.),  // not the old set speed
            ((true, 0., true, 0., 0.), false, 5.),   // unknown limit: the current speed
            ((true, 0., true, 80., 0.), false, 80.), // the app knows none, the car does
            ((false, 50., true, 0., 0.), false, 5.), // option off
            ((true, 50., false, 0., 0.), false, 5.), // every source quiet: 50 is stale
            ((true, 50., false, 0., 50.), false, 50.), // no live source: the cluster sign
        ] {
            assert_eq!(
                engage(Button::AccelCruise, [80., 0., 0.], initialized, limits),
                expected,
                "{limits:?} {initialized}"
            );
        }
    }

    /// The owner's rule: down is the current speed, whatever the limit.
    #[test]
    fn a_set_engage_takes_the_current_speed() {
        for limits in [
            (true, 60., true, 0., 0.),
            (true, 60., false, 60., 50.),
            (true, 0., false, 0., 0.),
            (false, 60., true, 0., 0.),
        ] {
            for (v_ego_kph, expected) in [(0., 5.), (45., 45.), (100., 100.)] {
                let from = [64., v_ego_kph, 64.];
                let speed = engage(Button::DecelCruise, from, true, limits);
                assert_eq!(speed, expected, "{limits:?} {v_ego_kph}");
            }
        }
    }

    #[test]
    fn the_engaged_set_speed_is_remembered_but_not_a_paddle_stops_hand_off_speed() {
        let mut c = helper(2);
        c.s.v_cruise_kph = Number::int(64.);
        c.remember_engaged_speed(false);
        assert_eq!(c.s.last_engaged_kph.value, 0., "not engaged");
        c.remember_engaged_speed(true);
        assert_eq!(c.s.last_engaged_kph.value, 64.);
        // Slowing by the paddle: the published set speed is 0.
        c.s._paddle_decel_active = true;
        c.s.v_cruise_kph = Number::int(5.);
        c.remember_engaged_speed(true);
        assert_eq!(c.s.last_engaged_kph.value, 64.);
        // Handed to a light at 29 km/h with 64 held for after the stop.
        c.s._paddle_decel_active = false;
        c.s._paddle_resume_kph = 64.;
        c.s.v_cruise_kph = Number::int(29.);
        c.remember_engaged_speed(true);
        assert_eq!(c.s.last_engaged_kph.value, 64.);
    }
}
