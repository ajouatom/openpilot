use super::{CruiseCarrot, Number};
use crate::core::Error;
use openpilot_cereal::car_capnp::car_state;

#[derive(Clone, Copy)]
pub(super) enum CancelTimer {
    Bypass,
    Immediate,
    Traffic,
    Braking,
}
impl CancelTimer {
    fn frames(self) -> i64 {
        match self {
            Self::Bypass => -100,
            Self::Immediate => 0,
            Self::Traffic => 300,
            Self::Braking => 500,
        }
    }
}

/// The engine mode's cruise comes back from this speed on (km/h, as shown).
const ENGINE_RETURN_KPH: f64 = 20.;

impl CruiseCarrot {
    pub(super) fn control(
        &mut self,
        enable: i16,
        timer: CancelTimer,
        reason: &str,
        allow_cancel: bool,
        manual: bool,
    ) {
        if enable > 0 && !self.s._cruise_available {
            self.s._activate_cruise = 0;
            self.add_log(&format!("{reason} > Cruise unavailable"));
            return;
        }
        if enable > 0 && self.s._steering_interlock_active {
            self.s._activate_cruise = 0;
            self.add_log(&format!("{reason} > Steering angle interlock active"));
            return;
        }
        if enable > 0 && self.s._hold_interlock_active {
            self.s._activate_cruise = 0;
            self.add_log(&format!("{reason} > Brake hold interlock active"));
            return;
        }
        if self.s._cruise_cancel_state && !allow_cancel {
            self.add_log(&format!("{reason} > Cancel state"));
        } else if enable > 0 && self.s._cancel_timer > 0 && timer.frames() >= 0 {
            self.add_log(&format!("{reason} > Canceled"));
        } else {
            if !manual && self.s.auto_cruise_control == 0. && enable != 0 {
                self.s._soft_hold_active = 0;
                return;
            }
            if !manual && self.s.auto_cruise_control_cancel_timer > 0 && enable != 0 {
                self.add_log(&format!("{reason} > timer Canceled"));
                self.s._soft_hold_active = 0;
                return;
            }
            self.s._activate_cruise = enable;
            self.s._cancel_timer = timer.frames();
            self.add_log(reason);
        }
    }
    /// In the engine mode (`VirtualShiftTest`) a shift is felt only with the cruise
    /// on, so one that a brake ended comes back by itself once the car rolls again
    /// in D. There it cannot speed the car up: above 10 km/h the mode never pushes
    /// (`HyundaiJerk::check_cruise`). Cancel, an error, or a cruise that was never on
    /// in the mode: it stays off. True in the cycle that asks for it.
    pub(super) fn engine_cruise_returns(
        &mut self,
        cs: car_state::Reader<'_>,
        enabled: bool,
    ) -> Result<bool, Error> {
        let ended = std::mem::replace(&mut self.s.engine_cruise, enabled) && !enabled;
        if !self.s.engine_mode || enabled || self.s._cruise_cancel_state {
            self.s.engine_return = false;
        } else if ended {
            self.s.engine_return = self.s._brake_pressed_count > -30;
        }
        let rolls = self.s.v_ego_kph_set >= ENGINE_RETURN_KPH
            && !cs.get_brake_pressed()
            && !cs.get_parking_brake()
            && cs.get_gear_shifter()? == car_state::GearShifter::Drive;
        // Twice a second: engaging needs a rising edge.
        let asks = self.s.engine_return && rolls && self.s.frame.is_multiple_of(50);
        if asks {
            self.control(
                1,
                CancelTimer::Bypass,
                "Cruise on (virtual gears)",
                false,
                true,
            );
        }
        Ok(asks)
    }

    pub(super) fn prepare_brake_gas(&mut self, cs: car_state::Reader<'_>) -> Result<(), Error> {
        if cs.get_gas_pressed() {
            let start = self.s._gas_pressed_count <= 0;
            let cancel = start && self.s._soft_hold_active > 0 && self.s._cruise_cancel_state;
            self.s._paddle_decel_active = false;
            self.s._paddle_resume_kph = 0.;
            self.s._gas_pressed_count = (self.s._gas_pressed_count + 1).max(1);
            self.s._gas_pressed_count_last = self.s._gas_pressed_count;
            self.s._gas_pressed_value = if self.s._gas_pressed_count > 1 {
                f64::from(cs.get_gas()).max(self.s._gas_pressed_value)
            } else {
                f64::from(cs.get_gas())
            };
            self.s._gas_tok = false;
            self.s._soft_hold_active = 0;
            if cancel {
                self.s._cruise_ready = false;
                self.s.carrot_cruise_active = false;
                self.control(
                    -1,
                    CancelTimer::Bypass,
                    "Cruise off (cancel soft hold released)",
                    true,
                    false,
                );
            } else if start && self.s.disengage_on_accelerator {
                self.s._cruise_ready = false;
                self.s.carrot_cruise_active = false;
                self.control(
                    -1,
                    CancelTimer::Immediate,
                    "Cruise off (gas pressed)",
                    false,
                    false,
                );
            }
        } else {
            self.s.gas_sync_hold = false;
            self.s._gas_tok = 0 < self.s._gas_pressed_count
                && self.s._gas_pressed_count < self.s._gas_tok_timer
                && !self.s.speedcam_gas_tok_consumed;
            self.s._gas_pressed_count = (self.s._gas_pressed_count - 1).min(-1);
            if self.s._gas_pressed_count < -1 {
                self.s._gas_pressed_count_last = 0;
                self.s._gas_tok = false;
            }
        }
        if cs.get_brake_pressed() {
            self.s._cruise_ready = false;
            self.s._paddle_decel_active = false;
            self.s._paddle_resume_kph = 0.;
            self.s._brake_pressed_count = (self.s._brake_pressed_count + 1).max(1);
            if self.s._brake_pressed_count == 1 && self.s.enabled_last {
                self.s._v_cruise_kph_at_brake = self.s.v_cruise_kph;
                self.add_log(&format!("{} Cruise speed at brake", self.s.v_cruise_kph));
            }
            let available = cs.get_cruise_state()?.get_available()
                && self.s.auto_cruise_control != 0.
                && !self.pcm_cruise
                && self.s.auto_cruise_control_cancel_timer == 0
                && (!self.s._cruise_cancel_state || self.s.soft_hold_on_cancel);
            self.s._soft_hold_count = if available
                && cs.get_v_ego() < 0.1
                && cs.get_gear_shifter()? == car_state::GearShifter::Drive
            {
                self.s._soft_hold_count + 1
            } else {
                0
            };
            self.s._soft_hold_active = if available && self.s._soft_hold_count > 60 {
                1
            } else {
                0
            };
        } else {
            self.s._soft_hold_count = 0;
            self.s._brake_pressed_count = (self.s._brake_pressed_count - 1).min(-1);
        }
        Ok(())
    }
    // carControl.enabled survives the pedal override; longActive does not.
    // Publish the release time so the 20 Hz planner need not see the 10 ms tap flag.
    pub(super) fn update_standstill_gas_tap(
        &mut self,
        cs: car_state::Reader<'_>,
        engaged: bool,
        now: f64,
    ) -> Result<(), Error> {
        if !engaged
            || !self.s._cruise_available
            || self.s._cruise_cancel_state
            || self.s._activate_cruise < 0
            || self.s.disengage_on_accelerator
            || self.s._hold_interlock_active
            || cs.get_brake_pressed()
            || !cs.get_can_valid()
            || cs.get_can_timeout()
            || cs.get_gear_shifter()? != car_state::GearShifter::Drive
            || !now.is_finite()
            || now <= 0.
            || cs
                .get_button_events()?
                .iter()
                .any(|b| matches!(b.get_type(), Ok(car_state::button_event::Type::Cancel)))
        {
            self.s.standstill_tap_pending = false;
            self.s.standstill_gas_tap_time = 0.;
        } else if self.s._gas_pressed_count == 1 {
            // Capture E2eStopped on the down edge. The pedal override can
            // already have moved xState to E2eCruise before the up edge.
            self.s.standstill_tap_pending = cs.get_standstill() && self.s.x_state == 5;
            self.s.standstill_gas_tap_time = 0.;
        } else if self.s._gas_pressed_count == -1 {
            if self.s.standstill_tap_pending && self.s._gas_tok {
                self.s.standstill_gas_tap_time = now;
            }
            self.s.standstill_tap_pending = false;
        }
        Ok(())
    }

    pub(super) fn update_cruise_state(
        &mut self,
        cs: car_state::Reader<'_>,
        enabled: bool,
        mut speed: Number,
    ) -> Result<Number, Error> {
        let ego = Number::int(self.s.v_ego_kph_set);
        let v = f64::from(cs.get_v_ego());
        if !enabled {
            self.s._paddle_resume_kph = 0.;
        }
        if !enabled {
            if self.s._brake_pressed_count == -1 && self.s._soft_hold_active > 0 {
                self.s._soft_hold_active = 2;
                self.control(
                    1,
                    CancelTimer::Bypass,
                    "Cruise on (soft hold)",
                    self.s.soft_hold_on_cancel,
                    false,
                );
            } else if self.params.get_bool("ActivateCruiseAfterBrake")? {
                self.put("ActivateCruiseAfterBrake", "0".to_owned());
                self.control(1, CancelTimer::Bypass, "Cruise on (brake)", false, false);
            } else if self.s.v_cruise_kph.value < ego.value {
                self.s.v_cruise_kph = ego;
            }
        }
        if !self.s.disengage_on_accelerator
            && self.s._gas_tok
            && ego.value >= self.s.auto_gas_tok_speed
        {
            if !enabled {
                self.control(1, CancelTimer::Bypass, "Cruise on (gas tok)", false, false);
                if ego.value > speed.value {
                    speed = ego;
                }
            } else if !self.s.standstill_tap_pending {
                // A departure tap belongs to the planner. All other taps
                // keep the driver's configured threshold and speed steps.
                speed = self.desired(speed)?;
            }
        } else if self.s._gas_pressed_count == -1 {
            if 0. < self.s.d_rel && self.s.d_rel < v * 0.8 {
                if v < 1. {
                    self.control(
                        1,
                        if self.s.a_target > 0. {
                            CancelTimer::Bypass
                        } else {
                            CancelTimer::Immediate
                        },
                        "Cruise on (safe speed)",
                        false,
                        false,
                    );
                } else {
                    self.control(
                        -1,
                        CancelTimer::Immediate,
                        "Cruise off (lead car too close)",
                        false,
                        false,
                    );
                }
            } else if ego.value < self.s.auto_gas_cancel_speed {
                self.control(
                    -1,
                    CancelTimer::Immediate,
                    "Cruise off (gas speed)",
                    false,
                    false,
                );
            } else if self.s.x_state == 3 {
                speed = ego.min(speed);
                self.control(
                    -1,
                    CancelTimer::Traffic,
                    "Cruise off (traffic sign)",
                    false,
                    false,
                );
            } else if !cs.get_left_blinker()
                && !cs.get_right_blinker()
                && !self.s.disengage_on_accelerator
                && ego.value >= self.s.auto_gas_tok_speed
                && !enabled
            {
                speed = ego.min(speed);
                self.control(
                    1,
                    if self.s.a_target > 0. {
                        CancelTimer::Bypass
                    } else {
                        CancelTimer::Immediate
                    },
                    "Cruise on (gas pressed)",
                    false,
                    false,
                );
            }
        } else if self.s._brake_pressed_count == -1 && self.s._soft_hold_active == 0 {
            if !cs.get_left_blinker() && !cs.get_right_blinker() {
                if ego.value > self.s.auto_gas_tok_speed {
                    speed = ego;
                    self.control(
                        1,
                        if self.s.a_target > 0. {
                            CancelTimer::Bypass
                        } else {
                            CancelTimer::Immediate
                        },
                        "Cruise on (speed)",
                        false,
                        false,
                    );
                } else if cs.get_steering_angle_deg().abs() < 20. {
                    if [3, 5].contains(&self.s.x_state) {
                        if self.s.x_state == 3 {
                            speed = ego;
                        }
                        self.control(
                            1,
                            CancelTimer::Immediate,
                            "Cruise on (traffic sign)",
                            false,
                            false,
                        );
                    } else if 0. < self.s.d_rel && self.s.d_rel < 20. {
                        self.control(
                            1,
                            if ego.value < 1. {
                                CancelTimer::Bypass
                            } else {
                                CancelTimer::Immediate
                            },
                            "Cruise on (lead car)",
                            false,
                            false,
                        );
                    }
                }
            }
        } else if self.s._brake_pressed_count < 0 && self.s._gas_pressed_count < 0 {
            if !enabled {
                if self.s.d_rel > 0. && v > 0.02 {
                    let safe = self.s.d_rel - v.powi(2) / 3. - self.s.v_rel.powi(2) / 3.;
                    if cs.get_steering_angle_deg().abs() <= 70. {
                        if safe < 4. {
                            self.control(1, CancelTimer::Bypass, "Cruise on (fcw)", false, false);
                        } else if self.s.d_rel < self.s.cruise_on_dist {
                            self.control(
                                1,
                                CancelTimer::Immediate,
                                "Cruise on (fcw dist)",
                                false,
                                false,
                            );
                        } else if self.lead_preview && self.s._activate_cruise == 0 {
                            self.control(
                                1,
                                CancelTimer::Immediate,
                                "Cruise on (lead preview)",
                                false,
                                false,
                            );
                        } else {
                            self.add_log(&format!(
                                "leadCar d={:.1},v={:.1},{v:.1}, {safe:.1}",
                                self.s.d_rel, self.s.v_rel
                            ));
                        }
                    }
                }
                if !cs.get_left_blinker() && !cs.get_right_blinker() {
                    if self.s.desired_speed < ego.value {
                        self.control(
                            1,
                            CancelTimer::Bypass,
                            "Cruise on (desired speed)",
                            false,
                            false,
                        );
                    }
                    if self.s._cruise_ready {
                        if self.s.x_state == 3 {
                            self.control(
                                1,
                                CancelTimer::Immediate,
                                "Cruise on (traffic sign)",
                                false,
                                false,
                            );
                        } else if self.s.d_rel > 0. {
                            self.control(
                                1,
                                CancelTimer::Immediate,
                                "Cruise on (lead car)",
                                false,
                                false,
                            );
                        }
                    }
                }
            } else if self.s._paddle_decel_active {
                // joongyu01: every paddle stop (any PaddleMode, the Bluetooth
                // paddleDecel, SET- while ready) is handed to the
                // traffic-light stop (xState 3 slowing, 5 stopped) or to a
                // (nearly) stopped lead and keeps the driver's set speed; a
                // moving lead must not cancel the driver's stop request.
                if matches!(self.s.x_state, 3 | 5) || (self.s.d_rel > 0. && v + self.s.v_rel < 1.) {
                    self.s._paddle_decel_active = false;
                    if v > 0.5 {
                        // Still rolling: hold the current speed into the
                        // stop; the set speed returns once stopped.
                        self.s._paddle_resume_kph = speed.value;
                        self.s._paddle_resume_cnt = 0;
                        speed = ego;
                    }
                }
            } else if self.s._paddle_resume_kph > 0. {
                // Give the set speed back once stopped, or when the light has
                // not asked for a stop for 1 s (green before we stopped).
                self.s._paddle_resume_cnt = if matches!(self.s.x_state, 3 | 5) {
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
        }
        if self.s._gas_pressed_count > self.s._gas_tok_timer {
            if cs.get_a_ego() < -0.5 {
                self.control(
                    -1,
                    CancelTimer::Braking,
                    "Cruise off (gas pressed while braking)",
                    false,
                    false,
                );
            }
            if ego.value > speed.value && self.s.auto_gas_sync_speed != 0 && !self.s.gas_sync_hold {
                speed = ego;
            }
        }
        if self.s._gas_pressed_count == 1 || v < 0.1 {
            self.s._pause_auto_speed_up = false;
            if self.s._gas_pressed_count == 1 && v < 0.1 {
                self.control(
                    -1,
                    CancelTimer::Bypass,
                    "Cruise off (gasPressed)",
                    false,
                    false,
                );
            }
        } else if self.s._brake_pressed_count > 0 {
            self.s._pause_auto_speed_up = true;
        }
        Ok(self.auto_speed_up(speed))
    }
    pub(super) fn auto_speed_up(&mut self, mut speed: Number) -> Number {
        if !self.s._pause_auto_speed_up && self.s.apply_model_speed != 0. {
            let model = self.s.model_v_kph * self.s.apply_model_speed.abs();
            // joongyu01 bc8ab1bf6: the live navi/car limit, else the cluster sign.
            // carrot's last value may be stale: a positive ratio no longer raises
            // SET to it (8ab916ca7), for a negative one it stays the cap.
            let cap = if self.s.speed_up_limit > 0. || self.s.apply_model_speed > 0. {
                self.s.speed_up_limit
            } else {
                self.s.n_road_limit_speed
            };
            // carrot capped with `nRoadLimitSpeed * 1.1` unconditionally; with no
            // road limit (0) a negative ApplyModelSpeed set the cruise speed to 0,
            // i.e. the minimum. Without a limit only the model speed applies; on a
            // ramp or while the sign is blank, the last limit is still known.
            let apply = if cap > 0. {
                model.min(cap * 1.1)
            } else if self.s.apply_model_speed < 0. {
                model.min(self.s.stock_limits.last_limit() * 1.1)
            } else {
                0.
            };
            if self.s.apply_model_speed < 0. {
                speed = Number::float(model.min(apply));
            } else if speed.value < apply {
                speed = Number::float(apply);
            }
        }
        let limit = self.s.n_road_limit_speed * self.s.auto_speed_upto_road_speed_limit;
        if self.s.n_road_limit_speed < 1. {
            return speed;
        }
        // joongyu01: AutoSpeedUptoRoadSpeedLimit 0 keeps only the downward
        // AutoRoadSpeedAdjust below.
        if limit >= 1. && self.s.auto_road_speed_limit_offset > 0 {
            self.s._v_cruise_kph_at_brake = Number::int(
                self.s.n_road_limit_speed + f64::from(self.s.auto_road_speed_limit_offset),
            );
        }
        if !self.s._pause_auto_speed_up
            && self.s.v_lead_kph + 5. > speed.value
            && speed.value < limit
            && self.s.d_rel < 60.
        {
            speed = Number::float((speed.value + 5.).min(limit));
        } else if limit >= 1.
            && self.s.auto_road_speed_adjust < 0.
            && self.s.n_road_limit_speed != self.s.n_road_limit_speed_last
        {
            speed = if self.s.auto_road_speed_limit_offset < 0 {
                Number::float(self.s.n_road_limit_speed * self.s.auto_navi_speed_safety_factor)
            } else {
                Number::int(
                    self.s.n_road_limit_speed + f64::from(self.s.auto_road_speed_limit_offset),
                )
            };
        } else if self.s.n_road_limit_speed < self.s.n_road_limit_speed_last
            && self.s.auto_road_speed_adjust > 0.
        {
            let limit = super::road_limit::downward(
                speed.value,
                self.s.n_road_limit_speed,
                self.s.auto_road_speed_adjust,
            );
            self.add_log(&format!("AutoSpeed change {speed} -> {limit:.1}"));
            speed = speed.min(Number::float(limit));
        }
        self.s.road_limit_kph = limit;
        self.s.n_road_limit_speed_last = self.s.n_road_limit_speed;
        speed
    }
    pub(super) fn desired(&self, mut speed: Number) -> Result<Number, Error> {
        if self.s._cruise_button_mode == 3 {
            if let Some(next) = self
                .s
                ._cruise_speed_table
                .iter()
                .find(|&&v| speed.value < v)
            {
                speed = Number::float(*next);
            } else {
                let unit = f64::from(self.s._cruise_speed_unit);
                if unit == 0. {
                    return Err(Error::Numeric);
                }
                speed = Number::float(((speed.value / unit).floor() + 1.) * unit);
            }
        } else if speed.value < 30. {
            speed = Number::int(30.);
        } else {
            if self.s._cruise_speed_unit == 0 {
                return Err(Error::Numeric);
            }
            if self.s._cruise_speed_unit > 0 {
                let mut next = 40;
                while next < 160 {
                    if speed.value < f64::from(next) {
                        speed = Number::int(f64::from(next));
                        break;
                    }
                    next += self.s._cruise_speed_unit;
                }
            }
        }
        Ok(speed)
    }
}

#[cfg(test)]
pub(super) mod tests {
    use super::super::{
        assistant_speed::AssistantSpeed, number::Number, state::CruiseState, CruiseCarrot,
    };
    use openpilot_desire::command::CommandReader;

    pub(in crate::cruise) fn cruise() -> CruiseCarrot {
        let root = std::env::temp_dir().join(format!("card-cruise-{}", std::process::id()));
        std::fs::create_dir_all(&root).unwrap();
        CruiseCarrot {
            s: CruiseState::new(0, 0, false, false),
            params: openpilot_params::Params::open(&root, "d").unwrap(),
            pcm_cruise: false,
            brand: "hyundai".into(),
            fingerprint: String::new(),
            openpilot_longitudinal: true,
            commands: CommandReader::new(&root, "cruise", 0.),
            assistant_speed: AssistantSpeed::new(0.),
            assistant_speed_valid: false,
            long_active: false,
            lead_entry: Some(Default::default()),
            lead_preview: false,
            writes: Vec::new(),
            prints: Vec::new(),
        }
    }

    #[test]
    fn standstill_tap_reaches_the_planner_after_the_release_frame() {
        use openpilot_cereal::{car_capnp::car_state, log_capnp::event};
        use openpilot_messaging::state::State;

        let mut c = cruise();
        c.s.x_state = 5;
        let mut sm = State::new(&crate::core::SERVICES, Default::default()).unwrap();
        let mut message = capnp::message::Builder::new_default();
        let mut cs = message.init_root::<car_state::Builder<'_>>();
        cs.set_can_valid(true);
        cs.set_gear_shifter(car_state::GearShifter::Drive);
        cs.reborrow().init_cruise_state().set_available(true);
        let mut tick = |cs: &mut car_state::Builder<'_>, now: f64, enabled: bool, gas: bool| {
            let mut control = capnp::message::Builder::new_default();
            let mut event = control.init_root::<event::Builder<'_>>();
            event.set_valid(true);
            let mut cc = event.init_car_control();
            cc.set_enabled(enabled);
            cc.set_long_active(enabled && !gas);
            sm.update(now, &[capnp::serialize::write_message_to_words(&control)])
                .unwrap();
            cs.set_gas_pressed(gas);
            c.update_at(cs.reborrow_as_reader(), &sm, true, now)
                .unwrap();
            c.project(cs.reborrow()).unwrap();
            cs.reborrow_as_reader().get_standstill_gas_tap_time()
        };
        cs.set_standstill(true);
        assert_eq!(tick(&mut cs, 10., true, true), 0.);
        cs.set_standstill(false);
        assert_eq!(tick(&mut cs, 10.01, true, false), 10.01);
        assert_eq!(tick(&mut cs, 10.06, true, false), 10.01);
        assert_eq!(tick(&mut cs, 10.07, false, false), 0.);
        assert_eq!(tick(&mut cs, 10.08, true, false), 0.);
        cs.set_standstill(true);
        assert_eq!(tick(&mut cs, 10.09, true, true), 0.);
        assert_eq!(tick(&mut cs, 10.10, true, false), 10.10);
        cs.set_brake_pressed(true);
        assert_eq!(tick(&mut cs, 10.11, true, false), 0.);
        cs.set_brake_pressed(false);
        assert_eq!(tick(&mut cs, 10.12, true, true), 0.);
        assert_eq!(tick(&mut cs, 10.13, true, false), 10.13);
        let mut cancel = cs.reborrow().init_button_events(1).get(0);
        cancel.set_type(car_state::button_event::Type::Cancel);
        cancel.set_pressed(true);
        assert_eq!(tick(&mut cs, 10.14, true, false), 0.);
    }

    /// VirtualShiftTest: the set speed may be far above the car when the engine
    /// mode ends, and that must not speed it up.
    #[test]
    fn the_engine_mode_ends_into_the_present_speed() {
        use openpilot_cereal::{car_capnp::car_state, log_capnp::event};
        use openpilot_messaging::state::State;

        for (kph, after) in [(62., 62.), (0., 30.)] {
            let mut c = cruise();
            c.s._cruise_speed_min = 30.;
            c.s.v_cruise_kph = Number::float(100.);
            c.s.cruise_state_available_last = true;
            let mut sm = State::new(&crate::core::SERVICES, Default::default()).unwrap();
            let mut message = capnp::message::Builder::new_default();
            let mut cs = message.init_root::<car_state::Builder<'_>>();
            cs.set_can_valid(true);
            cs.set_gear_shifter(car_state::GearShifter::Drive);
            cs.reborrow().init_cruise_state().set_available(true);
            cs.set_v_ego(kph / 3.6);
            cs.set_v_ego_cluster(kph / 3.6);
            for (index, (gear, expected)) in
                [(0, 100.), (3, 100.), (2, 100.), (0, after), (0, after)]
                    .into_iter()
                    .enumerate()
            {
                let now = 10. + index as f64 * 0.01;
                let mut control = capnp::message::Builder::new_default();
                let mut event = control.init_root::<event::Builder<'_>>();
                event.set_valid(true);
                let mut cc = event.init_car_control();
                cc.set_enabled(true);
                cc.set_long_active(true);
                sm.update(now, &[capnp::serialize::write_message_to_words(&control)])
                    .unwrap();
                cs.set_virtual_gear(gear);
                c.update_at(cs.reborrow_as_reader(), &sm, true, now)
                    .unwrap();
                assert_eq!(c.s.v_cruise_kph.value, expected, "{kph} {index}");
            }
        }
    }

    #[test]
    fn the_engine_modes_cruise_comes_back_after_a_brake_and_only_then() {
        use openpilot_cereal::{car_capnp::car_state, log_capnp::event};
        use openpilot_messaging::state::State;

        for (case, expected) in [
            ("brake", true),
            ("cancel", false),
            ("error", false),
            ("never on", false),
            ("mode off", false),
            ("slow", false),
            ("neutral", false),
            ("still braking", false),
        ] {
            let mut c = cruise();
            c.s._cruise_available = true;
            c.s.cruise_state_available_last = true;
            c.s.v_cruise_kph = Number::float(100.);
            let mut sm = State::new(&crate::core::SERVICES, Default::default()).unwrap();
            let mut message = capnp::message::Builder::new_default();
            let mut cs = message.init_root::<car_state::Builder<'_>>();
            cs.set_can_valid(true);
            cs.reborrow().init_cruise_state().set_available(true);
            let mut asked = 0;
            for index in 0..400 {
                // On for 1 s, a brake of 1 s that ends it 0.05 s later, then rolling.
                let on = index < 105 && case != "never on";
                let braking = (100..200).contains(&index) || case == "still braking" && index > 99;
                let kph = if case == "slow" { 15. } else { 50. };
                cs.set_v_ego(kph / 3.6);
                cs.set_v_ego_cluster(kph / 3.6);
                cs.set_virtual_gear(u8::from(case != "mode off") * 3);
                cs.set_brake_pressed(braking && case != "error");
                cs.set_gear_shifter(if case == "neutral" && index > 99 {
                    car_state::GearShifter::Neutral
                } else {
                    car_state::GearShifter::Drive
                });
                let now = 10. + f64::from(index) * 0.01;
                let mut control = capnp::message::Builder::new_default();
                let mut event = control.init_root::<event::Builder<'_>>();
                event.set_valid(true);
                let mut cc = event.init_car_control();
                cc.set_enabled(on);
                cc.set_long_active(on);
                sm.update(now, &[capnp::serialize::write_message_to_words(&control)])
                    .unwrap();
                c.s._cruise_cancel_state = case == "cancel" && index > 150;
                c.update_at(cs.reborrow_as_reader(), &sm, true, now)
                    .unwrap();
                if c.s._activate_cruise > 0 {
                    assert!(index >= 200, "{case} {index}: not under the brake");
                    assert_eq!(c.s.v_cruise_kph.value, 50., "at the present speed");
                    asked += 1;
                }
            }
            assert_eq!(asked > 0, expected, "{case}");
            // A request a cycle, twice a second, until the cruise is on.
            assert!(!expected || asked == 4, "{asked}");
        }
    }

    #[test]
    fn a_standstill_tap_cannot_survive_a_cancel_or_use_a_consumed_or_long_press() {
        use openpilot_cereal::car_capnp::car_state;
        for case in ["brake", "cancel", "off", "moving", "consumed", "long"] {
            let mut c = cruise();
            c.s._cruise_available = true;
            c.s.x_state = 5;
            let mut message = capnp::message::Builder::new_default();
            let mut cs = message.init_root::<car_state::Builder<'_>>();
            cs.set_can_valid(true);
            cs.set_gear_shifter(car_state::GearShifter::Drive);
            cs.set_standstill(case != "moving");
            let frames = if case == "long" { 40 } else { 13 };
            for i in 0..=frames {
                cs.set_gas_pressed(i < frames);
                cs.set_brake_pressed(case == "brake" && i == 5);
                c.s._cruise_cancel_state = case == "cancel" && i == 5;
                c.set_speedcam_gas_tok_consumed(case == "consumed" && i == frames);
                let input = cs.reborrow_as_reader();
                c.prepare_brake_gas(input).unwrap();
                c.update_standstill_gas_tap(
                    input,
                    !(case == "off" && i == 5),
                    1. + f64::from(i) / 100.,
                )
                .unwrap();
            }
            assert_eq!(c.s.standstill_gas_tap_time, 0., "{case}");
        }
    }

    fn tap(c: &mut CruiseCarrot, enabled: bool, kph: f32, angle: f32, standstill: bool) -> f64 {
        let mut message = capnp::message::Builder::new_default();
        let mut cs = message.init_root::<super::car_state::Builder<'_>>();
        cs.set_v_ego(kph / 3.6);
        cs.set_steering_angle_deg(angle);
        cs.set_standstill(standstill);
        c.s.v_ego_kph_set = f64::from(kph);
        cs.set_gas_pressed(true);
        c.prepare_brake_gas(cs.reborrow_as_reader()).unwrap();
        cs.set_gas_pressed(false);
        c.prepare_brake_gas(cs.reborrow_as_reader()).unwrap();
        assert!(c.s._gas_tok);
        c.update_cruise_state(cs.reborrow_as_reader(), enabled, Number::float(45.25))
            .unwrap()
            .value
    }

    #[test]
    fn the_press_state_routes_a_tap_once_even_if_the_plan_changes_before_release() {
        use openpilot_cereal::car_capnp::car_state;
        // Only a tap starting during a planned stop is a departure request.
        // Moving inputs include turns with a close lead and two highway taps.
        for (stopped, state, frames, kph, angle, lead, initial, expected, departure) in [
            (true, 5, 13, 0., 1., 0., 70., 70., true),
            (true, 2, 13, 0., 1., 0., 70., 80., false),
            (false, 5, 13, 6., 0., 0., 70., 80., false),
            (false, 3, 13, 32., 0., 0., 70., 80., false),
            (false, 0, 29, 30.2, -36., 7.8, 45.25, 50., false),
            (false, 0, 34, 16.9, 50., 12.1, 67., 70., false),
            (false, 0, 26, 19.1, 59., 11.2, 70., 80., false),
            (false, 0, 6, 102.9, 4.2, 0., 130., 140., false),
            (false, 0, 6, 102.9, 3.9, 0., 140., 150., false),
        ] {
            let mut c = cruise();
            c.s._cruise_available = true;
            c.s._cruise_speed_unit = 10;
            c.s.v_ego_kph_set = f64::from(kph).round();
            c.s.d_rel = lead;
            let mut message = capnp::message::Builder::new_default();
            let mut cs = message.init_root::<car_state::Builder<'_>>();
            cs.set_can_valid(true);
            cs.set_gear_shifter(car_state::GearShifter::Drive);
            cs.set_steering_angle_deg(angle);
            cs.set_v_ego(kph / 3.6);
            // The captured taps occur mid-drive with the brake already up.
            c.prepare_brake_gas(cs.reborrow_as_reader()).unwrap();
            let mut speed = Number::float(initial);
            for i in 0..=frames + 1 {
                cs.set_standstill(stopped && i == 0);
                cs.set_gas_pressed(i < frames);
                c.s.x_state = if stopped && i > 0 { 2 } else { state };
                let car = cs.reborrow_as_reader();
                c.prepare_brake_gas(car).unwrap();
                speed = c.update_cruise_state(car, true, speed).unwrap();
                c.update_standstill_gas_tap(car, true, 1. + f64::from(i) / 100.)
                    .unwrap();
            }
            assert_eq!(speed.value, expected, "{kph} km/h, SET {initial}");
            assert_eq!(c.s.standstill_gas_tap_time > 0., departure);
            assert!(!c.s.standstill_tap_pending);
        }
    }

    #[test]
    fn a_clear_road_tap_still_steps_up_and_a_disabled_tap_can_resume() {
        let mut c = cruise();
        c.s.auto_gas_tok_speed = 35.;
        assert_eq!(tap(&mut c, true, 30., 0., false), 45.25);
        c.s.auto_gas_tok_speed = 0.;
        assert_eq!(tap(&mut c, true, 30., 0., false), 50.);
        c.s.d_rel = 12.;
        assert_eq!(tap(&mut c, true, 55., 0., false), 50.);
        c.s.auto_cruise_control = 1.;
        c.s._cruise_available = true;
        assert_eq!(tap(&mut c, false, 18., 0., false), 45.25);
        assert_eq!(c.s._activate_cruise, 1);
    }

    #[test]
    fn a_negative_model_speed_without_a_road_limit_follows_the_model() {
        let mut c = cruise();
        c.s.apply_model_speed = -1.;
        c.s.model_v_kph = 72.;
        c.s.n_road_limit_speed = 0.;
        // carrot computed min(model, 0) here: the set speed collapsed to 0.
        assert_eq!(c.auto_speed_up(Number::float(100.)).value, 72.);
        c.s.n_road_limit_speed = 50.;
        assert!((c.auto_speed_up(Number::float(100.)).value - 55.).abs() < 1e-9);
        // A positive ratio still never raises the speed without a road limit.
        c.s.apply_model_speed = 1.;
        c.s.n_road_limit_speed = 0.;
        assert_eq!(c.auto_speed_up(Number::float(40.)).value, 40.);
    }

    /// joongyu01 test_road_speed_adjust_lowers_cruise_without_auto_speed_up
    /// and test_road_speed_follow_mode_stays_off_without_auto_speed_up.
    #[test]
    fn a_lower_road_limit_lowers_the_set_speed_without_auto_speed_up() {
        for upto in [0., 1.] {
            let mut c = cruise();
            c.s.auto_speed_upto_road_speed_limit = upto;
            c.s.auto_road_speed_adjust = 0.39;
            c.s.auto_road_speed_limit_offset = -1;
            c.s.auto_navi_speed_safety_factor = 1.;
            c.s.n_road_limit_speed_last = 100.;
            c.s.n_road_limit_speed = 60.;
            // 60 * 0.39 + 110 * 0.61
            let speed = c.auto_speed_up(Number::float(110.)).value;
            assert!((speed - 90.5).abs() < 1e-9, "{upto}: {speed}");
            assert_eq!(c.s.n_road_limit_speed_last, 60.);
        }
        // Following the limit up and down (AutoRoadSpeedAdjust < 0) stays
        // off without AutoSpeedUptoRoadSpeedLimit.
        let mut c = cruise();
        c.s.auto_road_speed_adjust = -1.;
        c.s.auto_road_speed_limit_offset = -1;
        c.s.auto_navi_speed_safety_factor = 1.;
        c.s.n_road_limit_speed_last = 60.;
        c.s.n_road_limit_speed = 100.;
        assert_eq!(c.auto_speed_up(Number::float(60.)).value, 60.);
    }
}
