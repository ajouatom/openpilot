//! Source-equivalent VCruiseCarrot state tail from selfdrive/car/cruise.py.
mod assistant_speed;
mod buttons;
mod integer;
#[cfg(test)]
mod lead_preview_tests;
mod number;
mod paddle;
mod parallax_auto;
mod pedals;
mod road_limit;
mod state;
pub mod toyota_pcm;
use crate::{
    brands::{
        hyundai::{parameters::setting_int, settings_float},
        tesla::speed_sync::{self, Press},
    },
    core::{Error, StateTail},
};
use num_traits::ToPrimitive;
use number::Number;
use openpilot_cereal::{
    car_capnp::{car_params, car_state},
    log_capnp::event,
};
use openpilot_control_policy::lead_entry::{self, LeadEntry};
use openpilot_desire::command::CommandReader;
use openpilot_messaging::state::State;
use openpilot_params::Params;
use std::path::Path;

pub struct CruiseCarrot {
    s: state::CruiseState,
    params: Params,
    pcm_cruise: bool,
    brand: String,
    fingerprint: String,
    openpilot_longitudinal: bool,
    commands: CommandReader,
    assistant_speed: assistant_speed::AssistantSpeed,
    assistant_speed_valid: bool,
    long_active: bool,
    /// Watches a closing lead while cruise is off.
    lead_entry: Option<LeadEntry>,
    lead_preview: bool,
    writes: Vec<(String, Vec<u8>)>,
    prints: Vec<String>,
    /// `TeslaSpeedSync`: speed presses go to the car's own cruise.
    speed_sync: bool,
    speed_press: Option<Press>,
    vehicle_remote: Option<&'static str>,
}
impl CruiseCarrot {
    pub fn new(
        cp: car_params::Reader<'_>,
        params: Params,
        root: &Path,
        started: f64,
    ) -> Result<Self, Error> {
        let s = state::CruiseState::new(
            setting_int(&params, "AutoEngage")?,
            setting_int(&params, "UseLaneLineSpeed")?,
            params.get_bool("DisengageOnAccelerator")?,
            params.get_bool("SoftHoldOnCancel")?,
        );
        Ok(Self {
            s,
            params,
            pcm_cruise: cp.get_pcm_cruise(),
            brand: cp.get_brand()?.to_str()?.to_owned(),
            fingerprint: cp.get_car_fingerprint()?.to_str()?.to_owned(),
            openpilot_longitudinal: cp.get_openpilot_longitudinal_control(),
            commands: CommandReader::new(root, "cruise", started),
            assistant_speed: assistant_speed::AssistantSpeed::new(started),
            assistant_speed_valid: false,
            long_active: false,
            lead_entry: (cp.get_openpilot_longitudinal_control() && !cp.get_pcm_cruise())
                .then(LeadEntry::default),
            lead_preview: false,
            writes: Vec::new(),
            prints: Vec::new(),
            speed_sync: speed_sync::selected(cp),
            speed_press: None,
            vehicle_remote: None,
        })
    }
    pub fn set_speedcam_gas_tok_consumed(&mut self, consumed: bool) {
        self.s.speedcam_gas_tok_consumed = consumed;
    }
    pub fn take_param_writes(&mut self) -> Vec<(String, Vec<u8>)> {
        std::mem::take(&mut self.writes)
    }
    pub fn take_prints(&mut self) -> Vec<String> {
        std::mem::take(&mut self.prints)
    }
    fn put(&mut self, key: &str, value: String) {
        self.writes.push((key.to_owned(), value.into_bytes()));
    }
    fn int(&self, key: &str) -> Result<i32, Error> {
        Ok(setting_int(&self.params, key)?)
    }
    fn float(&self, key: &str) -> Result<f64, Error> {
        Ok(settings_float::read(&self.params, key)?)
    }
    /// SpeedFromPCM or TeslaSpeedSync: the set speed is that of the car's own cruise.
    fn car_owns_set_speed(&self) -> bool {
        self.pcm_cruise
            && (self.speed_sync
                || self.s.speed_from_pcm == 1
                || (self.s.speed_from_pcm == 3 && self.brand == "toyota"))
    }
    fn add_log(&mut self, log: &str) {
        if log.is_empty() {
            self.s._log_timer = (self.s._log_timer - 1).max(0);
            if self.s._log_timer <= 0 {
                self.s.log.clear();
            }
        } else {
            self.s.log = log.to_owned();
            self.s._log_timer = self.s._log_timeout;
        }
    }
    fn update_params(&mut self, is_metric: bool) -> Result<(), Error> {
        if !self.s.frame.is_multiple_of(10) {
            return Ok(());
        }
        let unit = if is_metric { 1. } else { 1.609344 };
        // A mode, not a speed.
        self.s.auto_cruise_control = f64::from(self.int("AutoCruiseControl")?);
        self.s.soft_hold_on_cancel = self.params.get_bool("SoftHoldOnCancel")?;
        self.s.auto_gas_tok_speed = f64::from(self.int("AutoGasTokSpeed")?) * unit;
        self.s.auto_gas_cancel_speed = f64::from(self.int("AutoGasCancelSpeed")?) * unit;
        self.s.auto_gas_sync_speed = self.int("AutoGasSyncSpeed")?;
        self.s.apply_model_speed = self.float("ApplyModelSpeed")? * 0.01;
        self.s.auto_speed_upto_road_speed_limit = self.float("AutoSpeedUptoRoadSpeedLimit")? * 0.01;
        self.s.auto_road_speed_adjust = self.float("AutoRoadSpeedAdjust")? * 0.01;
        self.s.auto_road_speed_on_engage = self.params.get_bool("AutoRoadSpeedOnEngage")?;
        let lane = f64::from(self.int("UseLaneLineSpeed")?) * unit;
        if self.s.use_lane_line_speed != lane {
            self.s.use_lane_line_speed_apply = lane;
        }
        self.s.use_lane_line_speed = lane;
        self.s.speed_from_pcm = self.int("SpeedFromPCM")?;
        // A step of 0 (a lost file, an old backup) would end card at the next press.
        let step = |value, installed| {
            if (1..=100).contains(&value) {
                value
            } else {
                installed
            }
        };
        self.s._cruise_speed_unit = step(self.int("CruiseSpeedUnit")?, 10);
        self.s._cruise_button_long_delay = self.int("CruiseButtonLongDelay")?;
        self.s._cruise_speed_unit_basic = step(self.int("CruiseSpeedUnitBasic")?, 1);
        self.s._paddle_mode = self.int("PaddleMode")?;
        self.s._cruise_button_mode = self.int("CruiseButtonMode")?;
        self.s._cancel_button_mode = self.int("CancelButtonMode")?;
        self.s._lfa_button_mode = self.int("LfaButtonMode")?;
        self.update_carrot_mode()?;
        self.s.disengage_on_accelerator = self.params.get_bool("DisengageOnAccelerator")?;
        self.s.auto_road_speed_limit_offset = self.int("AutoRoadSpeedLimitOffset")?;
        self.s.auto_navi_speed_safety_factor = self.float("AutoNaviSpeedSafetyFactor")? * 0.01;
        self.s.cruise_on_dist = self.float("CruiseOnDist")? * 0.01;
        let mut first = self.float("CruiseSpeed1")? * unit;
        if first <= 0. {
            first = if self.s.auto_road_speed_limit_offset < 0 {
                self.s.n_road_limit_speed * self.s.auto_navi_speed_safety_factor
            } else {
                self.s.n_road_limit_speed + f64::from(self.s.auto_road_speed_limit_offset)
            };
        }
        self.s._cruise_speed_table = [
            first,
            self.float("CruiseSpeed2")? * unit,
            self.float("CruiseSpeed3")? * unit,
            self.float("CruiseSpeed4")? * unit,
            self.float("CruiseSpeed5")? * unit,
        ];
        Ok(())
    }
    pub fn update_at(
        &mut self,
        cs: car_state::Reader<'_>,
        sm: &State,
        is_metric: bool,
        now: f64,
    ) -> Result<(), Error> {
        let prior_speed = self.s.v_cruise_kph.value;
        self.add_log("");
        self.update_params(is_metric)?;
        self.s.frame += 1;
        self.update_cluster_limit(
            f64::from(cs.get_cluster_speed_limit()),
            f64::from(cs.get_v_ego()),
        );
        if cs.get_gear_shifter()? != car_state::GearShifter::Drive {
            self.s.auto_cruise_control_cancel_timer = 2000;
        } else {
            self.s.auto_cruise_control_cancel_timer =
                (self.s.auto_cruise_control_cancel_timer - 1).max(0);
        }
        let event::Which::CarControl(cc) = sm.topic("carControl")?.event()?.which()? else {
            return Err(Error::Event("carControl"));
        };
        let cc = cc?;
        let control = sm.topic("carControl")?;
        let control_fresh =
            control.valid && control.alive && (0. ..0.35).contains(&(now - control.receive_time));
        self.assistant_speed_valid = control_fresh;
        self.long_active = cc.get_long_active();
        self.update_inputs(sm, now)?;
        self.update_set_limit(cs, now, self.long_active && control_fresh);
        // joongyu01 bc8ab1bf6: the cap of the model speed, 0 = unknown. A negative
        // ratio keeps carrotMan's limit when the car's own is lower (8ab916ca7).
        let road = self.s.n_road_limit_speed;
        let keep = self.s.apply_model_speed < 0. && road > 0. && cs.get_speed_limit() > 0.;
        self.s.speed_up_limit = if keep { road } else { self.live_road_limit(cs) };
        // joongyu01 `_paddle_highway`: paddle stop requests are for city
        // lights. card does not subscribe to its own carState, so the stock
        // HDA road class comes from the state being built.
        self.s.paddle_highway =
            paddle::motorway(sm, now, cs.get_can_valid() && cs.get_navi_motorway())?;
        self.s.is_metric = is_metric;
        self.s._cancel_timer = (self.s._cancel_timer - 1).max(0);
        self.s.v_ego_kph_set = (f64::from(cs.get_v_ego_cluster()) * 3.6 + 0.5).trunc();
        self.s._activate_cruise = 0;
        let cruise = cs.get_cruise_state()?;
        self.s._cruise_available = cruise.get_available();
        if !self.s._cruise_available {
            self.s._cruise_ready = false;
            self.s._paddle_decel_active = false;
            self.s._soft_hold_count = 0;
            self.s._soft_hold_active = 0;
        }
        self.s._hold_interlock_active = cs.get_brake_hold_active() || cs.get_parking_brake();
        self.s._steering_interlock_active = cs.get_steering_angle_deg().abs() >= 70.;
        if self.s._hold_interlock_active {
            self.s._cruise_ready = false;
            self.s._paddle_decel_active = false;
            self.s._soft_hold_active = 0;
        }
        self.lead_preview = match &mut self.lead_entry {
            Some(entry) => {
                let allowed = self.s.auto_cruise_control == 1.
                    && !cc.get_enabled()
                    && !cc.get_long_active()
                    && cc.get_lat_active()
                    && self.s.cruise_on_dist > 0.
                    && !self.s._cruise_cancel_state
                    && self.s._cancel_timer == 0
                    && self.s.auto_cruise_control_cancel_timer == 0
                    && self.s._soft_hold_active == 0
                    && !self.s._paddle_decel_active
                    && !self.s.carrot_cruise_active
                    && lead_entry::current(control, now);
                let sample = lead_entry::Sample::read(sm, cs, now).unwrap_or_default();
                entry.update(&sample, allowed, false).is_some()
            }
            None => false,
        };
        self.prepare_brake_gas(cs)?;
        if cc.get_enabled() {
            self.s._cruise_ready = false;
        }
        let previous_lat_enabled = self.s._lat_enabled;
        let mut speed = self.update_buttons(cs, cc.get_enabled(), self.s.v_cruise_kph, now)?;
        self.update_standstill_gas_tap(cs, cc.get_enabled() && control_fresh, now)?;
        // The engine mode ends into the ordinary cruise at the present speed. The
        // set speed may be far above it: gas taps still raise it in between.
        let engine_mode = cs.get_virtual_gear() > 0;
        if self.s.engine_mode && !engine_mode && cc.get_enabled() {
            speed = Number::int(self.s.v_ego_kph_set);
        }
        self.s.engine_mode = engine_mode;
        if self.engine_cruise_returns(cs, cc.get_enabled())? {
            speed = Number::int(self.s.v_ego_kph_set);
        }
        if self.assistant_speed.speed_action_active() {
            // A speed request must not enable lateral control.
            self.s._lat_enabled = previous_lat_enabled;
        }
        let eligible = self.fingerprint == "TOYOTA_RAV4_TSS2_2022"
            && self.brand == "toyota"
            && self.pcm_cruise
            && self.openpilot_longitudinal
            && self.s.speed_from_pcm == 0;
        let pcm_speed = self.s.toyota_pcm_speed_sync.update(
            eligible,
            cs,
            (speed.value - prior_speed).abs() > 1e-3,
        )?;
        if self.s._activate_cruise > 0 {
            self.s._cruise_ready = false;
        } else if self.s._activate_cruise < 0 {
            self.s._cruise_ready = self.s._activate_cruise == -2;
        }
        if cruise.get_available() {
            if !self.s.cruise_state_available_last {
                self.s._lat_enabled = true;
                speed = Number::int(self.s.v_ego_kph_set);
            }
            // carrot PR580 `_adopt_stock_cruise`: the device restarted while
            // the camera's stock SCC cruised; take it over at the stock set
            // speed. Interlocks and the cancel latch still apply; re-request
            // every 0.5 s since engage needs a rising edge.
            if self.s.stock_adopt_kph > 0. && !cc.get_enabled() {
                if self.s.frame.is_multiple_of(50) {
                    self.control(
                        1,
                        pedals::CancelTimer::Bypass,
                        "Cruise on (stock SCC)",
                        false,
                        true,
                    );
                }
                speed = Number::float(self.s.stock_adopt_kph);
            }
            if self.car_owns_set_speed() {
                self.s.v_cruise_kph = Number::float(f64::from(cruise.get_speed()) * 3.6);
                self.s.v_cruise_cluster_kph =
                    Number::float(f64::from(cruise.get_speed_cluster()) * 3.6);
            } else if !self.pcm_cruise {
                self.s.v_cruise_kph =
                    speed.clip(self.s._cruise_speed_min, self.s._cruise_speed_max);
                self.s.v_cruise_cluster_kph = self.s.v_cruise_kph;
            } else {
                if let Some([value, _]) = pcm_speed {
                    speed = Number::float(value);
                }
                self.s.v_cruise_kph = speed.clip(30., self.s._cruise_speed_max);
                self.s.v_cruise_cluster_kph = pcm_speed
                    .map_or(self.s.v_cruise_kph, |[_, cluster]| {
                        Number::float(cluster).clip(30., self.s._cruise_speed_max)
                    });
            }
        } else {
            self.s.v_cruise_kph = speed.clip(self.s._cruise_speed_min, self.s._cruise_speed_max);
            self.s.v_cruise_cluster_kph = self.s.v_cruise_kph;
        }
        self.s.cruise_state_available_last = cruise.get_available();
        self.s.enabled_last = cc.get_enabled();
        self.remember_engaged_speed(cc.get_enabled());
        let gap = self.int("LongitudinalPersonality").ok().map(|p| p + 1);
        self.assistant_speed
            .finish(now, self.s.v_cruise_kph.value, gap);
        self.update_parallax_state(cs, sm, now)
    }
    /// Keep the navigation planner's target independent of the remembered
    /// cruise setting. External road metadata still has priority on roads.
    fn update_set_limit(&mut self, cs: car_state::Reader<'_>, now: f64, active: bool) {
        let class = match cs.get_vehicle_navi_link_class() {
            // -1: SET follows every limit up and down, so a ramp is a road.
            2 | 3 if self.s.auto_road_speed_adjust < 0. => 1,
            class => class,
        };
        if class == 255 && !self.s.stock_limits.seen_link {
            return;
        }
        let had_road = self.s.stock_limits.has_baseline();
        let link = f64::from(cs.get_vehicle_navi_link_speed());
        // Only an ordinary road's sign is remembered for 150 m. Any other must
        // not start SET on the road behind it, where the cluster still shows it
        // for 0.1-0.2 s. 0.1 m: it stays while the car stands.
        if matches!(cs.get_vehicle_navi_link_class(), 1..=4) {
            self.s.other_road_time = now;
        }
        if now - self.s.other_road_time < 1. {
            self.s.cluster_limit_hold_m = self.s.cluster_limit_hold_m.min(0.1);
        }
        let limits = &mut self.s.stock_limits;
        let app = self.s.road_limit_live && self.s.n_road_limit_speed > 0.;
        if app && !matches!(class, 2 | 3) && limits.ramp.is_none() {
            // An alert, or a road the app knows no limit for, hands over to the
            // car's sign and back. That the two disagree lowers nothing, unless
            // the sign has moved meanwhile.
            if let Some((app, sign)) = limits.app {
                if self.s.n_road_limit_speed_last == sign {
                    self.s.n_road_limit_speed_last = app;
                }
            }
            limits.app = Some((self.s.n_road_limit_speed, 0.));
            limits.reset_source();
            return;
        }
        self.s.n_road_limit_speed = limits.update(road_limit::Sample {
            now,
            speed: f64::from(cs.get_v_ego()),
            class,
            link,
            sign: f64::from(cs.get_cluster_speed_limit()),
            event: cs.get_vehicle_navi_active()
                || cs.get_vehicle_navi_section_active()
                || cs.get_school_zone_active()
                || cs.get_speed_limit_distance() > 0.,
            valid: cs.get_can_valid() && !cs.get_can_timeout(),
        });
        self.s.road_limit_live = false;
        if let Some((_, sign)) = limits.app.as_mut().filter(|_| !had_road) {
            *sign = self.s.n_road_limit_speed;
        }
        if let Some(limit) = limits.exited_ramp.take() {
            let set = self.s.v_cruise_kph;
            self.leave_ramp(limit);
            if self.s.v_cruise_kph.value < set.value {
                let lowered = self.s.v_cruise_kph.value;
                self.add_log(&format!("AutoSpeed change {set} -> {lowered:.1}"));
            }
        }
        // Acquiring a source is not a speed change. Observe limits while
        // paused or under pedal override without rewriting the driver's SET.
        if self.s.n_road_limit_speed > 0.
            && (!had_road || !active || cs.get_gas_pressed() || cs.get_brake_pressed())
        {
            self.s.n_road_limit_speed_last = self.s.n_road_limit_speed;
        }
    }
    /// SET takes over the ramp's target, once, and so do the speeds that RES+
    /// or the end of a stop would bring back. Also after a ramp driven by hand:
    /// RES+ then brought 142 and 110 back on ordinary roads (owner's drives).
    fn leave_ramp(&mut self, limit: f64) {
        self.s.stock_limits.app = None; // its limit from before the ramp
        for kph in [
            &mut self.s.v_cruise_kph.value,
            &mut self.s.last_engaged_kph.value,
            &mut self.s._v_cruise_kph_at_brake.value,
            &mut self.s._paddle_resume_kph,
        ] {
            let target = road_limit::target(*kph, limit, self.s.auto_road_speed_adjust);
            if target > 0. {
                *kph = target;
            }
        }
        self.s.n_road_limit_speed_last = limit;
    }
    fn update_inputs(&mut self, sm: &State, now: f64) -> Result<(), Error> {
        let topic = sm.topic("carrotMan")?;
        let age = now - topic.receive_time;
        let event::Which::CarrotMan(cm) = topic.event()?.which()? else {
            return Err(Error::Event("carrotMan"));
        };
        let cm = cm?;
        if topic.seen
            && topic.alive
            && topic.valid
            && (0.0..=1.).contains(&age)
            && cm.get_desired_speed() > 0
            && cm.get_desired_speed() <= 250
        {
            self.s.n_road_limit_speed = f64::from(cm.get_n_road_limit_speed());
            self.s.road_limit_live =
                buttons::road_limit_live(cm.get_active_carrot(), cm.get_external_route_active());
            self.s.desired_speed = f64::from(cm.get_desired_speed());
            self.s.carrot_cmd_index = cm.get_carrot_cmd_index();
            self.s.carrot_cmd = cm
                .get_carrot_cmd()?
                .to_str()
                .map_err(|_| Error::Numeric)?
                .to_owned();
            self.s.carrot_arg = cm
                .get_carrot_arg()?
                .to_str()
                .map_err(|_| Error::Numeric)?
                .to_owned();
        } else {
            self.s.n_road_limit_speed = 0.;
            self.s.road_limit_live = false;
            self.s.desired_speed = 250.;
            self.s.carrot_cmd.clear();
            self.s.carrot_arg.clear();
        }
        if sm.topic("longitudinalPlan")?.alive {
            let event::Which::LongitudinalPlan(lp) =
                sm.topic("longitudinalPlan")?.event()?.which()?
            else {
                return Err(Error::Event("longitudinalPlan"));
            };
            let lp = lp?;
            self.s.x_state = lp.get_x_state();
            self.s.a_target = f64::from(lp.get_a_target());
        }
        if sm.topic("radarState")?.alive {
            let event::Which::RadarState(r) = sm.topic("radarState")?.event()?.which()? else {
                return Err(Error::Event("radarState"));
            };
            let l = r?.get_lead_one()?;
            self.s.d_rel = if l.get_status() {
                f64::from(l.get_d_rel())
            } else {
                0.
            };
            self.s.v_rel = if l.get_status() {
                f64::from(l.get_v_rel())
            } else {
                0.
            };
            self.s.v_lead_kph = if l.get_status() {
                f64::from(l.get_v_lead_k()) * 3.6
            } else {
                0.
            };
        }
        if sm.topic("drivingModelData")?.alive {
            let event::Which::DrivingModelData(m) =
                sm.topic("drivingModelData")?.event()?.which()?
            else {
                return Err(Error::Event("drivingModelData"));
            };
            self.s.model_v_kph = f64::from(m?.get_action()?.get_desired_velocity()) * 3.6;
        }
        Ok(())
    }
    pub fn project(&self, mut cs: car_state::Builder<'_>) -> Result<(), Error> {
        // The car may have left a line of its own (Carnival 5W navigation).
        if !self.s.log.is_empty() || !cs.reborrow_as_reader().has_log_carrot() {
            cs.set_log_carrot(self.s.log.as_str());
        }
        // With the cruise off a cap has no use, and AutoCruiseControl would
        // switch the cruise on for it.
        let target = if self.s.enabled_last {
            self.s.stock_limits.target(
                self.s.v_cruise_cluster_kph.value,
                self.s.auto_road_speed_adjust,
            )
        } else {
            0.
        };
        cs.set_vehicle_navi_temporary_target(target.to_f32().ok_or(Error::Numeric)?);
        cs.set_standstill_gas_tap_time(self.s.standstill_gas_tap_time);
        cs.set_v_cruise(if self.s._paddle_decel_active {
            0.
        } else {
            self.s.v_cruise_kph.value.to_f32().ok_or(Error::Numeric)?
        });
        cs.set_v_cruise_cluster(if self.s._paddle_decel_active {
            0.
        } else {
            self.s
                .v_cruise_cluster_kph
                .value
                .to_f32()
                .ok_or(Error::Numeric)?
        });
        cs.set_soft_hold_active(self.s._soft_hold_active);
        cs.set_cruise_cancel_state(self.s._cruise_cancel_state);
        cs.set_cancel_button_count(self.s._cancel_button_count);
        cs.set_activate_cruise(self.s._activate_cruise);
        cs.set_lat_enabled(self.s._lat_enabled);
        cs.set_use_lane_line_speed(
            self.s
                .use_lane_line_speed_apply
                .to_f32()
                .ok_or(Error::Numeric)?,
        );
        cs.set_carrot_cruise(i16::from(self.s.carrot_cruise_active));
        cs.set_parallax_auto_state(self.s.parallax.state);
        // joongyu01 card.py: the planner keeps its paddle-stop latch
        // (PaddleSignalPriority) only while card still owns the stop.
        cs.set_paddle_stop_active(self.s._paddle_decel_active || self.s._paddle_resume_kph > 0.);
        Ok(())
    }
}
impl StateTail for CruiseCarrot {
    fn cruise_speed_kph(&self) -> f64 {
        self.s.v_cruise_kph.value
    }
    fn set_speedcam_gas_tok_consumed(&mut self, consumed: bool) {
        self.s.speedcam_gas_tok_consumed = consumed;
    }
    fn set_stock_adopt_kph(&mut self, kph: f64) {
        self.s.stock_adopt_kph = kph;
    }
    fn set_vehicle_remote(&mut self, command: Option<&'static str>) {
        self.vehicle_remote = command;
    }
    fn take_speed_press(&mut self) -> Option<Press> {
        self.speed_press.take()
    }
    fn update(
        &mut self,
        cs: car_state::Builder<'_>,
        sm: &State,
        is_metric: bool,
        now: f64,
    ) -> Result<(), Error> {
        self.update_at(cs.reborrow_as_reader(), sm, is_metric, now)
    }
    fn initialize(
        &mut self,
        _previous: car_state::Reader<'_>,
        _experimental: bool,
    ) -> Result<(), Error> {
        Ok(())
    }
    fn project(&self, cs: car_state::Builder<'_>) -> Result<(), Error> {
        self.project(cs)
    }
    fn take_prints(&mut self) -> Vec<String> {
        self.take_prints()
    }
    fn take_param_writes(&mut self) -> Vec<(String, Vec<u8>)> {
        self.take_param_writes()
    }
}
