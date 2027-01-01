use super::{effects::Effects, views::Views, Controller, Error};
use crate::{
    car_specific::{CarControl, CarInputs, CarState},
    cutin::{self, Candidate, Raw},
};
use openpilot_cereal::{
    car_capnp::car_state,
    log_capnp::{self, onroad_event::EventName as E, LaneChangeDirection, LaneChangeState},
};
use openpilot_messaging::state::State;
use openpilot_radard::path::Path;

impl Controller {
    pub fn update_events(
        &mut self,
        cs: car_state::Reader<'_>,
        state: &State,
        lagging: bool,
        effects: &mut impl Effects,
    ) -> Result<(), Error> {
        self.events.clear();
        if effects.jetlink_fault_active() {
            self.events.add(E::CommIssue, false);
        }
        let views = Views { state };
        if matches!(
            views.controls()?.get_lateral_control_state().which()?,
            log_capnp::controls_state::lateral_control_state::Which::DebugState(_)
        ) {
            self.events.add(E::JoystickDebug, false);
            self.startup_event = None;
        }
        if state.topic("alertDebug")?.receive_frame > 0 {
            self.events.add(E::LongitudinalManeuver, false);
            self.startup_event = None;
        }
        if let Some(event) = self.startup_event.take() {
            self.events.add(event, false);
        }
        if !self.initialized {
            self.events.add(E::SelfdriveInitializing, false);
            return Ok(());
        }
        self.update_reboot_alert(state)?;
        if state.topic("userBookmark")?.updated {
            self.events.add(E::UserBookmark, false);
        }
        if state.topic("audioFeedback")?.updated {
            self.events.add(E::AudioFeedback, false);
        }
        if self.config.passive {
            return Ok(());
        }
        self.cutin_events(cs, state, effects)?;
        self.radar_warning_event(cs, state, effects)?;
        let mut resume = false;
        for button in cs.get_button_events()?.iter() {
            // Validate every enum, even after the first resume button.
            resume |= matches!(
                button.get_type()?,
                car_state::button_event::Type::AccelCruise
                    | car_state::button_event::Type::ResumeCruise
            );
        }
        if !self.config.car.pcm_cruise && cs.get_v_cruise() > 250.0 && resume {
            self.events.add(E::ResumeBlocked, false);
        }
        self.driver_monitoring(state, effects)?;
        for event in views.plan()?.get_events()?.iter() {
            self.events.add(event.get_name()?, false);
        }
        if cs.get_can_valid() {
            let previous = self.previous.state()?;
            let inputs = CarInputs {
                current: CarState::read(cs)?,
                previous: CarState::read(previous)?,
                control: CarControl::read(views.control()?)?,
            };
            for event in self
                .car_events
                .update(&inputs, effects, self.events.catalog())?
            {
                self.events.add(event, false);
            }
            if self.config.not_car && state.frame() > 200 && self.initialized {
                self.events.add(E::PcmEnable, false);
            }
            if (cs.get_gas_pressed()
                && !previous.get_gas_pressed()
                && effects.boolean("DisengageOnAccelerator")?)
                || (cs.get_brake_pressed()
                    && (!previous.get_brake_pressed() || !cs.get_standstill()))
                || (cs.get_regen_braking()
                    && (!previous.get_regen_braking() || !cs.get_standstill()))
            {
                self.events.add(E::PedalPressed, false);
            }
            if cs.get_lat_enabled() != previous.get_lat_enabled() {
                self.events.add(E::AudioPrompt, false);
            }
        }
        self.hardware_events(state)?;
        self.calibration_events(cs, state, effects)?;
        self.lane_events(cs, state, effects)?;
        self.safety_events(state)?;
        self.health_events(cs, state, lagging, effects)?;
        self.motion_events(cs, state, effects)?;
        Ok(())
    }

    pub fn update_reboot_alert(&mut self, state: &State) -> Result<(), Error> {
        if !self.mode.replay
            && !self.mode.simulation
            && !self.update_reboot_alerted
            && state.frame() as f64 * 0.01 >= 15.0
            && state.all_checks(&["managerState"])?
            && (Views { state }).manager()?.get_reboot_required()
        {
            self.events.add(E::UpdateRebootRequired, false);
            self.update_reboot_alerted = true;
        }
        Ok(())
    }

    fn cutin_events(
        &mut self,
        cs: car_state::Reader<'_>,
        state: &State,
        effects: &mut impl Effects,
    ) -> Result<(), Error> {
        let topic = state.topic("radarState")?;
        // joongyu01 selfdrived.py: enabled and radarState valid and vEgo >= 15 km/h (no alive term).
        let enabled = self.enabled && topic.valid && f64::from(cs.get_v_ego()) >= cutin::MIN_V_EGO;
        let now = if self.mode.replay {
            self.car_state_time_s
        } else {
            effects.monotonic()
        };
        let views = Views { state };
        // The gate also observes while disabled: its history must be ready.
        let tracks = state.topic("liveTracks")?;
        if tracks.updated {
            let time_s = tracks.log_mono_time as f64 * 1e-9;
            let points = views.tracks()?.get_points()?;
            self.cutin_gate.observe(
                time_s,
                points.iter().filter(|p| p.get_measured()).map(|p| {
                    let raw = Raw {
                        time_s,
                        d_rel: f64::from(p.get_d_rel()),
                        y_rel: f64::from(p.get_y_rel()),
                        v_rel: f64::from(p.get_v_rel()),
                    };
                    (p.get_track_id(), raw)
                }),
            );
        }
        if state.topic("modelV2")?.updated {
            let meta = views.model()?.get_meta()?;
            let direction = meta.get_lane_change_direction()?;
            if matches!(
                meta.get_lane_change_state()?,
                LaneChangeState::LaneChangeStarting | LaneChangeState::LaneChangeFinishing
            ) && direction != LaneChangeDirection::None
            {
                self.cutin_gate
                    .lane_change(now, direction == LaneChangeDirection::Left);
            }
        }
        if !enabled {
            // joongyu01 selfdrived.py: the per-track memory survives disabled frames.
            self.cutin_tracker.update(&[], false, Some(now));
            return Ok(());
        }
        let radar = views.radar()?;
        let candidate = |lead: log_capnp::radar_state::lead_data::Reader<'_>| Candidate {
            track_id: lead.get_radar_track_id(),
            d_rel: f64::from(lead.get_d_rel()),
            y_rel: f64::from(lead.get_y_rel()),
            v_rel: f64::from(lead.get_v_rel()),
            v_lat: f64::from(lead.get_v_lat()),
        };
        let lead_two = radar.get_lead_two()?;
        let promoted = lead_two.get_status().then(|| candidate(lead_two));
        let candidates = radar.get_leads_cut_in()?;
        let mut matched = cutin::promoted_iter(candidates.iter().map(candidate), promoted);
        if !matched.is_empty() {
            let position = views.model()?.get_position()?;
            let (x, y) = (position.get_x()?, position.get_y()?);
            let d_path = |raw: &Raw| {
                let path: Vec<_> = x
                    .iter()
                    .zip(y.iter())
                    .map(|(x, y)| [f64::from(x), f64::from(y)])
                    .collect();
                let path = Path::new(&path).ok()?;
                Some(path.project(raw.d_rel, raw.y_rel).d_path)
            };
            // One that already rang stays known, so it cannot ring twice when
            // its closing speed crosses the limit again.
            matched.retain(|candidate| {
                self.cutin_tracker.seen(candidate) || self.cutin_gate.rings(candidate, now, d_path)
            });
        }
        if self.cutin_tracker.update(&matched, true, Some(now)) {
            self.events.add(E::RadarCutin, false);
        }
        Ok(())
    }

    fn driver_monitoring(
        &mut self,
        state: &State,
        effects: &mut impl Effects,
    ) -> Result<(), Error> {
        use log_capnp::driver_monitoring_state::{AlertLevel, MonitoringPolicy};
        let dm = (Views { state }).dm()?;
        let disabled = dm.get_dm2_disabled();
        if disabled && !self.dm_disabled_previous {
            effects.remove("Offroad_DriverMonitoringUncertain")?;
            self.dm_uncertain_alerted = false;
        }
        self.dm_disabled_previous = disabled;
        if !self.config.not_car && !disabled {
            if state.all_checks(&["driverMonitoringState"])? {
                let age = effects.monotonic()
                    - state.topic("driverMonitoringState")?.log_mono_time as f64 / 1e9;
                if (0. ..0.25).contains(&age) && dm.get_lockout() != self.dm_lockout_set {
                    effects.put_bool("DriverTooDistracted", dm.get_lockout())?;
                    self.dm_lockout_set = dm.get_lockout();
                }
            }
            if dm.get_lockout() || dm.get_always_on_lockout() {
                self.events.add(E::TooDistracted, false);
            }
            let vision = dm.get_active_policy()? == MonitoringPolicy::Vision;
            let event = match dm.get_alert_level()? {
                AlertLevel::One => Some(if vision {
                    E::DriverDistracted1
                } else {
                    E::DriverUnresponsive1
                }),
                AlertLevel::Two => Some(if vision {
                    E::DriverDistracted2
                } else {
                    E::DriverUnresponsive2
                }),
                AlertLevel::Three => Some(if vision {
                    E::DriverDistracted3
                } else {
                    E::DriverUnresponsive3
                }),
                AlertLevel::None => None,
            };
            if let Some(event) = event {
                self.events.add(event, false);
            }
            if dm
                .get_vision_policy_state()?
                .get_uncertain_offroad_alert_percent()
                >= 100
                && !self.dm_uncertain_alerted
            {
                effects.offroad("Offroad_DriverMonitoringUncertain", None)?;
                self.dm_uncertain_alerted = true;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
#[path = "dm_tests.rs"]
pub(super) mod dm_tests;
