use super::{CarrotPlanner, DrivingMode, Input, Parameters, PlannerMode, TrafficState, XState};
use crate::{
    driving_mode::TrafficSample,
    following::{self, FollowingInput},
    traffic_stop::ModelLeadInput,
    Error,
};
use openpilot_control_policy::math::{maximum, minimum};

/// Camera frames (20 Hz) a red stop outlives its last red reading. Without
/// a limit one red frame held its line for good: route 0000001b seg 8
/// (KIA EV6 PE, 599d846) crawled through an empty parking aisle at 7 km/h,
/// the plan end (10.8 km/h) counted as a stop for one frame, the line then
/// stayed 10 s without another red, a 3.6 s green could not release it below
/// 3 m/s, and the car stopped 4 m short of nothing. Over 12 h of IONIQ 5 logs
/// (TrafficLightDetectMode 2) the longest red-free stretch before a real stop
/// more than 5 m from the line was 40 frames (00000cf5 seg 83: the model read
/// green at 7 m from a red light); this limit keeps all 43 stops the hold
/// kept and drops only the parking aisle. Past it the stop behaves as before
/// 2026-12-13: released on Off, set again by the next red frame.
pub(super) const RED_EVIDENCE_FRAMES: u64 = 60;
/// A slow roll this close to the line keeps the stop without a fresh red:
/// carrot 00d9cae3b, the model planned "go" 2 m before a red line.
pub(super) const SLOW_ROLL_LINE: f64 = 5.;
/// A stop planned this far, m, beyond the line that the driver passed is for another light.
/// Before reds that the car then stood at (98 h), a line read within 90 m and moved along
/// with the plan was too short by more than this in 1.5 % of the readings, from farther away
/// in 7 %; one read only once in 37 %.
const ANOTHER_LINE: f64 = 30.;

impl CarrotPlanner {
    pub fn update(
        &mut self,
        input: &Input<'_>,
        cruise_kph: f64,
        mode: PlannerMode,
        parameters: &mut impl Parameters,
        clock: &mut impl FnMut() -> f64,
        mono_clock: &mut impl FnMut() -> f64,
    ) -> Result<f64, Error> {
        self.update_with_signals(input, cruise_kph, mode, parameters, clock, mono_clock, None)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn update_with_signals(
        &mut self,
        input: &Input<'_>,
        cruise_kph: f64,
        mode: PlannerMode,
        parameters: &mut impl Parameters,
        clock: &mut impl FnMut() -> f64,
        mono_clock: &mut impl FnMut() -> f64,
        mut signals: Option<&mut dyn super::SignalSource>,
    ) -> Result<f64, Error> {
        let suspended = match signals.as_deref_mut() {
            Some(source) => source.policy()?,
            None => false,
        };
        let resumed = self.signal_detection_suspended && !suspended;
        self.signal_policy(input, suspended);
        self.signal_lead_present = input.traffic_lead();
        self.parameters_update(parameters)?;
        // Guidance older than 1 s limits nothing. An idle app permits the
        // stock junction display but still blocks the assist.
        let navigation = input.current_navigation(mono_clock);
        self.vehicle_navi_junction_accel_limited = navigation.is_some_and(|nav| {
            self.config.vehicle_navi_junction_assist
                && !nav.external_navigation_connected
                && matches!(nav.vehicle_navi_junction_type, 1 | 2)
                && (0..=300).contains(&nav.vehicle_navi_junction_distance)
                && input.car.v_ego > 10.0
                && !input.car.gas_pressed
        });
        self.observe_model(input.model_ns);
        // A live radar refresh reuses the camera's 50 ms step. It can
        // invalidate evidence immediately, but cannot add another step.
        if self.model_updated || !input.mode_checks {
            self.detector.update(&TrafficSample {
                valid: input.mode_checks,
                dt: 0.05,
                ego_speed: input.car.v_ego,
                lead: input.radar.lead_one,
            });
        }
        if self.config.automatic_mode > 0 && !self.disable_auto {
            self.driving_mode = self.detector.mode(self.config.automatic_mode);
        }
        self.lead_response = self.driving_mode.lead_response(following::response_for_gap(
            self.config.response_base,
            &self.config.response_overrides,
            input.personality,
        ));
        self.update_desire(input)?;
        self.events.clear();
        self.soft_hold_active = input.car.soft_hold_active;
        // The guard may have injected E2eStopped on the previous cycle. Retiring its
        // latch must retire that injected state too, before the normal model/lead
        // state machine runs again. Explicit driver holds retain ownership.
        if self.x_state != XState::E2eStopped {
            self.signal_stop_owned = false;
        }
        if crate::signal::start::departed_signal_stop(input.car.v_ego)
            && (self.signal_stop_owned || self.start_guard.holding())
            && self.x_state == XState::E2eStopped
            && self.soft_hold_active == 0
            && !self.carrot_stay_stop
        {
            self.x_state = XState::E2eCruise;
            self.actual_stop_distance = 0.;
            self.stopping_count = 0;
            self.signal_stop_owned = false;
        }
        // joongyu01 4ba04e786: own braking assumption = the lead's (2.5 in
        // `stopped_equivalence`), so following at the same speed adds no v^2
        // term; 2.4 left 7.5 m extra at 108 km/h. Only the red-light branch
        // of `transition` still caps it at 2.4 * 0.9.
        self.comfort_brake = 2.5 * self.driving_mode.comfort_brake_factor();
        [self.safe_factor, self.follow_factor] = self.driving_mode.factors();
        // joongyu01 PaddleSignalPriority: card publishes vCruise 0 while a
        // paddle stop is active; latch it across the hand-off to a light.
        self.paddle.update(
            cruise_kph,
            input.car,
            self.stopping(),
            &input.radar.lead_one,
        );
        if self.paddle.hint {
            // A paddle after the gas is a fresh stop request: drop the 10 s
            // red-ignore the gas started.
            self.traffic_starting_count = 0;
        }
        let cruise_kph = self.eco_control(input.car.v_ego_cluster * 3.6, cruise_kph);
        let (cruise_kph, atc_active) = self.navigation(input, navigation, cruise_kph, clock);
        self.atc_active = atc_active;
        let mut cruise = cruise_kph * (1. / 3.6);
        if input.car.v_clu_ratio > 0.5 {
            cruise *= input.car.v_clu_ratio;
        }
        self.fake_cruise_distance = 0.;
        let previous_traffic = self.traffic_state;
        // carrot 00d9cae3b red-light slow-roll hold: while a red stop rolls
        // to the line below 3 m/s, a green/off frame does not end it (the
        // model planned "go" 2 m before a red line and the car accelerated
        // 1.4 -> 10 km/h). Once stopped, a green starts the car as before.
        let approaching = self.x_state == XState::E2eStop;
        if self.signal_detection_suspended {
            self.traffic_state = TrafficState::Off;
            self.stop_sign_count = 0;
            self.start_sign_count = 0;
        } else {
            self.check_stopping(input, cruise, resumed)?;
        }
        let detect = self.driving_mode != DrivingMode::High && self.config.traffic_light_mode != 0;
        if !detect {
            self.traffic_state = TrafficState::Off;
        }
        // Counted from the model's own reading, before the start guard below
        // can force Red: a guard hold must not keep these holds alive.
        if self.traffic_state == TrafficState::Red {
            self.frames_since_red = 0;
        } else if self.model_updated {
            self.frames_since_red = self.frames_since_red.saturating_add(1);
        }
        let red_recent = self.frames_since_red <= RED_EVIDENCE_FRAMES;
        let near_line = self.stop_distance <= SLOW_ROLL_LINE;
        let slow_roll = approaching && input.car.v_ego < 3. && (red_recent || near_line);
        // Off can mean an inconclusive frame or an unconfirmed start.
        // Neither should move an active line or remove it from the MPC,
        // as long as the model read red within the last three seconds.
        let hold_line = approaching
            && detect
            && !self.signal_detection_suspended
            && self.stop_distance < 300.
            && self.traffic_state != TrafficState::Red
            && (slow_roll
                || (red_recent && self.start_sign_count < super::traffic::GREEN_RELEASE_FRAMES));
        // A paddle stop keeps its target the same way (joongyu01).
        let stop_hold = self.paddle.stop || slow_roll || hold_line;
        let position = *input
            .model
            .position
            .x
            .get(31)
            .ok_or(Error::Contract("missing traffic stop horizon"))?;
        // A go horizon must not move the filtered line away if red returns.
        if self.model_updated && !hold_line {
            self.stop_filter.push(position);
            self.stop_filter2.push(self.stop_filter.median()?);
            self.x_stop = self.stop_filter2.mean()?;
        }
        let stop_raw = self.x_stop;
        let stop_rl = match self.stop_x_rate_limited {
            None => stop_raw,
            Some(previous) if !self.model_updated || hold_line => previous,
            Some(previous) if stop_raw > previous => stop_raw,
            Some(previous) => maximum(previous - (input.car.v_ego * 0.05 + 0.5), stop_raw),
        };
        self.stop_x_rate_limited = Some(stop_rl);
        let mut stop_model = stop_rl;
        let start_read = match signals.as_deref_mut() {
            Some(source) => Some(source.start()?),
            None => None,
        };
        let lead_follow = input.lead_in_stop_range(stop_raw);
        let start_hold = self.signal_start(input, start_read.as_ref(), lead_follow, clock);
        if let (Some(source), Some(decision)) = (signals.as_deref_mut(), &self.start_decision) {
            source.record_start(decision, input.car.v_ego, stop_rl)?;
        }
        if start_hold {
            self.signal_stop_owned = true;
            self.x_state = XState::E2eStopped;
            self.actual_stop_distance = 0.;
            stop_model = 0.;
            self.stopping_count = self.stopping_count.max(10);
            cruise = 0.;
            self.traffic_state = TrafficState::Red;
        } else {
            self.transition(
                input,
                &mut cruise,
                [stop_raw, stop_rl],
                &mut stop_model,
                (previous_traffic, stop_hold),
                clock,
            )?;
        }
        // By hand the pedal only drives the car: it says nothing about the light.
        // After `transition`, which starts the count on this same frame.
        let count = if self.engaged {
            0
        } else {
            std::mem::take(&mut self.traffic_starting_count)
        };
        if count > 0 {
            // For 0.7 s after the plan turned into a stop the average still holds the way on
            // from before, up to 50 m too far: then the nearer of the two. Frozen, the average
            // is right on the drives, and a nearer line had this same red count again.
            // The window is empty when the red is read before the first picture after a gap.
            self.passed_line = Some(if hold_line {
                stop_raw
            } else {
                minimum(stop_raw, self.stop_filter.median().unwrap_or(stop_raw))
            });
        }
        self.gas_by_hand =
            if !input.car.gas_pressed || (self.engaged && !input.car.engine_cruise_returns) {
                0
            } else if count > 0 {
                count
            } else {
                self.gas_by_hand
                    .saturating_sub(u32::from(self.model_updated))
            };
        // Under this pedal the engine mode, not the driver, switched the cruise on. Down
        // for more than 0.5 s it is no brush: the driver goes on past the red, for 5 s from
        // the release and at most 10 s from the press.
        if self.engaged && (1..=190).contains(&self.gas_by_hand) {
            self.traffic_starting_count = self.gas_by_hand;
            self.red_after_gas = Some(Self::RESTOP_BY_HAND);
        }
        // A lead handover or a driver override still ends the stop immediately.
        if (matches!(self.traffic_state, TrafficState::Off | TrafficState::Green) && !stop_hold)
            || !self.stopping()
        {
            stop_model = 1000.;
        }
        let travel = if self.model_updated {
            input.car.v_ego * 0.05
        } else {
            0.
        };
        self.pass_line(position, travel);
        self.actual_stop_distance = maximum(0., self.actual_stop_distance - travel);
        self.mode = if start_hold { PlannerMode::Acc } else { mode };
        if stop_model == 1000. {
            self.actual_stop_distance = 0.;
        } else if self.actual_stop_distance > 0. {
            stop_model = 0.;
        }
        if self.stopping() {
            self.stop_x_rate_limited = Some(stop_raw);
        }
        let stop = maximum(stop_model + self.actual_stop_distance, 0.);
        let lead = if self.stopping() && !input.radar.lead_one.status {
            input.model.leads_v3.first()
        } else {
            None
        };
        let first = |values: &[f64]| values.first().copied().unwrap_or(f64::NAN);
        let observation = ModelLeadInput {
            stop_active: self.stopping() && stop < 300.,
            allow_confirmation: self.traffic_state == TrafficState::Red && input.car.v_ego > 0.3,
            active_lead: input.radar.lead_one.status,
            stop_distance: stop,
            lead_probability: lead.map_or(f64::NAN, |lead| lead.prob),
            lead_distance: lead.map_or(f64::NAN, |lead| first(&lead.x) - 1.52),
            lead_velocity: lead.map_or(f64::NAN, |lead| first(&lead.v)),
            lead_x_std: lead.map_or(f64::NAN, |lead| first(&lead.x_std)),
            lead_y_std: lead.map_or(f64::NAN, |lead| first(&lead.y_std)),
            lead_v_std: lead.map_or(f64::NAN, |lead| first(&lead.v_std)),
        };
        self.traffic_stop_model_lead_offset = self
            .matcher
            .update_frame(&observation, self.model_updated)?;
        if let Some(hint) = self.paddle.hint_speed(self.stopping(), input.car.v_ego) {
            cruise = hint;
        }
        if self.stopping() && stop < 300. {
            let soft = maximum(stop - 1., 0.);
            cruise = minimum(cruise, maximum(0., 2. * self.comfort_brake * soft).sqrt());
        }
        self.cruise_speed = cruise;
        self.stop_distance = stop;
        let prepare_read = match signals.as_deref_mut() {
            Some(source) => Some(source.prepare()?),
            None => None,
        };
        self.signal_prepare(input, prepare_read);
        self.signal_gap = self.approach_gap(input, hold_line);
        if let (Some(source), Some(decision)) = (signals, &self.prepare_decision) {
            source.record_prepare(decision)?;
        }
        Ok(cruise_kph)
    }

    /// The pedal was for one line: once that is behind, a red farther on counts.
    fn pass_line(&mut self, planned: f64, travel: f64) {
        let line = self.passed_line.filter(|_| !self.stopping());
        self.passed_line = line.map(|line| line - travel);
        let Some(line) = &mut self.passed_line else {
            return;
        };
        if self.traffic_state == TrafficState::Red {
            if planned <= *line + ANOTHER_LINE {
                *line = maximum(*line, planned);
            } else if *line <= 0. {
                self.traffic_starting_count = 0;
            }
        }
    }

    // Keep the same reference during a held red frame. A lead handover,
    // driver stop or launch guard takes priority over the signal-only gap.
    fn approach_gap(&self, input: &Input<'_>, hold_line: bool) -> Option<f64> {
        self.config.traffic_stop_gap.filter(|_| {
            self.x_state == XState::E2eStop
                && (self.traffic_state == TrafficState::Red || hold_line)
                && !self.signal_detection_suspended
                && !self.signal_stop_owned
                && !self.start_guard.holding()
                && self.stop_distance > 0.
                && self.stop_distance < 300.
                && !self.paddle.stop
                && self.soft_hold_active == 0
                && !self.carrot_stay_stop
                && !input.car.gas_pressed
                && !input.car.brake_pressed
                && input.car.v_ego > 0.1
                && !input.radar.lead_one.status
                && !input.radar.lead_two.status
                && self.traffic_stop_model_lead_offset == 0.
        })
    }

    pub fn following_time(
        &mut self,
        personality: crate::types::Personality,
        speed: f64,
        acceleration: f64,
    ) -> Result<f64, Error> {
        self.following.update(
            FollowingInput {
                personality,
                speed,
                acceleration,
                mode_factor: self.follow_factor,
            },
            &self.config.gaps,
        )
    }

    pub fn stopping(&self) -> bool {
        matches!(self.x_state, XState::E2eStop | XState::E2eStopped)
    }
}

#[cfg(test)]
#[path = "comfort_brake_tests.rs"]
mod comfort_brake_tests;
