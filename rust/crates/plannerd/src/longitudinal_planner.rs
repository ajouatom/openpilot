use crate::{
    carrot::{self, CarrotPlanner},
    coasting::CruiseCoastingPlan,
    downhill::Downhill,
    longitudinal_mpc::{LongitudinalMpc, Reference},
    model::Model,
    parameters::Parameters,
    radar::Radar,
    Error,
};
use openpilot_cereal::car_capnp::car_control::actuators::LongControlState;
use openpilot_control_policy::{drive::TIMES, math::interp};
use openpilot_runtime_core::filters::FirstOrderFilter;
use std::path::Path;

mod coasting;
mod downhill;
mod gas;
mod queue;
mod stop_go;
mod target;
mod update;

#[derive(Clone, Copy, Debug, serde::Deserialize)]
pub struct Vehicle {
    pub longitudinal_control: bool,
    pub volkswagen_meb: bool,
    /// carrot `create_tesla_traffic_stop`: Tesla, openpilot longitudinal,
    /// not dashcam-only, CAN_TRAFFIC_STOP.
    pub tesla_traffic_stop: bool,
    /// carrot-wip `CourseSession.for_vehicle`: openpilot longitudinal, not
    /// passive, not notCar (`ModelVSignalDecel`).
    #[serde(default)]
    pub model_course: bool,
}

pub struct Input<'a> {
    pub carrot: carrot::Input<'a>,
    pub enabled: bool,
    pub experimental: bool,
    pub control_state: LongControlState,
    pub force_deceleration: bool,
    pub desired_curvature: f64,
    pub curvature: f64,
    pub coasting_checks: bool,
    /// Road pitch (rad, uphill positive) from controlsd's calibrated pose.
    pub pitch: Option<f64>,
    pub navigation_seen: bool,
    /// carState fields and `teslaTrafficControl` for the stop-line constraint.
    pub tesla: crate::tesla_traffic_stop::Car,
    /// The same stop-line sample from the NOO model (`nooAux`, drivingd
    /// `noo_aux.rs`) with this carState, when drivingd publishes one.
    pub noo: Option<crate::tesla_traffic_stop::Car>,
    /// `carControl.longActive` and all checks of carState, carControl,
    /// selfdriveState, controlsState and modelV2.
    pub long_active_checks: bool,
    /// No `leadsCutIn`, and radarState within 150 ms of carState.
    pub queue_radar_ok: bool,
    /// `carControl.longActive`, all checks of carControl, carState and radarState, and
    /// radarState within 150 ms of carState.
    pub moving_lead_checks: bool,
    /// carState `logMonoTime`-domain now (boot time ns).
    pub boot_ns: u64,
}

/// Whether the plan starts over from the car's own speed.
#[derive(Default)]
struct Start {
    planned: bool,
    /// This process started while the cruise drove, which it has done since.
    resumed: bool,
}
impl Start {
    /// With the controls off, and in the first cycle of this process: one that restarts
    /// while the cruise drives knows no speed yet and would plan from a standstill, which
    /// the controls follow with their hardest braking.
    fn over(&mut self, off: bool) -> bool {
        let first = !std::mem::replace(&mut self.planned, true);
        self.resumed = !off && (first || self.resumed);
        first || off
    }
    /// The most acceleration in the 2 s after a start from `from` m/s2. A process that restarts
    /// while the car brakes has forgotten what for, a red light for one: no pull until it can
    /// have seen it again.
    fn most(&self, limit: f64, from: f64) -> f64 {
        if self.resumed && from < 0. {
            limit.min(0.)
        } else {
            limit
        }
    }
}

// Camera and live radar wakeups may share one radarState selection.
#[derive(Default)]
struct TrackHistory {
    stamp: u64,
    ids: [Option<i32>; 2],
}

impl TrackHistory {
    fn observe(&mut self, frames: &mut [u64; 2], radar: &Radar, stamp: u64, valid: bool) -> bool {
        let ids = [&radar.lead_one, &radar.lead_two].map(|lead| {
            let id = lead.radar_track_id;
            (lead.status && lead.radar && id >= 0).then_some(id)
        });
        if !valid
            || stamp == 0
            || stamp < self.stamp
            || (stamp == self.stamp && ids != self.ids)
            || (ids[0].is_some() && ids[0] == ids[1])
        {
            self.ids = [None; 2];
            *frames = [0; 2];
            return false;
        }
        if stamp == self.stamp {
            return true;
        }
        let continuous = crate::fast_radar::selection_fresh(self.stamp, stamp);
        for i in 0..2 {
            frames[i] = match ids[i] {
                None => 0,
                Some(_) if continuous && ids[i] == self.ids[i] => frames[i].saturating_add(1),
                Some(_) => 1,
            };
        }
        self.stamp = stamp;
        self.ids = ids;
        true
    }
}

pub struct LongitudinalPlanner {
    vehicle: Vehicle,
    pub mpc: LongitudinalMpc,
    pub fcw: bool,
    dt: f64,
    pub desired_acceleration: f64,
    desired_speed: FirstOrderFilter,
    pub target_acceleration: f64,
    pub base_acceleration: f64,
    pub target_speed: f64,
    pub target_jerk: f64,
    pub should_stop: bool,
    pub lead_preview: f64,
    pub preview_action_time: f64,
    pub preview_acceleration: f64,
    track_history: TrackHistory,
    pub track_frames: [u64; 2],
    pub speed_trajectory: [f64; 17],
    pub accel_trajectory: [f64; 17],
    pub jerk_trajectory: [f64; 17],
    pub cluster_ratio: f64,
    start: Start,
    reset_decel_timer: u64,
    reset_decel_start: f64,
    pub cruise_kph: f64,
    coasting: CruiseCoastingPlan,
    pub coasting_percent: i32,
    coasting_param_time: f64,
    pub coasting_target: f64,
    downhill: Downhill,
    /// The car rolls downhill, or back from it: `coasting_target` is the MPC's cruise speed.
    pub rolling: bool,
    /// Log only (`longitudinalPlan.accelLimiter`).
    pub accel_limiter: crate::types::AccelLimiter,
    since_standstill: f64,
    queue_follow: crate::queue_follow::QueueFollow,
    gas: gas::GasOverride,
    signal_constraints: crate::signal::longitudinal::Constraints,
    model_course: Option<crate::signal::course::Session>,
    /// `ModelVSignalDecel` lowered the target this cycle.
    pub model_course_active: bool,
    tesla_stop: Option<crate::tesla_traffic_stop::TeslaTrafficStop>,
    /// The stop-line decision the MPC and the stop hold follow: Tesla CAN, or
    /// the NOO model on other cars with NooSignalStop 1.
    pub stop_line_decision: Option<crate::tesla_traffic_stop::Decision>,
    noo_stop: crate::noo_signal_stop::NooSignalStop,
    /// The NOO sample and decision of this cycle (`nooStop`), `None` when off.
    pub noo: Option<(
        crate::tesla_traffic_stop::Car,
        crate::tesla_traffic_stop::Decision,
    )>,
    tesla_blended: bool,
    /// Tesla `TeslaDashSpeed`.
    pub dash_speed: Option<crate::dash_speed::DashSpeed>,
}

impl LongitudinalPlanner {
    pub fn load(
        vehicle: Vehicle,
        directory: &Path,
        speed: f64,
        acceleration: f64,
        dt: f64,
    ) -> Result<Self, Error> {
        let tesla_stop = vehicle
            .tesla_traffic_stop
            .then(crate::tesla_traffic_stop::TeslaTrafficStop::default);
        Ok(Self {
            tesla_stop,
            stop_line_decision: None,
            noo_stop: Default::default(),
            noo: None,
            tesla_blended: false,
            dash_speed: None,
            vehicle,
            mpc: LongitudinalMpc::load(directory, crate::types::PlannerMode::Acc, dt)?,
            fcw: false,
            dt,
            desired_acceleration: acceleration,
            desired_speed: FirstOrderFilter::new(speed, 2., dt, true),
            target_acceleration: 0.,
            base_acceleration: 0.,
            target_speed: 0.,
            target_jerk: 0.,
            should_stop: false,
            lead_preview: 0.,
            preview_action_time: 0.,
            preview_acceleration: 0.,
            track_history: TrackHistory::default(),
            track_frames: [0; 2],
            speed_trajectory: [0.; 17],
            accel_trajectory: [0.; 17],
            jerk_trajectory: [0.; 17],
            cluster_ratio: 1.,
            start: Start::default(),
            reset_decel_timer: 0,
            reset_decel_start: 0.,
            cruise_kph: 0.,
            coasting: CruiseCoastingPlan::default(),
            coasting_percent: 0,
            coasting_param_time: 1.,
            coasting_target: 0.,
            downhill: Downhill::default(),
            rolling: false,
            accel_limiter: Default::default(),
            // No standstill seen yet: StopGo departure assist needs a real stop first.
            since_standstill: f64::INFINITY,
            queue_follow: crate::queue_follow::QueueFollow::default(),
            gas: gas::GasOverride::default(),
            signal_constraints: crate::signal::longitudinal::Constraints::default(),
            model_course: crate::signal::course::Session::for_vehicle(vehicle.model_course),
            model_course_active: false,
        })
    }

    /// Owner hook after MPC target selection and coasting. The runtime supplies
    /// current validated observer decisions and monotonic time on every update.
    pub fn apply_signal_constraints(
        &mut self,
        input: &crate::signal::longitudinal::Input,
        course: impl FnOnce(f64, crate::signal::longitudinal::CourseStep) -> f64,
    ) {
        let mut output = crate::signal::longitudinal::Output {
            should_stop: self.should_stop,
            speed: self.target_speed,
            accel: self.target_acceleration,
            jerk: self.target_jerk,
            a_desired: self.desired_acceleration,
            coasting: self.coasting_target,
        };
        self.model_course_active = self
            .signal_constraints
            .apply_with(input, &mut output, course);
        self.should_stop = output.should_stop;
        self.target_speed = output.speed;
        self.target_acceleration = output.accel;
        self.target_jerk = output.jerk;
        self.desired_acceleration = output.a_desired;
        self.coasting_target = output.coasting;
    }

    /// `signalModelCourse` log events since the last call.
    pub fn take_course_events(&mut self) -> Vec<serde_json::Value> {
        self.model_course
            .as_mut()
            .map(crate::signal::course::Session::take_events)
            .unwrap_or_default()
    }

    pub fn signal_constraint_snapshot(&self) -> serde_json::Value {
        self.signal_constraints.snapshot()
    }

    pub fn parse_model(model: &Model) -> Result<Reference, Error> {
        let mut result = Reference {
            x: [0.; 13],
            speed: [0.; 13],
            acceleration: [0.; 13],
            jerk: [0.; 13],
        };
        if model.position.x.len() == 33
            && model.velocity.x.len() == 33
            && model.acceleration.x.len() == 33
        {
            for (i, time) in crate::longitudinal_mpc::TIMES.iter().enumerate() {
                result.x[i] = interp(*time, &TIMES, &model.position.x)?;
                result.speed[i] = interp(*time, &TIMES, &model.velocity.x)?;
                result.acceleration[i] = interp(*time, &TIMES, &model.acceleration.x)?;
            }
        }
        Ok(result)
    }

    /// The coasting margin for the controller, 0 while the car rolls downhill: the way
    /// back to the set speed needs the braking that the controller would take away.
    pub const fn relief_percent(&self) -> i32 {
        if self.rolling {
            0
        } else {
            self.coasting_percent
        }
    }

    pub(crate) fn observe_tracks(&mut self, radar: &Radar, stamp: u64, valid: bool) -> bool {
        self.track_history
            .observe(&mut self.track_frames, radar, stamp, valid)
    }

    fn set_speed_filter(&mut self, value: f64) {
        self.desired_speed = FirstOrderFilter::new(value, 2., self.dt, true);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lead::Lead;

    fn selection(first: i32, second: i32) -> Radar {
        let lead = |id| Lead {
            status: true,
            radar: true,
            radar_track_id: id,
            ..Lead::default()
        };
        Radar {
            lead_one: lead(first),
            lead_two: lead(second),
            ..Radar::default()
        }
    }

    #[test]
    fn the_first_plan_of_a_process_starts_from_the_car_also_with_the_controls_on() {
        let mut start = Start::default();
        assert_eq!(
            [false, false, true, false].map(|off| (start.over(off), start.resumed)),
            [(true, true), (false, true), (true, false), (false, false)]
        );
        // Not in a drive without a restart.
        let mut start = Start::default();
        assert_eq!(
            [true, false].map(|off| (start.over(off), start.resumed)),
            [(true, false), (false, false)]
        );
    }

    #[test]
    fn a_planner_that_restarts_while_the_car_brakes_does_not_pull() {
        let resumed = |resumed| Start {
            planned: true,
            resumed,
        };
        assert_eq!(resumed(true).most(1.5, -1.), 0.);
        assert_eq!(resumed(true).most(-0.5, -1.), -0.5);
        assert_eq!(resumed(true).most(1.5, 0.), 1.5, "a standing car may start");
        assert_eq!(resumed(false).most(1.5, -1.), 1.5, "the cruise was set");
    }

    #[test]
    fn three_radar_selections_are_required_even_with_faster_planner_ticks() {
        let mut history = TrackHistory::default();
        let mut frames = [0; 2];
        let radar = selection(0, 7);
        for i in 1..=3 {
            for _ in 0..3 {
                assert!(history.observe(&mut frames, &radar, i * 50_000_000, true));
                assert_eq!(frames, [i; 2]);
            }
        }
        let next = selection(8, 7);
        assert!(history.observe(&mut frames, &next, 200_000_000, true));
        assert_eq!(frames, [1, 4]);
        assert!(history.observe(&mut frames, &next, 350_000_000, true));
        assert_eq!(frames, [2, 5]);
        assert!(history.observe(&mut frames, &next, 500_000_001, true));
        assert_eq!(frames, [1, 1]);
    }

    #[test]
    fn inconsistent_or_invalid_observations_break_confirmation() {
        let radar = selection(3, 7);
        for (stamp, current, valid) in [
            (0, radar, true),
            (90, radar, true),
            (100, selection(7, 3), true),
            (110, selection(7, 7), true),
            (u64::MAX, radar, false),
        ] {
            let mut history = TrackHistory::default();
            let mut frames = [0; 2];
            assert!(history.observe(&mut frames, &radar, 50, true));
            assert!(history.observe(&mut frames, &radar, 100, true));
            assert!(!history.observe(&mut frames, &current, stamp, valid));
            assert_eq!(frames, [0, 0]);
            let mut recovered = radar;
            recovered.lead_two.radar = false;
            assert!(history.observe(&mut frames, &recovered, 150, true));
            assert_eq!(frames, [1, 0]);
        }
    }
}
