use crate::{
    carrot_cruise,
    centering::{Centering, Sample},
    config::Config,
    inputs::{Inputs, Pose},
    interface::ControlInterface,
    lateral::{Lateral, Log},
    longitudinal::Longitudinal,
    parallax_steering::{self, ParallaxSteering},
    parameters::Parameters,
    suspend::Suspend,
    Error,
};
use openpilot_control_policy::{
    drive::{self, Plan},
    lead_entry::{LeadEntry, CRAWL_LIMIT},
    math::{interp, maximum, smooth},
    pid::{Gain, Gains, Multiplicative, Pid, Step},
    vehicle::VehicleModel,
};

/// The laneless smoothing of the model's curvature in controlsd (carrot c4-v1).
/// lagd measures the lateral delay from `desiredCurvature`, after this filter,
/// as carrot does. Same value as `openpilot_torqued::CONTROLS_LATERAL_SMOOTH_S`.
pub const LANELESS_SMOOTH_S: f64 = drive::LANELESS_CURVATURE_SMOOTH_TAU;

/// AlwaysLateral lets the wheel go this long after the last modelV2. Without cruise no
/// soft disable ends the steering, which kept the last curvature for good. selfdrived
/// calls the driver from 1 s on (`MODEL_SILENT`), so 3 s are left, as in a soft disable.
/// In 70 h of steering the longest pause was 0.56 s. Letting go sooner is worse: replayed
/// in bends, the car is 1 m off its path after 3 s in 53 % at 1 s, in 28 % at 4 s.
const RELEASE_S: f64 = 4.;
/// Control cycles (1 s) with a sound model after which it steers again.
const STEADY: u32 = 100;

#[derive(Default)]
pub struct AlwaysLateral {
    lost: bool,
    steady: u32,
}
impl AlwaysLateral {
    /// Steering without cruise, where the setting asks for it.
    fn update(&mut self, input: &Inputs, wanted: bool) -> bool {
        self.steady = if input.model_checks {
            self.steady.saturating_add(1)
        } else {
            0
        };
        if input.model_age > RELEASE_S {
            self.lost = true;
        } else if self.steady >= STEADY {
            self.lost = false;
        }
        let jetlink_lost =
            input.model.jetlink_latched || (input.model.jetlink && !input.model_checks);
        input.car.driving_gear && wanted && !jetlink_lost && !self.lost
    }
}

/// Whether the last cycle steered. A pause of the model is bridged for steering under way;
/// it must not begin on the curvature of a model that is silent.
#[derive(Default)]
pub struct Steering(bool);
impl Steering {
    fn update(&mut self, input: &Inputs, wanted: bool) -> bool {
        self.0 = wanted && (self.0 || current_model(input));
        self.0
    }
}

/// The model's left/right turn and lane change probabilities (desire indices 1..=4).
fn keeping_lane(desire: &[f64]) -> bool {
    desire.get(1..5).is_some_and(|moves| {
        moves.iter().all(|p| (0.0..=1.0).contains(p)) && moves.iter().sum::<f64>() < 0.2
    })
}

// The rate limiter and smoothing must use the same starting point.
fn curvature_seed(previous: f64, measured: f64, starting: bool) -> f64 {
    if starting || !previous.is_finite() {
        measured
    } else {
        previous
    }
}

// carrot `lateral_vehicle_parameters`: before the first lateral readiness,
// unusable liveParameters give way to nominal ones without a
// centerToFrontRatio, and 0 keeps the current geometry.
fn geometry_ratio(input: &Inputs, lateral_ready: bool) -> f64 {
    if lateral_ready || input.live.ready(input.startup.services.live) {
        input.center_to_front_ratio
    } else {
        0.
    }
}

// carrot `inhibit_faulted_controls`: a confirmed vehicle-controller fault
// clears enabled with latActive and longActive (so cruise is cancelled too).
fn enabled(input: &Inputs, reboot: bool) -> bool {
    input.selfdrive.enabled && !input.vehicle_fault && !reboot
}

// A moving pedal override can supply measurements, never a command.
fn observe_lead(input: &Inputs, pcm_cruise: bool, on: [bool; 3], recent_gas: f64) -> bool {
    let [enabled, lateral, longitudinal] = on;
    let cs = &input.car;
    let moving = cs.speed >= CRAWL_LIMIT;
    (moving || (lateral && !pcm_cruise))
        && (!enabled || longitudinal || (moving && (cs.gas || recent_gas > 0.9)))
        && !cs.cruise_cancel
        && input.entry.activate >= 0
        && input.car_current
}

fn entry_preview(
    entry: &mut LeadEntry,
    input: &Inputs,
    allowed: bool,
    longitudinal: bool,
) -> Option<f64> {
    // Under a held paddle LoC runs as off, while CC.longActive stays true.
    let active = crate::longitudinal::active(longitudinal, &input.car);
    entry.update(&input.entry, allowed, active)
}

fn current_model(input: &Inputs) -> bool {
    let model = &input.model;
    input.model_checks && !model.jetlink_latched && model.desired_curvature.is_finite()
}

// Both the indicator and the optional steering boost consume the cached
// model. An external adapter may own the lamp on a valid maneuver.
fn directed_lane_change(input: &Inputs) -> bool {
    let model = &input.model;
    input.selfdrive.current
        && current_model(input)
        && input.car.can_valid
        && !input.car.can_timeout
        && input.car.driving_gear
        && !input.vehicle_fault
        && model.lane_change
        && model.lane_left != model.lane_right
        && (model.assistant_route != "native" || !model.assistant_id.is_empty())
}

fn boost_starting(input: &Inputs) -> bool {
    input.model.lane_change_starting && !input.car.steering_pressed && directed_lane_change(input)
}

fn lane_signals(input: &Inputs, lateral: bool, reboot: bool) -> (bool, bool, &str) {
    let model = &input.model;
    let off = (false, false, "");
    if reboot || !directed_lane_change(input) {
        return off;
    }
    let id = match model.assistant_route.as_str() {
        "" | "ordinary" => "",
        "native" if lateral => model.assistant_id.as_str(),
        _ => return off,
    };
    (model.lane_left, model.lane_right, id)
}

// liveDelay is measured after the laneless smoothing, as in carrot, and is
// used as is. The lane path adds its own time constant.
fn lane_timing(smooth: f64, setting: f64, live: f64, nominal: f64) -> (f64, f64) {
    let tau = if smooth.is_finite() && smooth > 0. {
        smooth * 0.01
    } else {
        0.
    };
    let delay = if setting.is_finite() && setting > 0. {
        setting * 0.01
    } else if !live.is_finite() || live < 0. {
        if nominal.is_finite() {
            maximum(nominal, 0.)
        } else {
            0.
        }
    } else {
        live
    };
    (delay, tau)
}

pub struct Command {
    pub enabled: bool,
    pub lateral: bool,
    pub longitudinal: bool,
    pub left: bool,
    pub right: bool,
    /// `carControl.assistantLaneSignalId` for a native voice indicator.
    pub assistant_id: String,
    pub accel: f32,
    pub target: f32,
    pub jerk: f32,
    pub curvature: f32,
    pub torque: f32,
    pub angle: f32,
    /// `actuators.parallaxActive`: this accel already used Carrot Cruise.
    pub parallax: bool,
    pub log: Log,
    pub errors: Vec<String>,
}
pub struct Controls {
    pub config: Config,
    pub interface: ControlInterface,
    pub vm: VehicleModel,
    pub longitudinal: Longitudinal,
    pub lead_entry: Option<LeadEntry>,
    pub lateral: Lateral,
    pub suspend: Suspend,
    pub always: AlwaysLateral,
    pub steering: Steering,
    pub meb: Option<Pid>,
    pub curvature: f64,
    pub desired: f64,
    /// The curvature aimed at before controlsd's own smoothing
    /// (`controlsState.desiredCurvatureTarget`, lagd's input).
    pub target: f64,
    pub safety_limited: bool,
    /// `carOutput` steering angle of the previous cycle.
    pub last_output_angle: f64,
    pub lateral_startup: openpilot_control_policy::lateral_readiness::Gate,
    pub lateral_started: bool,
    pub lane_lines: bool,
    /// carrot PR580 `lat_err_frames`: angle error above 3 deg in a row.
    pub lat_err_frames: u32,
    /// LanelessCentering's state (see `centering.rs`).
    pub centering: Centering,
    /// JetlinkLaneChangeBoost's state (see `lane_change_boost.rs`).
    pub lane_change_boost: crate::lane_change_boost::LaneChangeBoost,
    /// PocketLaneHold's state (see `pocket_hold.rs`).
    pub pocket_hold: crate::pocket_hold::PocketHold,
    /// The driver's own place on a lane line (see `driver_line.rs`).
    pub driver_line: crate::driver_line::DriverLine,
    /// Not after a car that turns off to the left (see `turnoff.rs`).
    pub turnoff: crate::turnoff::TurnoffHold,
    pub parallax_steering: ParallaxSteering,
    pub turn_speed: i32,
    pub calibration: [f64; 3],
    pub pose: Option<Pose>,
    pub physical_hold: crate::physical_hold::HoldReader,
}
impl Controls {
    pub fn new(
        config: Config,
        interface: ControlInterface,
        params: &mut impl Parameters,
    ) -> Result<Self, Error> {
        let mut meb = config.meb().then(|| {
            Pid::new(
                Gains {
                    p: Gain {
                        x: vec![10., 40.],
                        y: vec![0., 1.45],
                    },
                    i: Gain {
                        x: vec![10., 40.],
                        y: vec![0., 0.12],
                    },
                    d: Gain::constant(0.),
                    f: 1.,
                },
                [-0.2, 0.2],
            )
        });
        if let Some(pid) = &mut meb {
            pid.multiplicative = Some(Multiplicative {
                previous_override: false,
                factor: 1.,
                min_command: 1e-10,
                reduction_time: 1.,
            });
        }
        let turn_speed = params.integer("AutoTurnControlSpeedTurn")?;
        let longitudinal = Longitudinal::new(&config, params)?;
        let lateral = Lateral::new(&config, &interface, params)?;
        let vm = VehicleModel::new(config.physical.clone());
        let physical_hold = crate::physical_hold::HoldReader::new(&config);
        let lead_entry = config.openpilot_long.then(LeadEntry::controller);
        Ok(Self {
            config,
            interface,
            vm,
            longitudinal,
            lead_entry,
            lateral,
            suspend: Suspend::default(),
            always: AlwaysLateral::default(),
            steering: Steering::default(),
            meb,
            curvature: 0.,
            desired: 0.,
            target: 0.,
            safety_limited: false,
            last_output_angle: 0.,
            lateral_startup: Default::default(),
            lateral_started: false,
            lane_lines: false,
            lat_err_frames: 0,
            centering: Centering::default(),
            lane_change_boost: crate::lane_change_boost::LaneChangeBoost::default(),
            pocket_hold: crate::pocket_hold::PocketHold::default(),
            driver_line: crate::driver_line::DriverLine::default(),
            turnoff: crate::turnoff::TurnoffHold::default(),
            parallax_steering: ParallaxSteering::default(),
            turn_speed,
            calibration: [0.; 3],
            pose: None,
            physical_hold,
        })
    }
    pub fn control(
        &mut self,
        input: &Inputs,
        params: &mut impl Parameters,
    ) -> Result<Command, Error> {
        self.update_pose(input);
        let cs = &input.car;
        let startup = input.startup_inputs();
        let lane = startup.lane;
        let lateral_ready = self.lateral_startup.update(startup);
        let live = if lateral_ready {
            input.live
        } else {
            input.live.for_inactive(
                input.startup.services.live,
                self.config.physical.steer_ratio,
            )
        };
        let ratio = drive::steer_ratio(
            live.ratio,
            params.float("SteerRatioRate")?,
            params.float("CustomSR")?,
        );
        let center_to_front = geometry_ratio(input, lateral_ready);
        self.vm.update_geometry(center_to_front);
        self.vm.update(maximum(live.stiffness, 0.1), ratio);
        let angle = (cs.steer_angle - live.offset).to_radians();
        self.curvature = -self.vm.curvature(angle, cs.speed, live.roll)?;
        if self.config.angle
            && matches!(self.config.tuning, crate::config::Tuning::Torque(_))
            && input.torque_checks
            && input.torque.use_params
        {
            return Err(Error::Contract(
                "angle controller cannot update torque tuning",
            ));
        }
        self.lateral.live(input);
        let always = self.always.update(input, params.boolean("AlwaysLateral")?);
        let below = cs.speed.abs() <= maximum(self.config.min_steer_speed, 0.3);
        let standstill = self.config.brand == "tesla" && self.config.standstill_steering;
        let lateral = input.selfdrive.current
            && (input.selfdrive.active || always)
            && cs.lat_enabled
            && !cs.fault_temporary
            && !cs.fault_permanent
            && ((cs.standstill && standstill) || (!cs.standstill && !below));
        // AlwaysLateral must also stop while manager drains workers for an impact reboot.
        let impact_reboot = params.boolean("ImpactDashcamReboot")?;
        let lateral = self.suspend.update(cs, lateral, params)?
            && lateral_ready
            && !input.vehicle_fault
            && !impact_reboot;
        let lateral = self.steering.update(input, lateral);
        let longitudinal = input.selfdrive.enabled
            && !input.override_long
            && !input.vehicle_fault
            && !impact_reboot
            && self.config.openpilot_long;
        if !lateral {
            self.lateral.reset();
        }
        let starting = lateral && !self.lateral_started;
        self.desired = curvature_seed(self.desired, self.curvature, starting);
        self.lateral_started |= lateral;
        // joongyu01 controlsd.py: LoC runs as off under a held paddle
        // (carState.paddlePause); CC.longActive itself is unchanged.
        let loc_active = crate::longitudinal::active(longitudinal, cs);
        if !loc_active {
            self.longitudinal.reset();
        }
        let limits = self.interface.identity.accel_limits(
            self.config.flags,
            cs.speed,
            cs.cruise * (1. / 3.6),
        )?;
        let finite_target = input.model.desired_curvature.is_finite();
        let model_current = current_model(input);
        let parallax =
            carrot_cruise::candidate(input, loc_active, params)?.filter(|_| model_current);
        // Observed on every frame, with or without a candidate.
        let steers =
            self.parallax_steering
                .select(input.now, cs, &input.model, parallax.as_ref(), lateral);
        let steering = parallax.filter(|_| steers).map(|action| action.curvature);
        let entry = self.lead_entry.as_mut().and_then(|entry| {
            let on = [enabled(input, impact_reboot), lateral, longitudinal];
            let allowed = parallax.is_none()
                && observe_lead(
                    input,
                    self.config.pcm_cruise,
                    on,
                    self.longitudinal.recent_gas,
                );
            entry_preview(entry, input, allowed, longitudinal)
        });
        let [accel, target, jerk] = self.longitudinal.update(
            &self.config,
            params,
            loc_active,
            input,
            limits,
            parallax.as_ref(),
            entry,
        )?;
        let parallax_active = parallax.is_some_and(|action| {
            !carrot_cruise::decel_only(&action) || self.longitudinal.parallax_trim > 0.
        });
        let service = input.startup.services.lane;
        let lane_ready = lane.use_lane_lines && model_current && lane.ready(service);
        let atc = input.carrot.turn_type.as_str();
        let atc_idle = matches!(atc, "" | "none" | "straight") || atc.ends_with(" prepare");
        let model = &input.model;
        let place = self.driver_line.update(&crate::driver_line::Sample {
            // Known on this car only: the driver's torque and what the car does against it.
            allowed: self.config.fingerprint == "HYUNDAI_IONIQ_5_PE"
                && lateral
                && model_current
                && steering.is_none()
                && !model.lane_change
                && !model.desire_requested
                && keeping_lane(&model.desire)
                && atc_idle
                && !cs.blinker,
            torque: cs.steer_torque,
            beside: [0, 1].map(|side| cs.blindspot[side] || input.radar.beside[side]),
            colour: cs.lane_colour,
            speed: cs.speed,
            model_curvature: model.desired_curvature,
            lane_x: &model.lane_x,
            left_y: &model.left_y,
            right_y: &model.right_y,
            left_prob: model.left_prob,
            right_prob: model.right_prob,
            path_x: &model.path_x,
            path_y: &model.path_y,
        });
        // The lane planner knows only the middle of the lane.
        let requested = lane.use_lane_lines
            && !self.driver_line.holds()
            && input.carrot.turn_speed.abs() > f64::from(params.integer("UseLaneLineCurveSpeed")?);
        self.lane_lines = requested && lane_ready;
        let meb = self.config.meb();
        // (aim, smoothing time constant applied to it)
        let (aim, filter) = if !lateral || !finite_target {
            (self.curvature, None)
        } else if let Some(raw) = steering {
            (raw, None)
        } else if lane_ready && (meb || requested) {
            let (delay, tau) = lane_timing(
                params.float("LatSmoothSec")?,
                params.float("SteerActuatorDelay")?,
                input.delay,
                self.config.steer_delay,
            );
            let aim = drive::lag_adjusted(
                cs.speed,
                delay + tau,
                Plan {
                    psis: lane.psis,
                    curvatures: lane.curvatures,
                    distances: lane.distances,
                },
            )?;
            (aim, Some(tau))
        } else if meb {
            (input.model.desired_curvature, None)
        } else if !model_current {
            // Do not amplify a stale request or learn lane geometry from it.
            (input.model.desired_curvature, Some(LANELESS_SMOOTH_S))
        } else {
            // Also while lane mode is wanted but its plan is missing or
            // unsolved. Holding the measured curvature there would drive on
            // with the present wheel angle, past the bend ahead.
            let lane_keeping = !model.lane_change
                && !cs.steering_pressed
                && !self.driver_line.holds()
                && atc_idle
                && keeping_lane(&model.desire);
            let correction = self.centering.update(&Sample {
                strength: f64::from(params.integer("LanelessCentering")?) * 0.01,
                allowed: lane_keeping,
                speed: cs.speed,
                model_curvature: model.desired_curvature,
                lane_x: &model.lane_x,
                left_y: &model.left_y,
                right_y: &model.right_y,
                left_prob: model.left_prob,
                right_prob: model.right_prob,
                path_x: &model.path_x,
                path_y: &model.path_y,
            });
            let boost = self
                .lane_change_boost
                .update(&crate::lane_change_boost::Sample {
                    gain: f64::from(params.integer("JetlinkLaneChangeBoost")?) * 0.01,
                    speed: cs.speed,
                    jetlink: model.jetlink,
                    starting: boost_starting(input),
                    model_curvature: model.desired_curvature,
                    lane_x: &model.lane_x,
                    left_y: &model.left_y,
                    right_y: &model.right_y,
                    left_prob: model.left_prob,
                    right_prob: model.right_prob,
                });
            let pocket = self.pocket_hold.update(&crate::pocket_hold::Sample {
                strength: f64::from(params.integer("PocketLaneHold")?) * 0.01,
                allowed: lane_keeping
                    // the pocket is where navigation wants the car
                    && !atc.contains("left")
                    && !atc.starts_with("uturn")
                    && !cs.blinker,
                speed: cs.speed,
                model_curvature: model.desired_curvature,
                lane_x: &model.lane_x,
                left_y: &model.left_y,
                right_y: &model.right_y,
                outer_y: &model.outer_y,
                left_prob: model.left_prob,
                right_prob: model.right_prob,
                outer_prob: model.outer_prob,
                path_x: &model.path_x,
                path_y: &model.path_y,
            });
            let lead = &input.radar.lead;
            let wish = self.turnoff.limit(&crate::turnoff::Sample {
                allowed: !model.lane_change
                    && !(cs.steering_pressed && cs.steer_torque > 0.)
                    && atc_idle
                    && !cs.blinker
                    && !model.desire_requested
                    && keeping_lane(&model.desire),
                green: input.longitudinal.signal_observation_color & 2 != 0,
                speed: cs.speed,
                model_curvature: model.desired_curvature,
                lead: lead.status.then_some([lead.distance, lead.left]),
                lane_x: &model.lane_x,
                left_y: &model.left_y,
                right_y: &model.right_y,
                path_x: &model.path_x,
                path_y: &model.path_y,
            });
            let turn = if model.lane_change {
                wish
            } else {
                crate::turn_gain::apply(
                    wish,
                    cs.speed,
                    f64::from(params.integer("TurnCurvGain")?) * 0.01,
                )
            };
            let target = turn + correction + boost + pocket + place;
            let tau = drive::laneless_curvature_smooth_tau(cs.speed, target, self.desired)?;
            (target, Some(tau))
        };
        self.target = aim;
        let new = match (steering, filter) {
            (Some(raw), _) => parallax_steering::target(cs, &input.model, raw, self.desired),
            (None, Some(tau)) => smooth(aim, self.desired, tau),
            (None, None) => aim,
        };
        if !lateral || self.lane_lines || meb || !model_current || steering.is_some() {
            self.centering = Centering::default();
            self.lane_change_boost = crate::lane_change_boost::LaneChangeBoost::default();
            self.pocket_hold = crate::pocket_hold::PocketHold::default();
            self.turnoff = crate::turnoff::TurnoffHold::default();
        }
        let (desired, curvature_limited) =
            drive::clip_curvature(cs.speed, self.desired, new, live.roll)?;
        self.desired = desired;
        let mut curvature = desired;
        if let Some(pid) = &mut self.meb {
            if !lateral {
                pid.reset();
            } else {
                let compensation = -self.vm.roll(live.roll, cs.speed)?;
                let no_roll = -self.vm.curvature(angle, cs.speed, 0.)?;
                let mut actual = no_roll - compensation;
                if let Some(pose) = &self.pose {
                    if cs.speed > 5. {
                        actual = interp(
                            cs.speed,
                            &[2., 5.],
                            &[actual, pose.angular[2] / maximum(cs.speed, 0.1)],
                        )?;
                    }
                }
                let mut step = Step::new(desired - actual, cs.speed, desired - compensation);
                step.freeze = self.safety_limited || cs.speed < 5. || cs.steering_pressed;
                step.driver_override = cs.steering_pressed;
                curvature = pid.update(step)? + (cs.steer_curvature - no_roll);
            }
        }
        let (torque, angle, log) = self.lateral.update(
            &self.interface,
            params,
            crate::lateral::Request {
                config: &self.config,
                vm: &self.vm,
                input,
                live: &live,
                active: lateral,
                curvature: desired,
                limited: self.safety_limited,
                curvature_limited,
            },
        )?;
        let (left, right, assistant_id) = lane_signals(input, lateral, impact_reboot);
        let mut command = Command {
            enabled: enabled(input, impact_reboot),
            lateral,
            longitudinal,
            left,
            right,
            assistant_id: assistant_id.to_owned(),
            accel: accel as f32,
            target: target as f32,
            jerk: jerk as f32,
            curvature: curvature as f32,
            torque: torque as f32,
            angle: angle as f32,
            parallax: parallax_active,
            log,
            errors: Vec::new(),
        };
        crate::sanitize::apply(&mut command, self.longitudinal.state)?;
        Ok(command)
    }
}

#[cfg(test)]
mod tests {
    use super::{
        curvature_seed, enabled, geometry_ratio, keeping_lane, lane_signals, lane_timing, Inputs,
    };
    use openpilot_control_policy::{drive::clip_curvature, math::smooth};

    #[test]
    fn invalid_curvature_history_recovers_from_measurement_under_the_rate_limit() {
        let actual = 0.005;
        for previous in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let seed = curvature_seed(previous, actual, false);
            assert_eq!(seed, actual);
            let request = smooth(0.02, seed, 0.1);
            let (next, limited) = clip_curvature(20., seed, request, 0.).unwrap();
            // carrot clip_curvature: the jerk rate limit alone is not `limited`.
            assert!(!limited);
            assert!(next > actual && next < request);
            assert_eq!(curvature_seed(next, actual, false), next);
            assert_eq!(curvature_seed(next, actual, true), actual);
        }
    }

    #[test]
    fn steering_without_cruise_ends_with_the_model_and_returns_with_a_steady_one() {
        use super::AlwaysLateral;

        let mut always = AlwaysLateral::default();
        let mut input = Inputs::default();
        input.car.driving_gear = true;
        // `cycles` with this age of the last modelV2: steering in every, in no one?
        let mut run = |cycles: u32, age: f64, checks: bool| {
            (input.model_age, input.model_checks) = (age, checks);
            let on = (0..cycles).filter(|_| always.update(&input, true)).count();
            (on as u32 == cycles, on == 0)
        };
        let (steers, off) = ((true, false), (false, true));
        // Not a sound model yet: that is for the start-up gate to say.
        assert_eq!(run(300, 0., false), steers);
        assert_eq!(run(300, 0., true), steers);
        // Pauses are bridged as ever, also a long one, while the driver is called.
        assert_eq!(run(1, 0.6, false), steers);
        assert_eq!(run(1, 4., false), steers);
        assert_eq!(run(50, 4.01, false), off);
        // A few frames do not bring it back.
        assert_eq!(run(99, 0.05, true), off);
        assert_eq!(run(1, 0.6, false), off);
        assert_eq!(run(99, 0.05, true), off);
        assert_eq!(run(100, 0.05, true), steers);
        // As before: only where asked, in a driving gear, and with the external model.
        input.model_age = 0.;
        assert!(!always.update(&input, false));
        input.model.jetlink = true;
        assert!(always.update(&input, true));
        input.model_checks = false;
        assert!(!always.update(&input, true));
        input.model.jetlink = false;
        assert!(always.update(&input, true));
        input.car.driving_gear = false;
        assert!(!always.update(&input, true));
    }

    #[test]
    fn steering_is_carried_over_a_pause_of_the_model_but_never_begins_in_one() {
        use super::Steering;

        let sound = Inputs {
            model_checks: true,
            ..Inputs::default()
        };
        let silent = Inputs::default();
        let mut steering = Steering::default();
        assert!(!steering.update(&silent, true));
        // On from the first cycle with a sound model, and kept from there.
        assert!(steering.update(&sound, true));
        assert!((0..400).all(|_| steering.update(&silent, true)));
        // A stop, P, a pause of the driver's or the switch: from then on it is a start again.
        assert!(!steering.update(&silent, false));
        assert!((0..400).all(|_| !steering.update(&silent, true)));
        assert!(steering.update(&sound, true));
        let mut unsound = sound;
        unsound.model.desired_curvature = f64::NAN;
        assert!(steering.update(&unsound, true));
        assert!(!steering.update(&unsound, false));
        assert!(!steering.update(&unsound, true));
    }

    #[test]
    fn a_paddle_pause_observes_but_only_release_can_apply_the_preview() {
        use openpilot_control_policy::lead_entry::{Lead, LeadEntry, Sample, Source};
        let mut input = Inputs {
            car_current: true,
            ..Inputs::default()
        };
        input.car.speed = 11.;
        input.car.paddle_pause = true;
        input.entry = Sample {
            current: true,
            ready: true,
            speed: 11.,
            accel: 0.2,
            source: Source::Cruise,
            desired_distance: 16.5,
            lead: Lead {
                tracked: true,
                track: 22,
                distance: 16.5,
                relative_speed: -3.,
                speed: 8.,
                accel: -0.8,
                probability: 0.99,
                ..Lead::default()
            },
            ..Sample::default()
        };
        let mut entry = LeadEntry::controller();
        // Start after the button event. CC.longActive remains true throughout.
        for ms in [0_u64, 50, 100, 110] {
            input.car.paddle_pause = ms < 110;
            input.entry.now = 1. + ms as f64 * 0.001;
            let sample_ms = ms.min(100);
            input.entry.radar_time = 1_000_000_000 + sample_ms * 1_000_000;
            input.entry.lead.distance = 16.5 - 0.003 * sample_ms as f64;
            let allowed = super::observe_lead(&input, false, [true; 3], 0.);
            let preview = super::entry_preview(&mut entry, &input, allowed, true);
            assert_eq!(preview, (ms == 110).then_some(-0.02));
        }
        input.car.cruise_cancel = true;
        let allowed = super::observe_lead(&input, false, [true; 3], 0.);
        assert_eq!(
            super::entry_preview(&mut entry, &input, allowed, true),
            None
        );
    }

    #[test]
    fn a_lead_is_observed_only_while_off_active_or_under_the_gas_on_the_move() {
        use super::observe_lead;

        let mut input = Inputs {
            car_current: true,
            ..Inputs::default()
        };
        input.car.speed = 2.;
        // [enabled, lateral, longitudinal]
        let (off, lateral) = ([false; 3], [false, true, false]);
        let (active, overridden) = ([true; 3], [true, true, false]);
        assert!(!observe_lead(&input, false, off, 0.));
        assert!(observe_lead(&input, false, lateral, 0.));
        assert!(!observe_lead(&input, true, lateral, 0.));
        assert!(observe_lead(&input, false, active, 0.));
        assert!(!observe_lead(&input, false, overridden, 1.));
        input.car.speed = 3.;
        assert!(observe_lead(&input, true, off, 0.));
        assert!(!observe_lead(&input, false, overridden, 0.9));
        assert!(observe_lead(&input, false, overridden, 0.95));
        input.car.gas = true;
        assert!(observe_lead(&input, false, overridden, 0.));
        input.car.cruise_cancel = true;
        assert!(!observe_lead(&input, false, active, 0.));
        input.car.cruise_cancel = false;
        input.entry.activate = -1;
        assert!(!observe_lead(&input, false, active, 0.));
        input.entry.activate = 0;
        input.car_current = false;
        assert!(!observe_lead(&input, false, active, 0.));
    }

    #[test]
    fn boost_requires_a_directed_maneuver_even_with_an_external_indicator() {
        use super::boost_starting;

        let mut input = Inputs::default();
        input.selfdrive.current = true;
        input.car.can_valid = true;
        input.car.driving_gear = true;
        input.model_checks = true;
        input.model.jetlink = true;
        input.model.lane_change = true;
        input.model.lane_change_starting = true;
        input.model.assistant_route = "external".into();
        assert!(!boost_starting(&input));
        input.model.lane_left = true;
        assert!(boost_starting(&input));
        assert_eq!(lane_signals(&input, true, false), (false, false, ""));
        input.model.lane_right = true;
        assert!(!boost_starting(&input));
        input.model.lane_left = false;
        input.car.steering_pressed = true;
        assert!(!boost_starting(&input));
        input.car.steering_pressed = false;
        input.car.can_timeout = true;
        assert!(!boost_starting(&input));
        input.car.can_timeout = false;
        input.model.assistant_route = "native".into();
        assert!(!boost_starting(&input));
        input.model.assistant_id = "request".into();
        assert!(boost_starting(&input));
        input.model.lane_change_starting = false;
        assert!(!boost_starting(&input));
    }

    #[test]
    fn a_cached_signal_and_its_request_expire_together() {
        let mut input = Inputs::default();
        input.selfdrive.current = true;
        input.car.can_valid = true;
        input.model_checks = true;
        input.model.lane_change = true;
        input.model.lane_left = true;
        let off = (false, false, "");
        let left = (true, false, "");
        assert_eq!(lane_signals(&input, true, false), off);
        input.car.driving_gear = true;
        assert_eq!(lane_signals(&input, true, false), left);
        input.model.lane_right = true;
        assert_eq!(lane_signals(&input, true, false), off);
        input.model.lane_left = false;
        input.model.assistant_route = "ordinary".into();
        let ordinary = (false, true, "");
        assert_eq!(lane_signals(&input, true, false), ordinary);
        input.model.assistant_route = "native".into();
        assert_eq!(lane_signals(&input, true, false), off);
        input.model.assistant_id = "request".into();
        let right = (false, true, "request");
        assert_eq!(lane_signals(&input, true, false), right);
        assert_eq!(lane_signals(&input, false, false), off);
        assert_eq!(lane_signals(&input, true, true), off);
        input.model_checks = false;
        assert_eq!(lane_signals(&input, true, false), off);
        input.model_checks = true;
        input.model.jetlink_latched = true;
        assert_eq!(lane_signals(&input, true, false), off);
        input.model.jetlink_latched = false;
        input.car.can_timeout = true;
        assert_eq!(lane_signals(&input, true, false), off);
        input.car.can_timeout = false;
        assert_eq!(lane_signals(&input, true, false), right);
        input.vehicle_fault = true;
        assert_eq!(lane_signals(&input, true, false), off);
        input.vehicle_fault = false;
        input.model.desired_curvature = f64::NAN;
        assert_eq!(lane_signals(&input, true, false), off);
    }

    #[test]
    fn a_vehicle_fault_clears_enabled_too() {
        let mut input = Inputs::default();
        input.selfdrive.enabled = true;
        assert!(enabled(&input, false));
        assert!(!enabled(&input, true));
        input.vehicle_fault = true;
        assert!(!enabled(&input, false));
    }

    #[test]
    fn the_live_ratio_waits_for_usable_parameters_until_lateral_is_ready() {
        use openpilot_control_policy::lateral_readiness::Service;

        let mut input = Inputs::default();
        input.center_to_front_ratio = 0.45;
        assert_eq!(geometry_ratio(&input, false), 0.);
        assert_eq!(geometry_ratio(&input, true), 0.45);
        input.startup.services.live = Service {
            seen: true,
            checks: true,
            ..Service::default()
        };
        input.live.valid = true;
        input.live.sensor_valid = true;
        input.live.posenet_valid = true;
        input.live.ratio = 15.;
        input.live.stiffness = 1.;
        assert_eq!(geometry_ratio(&input, false), 0.45);
        input.live.valid = false;
        assert_eq!(geometry_ratio(&input, false), 0.);
    }

    #[test]
    fn lane_timing_uses_actuator_units_and_ignores_bad_overrides() {
        let live = 0.25;
        let nominal = 0.16;
        assert_eq!(lane_timing(15., 30., live, nominal), (0.3, 0.15));
        assert_eq!(lane_timing(0., 0., live, nominal), (0.25, 0.));
        let normal = lane_timing(0., f64::NAN, live, nominal);
        assert_eq!(normal, (0.25, 0.));
        let missing = lane_timing(f64::INFINITY, -2., f64::NAN, nominal);
        assert_eq!(missing, (nominal, 0.));
    }

    #[test]
    fn lane_corrections_require_a_complete_quiet_maneuver_prediction() {
        assert!(keeping_lane(&[0.9, 0.05, 0.05, 0., 0.]));
        assert!(!keeping_lane(&[0.8, 0., 0.1, 0., 0.1]));
        assert!(!keeping_lane(&[1., 0., 0., 0.]));
        assert!(!keeping_lane(&[1., f64::NAN, 0., 0., 0.]));
        assert!(!keeping_lane(&[1., -0.2, 0.3, 0., 0.]));
    }
}
