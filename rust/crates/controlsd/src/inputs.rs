#[derive(Default)]
pub struct CarState {
    pub speed: f64,
    pub accel: f64,
    pub steer_angle: f64,
    pub steer_rate: f64,
    pub steer_torque: f64,
    pub steering_pressed: bool,
    /// Either indicator lamp.
    pub blinker: bool,
    pub blindspot: [bool; 2],
    /// leftLaneLine and rightLaneLine: tens 1 white 2 yellow 3 blue, units 0 dashed.
    pub lane_colour: [i32; 2],
    pub can_valid: bool,
    pub can_timeout: bool,
    pub drive: bool,
    pub parking_brake: bool,
    pub brake_hold: bool,
    pub driving_gear: bool,
    pub lat_enabled: bool,
    pub fault_temporary: bool,
    pub fault_permanent: bool,
    pub standstill: bool,
    /// carState.paddlePause: the car is not applying our accel (held paddle).
    pub paddle_pause: bool,
    pub brake: bool,
    pub gas: bool,
    pub soft_hold: bool,
    pub carrot_cruise: i32,
    pub parallax_auto_state: u8,
    /// `cruiseCancelState`: the CANCEL latch.
    pub cruise_cancel: bool,
    pub activate_cruise: i32,
    pub cruise_enabled: bool,
    pub cruise_standstill: bool,
    pub cruise: f64,
    pub cluster: f64,
    pub cluster_ratio: f64,
    pub steer_curvature: f64,
}
pub use openpilot_control_policy::lateral_readiness::LiveParameters;
#[derive(Default)]
pub struct TorqueParameters {
    pub use_params: bool,
    pub factor: f32,
    pub offset: f32,
    pub friction: f32,
}
#[derive(Default)]
pub struct Selfdrive {
    pub current: bool,
    pub enabled: bool,
    pub active: bool,
    pub soft_disabling: bool,
    pub personality: u16,
    pub visual_alert: u16,
    /// `alertType` ("eventName/eventType"), for the CCNC cluster texts.
    pub alert_type: String,
}
/// `modelV2.action.parallax*`: the optional Carrot Cruise candidate.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Parallax {
    pub mode: u8,
    pub section: u8,
    pub acceleration: f64,
    pub curvature: f64,
    pub stop: bool,
}
/// `modelV2.nooReadout.readyForecast` and the NOO model's own speed forecast.
#[derive(Default)]
pub struct ReadyForecast {
    pub frame: u32,
    pub source_frame: u32,
    pub source_eof: u64,
    pub accel: f64,
    pub speed3: f64,
    pub speed5: f64,
    pub times: Vec<f64>,
    pub speeds: Vec<f64>,
}
#[derive(Default)]
pub struct Model {
    pub desired_curvature: f64,
    pub parallax: Parallax,
    /// Only on a frame of Springbock NOO v8 in CarrotCruiseMode 3's standby.
    pub ready: Option<ReadyForecast>,
    pub timestamp_eof: u64,
    /// `meta.desire`: -1 turnLeft, 1 turnRight.
    pub turn: i8,
    /// `meta.desire` is not none.
    pub desire_requested: bool,
    pub jetlink_latched: bool,
    pub jetlink: bool,
    pub lane_change: bool,
    /// laneChangeStarting (JetlinkLaneChangeBoost).
    pub lane_change_starting: bool,
    /// laneChangeStarting or laneChangeFinishing.
    pub lane_changing: bool,
    pub lane_left: bool,
    pub lane_right: bool,
    /// meta.assistantLaneSignalId / Route (carrot voice_indicator).
    pub assistant_id: String,
    pub assistant_route: String,
    pub desire: Vec<f64>,
    pub orientation_x: Vec<f64>,
    pub orientation_y: Vec<f64>,
    pub acceleration_y: Vec<f64>,
    /// Ego lane lines (laneLines[1] left, [2] right) and the plan, for
    /// laneless centring.
    pub lane_x: Vec<f64>,
    pub left_y: Vec<f64>,
    pub right_y: Vec<f64>,
    pub left_prob: f64,
    pub right_prob: f64,
    /// laneLines[3], for PocketLaneHold.
    pub outer_y: Vec<f64>,
    pub outer_prob: f64,
    pub path_x: Vec<f64>,
    pub path_y: Vec<f64>,
}
#[derive(Default)]
pub struct LongPlan {
    pub acceleration: f64,
    pub speed: f64,
    pub jerk: f64,
    pub stop: bool,
    pub speeds: Vec<f64>,
    pub has_lead: bool,
    pub x_state: i32,
    pub coast_target: f64,
    pub coast_percent: u8,
    pub cruise_source: bool,
    pub fcw: bool,
    pub cruise_target: f64,
    /// `trafficState` (0 off, 1 red, 2 green) and `desiredDistance` (m).
    pub traffic_state: i32,
    pub desired_distance: f64,
    pub signal_assist_action: u8,
    pub signal_observation_color: u8,
}
#[derive(Default)]
pub struct LateralPlan {
    pub lane_lines: bool,
    pub solution_valid: bool,
    pub psis: Vec<f64>,
    pub curvatures: Vec<f64>,
    pub distances: Vec<f64>,
}
#[derive(Default)]
pub struct Lead {
    pub status: bool,
    pub distance: f64,
    pub relative_speed: f64,
    pub radar: bool,
    pub path: f64,
    /// Metres to the left of the car.
    pub left: f64,
}
#[derive(Default)]
pub struct Radar {
    pub lead: Lead,
    pub lead_two: bool,
    pub cut_in: bool,
    /// A car in the next lane, within 10 m ahead of the bumper: left, right.
    pub beside: [bool; 2],
}
#[derive(Default)]
pub struct Carrot {
    pub desired: f64,
    pub turn_speed: f64,
    pub active: i32,
    pub turn_distance: f64,
    pub speed_type: i32,
    pub speed_limit: f64,
    pub turn_type: String,
    pub road_limit: f64,
    pub turn_info: i32,
    pub sdi: String,
    pub desired_source: String,
}
#[derive(Default)]
pub struct Pose {
    pub orientation: [f64; 3],
    pub angular: [f64; 3],
}
#[derive(Default)]
pub struct Inputs {
    pub startup: openpilot_control_policy::lateral_readiness::State,
    pub car: CarState,
    pub live: LiveParameters,
    pub torque: TorqueParameters,
    pub selfdrive: Selfdrive,
    pub model: Model,
    pub longitudinal: LongPlan,
    pub lateral: LateralPlan,
    pub radar: Radar,
    pub carrot: Carrot,
    pub output_torque: f64,
    pub output_angle: f64,
    pub output_curvature: f64,
    pub delay: f64,
    pub override_long: bool,
    pub vehicle_fault: bool,
    pub distracted: bool,
    pub monitoring_disabled: bool,
    pub assistance_valid: bool,
    pub left_depart: bool,
    pub right_depart: bool,
    pub torque_checks: bool,
    pub model_checks: bool,
    /// Seconds since the last modelV2, 0 before the first.
    pub model_age: f64,
    pub carrot_fresh: bool,
    pub stop_object_inputs: bool,
    pub driver_monitoring_alert: u8,
    pub center_to_front_ratio: f64,
    pub plan_age: f64,
    /// For the lead entry preview, with the age of carState.
    pub entry: openpilot_control_policy::lead_entry::Sample,
    pub car_current: bool,
    pub frame: i64,
    /// Monotonic seconds of this decode.
    pub now: f64,
    /// modelV2, longitudinalPlan and carState are valid, alive and under 150 ms old.
    pub parallax_services: bool,
    /// radarState likewise.
    pub parallax_radar: bool,
    /// No cancel button, and no warning or cut-out of leadOne.
    pub ready_follow_clear: bool,
    pub long_time: u64,
    pub model_time: u64,
    pub calibration: Option<[f64; 3]>,
    pub pose: Option<Pose>,
}

impl Inputs {
    pub fn startup_inputs(&self) -> openpilot_control_policy::lateral_readiness::Inputs<'_> {
        use openpilot_control_policy::lateral_readiness::{Car, Inputs as StartupInputs, Lane};
        StartupInputs {
            state: &self.startup,
            live: &self.live,
            car: Car {
                can_valid: self.car.can_valid,
                fault_temporary: self.car.fault_temporary,
                fault_permanent: self.car.fault_permanent,
                values: [
                    self.car.speed,
                    self.car.steer_angle,
                    self.car.steer_rate,
                    self.car.steer_torque,
                ],
            },
            desired_curvature: self.model.desired_curvature,
            lane: Lane {
                use_lane_lines: self.lateral.lane_lines,
                solution_valid: self.lateral.solution_valid,
                psis: &self.lateral.psis,
                curvatures: &self.lateral.curvatures,
                distances: &self.lateral.distances,
            },
        }
    }
}
