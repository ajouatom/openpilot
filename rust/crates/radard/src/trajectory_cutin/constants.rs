pub const EGO_PATH_HALF_WIDTH_M: f64 = 0.9;
pub const TARGET_HALF_WIDTH_M: f64 = 1.0;
pub const PATH_OVERLAP_HALF_WIDTH_M: f64 = 1.9;
pub const PAIRED_CLOSE_BODY_HALF_WIDTH_M: f64 = 2.65;
pub const OUTSIDE_HISTORY_MARGIN_M: f64 = 0.2;
pub const MOTION_SCOPE_HALF_WIDTH_M: f64 = 5.4;
pub const MAX_HISTORY_S: f64 = 1.5;
pub const SLOW_ENTRY_OUTSIDE_MEMORY_S: f64 = 3.0;
pub const LONG_MOTION_WINDOW_S: f64 = 0.9;
pub const SHORT_MOTION_WINDOW_S: f64 = 0.35;
pub const MAX_OBSERVATION_GAP_S: f64 = 0.2;
pub const MAX_DREL_M: f64 = 80.0;
pub const CUTIN_MAX_DREL_M: f64 = 45.0;
pub const FRONT_NEW_CUTIN_MIN_DREL_M: f64 = 2.0;
pub const FRONT_CLOSE_BORN_MIN_DREL_M: f64 = 5.0;
pub const FRONT_LATERAL_CONFIDENCE_MIN: f64 = 0.75;
pub const FRONT_LATERAL_NEAR_NOISE_M: f64 = 0.45;
pub const FRONT_LATERAL_MID_NOISE_M: f64 = 0.3;
pub const FRONT_LATERAL_FAR_NOISE_M: f64 = 0.2;
pub const CROSS_SENSOR_SLOT_HANDOFF_MAX_DREL_M: f64 = 12.0;
pub const CROSS_SENSOR_ALIAS_HOLD_S: f64 = 0.35;
pub const MIN_MOVING_VLEAD_MPS: f64 = 0.5;
pub const FRONT_CURVE_ALIAS_MIN_ABS_YAW_RATE_RAD_S: f64 = 0.025;
pub const CORNER_CURVE_ALIAS_MIN_ABS_YAW_RATE_RAD_S: f64 = 0.04;
pub const CORNER_CURVE_ALIAS_MIN_ABS_YREL_M: f64 = 4.0;
pub const CORNER_CURVE_ALIAS_MIN_OFFSET_DISCREPANCY_M: f64 = 2.0;
pub const CORNER_CURVE_MAX_REPORTED_INWARD_MPS: f64 = 3.0;
pub const CORNER_CURVE_MIN_RATE_DISAGREEMENT_MPS: f64 = 1.5;
pub const PAIRED_OUTER_BODY_MIN_REPORTED_INWARD_MPS: f64 = 0.15;
pub const PAIRED_OUTER_BODY_MAX_VREL_MPS: f64 = 1.0;
pub const PAIRED_OUTER_BODY_MAX_ABS_YAW_RATE_RAD_S: f64 = 0.04;
pub const PAIRED_OUTER_BODY_MIN_INWARD_PROGRESS_M: f64 = 0.15;
pub const PAIRED_OUTER_BODY_MAX_DREL_DELTA_M: f64 = 1.25;
pub const PAIRED_OUTER_BODY_RANGE_CHECK_MIN_ABS_YAW_RATE_RAD_S: f64 = 0.02;
pub const PAIRED_FAST_PASS_MIN_CLOSING_SPEED_MPS: f64 = 5.0;
pub const PAIRED_FAST_PASS_MAX_TTC_S: f64 = 0.8;
pub const PAIRED_FAST_PASS_MIN_HISTORY_S: f64 = 0.35;
pub const PAIRED_REAR_PASS_MAX_INITIAL_DREL_M: f64 = 1.5;
pub const PAIRED_REAR_PASS_MIN_PULL_AWAY_MPS: f64 = 0.5;
pub const PAIRED_REAR_PASS_MAX_INWARD_PROGRESS_M: f64 = 0.35;
pub const PAIRED_REAR_PASS_MAX_REPORTED_INWARD_MPS: f64 = 0.3;
pub const PAIRED_PARALLEL_MIN_HISTORY_S: f64 = 0.75;
pub const PAIRED_PARALLEL_MAX_ABS_VREL_MPS: f64 = 0.5;
pub const PAIRED_PARALLEL_MAX_INWARD_PROGRESS_M: f64 = 0.25;
pub const PAIRED_PARALLEL_MAX_REPORTED_INWARD_MPS: f64 = 0.2;
pub const CUTIN_CONFIRMATION_S: f64 = 0.1;
pub const CUTIN_CURRENT_OVERLAP_CONFIRMATION_S: f64 = 0.05;
pub const CUTIN_HOLD_S: f64 = 0.55;
/// Beyond 15 m an entrant controls once it is this close in time. At 5 s the
/// 65 km/h merge of route 6b 875.8 s (17 m, 6.75 s away) waited 0.56 s; 7 to
/// 10 s give the same result on the replayed 27 h.
pub const CONTROL_MAX_CLOSING_TIME_S: f64 = 8.0;
/// Median over 0.5 s. A flat 0.2 s wait instead delays 28 of 96 real entries.
pub const TURNING_MIN_STEADY_INWARD_MPS: f64 = 0.30;
pub const RISK_CONFIRMATION_S: f64 = 0.15;
pub const RISK_HOLD_S: f64 = 0.25;
// Early entry (`policy::early_entry`): the raw corner return alone, for a car
// that is already closing in and moving over but is not a confirmed cut-in yet.
// In 11.6 h of openpilot longitudinal the full rule fired 11 times and 8 were
// real entries. Lateral 2.8 m and inward 0.15 m/s each doubled the false ones;
// inward 0.35 m/s missed the 12-19 merge of track 3228.
pub const EARLY_ENTRY_MIN_CLOSING_MPS: f64 = 1.5;
pub const EARLY_ENTRY_MIN_INWARD_MPS: f64 = 0.25;
pub const EARLY_ENTRY_MAX_ABS_YREL_M: f64 = 2.6;
pub const EARLY_ENTRY_MIN_DREL_M: f64 = 2.0;
pub const EARLY_ENTRY_MAX_DREL_M: f64 = 20.0;
/// Clearly nearer than the present lead: without it the lead itself fired 12
/// more times.
pub const EARLY_ENTRY_MIN_LEAD_MARGIN_M: f64 = 3.0;
pub const EARLY_ENTRY_MIN_VLEAD_MPS: f64 = 2.0;
pub const EARLY_ENTRY_MAX_STEERING_DEG: f64 = 45.0;
/// 0.1 s, less the jitter of the camera timestamps: two frames after the first
/// are 0.0993 to 0.09999 s apart, which a bare 0.1 s turns into 0.15 s.
pub const EARLY_ENTRY_CONFIRMATION_S: f64 = 0.09;
/// The planner ignores a risk lead scored below 0.15.
pub const EARLY_ENTRY_MIN_SCORE: f64 = 0.2;
pub const MIN_INWARD_PROGRESS_M: f64 = 0.2;
pub const MIN_PREDICTED_INWARD_PROGRESS_M: f64 = 0.28;
pub const MIN_INWARD_RATE_MPS: f64 = 0.15;
pub const MIN_DIRECTION_CONSISTENCY: f64 = 0.65;
pub const MIN_EXISTENCE_HISTORY_S: f64 = 0.2;
pub const TENTATIVE_FRONT_HISTORY_S: f64 = 0.75;
pub const JITTER_MIN_TRAVEL_M: f64 = 0.45;
pub const JITTER_MIN_NET_FRACTION: f64 = 0.5;
