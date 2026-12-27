use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default, rename_all = "camelCase", deny_unknown_fields)]
pub struct CarState {
    pub v_ego: f64,
    pub a_ego: f64,
    pub v_ego_cluster: f64,
    pub v_clu_ratio: f64,
    pub gas_pressed: bool,
    pub standstill_gas_tap_time: f64,
    pub brake_pressed: bool,
    pub standstill: bool,
    pub steering_angle_deg: f64,
    pub steering_torque: f64,
    pub steering_pressed: bool,
    pub left_blinker: bool,
    pub right_blinker: bool,
    /// Lever position (0 released) and its presses to the left and right.
    pub blinker_lever: u8,
    pub stalk_counts: [u8; 2],
    pub cruise_cancel_state: bool,
    pub left_blindspot: bool,
    pub right_blindspot: bool,
    pub soft_hold_active: i32,
    pub brake_hold_active: bool,
    pub carrot_cruise: i32,
    pub use_lane_line_speed: f64,
    pub v_cruise: f64,
    pub v_cruise_cluster: f64,
    /// The stock navigation knows this road but no speed limit for it: alleys,
    /// housing estates. Few of them have a traffic light.
    pub navi_without_limit: bool,
    /// The stock navigation's speed limit of now, km/h; 0 without one.
    pub speed_limit: f64,
    /// card still owns a paddle stop (slowing, or handed to a light).
    pub paddle_stop_active: bool,
    /// The engine mode has just asked for the cruise by itself.
    pub engine_cruise_returns: bool,
}
