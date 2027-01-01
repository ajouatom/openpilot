use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default, rename_all = "camelCase")]
pub struct CarState {
    pub v_ego: f64,
    pub a_ego: f64,
    pub v_clu_ratio: f64,
    pub v_ego_cluster: f64,
    pub v_cruise: f64,
    pub v_cruise_cluster: f64,
    pub cruise_enabled: bool,
    pub cruise_speed: f64,
    /// cruiseState.speedCluster (m/s).
    pub cruise_speed_cluster: f64,
    pub log_carrot: String,
    pub speed_limit: f64,
    pub speed_limit_distance: f64,
    pub speed_bump_distance: f64,
    /// livePose at this tick, while it is usable (bump_shake.rs).
    pub pose: Option<super::bump_shake::Pose>,
    pub school_zone_active: bool,
    pub vehicle_navi_active: bool,
    /// Provisional road or ramp target, independent of stored cruise speed.
    pub vehicle_navi_temporary_target: f64,
    pub vehicle_navi_link_class: u8,
    pub vehicle_navi_speed: f64,
    pub vehicle_navi_section_active: bool,
    pub vehicle_navi_available: bool,
    pub vehicle_navi_curve_distance: f64,
    pub vehicle_navi_curve_speed: f64,
    pub vehicle_navi_curve_curvature: f64,
    pub vehicle_navi_curve_route_active: bool,
    pub vehicle_navi_curve_route_state: u8,
    pub vehicle_navi_curve_target_speed: f64,
    pub vehicle_navi_curve_is_ramp: bool,
    pub vehicle_navi_curve_road_allowed: bool,
    pub vehicle_navi_junction_type: u8,
    pub vehicle_navi_junction_side: u8,
    pub vehicle_navi_junction_distance: f64,
    pub vehicle_navi_junction_lane: u8,
    pub vehicle_navi_frw_info: u8,
    /// Stock guidance (0x2A3/ADASIS): -1 inactive, 1..8 xTurnInfo, 9 straight,
    /// 10 roundabout guidance; distance m, raw display type, source (2 ADASIS).
    pub vehicle_navi_turn_info: i64,
    pub vehicle_navi_turn_distance: f64,
    pub vehicle_navi_turn_display_type: u8,
    pub vehicle_navi_turn_source: u8,
    pub vehicle_navi_current_lane: u8,
    pub vehicle_navi_lane_count: u8,
    pub vehicle_navi_controlled_access_road: bool,
    pub navi_motorway: bool,
    pub gas_pressed: bool,
    pub brake_pressed: bool,
    pub steering_pressed: bool,
    pub steering_torque: f64,
    pub steering_angle_deg: f64,
    pub can_valid: bool,
    pub can_timeout: bool,
    pub left_blindspot: bool,
    pub right_blindspot: bool,
}

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default)]
pub struct GpsInput {
    pub gps_alive: bool,
    pub gps_valid: bool,
    pub gps_received: f64,
    pub gps_speed: f64,
    pub car_valid: bool,
    pub vehicle_valid: bool,
    pub vehicle_latitude: f64,
    pub vehicle_longitude: f64,
    pub vehicle_stamp: f64,
    pub vehicle_heading: Option<f64>,
    pub car_updated: bool,
    pub control_updated: bool,
    pub gps_updated: bool,
    pub has_fix: bool,
    pub bearing_deg: f64,
    pub latitude: f64,
    pub longitude: f64,
}

#[derive(Clone, Debug, Default, Serialize)]
pub struct GpsState {
    pub sources: super::gps_sources::Sources,
    pub position_source: &'static str,
    pub position_mono_time: f64,
    pub position_heading_valid: bool,
    pub latitude: f64,
    pub longitude: f64,
    pub navi_latitude: f64,
    pub navi_longitude: f64,
    pub phone_latitude: f64,
    pub phone_longitude: f64,
    pub phone_accuracy: f64,
    pub phone_frame: u64,
    pub angle: f64,
    pub phone_angle: f64,
    pub speed: f64,
    pub bearing: f64,
    pub offset: f64,
    pub measured: f64,
    pub diff_angle_count: u64,
    pub last_calculate: f64,
    pub last_phone: f64,
    pub last_navi: f64,
    pub valid: bool,
}

#[derive(Clone, Debug, Serialize)]
pub struct NavigationState {
    pub road_limit: f64,
    pub last_road_limit: f64,
    pub active_carrot: i64,
    pub active_count: i64,
    pub active_sdi_count: i64,
    pub active_kisa_count: i64,
    pub road_category: i64,
    pub sdi_type: i64,
    pub sdi_limit: f64,
    pub sdi_distance: f64,
    pub sdi_section: i64,
    pub block_type: i64,
    pub block_speed: f64,
    pub block_distance: f64,
    pub secondary_type: i64,
    pub secondary_limit: f64,
    pub secondary_distance: f64,
    pub secondary_block_type: i64,
    pub secondary_block_speed: f64,
    pub secondary_block_distance: f64,
    pub speed_type: i64,
    pub speed_limit: f64,
    pub speed_distance: f64,
    pub turn_type: i64,
    pub next_turn_type: i64,
    pub turn_distance: f64,
    pub next_turn_distance: f64,
    pub turn_info: i64,
    pub next_turn_info: i64,
    pub x_turn_distance: f64,
    /// Node-link lanes (here, 30 m before the turn; 0 = unknown), AtcLaneCount.
    pub atc_lanes: Option<(u8, u8)>,
    /// TMAP lane guidance while fresh (see LaneGuide).
    pub lane_guide: Option<LaneGuide>,
    /// Lane changes the current turn needs by TMAP, when known (logged).
    pub atc_lane_changes: Option<u8>,
    pub x_next_turn_distance: f64,
    pub main_text: String,
    pub next_main_text: String,
    pub near_direction: String,
    pub far_direction: String,
    pub road_name: String,
    pub next_road_width: i64,
    pub goal_distance: f64,
    pub goal_time: f64,
    pub goal_latitude: f64,
    pub goal_longitude: f64,
}
impl Default for NavigationState {
    fn default() -> Self {
        Self {
            road_limit: 30.,
            last_road_limit: 30.,
            active_carrot: 0,
            active_count: 0,
            active_sdi_count: 0,
            active_kisa_count: 0,
            road_category: 8,
            sdi_type: -1,
            sdi_limit: 0.,
            sdi_distance: 0.,
            sdi_section: 0,
            block_type: -1,
            block_speed: 0.,
            block_distance: 0.,
            secondary_type: -1,
            secondary_limit: 0.,
            secondary_distance: 0.,
            secondary_block_type: -1,
            secondary_block_speed: 0.,
            secondary_block_distance: 0.,
            speed_type: -1,
            speed_limit: 0.,
            speed_distance: 0.,
            turn_type: -1,
            next_turn_type: -1,
            turn_distance: 0.,
            next_turn_distance: 0.,
            turn_info: -1,
            next_turn_info: -1,
            x_turn_distance: 0.,
            atc_lanes: None,
            lane_guide: None,
            atc_lane_changes: None,
            x_next_turn_distance: 0.,
            main_text: String::new(),
            next_main_text: String::new(),
            near_direction: String::new(),
            far_direction: String::new(),
            road_name: String::new(),
            next_road_width: 0,
            goal_distance: 0.,
            goal_time: 0.,
            goal_latitude: 0.,
            goal_longitude: 0.,
        }
    }
}

#[derive(Clone, Debug, Serialize)]
pub struct CommandState {
    pub index: i64,
    pub command_index: i64,
    pub last_command_index: i64,
    pub command: String,
    pub argument: String,
    pub command_text: bool,
    pub argument_text: bool,
    pub command_hashable: bool,
    pub handler_failed: bool,
    /// Last zone the phone app sent.
    pub timezone: Option<String>,
}
impl Default for CommandState {
    fn default() -> Self {
        Self {
            index: 0,
            command_index: 0,
            last_command_index: 0,
            command: String::new(),
            argument: String::new(),
            command_text: true,
            argument_text: true,
            command_hashable: true,
            handler_failed: false,
            timezone: None,
        }
    }
}

#[derive(Clone, Debug, Serialize)]
pub struct SpeedState {
    pub total_distance: f64,
    pub rear_events: Vec<RearEvent>,
    pub external_active: bool,
    pub gas_override: f64,
    pub gas_pressed_state: bool,
    pub event_gas_pressed: bool,
    pub last_source: String,
    pub school_override_since: Option<f64>,
    pub school_suppressed: bool,
    pub speed_countdown_distance: f64,
    pub turn_countdown_distance: f64,
    pub left_speed_seconds: i64,
    pub left_turn_seconds: i64,
    pub left_seconds: i64,
    pub max_left_seconds: i64,
    pub carrot_left_seconds: i64,
    pub sdi_inform: bool,
    pub fork_cancel: super::fork_cancel::ForkCancel,
    /// ATC approach speed latch (atc.rs).
    pub atc_approach: super::atc::Approach,
    /// ATC freeway fork left that stays on the main line (atc.rs).
    pub keep_mainline: super::atc::KeepMainline,
    /// (highway, controlled access) for this tick's ATC (atc::highway).
    pub atc_road: (bool, bool),
    /// Monotonic time of the current tick (s), for the fork cancel.
    pub tick_now: f64,
    pub atc_activate_count: i64,
    /// The stock speed bump held through a CAN gap (bump_hold.rs).
    pub bump_hold: super::bump_hold::BumpHold,
    /// The car has shaken over the announced bump (bump_shake.rs).
    pub bump_shake: super::bump_shake::BumpShake,
    pub bump_passed: bool,
}
impl Default for SpeedState {
    fn default() -> Self {
        Self {
            total_distance: 0.,
            rear_events: Vec::new(),
            external_active: false,
            gas_override: 0.,
            gas_pressed_state: false,
            event_gas_pressed: false,
            last_source: "none".into(),
            school_override_since: None,
            school_suppressed: false,
            speed_countdown_distance: 0.,
            turn_countdown_distance: 0.,
            left_speed_seconds: 100,
            left_turn_seconds: 100,
            left_seconds: 100,
            max_left_seconds: 100,
            carrot_left_seconds: 100,
            sdi_inform: false,
            fork_cancel: Default::default(),
            atc_approach: Default::default(),
            keep_mainline: Default::default(),
            atc_road: (false, false),
            tick_now: 0.,
            atc_activate_count: 0,
            bump_hold: Default::default(),
            bump_shake: Default::default(),
            bump_passed: false,
        }
    }
}
#[derive(Clone, Debug, Serialize)]
pub struct RearEvent {
    pub target: f64,
    pub speed: f64,
}
#[derive(Clone, Debug, Serialize)]
pub struct Detection {
    pub x: f64,
    pub y: f64,
    pub color: String,
    pub confidence: f64,
}

#[derive(Clone, Debug, Serialize)]
pub struct TurnResult {
    pub desired: f64,
    pub kind: String,
    pub speed: f64,
    pub distance: f64,
}

#[derive(Clone, Debug, Deserialize)]
pub struct TickInput {
    pub now: f64,
    pub car: Option<CarState>,
    pub selfdrive_alive: bool,
    pub distance_traveled: f64,
    pub vision_speed: f64,
    /// `curve::path_bend` of the model path `vision_speed` was read from.
    #[serde(default)]
    pub path_bend: Option<(f64, f64)>,
    pub route_speed: f64,
    pub gps: GpsInput,
    #[serde(default)]
    pub nav_instruction: Option<InstructionInput>,
    /// The desire helper waiting in preLaneChange: 1 left, 2 right, 0 not (gap.rs).
    #[serde(default)]
    pub lane_change_wait: u8,
}

#[derive(Clone, Debug, Deserialize)]
pub struct InstructionInput {
    pub distance_remaining: f64,
    pub time_remaining: f64,
    pub speed_limit: f64,
    pub maneuver_distance: f64,
    pub primary_text: String,
    pub kind: String,
    pub modifier: String,
}

/// TMAP lane guidance (carrotNavi.laneCurrent) for ATC.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, Serialize)]
pub struct LaneGuide {
    pub count: i64,
    pub current: i64,
    /// Lanes (1-based) that keep to the route.
    pub on_route: Vec<i64>,
    /// Metres to the guided point.
    pub distance: f64,
}

impl LaneGuide {
    /// Usable guidance from a lane record: visible, the car's lane known, a
    /// route lane marked.
    pub fn from_tmap(
        visible: bool,
        count: i64,
        current: i64,
        distance_m: i64,
        available: &[i64],
    ) -> Option<Self> {
        if !visible || count < 2 || !(1..=count).contains(&current) || distance_m < 0 {
            return None;
        }
        let on_route: Vec<i64> = (1..=count)
            .zip(available)
            .filter(|(_, flag)| **flag != 0)
            .map(|(lane, _)| lane)
            .collect();
        (!on_route.is_empty()).then_some(Self {
            count,
            current,
            on_route,
            distance: distance_m as f64,
        })
    }

    /// Lane changes from the car's lane to the nearest route lane when the
    /// guided point is the turn `distance` m ahead (within 80 m).
    pub fn changes_for(&self, distance: f64) -> Option<u8> {
        if !(1..=self.count).contains(&self.current)
            || !distance.is_finite()
            || !self.distance.is_finite()
            || (self.distance - distance).abs() > 80.
        {
            return None;
        }
        let k = self
            .on_route
            .iter()
            .copied()
            .filter(|lane| (1..=self.count).contains(lane))
            .map(|lane| (lane - self.current).abs())
            .min()?;
        u8::try_from(k).ok()
    }
}

#[cfg(test)]
mod lane_tests {
    use super::LaneGuide;

    #[test]
    fn route_lanes_have_to_exist_on_the_guided_road() {
        assert!(LaneGuide::from_tmap(true, 2, 1, 60, &[0, 0, 1]).is_none());
        assert!(LaneGuide::from_tmap(true, 2, 1, -1, &[0, 1]).is_none());
        let mut g = LaneGuide::from_tmap(true, 3, 2, 60, &[1, 0, 0, 1]).unwrap();
        assert_eq!(g.on_route, [1]);
        assert_eq!(g.changes_for(60.), Some(1));
        g.distance = f64::NAN;
        assert_eq!(g.changes_for(60.), None);
    }
}
