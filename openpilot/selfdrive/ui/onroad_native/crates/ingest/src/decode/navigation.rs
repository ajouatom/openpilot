use arrayvec::ArrayVec;
use capnp::{Result, primitive_list};

use super::{finite, read_text};
use crate::custom_capnp::{carrot_man, carrot_navi_state};

#[derive(Debug, Default)]
pub(crate) struct CarrotMan {
    pub active_carrot: i32,
    pub remote: String,
    pub traffic_state: i32,
    pub desired_speed: i32,
    pub desired_source: String,
    pub vehicle_navi_available: bool,
    pub external_route_active: bool,
    pub camera_kph: i32,
    pub camera_kind: i32,
    pub road_kph: i32,
    pub turn: i32,
    pub turn_distance: i32,
    pub goal_distance: i32,
    pub goal_seconds: i32,
    pub atc: String,
    pub camera_text: String,
    pub road_name: String,
    pub main_text: String,
    pub curve_kph: f32,
    pub curve_is_ramp: bool,
    pub junction_kind: u8,
    pub junction_side: u8,
    pub junction_distance: i32,
}

impl CarrotMan {
    pub fn read(&mut self, m: carrot_man::Reader) -> Result<()> {
        self.active_carrot = m.get_active_carrot();
        self.traffic_state = m.get_traffic_state();
        self.desired_speed = m.get_desired_speed();
        self.vehicle_navi_available = m.get_vehicle_navi_available();
        self.external_route_active = m.get_external_route_active();
        self.camera_kph = m.get_x_spd_limit();
        self.camera_kind = m.get_x_spd_type();
        self.road_kph = m.get_n_road_limit_speed();
        self.turn = m.get_x_turn_info();
        self.turn_distance = m.get_x_dist_to_turn();
        self.goal_distance = m.get_n_go_pos_dist();
        self.goal_seconds = m.get_n_go_pos_time();
        self.curve_kph = finite(m.get_vehicle_navi_curve_current_speed()).unwrap_or_default();
        self.curve_is_ramp = m.get_vehicle_navi_curve_is_ramp();
        self.junction_kind = m.get_vehicle_navi_junction_type();
        self.junction_side = m.get_vehicle_navi_junction_side();
        self.junction_distance = m.get_vehicle_navi_junction_distance();
        read_text(&mut self.remote, m.get_remote()?);
        read_text(&mut self.desired_source, m.get_desired_source()?);
        read_text(&mut self.atc, m.get_atc_type()?);
        read_text(&mut self.camera_text, m.get_sz_sdi_descr()?);
        read_text(&mut self.road_name, m.get_sz_pos_road_name()?);
        read_text(&mut self.main_text, m.get_sz_t_b_t_main_text()?);
        Ok(())
    }
}

#[derive(Debug, Default)]
pub(crate) struct CarrotNavi {
    pub connected: bool,
    pub lane_present: bool,
    pub lane_visible: bool,
    pub lane_count: i16,
    pub turns: ArrayVec<i32, 16>,
    pub open: ArrayVec<i32, 16>,
    pub flags: ArrayVec<i32, 16>,
    /// 세 목록 가운데 가장 긴 것의 길이. 차로 수보다 길면 믿지 않는다
    pub longest_list: u32,
}

impl CarrotNavi {
    pub fn read(&mut self, m: carrot_navi_state::Reader) -> Result<()> {
        let lane = m.get_lane_current()?;
        self.connected = m.get_connected();
        self.lane_present = lane.get_meta()?.get_present();
        self.lane_visible = lane.get_visible();
        self.lane_count = lane.get_count();
        let (turns, open, flags) = (lane.get_turn_info()?, lane.get_available()?, lane.get_etc_info()?);
        self.longest_list = turns.len().max(open.len()).max(flags.len());
        read_shorts(&mut self.turns, turns);
        read_shorts(&mut self.open, open);
        read_shorts(&mut self.flags, flags);
        Ok(())
    }
}

fn read_shorts(into: &mut ArrayVec<i32, 16>, list: primitive_list::Reader<i16>) {
    into.clear();
    into.extend(list.iter().take(into.capacity()).map(i32::from));
}
