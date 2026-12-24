use arrayvec::ArrayVec;
use capnp::{Result, struct_list};
use model::{LeadSource, Sides};

use super::finite;
use crate::car_capnp::radar_data::{self, radar_point::RadarSource};
use crate::log_capnp::radar_state::{self, lead_data};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct LeadCar {
    pub present: bool,
    pub distance: f32,
    pub lateral: f32,
    pub relative_speed: Option<f32>,
    pub speed: Option<f32>,
    pub lateral_speed: Option<f32>,
    pub source: LeadSource,
}

impl LeadCar {
    /// 어디 있는지 모르면 없는 차다.
    fn read(m: lead_data::Reader) -> Option<Self> {
        Some(Self {
            present: m.get_status(),
            distance: finite(m.get_d_rel())?,
            lateral: finite(m.get_y_rel())?,
            relative_speed: finite(m.get_v_rel()),
            speed: finite(m.get_v_lead_k()),
            lateral_speed: finite(m.get_v_lat()),
            source: lead_source(m.get_radar(), m.get_radar_track_id()),
        })
    }
}

/// 차에 달린 레이더(SCC)는 늘 0 번이고 1 번부터가 레이더 트랙이다. `opendbc/car/hyundai/radar_interface.py`
const fn lead_source(radar: bool, track_id: i32) -> LeadSource {
    match track_id {
        0 if radar => LeadSource::Scc,
        1.. if radar => LeadSource::Track,
        _ => LeadSource::Vision,
    }
}

#[derive(Debug, Default)]
pub(crate) struct Radar {
    pub lead_one: LeadCar,
    pub lead_two: LeadCar,
    /// 양옆에서 가장 가까운 앞차
    pub beside: Sides<LeadCar>,
    /// 왼쪽 · 오른쪽 · 가운데 차례로 모은 둘레의 차
    pub around: ArrayVec<LeadCar, 48>,
}

impl Radar {
    pub fn read(&mut self, m: radar_state::Reader) -> Result<()> {
        let lead = |m| LeadCar::read(m).unwrap_or_default();
        self.lead_one = lead(m.get_lead_one()?);
        self.lead_two = lead(m.get_lead_two()?);
        self.beside = Sides::new(lead(m.get_lead_left()?), lead(m.get_lead_right()?));
        self.around.clear();
        for group in [m.get_leads_left()?, m.get_leads_right()?, m.get_leads_center()?] {
            self.push_group(group);
        }
        Ok(())
    }

    fn push_group(&mut self, group: struct_list::Reader<lead_data::Owned>) {
        let room = self.around.remaining_capacity();
        self.around.extend(group.iter().filter_map(LeadCar::read).take(room));
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct TrackPoint {
    pub id: u64,
    pub distance: f32,
    pub lateral: f32,
    pub speed: f32,
    pub lateral_speed: f32,
    /// 앞 레이더가 실제로 잰 점. 짐작한 점이 아니다
    pub measured_front: bool,
}

/// 레이더가 화면용으로 따로 보내는 점.
#[derive(Debug, Default)]
pub(crate) struct LiveTracks {
    pub has_display_points: bool,
    pub error: bool,
    /// 담지 못한 점이 있어도 개수는 그대로 적는다
    pub count: u32,
    pub points: ArrayVec<TrackPoint, 20>,
}

impl LiveTracks {
    pub fn read(&mut self, m: radar_data::Reader) -> Result<()> {
        self.has_display_points = m.get_has_display_data();
        self.points.clear();
        if !self.has_display_points {
            return Ok(());
        }
        let errors = m.get_errors()?;
        self.error = errors.get_can_error()
            || errors.get_radar_fault()
            || errors.get_wrong_config()
            || errors.get_radar_unavailable_temporary();
        let points = m.get_display_points()?;
        self.count = points.len();
        self.points.extend(points.iter().take(self.points.capacity()).filter_map(|p| {
            Some(TrackPoint {
                id: p.get_track_id(),
                distance: finite(p.get_d_rel())?,
                lateral: finite(p.get_y_rel())?,
                speed: finite(p.get_v_lead())?,
                lateral_speed: finite(p.get_yv_rel())?,
                measured_front: p.get_measured() && p.get_radar_source() == Ok(RadarSource::FrontRadar),
            })
        }));
        Ok(())
    }
}
