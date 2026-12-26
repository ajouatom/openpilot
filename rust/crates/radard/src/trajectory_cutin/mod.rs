pub mod constants;
pub mod history;
mod policy;
mod support;
#[cfg(test)]
mod tests;
mod update;

use crate::{
    association::Matches,
    model::Model,
    path::Path,
    point::{Identity, Point},
    Lead,
};
use history::Track;
use indexmap::IndexMap;
use serde::Serialize;

#[derive(Clone, Serialize)]
pub struct Estimate {
    pub point: Point,
    pub continuity_id: u64,
    pub d_path: f64,
    pub d_path_rate: f64,
    pub time_to_overlap_s: Option<f64>,
    pub inward_progress: f64,
    pub confidence: f64,
    pub vision_supported: bool,
    pub cross_sensor_supported: bool,
    pub current_path: bool,
    pub confirmed_cutin: bool,
    pub control_eligible: bool,
    pub predecel_risk: bool,
    pub early_entry: bool,
    pub rear_pass: bool,
    pub parallel_drift: bool,
    pub passing_before_overlap: bool,
    pub entry_withdrawn: bool,
    pub stationary_pair_alias: bool,
}

#[derive(Serialize)]
pub struct Detector {
    pub sensitivity: i32,
    #[serde(serialize_with = "crate::primary::entries")]
    pub _tracks: IndexMap<Identity, Track>,
    #[serde(serialize_with = "crate::primary::entries")]
    pub _corner_front_aliases: IndexMap<Identity, (Identity, f64)>,
    pub _next_continuity_id: u64,
    pub _last_time_s: Option<f64>,
    pub _last_v_ego: f64,
    pub _ego_distance: f64,
    pub last_estimates: Vec<Estimate>,
}

pub struct Frame<'a> {
    pub time_s: f64,
    pub v_ego: f64,
    pub points: &'a [Point],
    pub path: &'a Path,
    pub model: &'a Model,
    pub yaw_rate: f64,
    pub steering_angle_deg: f64,
    pub vision_required_front: bool,
    pub primary: Option<&'a Lead>,
    pub matches: Option<&'a Matches>,
}

impl Detector {
    pub fn new(sensitivity: i32) -> Self {
        Self {
            sensitivity: sensitivity.clamp(0, 5),
            _tracks: IndexMap::new(),
            _corner_front_aliases: IndexMap::new(),
            _next_continuity_id: 1,
            _last_time_s: None,
            _last_v_ego: 0.,
            _ego_distance: 0.,
            last_estimates: Vec::new(),
        }
    }
    pub fn reset(&mut self) {
        self._tracks.clear();
        self._corner_front_aliases.clear();
        self._last_time_s = None;
        self._last_v_ego = 0.;
        self._ego_distance = 0.;
        self.last_estimates.clear();
    }
}
