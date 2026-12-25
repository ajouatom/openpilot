pub mod constants;
mod dynamics;
mod forced_scc;
mod range;
mod scc;
mod update;

use crate::{
    association::Associator,
    model::Model,
    point::{Identity, Point},
    predictor::{CutOutPredictor, Predictor},
    primary::{self, Matcher},
    selection::{self, LeadTwoTracker, PrimaryHandoff, StationaryShadow},
    trajectory_cutin::Detector,
    trajectory_cutout, Lead,
};
use indexmap::IndexMap;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Options {
    pub prefer_corner_radar: bool,
    pub enable_radar_tracks: i32,
    pub cut_in_sensitivity: i32,
    pub front_radar_measurement_delay_s: f64,
    pub corner_radar_measurement_delay_s: f64,
    pub production_live_tracks: bool,
}
impl Default for Options {
    fn default() -> Self {
        Self {
            prefer_corner_radar: false,
            enable_radar_tracks: 1,
            cut_in_sensitivity: 3,
            front_radar_measurement_delay_s: 0.,
            corner_radar_measurement_delay_s: constants::CORNER_RADAR_MEASUREMENT_DELAY_S,
            production_live_tracks: false,
        }
    }
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Input {
    pub time_s: f64,
    pub v_ego: f64,
    pub points: Vec<Point>,
    pub model: Model,
    #[serde(default)]
    pub yaw_rate_rad_s: f64,
    #[serde(default)]
    pub steering_angle_deg: f64,
    #[serde(default)]
    pub radar_to_model_time_s: f64,
}

#[derive(Clone, Default, Serialize)]
pub struct Output {
    pub lead_one: Option<Lead>,
    pub lead_two: Option<Lead>,
    pub lead_left: Option<Lead>,
    pub lead_right: Option<Lead>,
    pub leads_left: Vec<Lead>,
    pub leads_center: Vec<Lead>,
    pub leads_right: Vec<Lead>,
    pub leads_cutin: Vec<Lead>,
    pub leads_left2: Vec<Lead>,
    pub leads_right2: Vec<Lead>,
    pub lead_cutin_risk: Option<Lead>,
}

#[derive(Serialize)]
pub struct Controller<P: CutOutPredictor = Predictor> {
    pub primary_matcher: Matcher,
    pub scc_primary_fallback_matcher: Matcher,
    pub forced_scc_rejected_s: Option<f64>,
    pub _forced_scc_previous: Option<(f64, Point)>,
    pub stopping_lane_corner_tracker: crate::stationary_lane::StoppingLaneCornerTracker,
    pub in_lane_corner_tracker: crate::in_lane::InLaneCornerTracker,
    #[serde(skip)]
    pub planned_stop_tracker: crate::planned_stop::PlannedStopTracker,
    pub enable_radar_tracks: i32,
    pub front_radar_measurement_delay_s: f64,
    pub corner_radar_measurement_delay_s: f64,
    pub production_live_tracks: bool,
    pub motion_sensor: &'static str,
    pub cut_in_sensitivity: i32,
    pub trajectory_cutin: Detector,
    #[serde(serialize_with = "primary::entries")]
    pub _same_row_suppressed_until: IndexMap<selection::Identity, f64>,
    pub primary_cut_out_predictor: P,
    pub trajectory_cutout: trajectory_cutout::Tracker,
    #[serde(serialize_with = "serialize_associator")]
    pub front_kinematic_associator: Associator,
    pub lead_two_tracker: LeadTwoTracker,
    pub stationary_shadow_tracker: StationaryShadow,
    pub stationary_primary_handoff_tracker: PrimaryHandoff,
    pub scc_lead_two_tracker: scc::Tracker,
    pub lead_dynamics: dynamics::Dynamics,
    pub _stationary_vision_range_mismatch_identity: Option<Identity>,
    pub _stationary_vision_range_mismatch_since_s: Option<f64>,
    pub _moving_range_last_point: Option<Point>,
    pub _moving_range_last_time_s: Option<f64>,
    pub _stationary_range_last_point: Option<Point>,
    pub _stationary_range_last_time_s: Option<f64>,
    pub _stationary_range_anchor_time_s: Option<f64>,
    #[serde(skip)]
    pub _vision_transition_radar: Option<(f64, Point)>,
    #[serde(skip)]
    pub _vision_transition_previous: Option<(f64, Lead)>,
    #[serde(skip)]
    pub _vision_transition_since_s: f64,
    /// RadarCutInLoadShed (joongyu01): set by radard each frame while it is
    /// falling behind (`load_shed::CutInLoadShed`).
    #[serde(skip)]
    pub cutin_load_shed: bool,
}

fn serialize_associator<S: serde::Serializer>(
    value: &Associator,
    serializer: S,
) -> Result<S::Ok, S::Error> {
    #[derive(Serialize)]
    struct Snapshot<'a> {
        #[serde(serialize_with = "primary::entries")]
        _pairs: &'a IndexMap<Identity, Identity>,
    }
    Snapshot {
        _pairs: &value.pairs,
    }
    .serialize(serializer)
}

impl<P: CutOutPredictor> Controller<P> {
    pub fn new(options: Options) -> Self {
        Self {
            forced_scc_rejected_s: None,
            _forced_scc_previous: None,
            stopping_lane_corner_tracker: Default::default(),
            in_lane_corner_tracker: Default::default(),
            planned_stop_tracker: Default::default(),
            primary_matcher: Matcher::default(),
            scc_primary_fallback_matcher: Matcher::default(),
            enable_radar_tracks: options.enable_radar_tracks,
            front_radar_measurement_delay_s: crate::math::maximum(
                0.,
                options.front_radar_measurement_delay_s,
            ),
            corner_radar_measurement_delay_s: crate::math::maximum(
                0.,
                options.corner_radar_measurement_delay_s,
            ),
            production_live_tracks: options.production_live_tracks,
            motion_sensor: if options.prefer_corner_radar {
                "corner"
            } else {
                "front"
            },
            cut_in_sensitivity: options.cut_in_sensitivity.clamp(0, 5),
            trajectory_cutin: Detector::new(options.cut_in_sensitivity.clamp(0, 5)),
            _same_row_suppressed_until: IndexMap::new(),
            primary_cut_out_predictor: P::default(),
            trajectory_cutout: trajectory_cutout::Tracker::default(),
            front_kinematic_associator: Associator::default(),
            lead_two_tracker: LeadTwoTracker::default(),
            stationary_shadow_tracker: StationaryShadow::default(),
            stationary_primary_handoff_tracker: PrimaryHandoff::default(),
            scc_lead_two_tracker: scc::Tracker::default(),
            lead_dynamics: dynamics::Dynamics::default(),
            _stationary_vision_range_mismatch_identity: None,
            _stationary_vision_range_mismatch_since_s: None,
            _moving_range_last_point: None,
            _moving_range_last_time_s: None,
            _stationary_range_last_point: None,
            _stationary_range_last_time_s: None,
            _stationary_range_anchor_time_s: None,
            _vision_transition_radar: None,
            _vision_transition_previous: None,
            _vision_transition_since_s: 0.,
            cutin_load_shed: false,
        }
    }
    fn reset_motion_pipeline(&mut self) {
        self.trajectory_cutin = Detector::new(self.cut_in_sensitivity);
        self._same_row_suppressed_until.clear();
    }
    fn reset_invalid_path(&mut self) {
        self.forced_scc_rejected_s = None;
        self._forced_scc_previous = None;
        self.primary_matcher.reset();
        self.planned_stop_tracker.reset();
        self.scc_primary_fallback_matcher.reset();
        self.lead_two_tracker.reset();
        self.stationary_shadow_tracker.reset();
        self.stopping_lane_corner_tracker.reset();
        self.in_lane_corner_tracker.reset();
        self.stationary_primary_handoff_tracker.reset();
        self.scc_lead_two_tracker.reset();
        self.primary_cut_out_predictor = P::default();
        self.trajectory_cutout.reset();
        self.lead_dynamics.reset();
        self.front_kinematic_associator.reset();
        self._same_row_suppressed_until.clear();
        self.trajectory_cutin.reset();
        self.reset_vision_transition();
        self.reset_range_mismatch();
        self._moving_range_last_point = None;
        self._moving_range_last_time_s = None;
        self.reset_stationary_range();
    }
    fn points_at_model_time(&self, points: &[Point], v_ego: f64, skew: f64) -> Vec<Point> {
        if !skew.is_finite() || skew.abs() > constants::RADAR_MOTION_MAX_TIME_SKEW_S {
            return Vec::new();
        }
        points
            .iter()
            .filter(|point| point.measured)
            .map(|point| {
                let source = point.source.rsplit('.').next().unwrap_or("");
                let delay = if source.starts_with("corner") {
                    self.corner_radar_measurement_delay_s
                } else {
                    self.front_radar_measurement_delay_s
                };
                point.aligned(v_ego, skew + delay)
            })
            .collect()
    }
    fn select_motion_points(&mut self, points: &[Point]) -> Vec<Point> {
        let corners: Vec<_> = points
            .iter()
            .filter(|point| point.corner())
            .cloned()
            .collect();
        if self.motion_sensor == "front" && !corners.is_empty() {
            self.motion_sensor = "corner";
            self.reset_motion_pipeline();
            self.lead_two_tracker.reset();
            self.stationary_shadow_tracker.reset();
            self.stopping_lane_corner_tracker.reset();
            self.in_lane_corner_tracker.reset();
            self.stationary_primary_handoff_tracker.reset();
            self.scc_lead_two_tracker.reset();
        }
        if self.motion_sensor == "corner" {
            corners
        } else {
            points
                .iter()
                .filter(|point| point.source == "frontRadar")
                .cloned()
                .collect()
        }
    }
    fn radar_lead(
        &self,
        point: &Point,
        d_path: f64,
        probability: f64,
        score: f64,
    ) -> Result<Lead, crate::Error> {
        let mut lead = crate::lead::from_point(point, d_path, probability, score)?;
        lead.a_lead_tau = self.lead_dynamics.tau(point);
        Ok(lead)
    }
}

#[cfg(test)]
mod tests {
    use super::{Controller, Input, Model, Options, Point};
    use crate::{point::TrackId, selection::Identity};

    #[test]
    fn missing_path_breaks_associations_observation_age_and_cut_in_suppression() {
        let mut radar: Controller = Controller::new(Options::default());
        let point = |source: &str, d_rel| Point {
            source: source.into(),
            track_id: TrackId(7),
            d_rel,
            measured: true,
            ..Point::default()
        };
        let front = point("frontRadar", 20.);
        let corner = point("cornerLeft", 20.);
        let pair = [corner, front];
        let matches = radar.front_kinematic_associator.update(&pair);
        assert_eq!(matches.len(), 1);
        let id = pair[1].identity();
        for matcher in [
            &mut radar.primary_matcher,
            &mut radar.scc_primary_fallback_matcher,
        ] {
            matcher._observed_since_s.insert(id.clone(), 1.);
            matcher._observed_last_s.insert(id.clone(), 2.);
        }
        radar
            ._same_row_suppressed_until
            .insert(Identity("frontRadar".into(), TrackId(7), 7), 2.75);
        let empty = Input {
            time_s: 2.05,
            v_ego: 0.,
            points: vec![],
            model: Model::default(),
            yaw_rate_rad_s: 0.,
            steering_angle_deg: 0.,
            radar_to_model_time_s: 0.,
        };
        assert!(radar.update(&empty).unwrap().lead_one.is_none());
        for matcher in [&radar.primary_matcher, &radar.scc_primary_fallback_matcher] {
            assert!(matcher._observed_since_s.is_empty());
            assert!(matcher._observed_last_s.is_empty());
        }
        assert!(radar._same_row_suppressed_until.is_empty());
        // Seven metres would allow a remembered pair but cannot form a new one.
        let reused = [point("cornerLeft", 13.), point("frontRadar", 20.)];
        assert!(radar.front_kinematic_associator.update(&reused).is_empty());
        assert_eq!(radar.front_kinematic_associator.update(&pair).len(), 1);
    }
}
