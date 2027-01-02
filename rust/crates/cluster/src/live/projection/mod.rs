mod car;
mod change;
mod lanes;
mod model;
mod plan;
mod points;
mod radar;
mod risk;
mod trip;
mod value;
mod vehicle;

use super::Error;
use crate::models::{ClusterUiState, DetectedVehicle};
use capnp::dynamic_value::Reader;
pub(crate) use change::animate;
pub use lanes::Snapshot as LaneSnapshot;
use num_traits::ToPrimitive;
use openpilot_cereal::log_capnp::event;
pub(crate) use value::Data;

pub struct Projection {
    pub state: ClusterUiState,
    pub(crate) selfdrive_enabled: Option<bool>,
    controls_enabled: Option<bool>,
    v_ego_cluster_seen: bool,
    nav_limit: Option<i64>,
    nav_time: f64,
    controls_curvature: Option<f64>,
    model_curvature: Option<f64>,
    wheelbase: f64,
    steer_ratio: f64,
    trip: trip::Tracker,
    lanes: lanes::Lanes,
    change: change::Change,
    model_detections: Vec<DetectedVehicle>,
    model_detection_time: f64,
    radar: radar::Radar,
}

impl Default for Projection {
    fn default() -> Self {
        Self {
            state: ClusterUiState::default(),
            selfdrive_enabled: None,
            controls_enabled: None,
            v_ego_cluster_seen: false,
            nav_limit: None,
            nav_time: -999.0,
            controls_curvature: None,
            model_curvature: None,
            wheelbase: 2.7,
            steer_ratio: 15.0,
            trip: trip::Tracker::default(),
            lanes: lanes::Lanes::default(),
            change: change::Change::default(),
            model_detections: Vec::new(),
            model_detection_time: -999.0,
            radar: radar::Radar::default(),
        }
    }
}

impl Projection {
    pub(crate) fn set_front_radar_only(&mut self, enabled: bool) {
        self.radar.front_only = enabled;
    }
    pub(crate) fn replay_front_only(&self) -> bool {
        self.radar.front_only
    }
    pub(crate) fn observe_replay_raw_corner(&mut self) {
        self.radar.corner_seen = true;
    }
    pub(crate) fn observe_replay_corner(
        &mut self,
        address: u32,
        detections: Vec<DetectedVehicle>,
        time: f64,
    ) {
        let index = usize::from(address == 0x1ea);
        self.radar.can_detections[index] = detections;
        self.radar.can_time[index] = time;
    }
    #[must_use]
    pub fn recorded_cutin_debug(&self) -> &str {
        &self.radar.debug_text
    }
    #[must_use]
    pub fn replay_geometry(&self) -> (LaneSnapshot, f64) {
        (
            self.lanes.snapshot(self.state.lane_width_m),
            self.change.recenter_start,
        )
    }
    pub fn set_onroad(&mut self, onroad: bool) {
        self.trip.set_onroad(onroad);
    }
    /// # Errors
    /// Returns malformed Cereal service or timestamp conversion errors.
    pub fn apply(&mut self, event: event::Reader<'_>) -> Result<(), Error> {
        let Reader::Struct(root) = event.into() else {
            unreachable!()
        };
        let Some(field) = root.which()? else {
            return Ok(());
        };
        let name = field
            .get_proto()
            .get_name()?
            .to_str()
            .map_err(|error| capnp::Error::failed(error.to_string()))?;
        let time = event.get_log_mono_time().to_f64().ok_or(Error::Clock)? / 1e9;
        self.apply_data(name, root.get(field)?, time, event.get_valid());
        Ok(())
    }
    pub fn apply_data(&mut self, name: &str, data: Reader<'_>, time: f64, valid: bool) {
        let value = Data(data);
        match name {
            "modelV2" => self.model(value, time),
            "drivingModelData" => self.driving_model(value),
            "controlsState" => self.controls(value),
            "selfdriveState" => {
                self.selfdrive(value);
                self.radar.sound(value, time);
            }
            "radarState" => self.radar.update(value, time, self.state.speed_kph),
            "liveTracks" => self.radar.tracks(value, time, self.state.speed_kph),
            "carControl" => self.state.lfa_active = value.field("latActive").boolean(),
            "longitudinalPlan" => self.longitudinal(value, valid),
            "lateralPlan" => self.lateral(value),
            "cameraOdometry" => self.odometry(value, valid),
            "liveCalibration" => self.calibration(value, valid),
            "deviceState" => self.device(value),
            "roadCameraState" => {
                self.state.camera_sensor = value
                    .field("sensor")
                    .text()
                    .map(|text| text.trim().to_lowercase());
            }
            "carParams" => self.car_params(value),
            "navInstruction" | "navInstructionCarrot" => self.navigation(value, time),
            "worldViewState" => {
                self.state.worldview_connected = value.flag("connected", false);
                self.state.worldview_align =
                    u8::try_from(value.field("alignState").int().unwrap_or(2)).unwrap_or(2);
                self.state.worldview_flash_state =
                    u8::try_from(value.field("flashState").int().unwrap_or(0)).unwrap_or(0);
                self.state.worldview_n_lanes =
                    u8::try_from(value.field("nLanes").int().unwrap_or(0)).unwrap_or(0);
                self.state.worldview_n_agents =
                    u8::try_from(value.field("nAgents").int().unwrap_or(0)).unwrap_or(0);
            }
            "worldViewPlan" => {
                let ok = valid && value.flag("valid", false);
                self.state.worldview_active = ok
                    && (value.flag("activeLat", false)
                        || value.flag("activeLon", false)
                        || value.flag("activeLaneChange", false));
                self.state.worldview_intent =
                    u8::try_from(value.field("intent").int().unwrap_or(0)).unwrap_or(0);
                self.state.worldview_stop_reason =
                    u8::try_from(value.field("stopReason").int().unwrap_or(0)).unwrap_or(0);
                self.state.worldview_infer_ms =
                    value.field("inferUs").float().unwrap_or(0.0) / 1000.0;
                self.state.worldview_traj_x = value.field("trajX").numbers(16, -20.0, 220.0);
                self.state.worldview_traj_y = value.field("trajY").numbers(16, -40.0, 40.0);
            }
            "nooAux" => {
                if valid {
                    self.state.noo_light =
                        u8::try_from(value.field("light").int().unwrap_or(0)).unwrap_or(0);
                    self.state.noo_left_arrow =
                        value.field("leftArrowProb").float().unwrap_or(0.0) >= 0.5;
                    self.state.noo_stop_line_m = value
                        .field("stopLineDistance")
                        .float()
                        .filter(|&d| d > 0.5 && d < 120.0);
                    let cw_prob = value.field("crosswalkProb").float().unwrap_or(0.0);
                    self.state.noo_crosswalk_m = if cw_prob >= 0.45 {
                        value
                            .field("crosswalkDistance")
                            .float()
                            .filter(|&d| d > 0.5 && d < 120.0)
                    } else {
                        None
                    };
                    self.state.noo_left_line =
                        u8::try_from(value.field("leftLine").int().unwrap_or(0)).unwrap_or(0);
                    self.state.noo_right_line =
                        u8::try_from(value.field("rightLine").int().unwrap_or(0)).unwrap_or(0);
                }
            }
            _ => (),
        }
    }
}
