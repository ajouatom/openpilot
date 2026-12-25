//! Server-to-browser frames for one subscription. State and job ordering are independent.
use crate::jobs::JobSnapshot;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "camelCase")]
pub enum StateTopic {
    CarState,
    ControlsState,
    DeviceState,
    ObdData,
    RoadCameraState,
    LiveCalibration,
    UiDebug,
    SelfdriveState,
    CarrotMan,
    ModelV2,
    RadarState,
    CarControl,
    LongitudinalPlan,
    Accelerometer,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "camelCase")]
pub struct Tire {
    pub pressure_psi: Option<f32>,
    pub temperature_c: Option<f32>,
}

/// What the car's own cluster shows. Absent on hosts that only send motion.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct Cluster {
    /// CarState.vEgoCluster in m/s, null while the car does not report it.
    pub speed_mps: Option<f32>,
    /// CarState.vCruiseCluster in km/h, null for the unset sentinels.
    pub set_speed_kph: Option<f32>,
    /// Selected forward gear, null outside of drive.
    pub gear_step: Option<u8>,
    pub left_blinker: bool,
    pub right_blinker: bool,
    pub left_blindspot: bool,
    pub right_blindspot: bool,
    pub brake_lights: bool,
    /// CarState lane code: tens for the colour (2 yellow), units for the type.
    pub left_lane_line: i16,
    pub right_lane_line: i16,
    /// The driver selected steering by lane lines. It may not be active yet.
    pub lane_mode: bool,
    /// Fuel or battery and urea levels from 0 to 1. Null for a car without one.
    pub fuel: Option<f32>,
    pub urea: Option<f32>,
    /// Tire pressure in psi: front left, front right, rear left, rear right.
    #[cfg_attr(feature = "openapi", schema(min_items = 4, max_items = 4))]
    pub tires_psi: [Option<f32>; 4],
    pub ev_active: bool,
}

/// Points in the calibrated road frame, in metres: forward, right and down.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct RoadLine {
    pub x: Vec<f32>,
    pub y: Vec<f32>,
    pub z: Vec<f32>,
}

impl RoadLine {
    pub const MAX_POINTS: usize = 40;

    fn is_valid(&self) -> bool {
        let count = self.x.len();
        count <= Self::MAX_POINTS
            && self.y.len() == count
            && self.z.len() == count
            && [&self.x, &self.y, &self.z]
                .into_iter()
                .flatten()
                .all(|v| v.is_finite())
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct VisionLead {
    pub prob: f32,
    /// Distance from the camera in metres.
    pub x: f32,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct RadarTrack {
    /// Distance ahead of the radar and offset to the left, in metres.
    pub d_rel: f32,
    pub y_rel: f32,
    /// Ground speeds in m/s.
    pub v_lead: f32,
    pub v_lat: f32,
    /// False when only the camera sees this vehicle.
    pub radar: bool,
    /// 0 is the target of the car's own cruise control. -1 is unknown.
    pub track_id: i32,
}

impl RadarTrack {
    fn is_valid(&self) -> bool {
        [self.d_rel, self.y_rel, self.v_lead, self.v_lat]
            .into_iter()
            .all(f32::is_finite)
    }
}

/// Only the fields used by the web client. Missing sensors are null, never a placeholder zero.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(untagged, deny_unknown_fields)]
pub enum Reading {
    #[serde(rename_all = "camelCase")]
    Car {
        /// Estimated speed in m/s.
        v_ego: Option<f32>,
        /// Estimated acceleration in m/s².
        a_ego: Option<f32>,
        steering_angle_deg: Option<f32>,
        /// Canonical CarState.GearShifter name, absent for unknown gears.
        gear_shifter: Option<String>,
        /// CruiseState.speed in m/s, only while cruise is enabled.
        cruise_speed_mps: Option<f32>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        cluster: Option<Cluster>,
    },
    #[serde(rename_all = "camelCase")]
    Controls {
        curvature: Option<f32>,
        /// Steering torque request from -1 to 1. Null for other controllers.
        #[serde(default)]
        lateral_output: Option<f32>,
        /// True while the lane lines, not the model path, steer the car.
        #[serde(default)]
        active_lane_line: Option<bool>,
    },
    #[serde(rename_all = "camelCase")]
    Device {
        memory_usage_percent: Option<i8>,
        free_space_percent: Option<f32>,
        cpu_temp_c: Vec<Option<f32>>,
        device_type: String,
        started: bool,
    },
    #[serde(rename_all = "camelCase")]
    Obd {
        connected: bool,
        tires: Vec<Tire>,
        batt_temp_max: Option<f32>,
        pack_voltage: Option<f32>,
        pack_power: Option<f32>,
        avail_discharge_power: Option<f32>,
        avail_charge_power: Option<f32>,
    },
    #[serde(rename_all = "camelCase")]
    RoadCamera {
        frame_id: u32,
        /// Start of frame on the boot clock, in decimal nanoseconds.
        timestamp_sof: String,
        /// End of frame on the boot clock, in decimal nanoseconds.
        timestamp_eof: String,
        /// Canonical FrameData.ImageSensor name, absent when it is unknown.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        sensor: Option<String>,
    },
    #[serde(rename_all = "camelCase")]
    LiveCalibration {
        /// True only for LiveCalibrationData.Status.calibrated.
        calibrated: bool,
        /// True for a finished calibration beyond the model's limits. Omitted otherwise.
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        out_of_range: bool,
        /// Roll, pitch and yaw in radians.
        #[cfg_attr(feature = "openapi", schema(min_items = 3, max_items = 3))]
        rpy_calib: [f32; 3],
    },
    UiDebug {
        /// Actual onroad GUI recording state, independent of command acceptance.
        recording: bool,
    },
    #[serde(rename_all = "camelCase")]
    SelfdriveState {
        /// CarControl.HUDControl.AudibleAlert ordinal.
        alert: u16,
        enabled: bool,
        /// Collector-local count of MAIN long presses. Baseline on subscription.
        prompt_sequence: u32,
        /// Following distance step from 1 to 4.
        #[serde(default)]
        gap: Option<u8>,
    },
    #[serde(rename_all = "camelCase")]
    CarrotMan {
        /// CarrotMan.leftSec, including the idle sentinel.
        countdown: i32,
        /// The camera limit ahead, otherwise the limit of the current road.
        #[serde(default)]
        speed_limit_kph: Option<i32>,
        /// Speed that Carrot asks for, and the short name of what asked.
        #[serde(default)]
        desired_speed_kph: Option<i32>,
        #[serde(default)]
        desired_source: Option<String>,
        /// 1 red, 2 green, 0 none.
        #[serde(default)]
        traffic_light: u8,
    },
    /// The driving model's road for one camera frame.
    #[serde(rename_all = "camelCase")]
    Model {
        frame_id: u32,
        path: RoadLine,
        /// Far left, left, right and far right.
        lane_lines: Vec<RoadLine>,
        lane_line_probs: Vec<f32>,
        road_edges: Vec<RoadLine>,
        road_edge_stds: Vec<f32>,
        #[cfg_attr(feature = "openapi", schema(required = true))]
        lead: Option<VisionLead>,
    },
    #[serde(rename_all = "camelCase")]
    Radar {
        #[cfg_attr(feature = "openapi", schema(required = true))]
        lead_one: Option<RadarTrack>,
        #[cfg_attr(feature = "openapi", schema(required = true))]
        lead_two: Option<RadarTrack>,
        /// Vehicles in this and the next lanes, nearest first.
        tracks: Vec<RadarTrack>,
    },
    #[serde(rename_all = "camelCase")]
    CarControl { lat_active: bool, long_active: bool },
    #[serde(rename_all = "camelCase")]
    Plan {
        /// 1 eco, 2 safe, 3 normal, 4 sport.
        #[cfg_attr(feature = "openapi", schema(required = true))]
        driving_mode: Option<u8>,
        /// 1 red, 2 green, 0 none.
        traffic_light: u8,
        /// Eco target above the set speed in km/h.
        #[cfg_attr(feature = "openapi", schema(required = true))]
        cruise_target_kph: Option<f32>,
    },
    /// How the device leans. Averaged over about 100 ms.
    Accelerometer {
        /// Specific force forward, right and down of the device, in m/s².
        #[cfg_attr(feature = "openapi", schema(min_items = 3, max_items = 3))]
        acceleration: [f32; 3],
        /// Largest change of one axis within the average.
        shake: f32,
    },
}

impl Reading {
    pub const MAX_TRACKS: usize = 24;

    /// A road or radar sample that the browser can draw. JSON has no NaN.
    pub fn is_drawable(&self) -> bool {
        match self {
            Self::Model {
                path,
                lane_lines,
                lane_line_probs,
                road_edges,
                road_edge_stds,
                lead,
                ..
            } => {
                lane_lines.len() <= 4
                    && lane_lines.len() == lane_line_probs.len()
                    && road_edges.len() <= 2
                    && road_edges.len() == road_edge_stds.len()
                    && path.is_valid()
                    && lane_lines.iter().chain(road_edges).all(RoadLine::is_valid)
                    && lane_line_probs
                        .iter()
                        .chain(road_edge_stds)
                        .all(|v| v.is_finite())
                    && lead
                        .as_ref()
                        .is_none_or(|v| v.prob.is_finite() && v.x.is_finite())
            }
            Self::Radar {
                lead_one,
                lead_two,
                tracks,
            } => {
                tracks.len() <= Self::MAX_TRACKS
                    && lead_one
                        .iter()
                        .chain(lead_two)
                        .chain(tracks)
                        .all(RadarTrack::is_valid)
            }
            Self::Accelerometer {
                acceleration,
                shake,
            } => acceleration.iter().chain([shake]).all(|v| v.is_finite()),
            _ => true,
        }
    }

    /// Older collectors only reported the speed.
    pub fn speed_only(speed: f32) -> Self {
        Self::Car {
            v_ego: Some(speed),
            a_ego: None,
            steering_angle_deg: None,
            gear_shifter: None,
            cruise_speed_mps: None,
            cluster: None,
        }
    }

    pub fn topic(&self) -> StateTopic {
        match self {
            Self::Car { .. } => StateTopic::CarState,
            Self::Controls { .. } => StateTopic::ControlsState,
            Self::Device { .. } => StateTopic::DeviceState,
            Self::Obd { .. } => StateTopic::ObdData,
            Self::RoadCamera { .. } => StateTopic::RoadCameraState,
            Self::LiveCalibration { .. } => StateTopic::LiveCalibration,
            Self::UiDebug { .. } => StateTopic::UiDebug,
            Self::SelfdriveState { .. } => StateTopic::SelfdriveState,
            Self::CarrotMan { .. } => StateTopic::CarrotMan,
            Self::Model { .. } => StateTopic::ModelV2,
            Self::Radar { .. } => StateTopic::RadarState,
            Self::CarControl { .. } => StateTopic::CarControl,
            Self::Plan { .. } => StateTopic::LongitudinalPlan,
            Self::Accelerometer { .. } => StateTopic::Accelerometer,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct StateSample {
    pub topic: StateTopic,
    /// Source boot time, decimal nanoseconds without JS rounding.
    pub source_monotonic_time: String,
    pub received_monotonic_ms: u64,
    pub age_ms: u64,
    pub ttl_ms: u64,
    pub valid: bool,
    pub stale: bool,
    /// Only on stale selfdriveState when the host confirms loss while enabled.
    /// Deadline in the same sample-age clock as age_ms. The payload stays null.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub warning_until_age_ms: Option<u64>,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub payload: Option<Reading>,
}

#[derive(Debug, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum StreamFrame {
    Hello {
        protocol_version: u16,
        server_build_id: String,
        stream_epoch: String,
        supported_features: Vec<String>,
    },
    /// Replaces all previous state. Topics with no sample are absent.
    Snapshot {
        stream_epoch: String,
        seq: u64,
        states: Vec<StateSample>,
        cursor: u64,
        #[cfg_attr(feature = "openapi", schema(required = true))]
        jobs: Option<JobSnapshot>,
    },
    State {
        stream_epoch: String,
        seq: u64,
        states: Vec<StateSample>,
    },
    Event {
        stream_epoch: String,
        topic: String,
        event_id: String,
        cursor: u64,
        payload: JobSnapshot,
    },
    /// The cursor is the last event sent. Discard local data until the next snapshot.
    Gap { stream_epoch: String, cursor: u64 },
}
