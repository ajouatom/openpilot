//! Server-to-browser frames for one subscription. State and job ordering are independent.
use crate::jobs::JobSnapshot;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "camelCase")]
pub enum StateTopic {
    CarState,
    DeviceState,
    ObdData,
    RoadCameraState,
    LiveCalibration,
    UiDebug,
    SelfdriveState,
    CarrotMan,
    RadarState,
    Accelerometer,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "camelCase")]
pub struct Tire {
    pub pressure_psi: Option<f32>,
    pub temperature_c: Option<f32>,
}

/// The vehicle ahead.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct Lead {
    /// Distance in metres.
    pub d_rel: f32,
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
    },
    #[serde(rename_all = "camelCase")]
    CarrotMan {
        /// CarrotMan.leftSec, including the idle sentinel.
        countdown: i32,
    },
    #[serde(rename_all = "camelCase")]
    Radar {
        #[cfg_attr(feature = "openapi", schema(required = true))]
        lead_one: Option<Lead>,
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
    /// JSON has no NaN.
    pub fn is_finite(&self) -> bool {
        match self {
            Self::Radar { lead_one } => lead_one.as_ref().is_none_or(|lead| lead.d_rel.is_finite()),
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
        }
    }

    pub fn topic(&self) -> StateTopic {
        match self {
            Self::Car { .. } => StateTopic::CarState,
            Self::Device { .. } => StateTopic::DeviceState,
            Self::Obd { .. } => StateTopic::ObdData,
            Self::RoadCamera { .. } => StateTopic::RoadCameraState,
            Self::LiveCalibration { .. } => StateTopic::LiveCalibration,
            Self::UiDebug { .. } => StateTopic::UiDebug,
            Self::SelfdriveState { .. } => StateTopic::SelfdriveState,
            Self::CarrotMan { .. } => StateTopic::CarrotMan,
            Self::Radar { .. } => StateTopic::RadarState,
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

/// One entry of what another program may subscribe to.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct DataService {
    pub name: String,
    /// The fastest rate that is sent. The car may publish less often.
    pub max_hz: u16,
}
