mod error;
pub use error::Error;
mod alert_snapshot;
mod calibration_events;
pub mod car_frame;
pub mod config;
mod diagnostics;
pub mod effects;
mod health_events;
mod impact;
mod initialization;
mod lane_notice;
mod motion_events;
pub mod native_effects;
pub mod param_conversion;
mod publication;
mod radar_warning;
mod sampling;
mod silent_start;
pub mod snapshot;
mod startup_events;
mod steering_notice;
mod subscriptions;
mod tesla_blindspot;
mod user_events;
pub mod views;

use crate::{
    alerts::AlertManager,
    car_specific::CarSpecificEvents,
    cutin::{Gate, Tracker},
    events::Events,
    helpers::{ExcessiveActuationCheck, Pose, PoseCalibrator},
    state::StateMachine,
};
use car_frame::CarFrame;
use config::{Config, Mode};
use effects::{Effects, Personality, Publications};
use openpilot_cereal::log_capnp::onroad_event::EventName;
use openpilot_messaging::state::State;
use serde::Serialize;
use std::collections::BTreeSet;

pub const BASE_TOPICS: &[&str] = &[
    "deviceState",
    "pandaStates",
    "peripheralState",
    "modelV2",
    "liveCalibration",
    "carOutput",
    "driverMonitoringState",
    "longitudinalPlan",
    "livePose",
    "managerState",
    "liveParameters",
    "radarState",
    "liveTracks",
    "liveTorqueParameters",
    "carrotMan",
    "controlsState",
    "carControl",
    "driverAssistance",
    "alertDebug",
    "userBookmark",
    "audioFeedback",
];

#[derive(Serialize)]
pub struct Controller {
    pub(crate) config: Config,
    pub(crate) mode: Mode,
    pub(crate) car_events: CarSpecificEvents,
    pub(crate) pose_calibrator: PoseCalibrator,
    pub(crate) calibrated_pose: Option<Pose>,
    pub(crate) excessive_actuation_check: ExcessiveActuationCheck,
    pub(crate) excessive_actuation: bool,
    #[serde(skip)]
    pub(crate) events: Events,
    #[serde(skip)]
    pub(crate) alerts: AlertManager,
    #[serde(skip)]
    pub(crate) previous: CarFrame,
    pub(crate) impact: Option<openpilot_impact_dashcam::ImpactDashcam>,
    pub(crate) impact_detector: crate::impact_detector::ImpactDetector,
    pub(crate) radar_warning: crate::radar_only_warning::Warning,
    #[serde(skip)]
    steering_notice: steering_notice::Notice,
    #[serde(skip)]
    tesla_blindspot: Option<(tesla_blindspot::Mode, bool)>,
    /// Ticks in a row the wheel stayed away from the sent angle.
    #[serde(skip)]
    steering_apart: u32,
    /// Ticks since the car refused the steering that ran without cruise.
    #[serde(skip)]
    steering_refused: Option<u32>,
    pub(crate) initialized: bool,
    pub(crate) enabled: bool,
    pub(crate) active: bool,
    pub(crate) mismatch_counter: u64,
    pub(crate) cruise_mismatch_counter: u64,
    pub(crate) last_steering_pressed_frame: i64,
    pub(crate) distance_traveled: f64,
    pub(crate) last_functional_fan_frame: i64,
    #[serde(skip)]
    pub(crate) events_previous: Vec<EventName>,
    pub(crate) logged_comm_issue: Option<diagnostics::Issues>,
    pub(crate) not_running_previous: Option<BTreeSet<String>>,
    pub(crate) manager_frame: i64,
    pub(crate) not_running_cache: BTreeSet<String>,
    pub(crate) experimental_mode: bool,
    pub(crate) personality: Personality,
    pub(crate) recalibrating_seen: bool,
    pub(crate) dm_lockout_set: bool,
    #[serde(skip)]
    pub(crate) cutin_tracker: Tracker,
    #[serde(skip)]
    pub(crate) cutin_gate: Gate,
    pub(crate) dm_uncertain_alerted: bool,
    pub(crate) dm_disabled_previous: bool,
    pub(crate) update_reboot_alerted: bool,
    pub(crate) nnff_alerted: bool,
    pub(crate) system_ready_alerted: bool,
    pub(crate) system_ready_since: Option<i64>,
    pub(crate) model_startup_complete: bool,
    #[serde(skip)]
    pub(crate) model_starting_current: bool,
    /// The driver has been told that the model is silent, since it fell silent.
    #[serde(skip)]
    model_silence_told: bool,
    pub(crate) car_state_time_s: f64,
    pub(crate) big_model_loading: bool,
    pub(crate) big_model_active: bool,
    pub(crate) big_model_ready_time: f64,
    pub(crate) state_machine: StateMachine,
    pub(crate) atc_type_previous: String,
    /// carrot 563bcf440: the previous modelV2 lane-change state, `None` while
    /// modelV2 is dead or invalid.
    #[serde(skip)]
    pub(crate) atc_lane_state_previous: Option<openpilot_cereal::log_capnp::LaneChangeState>,
    pub(crate) atc_turn_start: u64,
    #[serde(skip)]
    pub(crate) atc_turn_direction: openpilot_cereal::log_capnp::LaneChangeDirection,
    #[serde(skip)]
    pub(crate) vehicle_faults: crate::vehicle_faults::VehicleFaultMonitor,
    pub(crate) ignored_processes: BTreeSet<String>,
    #[serde(skip)]
    pub(crate) startup_event: Option<EventName>,
    pub(crate) gps_service: String,
    pub(crate) camera_packets: Vec<String>,
    pub(crate) is_metric: bool,
    pub(crate) is_ldw_enabled: bool,
    pub(crate) disable_dm: i32,
    pub(crate) use_wide_camera: bool,
    #[serde(skip)]
    pub(crate) language: openpilot_ui_framework::multilang::Multilang,
    #[serde(skip)]
    pub(crate) runtime_settings: Option<crate::runtime::settings::SharedSettings>,
}

impl Controller {
    pub fn observe_car_state_timestamp(&mut self, timestamp: u64) {
        self.car_state_time_s = timestamp as f64 * 1e-9;
    }
    pub fn previous_bytes(&self) -> &[u8] {
        &self.previous.bytes
    }
    pub fn params_cycle(&mut self, effects: &mut impl Effects) -> Result<(), Error> {
        self.is_metric = effects.boolean("IsMetric")?;
        self.experimental_mode =
            effects.boolean("ExperimentalMode")? && self.config.car.openpilot_longitudinal_control;
        self.personality = effects.personality()?;
        Ok(())
    }

    pub fn step(
        &mut self,
        input: (&CarFrame, &mut State, bool),
        effects: &mut impl Effects,
        publications: &mut impl Publications,
    ) -> Result<(), Error> {
        let car = input.0;
        self.process_frame(input, effects, publications)?;
        self.previous = CarFrame::read(car.bytes.clone())?;
        Ok(())
    }

    // The native loop owns this validated frame. Move it into history only
    // after publication so pedal and button edges still compare two frames.
    pub(crate) fn step_owned(
        &mut self,
        input: (CarFrame, &mut State, bool),
        effects: &mut impl Effects,
        publications: &mut impl Publications,
    ) -> Result<(), Error> {
        let (mut car, state, lagging) = input;
        self.process_frame((&car, state, lagging), effects, publications)?;
        car.timestamp = None;
        self.previous = car;
        Ok(())
    }

    fn process_frame(
        &mut self,
        input: (&CarFrame, &mut State, bool),
        effects: &mut impl Effects,
        publications: &mut impl Publications,
    ) -> Result<(), Error> {
        let (car, state, lagging) = input;
        if let Some(timestamp) = car.timestamp {
            self.observe_car_state_timestamp(timestamp);
        }
        let cs = car.state()?;
        self.data_sample(cs, state, effects)?;
        self.update_impact(cs, state, effects)?;
        self.update_events(cs, state, lagging, effects)?;
        if let Some(impact) = &self.impact {
            if impact.pending {
                self.events.add(EventName::ImpactDetected, false);
            }
            if impact.committed {
                self.events.add(EventName::ImpactDashcamReboot, false);
            }
        }
        if !self.config.passive && self.initialized {
            let events = &self.events;
            let categories = events
                .names()
                .iter()
                .flat_map(|event| events.categories(*event).map(|item| item.category));
            let flags = self.state_machine.update_iter(categories);
            self.enabled = flags.enabled;
            self.active = flags.active;
        }
        self.update_alerts(cs, state, effects)?;
        self.update_system_ready_alert(cs, state, effects)?;
        self.update_nnff_alert(cs, state, effects)?;
        self.update_steering_notice(car, cs, state, effects);
        self.publish(state, effects, publications)
    }
}
