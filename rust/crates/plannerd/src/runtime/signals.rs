//! Fresh observer inputs acquired at final Carrot owner phases.
use super::{views::Views, Output};
use crate::{
    carrot::{PrepareRead, SignalSource, StartRead},
    model::Model,
    platform::Clock,
    signal::{
        context::Context as GeometryInput,
        geometry::Geometry,
        prepare,
        priority::Candidate,
        road_policy::{MotorwayContinuity, RoadPolicy},
        transport::{self, Mode, ModeCache, Reader, Service, VehicleContext},
    },
    Error,
};
use openpilot_cereal::{
    car_capnp::car_state::GearShifter,
    log_capnp::{self, event},
};
use openpilot_messaging::{
    runtime::SubMaster,
    state::{Options, State},
};
use openpilot_params::Params;
use std::{path::PathBuf, time::Duration};
/// Owned signal inputs for an embedded planner or isolated replay. Production
/// construction retains canonical Params, observation paths and subscriptions.
pub struct Inputs {
    pub params: Params,
    pub start: PathBuf,
    pub prepare: PathBuf,
    pub geometry: Option<SubMaster>,
}
pub struct RuntimeSignals {
    motorway: MotorwayContinuity,
    junction_probe: Option<prepare::Prepare>,
    mode: ModeCache,
    params: Option<Params>,
    start: Reader,
    start_path: PathBuf,
    prepare: Reader,
    prepare_path: PathBuf,
    prepare_mode: Option<Mode>,
    mode_since: f64,
    extra: Option<SubMaster>,
    last_start: Option<serde_json::Value>,
    last_start_log: f64,
    last_prepare: Option<serde_json::Value>,
}
impl RuntimeSignals {
    pub fn new_at(mode: Mode, now: f64) -> Self {
        Self {
            motorway: MotorwayContinuity::default(),
            junction_probe: None,
            mode: ModeCache::primed(mode, now),
            params: None,
            start: Reader::new(mode.enabled()),
            start_path: transport::START_PATH.into(),
            prepare: Reader::new(mode.enabled()),
            prepare_path: transport::PREPARE_PATH.into(),
            prepare_mode: None,
            mode_since: f64::NEG_INFINITY,
            extra: None,
            last_start: None,
            last_start_log: -1.,
            last_prepare: None,
        }
    }
    pub fn with_inputs(mut self, inputs: Inputs) -> Self {
        self.params = Some(inputs.params);
        self.start_path = inputs.start;
        self.prepare_path = inputs.prepare;
        self.extra = inputs.geometry;
        self
    }
    fn mode(&mut self, now: f64) -> Result<Mode, Error> {
        self.ensure_params()?;
        let params = self
            .params
            .as_ref()
            .ok_or(Error::Contract("missing signal params"))?;
        Ok(current_mode(&mut self.mode, params, now))
    }
    fn ensure_params(&mut self) -> Result<(), Error> {
        if self.params.is_none() {
            self.params = Some(Params::for_runtime()?);
        }
        Ok(())
    }
}
fn current_mode(cache: &mut ModeCache, params: &Params, now: f64) -> Mode {
    cache.read(now, || {
        params.get("SignalAssistMode").map(|bytes| {
            crate::native_parameters::integer(bytes.as_deref().unwrap_or_default())
                .map(i64::from)
                .unwrap_or(0)
        })
    })
}
fn service(state: &State, name: &str) -> Service {
    state.topic(name).map_or(Service::default(), |t| Service {
        seen: t.seen,
        valid: t.valid,
        alive: t.alive,
        receive_time: t.receive_time,
    })
}
fn vehicle(views: &Views<'_>) -> Result<VehicleContext, Error> {
    Ok(VehicleContext {
        services: [
            "carState",
            "modelV2",
            "radarState",
            "selfdriveState",
            "carControl",
        ]
        .map(|s| service(views.0, s)),
        can_valid: views.car()?.get_can_valid(),
        selfdrive_enabled: views.selfdrive()?.get_enabled(),
        longitudinal_active: views.control()?.get_long_active(),
        drive: views.car()?.get_gear_shifter()? == GearShifter::Drive,
    })
}
fn suspended(
    views: &Views<'_>,
    now: f64,
    motorway: &mut MotorwayContinuity,
    mut traffic_control: bool,
) -> Result<bool, Error> {
    let status = service(views.0, "carrotNavi");
    // joongyu01: carState.naviMotorway (the fresh stock HDA road class)
    // decides when carrotNavi cannot say.
    let car = views.car().ok();
    let link = car.map_or(u8::MAX, |car| car.get_vehicle_navi_link_class());
    let stock = RoadPolicy {
        car_state: service(views.0, "carState"),
        can_valid: car.is_some_and(|car| car.get_can_valid() && !car.get_can_timeout()),
        hda_motorway: car.is_some_and(|car| car.get_navi_motorway()),
        ..RoadPolicy::default()
    };
    // Exit/fork notices (3, 4) and toll instructions are not intersections.
    traffic_control |= car.is_some_and(|car| {
        matches!(car.get_vehicle_navi_turn_info(), 1 | 2 | 7 | 10)
            && car.get_vehicle_navi_turn_distance() >= 0.
    });
    if service(views.0, "carrotMan").fresh(now, 1.) {
        if let Ok(nav) = views.navigation() {
            traffic_control |= matches!(nav.get_traffic_state(), 1..=3)
                || (matches!(nav.get_x_turn_info(), 1 | 2 | 7 | 10)
                    && nav.get_x_dist_to_turn() >= 0);
        }
    }
    if !status.fresh(now, 2.) {
        return Ok(motorway.suspended(&stock, link, now, traffic_control));
    }
    let event = views.0.topic("carrotNavi")?.event()?;
    let navi = match event.which()? {
        event::CarrotNavi(value) => value?,
        _ => return Ok(motorway.suspended(&stock, link, now, traffic_control)),
    };
    let lane = navi.get_lane_current()?;
    let lane_meta = lane.get_meta()?;
    let navigation = navi.get_navigation_status()?;
    let road = RoadPolicy {
        service: status,
        schema_version: navi.get_schema_version(),
        connected: navi.get_connected(),
        session_id: navi.get_session_id()?.to_str()?,
        navigation_present: navigation.get_meta()?.get_present(),
        off_route: navigation.get_off_route(),
        lane_present: lane_meta.get_present(),
        road_category_valid: lane.get_road_category_valid(),
        road_category: u8::try_from(lane.get_road_category()).unwrap_or(u8::MAX),
        received_mono_ns: lane_meta.get_received_mono_time_nanos(),
        ..stock
    };
    if road.schema_version == 1
        && road.connected
        && !road.session_id.is_empty()
        && !(road.navigation_present && road.off_route)
        && status.fresh(now, 1.)
    {
        let signal = navi.get_traffic_signal()?;
        let meta = signal.get_meta()?;
        let stamp = meta.get_received_mono_time_nanos();
        traffic_control |= meta.get_present()
            && stamp > 0
            && (0. ..1.).contains(&(now - stamp as f64 * 1e-9))
            && signal.get_visible()
            && signal.get_distance_m() >= 0
            && (signal.get_red_valid() || signal.get_green_valid() || signal.get_left_valid());
    }
    Ok(motorway.suspended(&road, link, now, traffic_control))
}
#[derive(Default)]
struct ModelGeometry(Option<Geometry>);
impl prepare::Geometry for ModelGeometry {
    fn range(&mut self, bounds: [f64; 4], night: bool) -> Option<[f64; 2]> {
        let g = self.0.as_ref()?;
        if night {
            g.night_support(bounds)
        } else {
            g.housing_range(bounds, 3.5)
        }
    }
    fn alignment(&mut self, candidate: &Candidate) -> Option<[f64; 2]> {
        self.0
            .as_ref()?
            .alignment(candidate.bounds, candidate.distance)
    }
    fn night(&self) -> bool {
        self.0.is_some()
    }
}
pub struct Source<'a, 's, C: Clock, O: Output> {
    runtime: &'a mut RuntimeSignals,
    views: &'a Views<'s>,
    model: &'a Model,
    clock: &'a C,
    output: &'a mut O,
    geometry: ModelGeometry,
    traffic_control: bool,
}
impl<'a, 's, C: Clock, O: Output> Source<'a, 's, C, O> {
    pub fn new(
        runtime: &'a mut RuntimeSignals,
        views: &'a Views<'s>,
        model: &'a Model,
        clock: &'a C,
        output: &'a mut O,
        traffic_control: bool,
    ) -> Self {
        Self {
            runtime,
            views,
            model,
            clock,
            output,
            geometry: ModelGeometry::default(),
            traffic_control,
        }
    }
}
fn geometry(
    extra: &State,
    views: &Views<'_>,
    now: f64,
) -> Result<Option<crate::signal::context::GeometryContext>, Error> {
    let e = extra.topic("liveCalibration")?.event()?;
    let calibration = match e.which()? {
        event::LiveCalibration(v) => v?,
        _ => return Ok(None),
    };
    let e = extra.topic("roadCameraState")?.event()?;
    let camera = match e.which()? {
        event::RoadCameraState(v) => v?,
        _ => return Ok(None),
    };
    let e = extra.topic("deviceState")?.event()?;
    let device = match e.which()? {
        event::DeviceState(v) => v?,
        _ => return Ok(None),
    };
    let pose = views.pose()?;
    let angular = pose.get_angular_velocity_device()?;
    let device_type = match device.get_device_type()? {
        log_capnp::init_data::DeviceType::Tici => "tici",
        log_capnp::init_data::DeviceType::Tizi => "tizi",
        log_capnp::init_data::DeviceType::Mici => "mici",
        _ => "unsupported",
    };
    let sensor = match camera.get_sensor()? {
        log_capnp::frame_data::ImageSensor::Os04c10 => "os04c10",
        log_capnp::frame_data::ImageSensor::Ar0231 => "ar0231",
        log_capnp::frame_data::ImageSensor::Ox03c10 => "ox03c10",
        _ => "unsupported",
    };
    Ok(GeometryInput {
        calibration: service(extra, "liveCalibration"),
        camera: service(extra, "roadCameraState"),
        device: service(extra, "deviceState"),
        pose: service(views.0, "livePose"),
        calibrated: calibration.get_cal_status()?
            == log_capnp::live_calibration_data::Status::Calibrated,
        device_type: device_type.into(),
        sensor: sensor.into(),
        rpy: calibration.get_rpy_calib()?.iter().map(f64::from).collect(),
        pose_timestamp_ns: pose.get_timestamp(),
        inputs_ok: pose.get_inputs_o_k(),
        posenet_ok: pose.get_posenet_o_k(),
        sensors_ok: pose.get_sensors_o_k(),
        angular_valid: angular.get_valid(),
        orientation_valid: pose.get_orientation_n_e_d()?.get_valid(),
        angular: vec![
            f64::from(angular.get_x()),
            f64::from(angular.get_y()),
            f64::from(angular.get_z()),
        ],
        angular_std: vec![
            f64::from(angular.get_x_std()),
            f64::from(angular.get_y_std()),
            f64::from(angular.get_z_std()),
        ],
    }
    .geometry(now))
}
impl<C: Clock, O: Output> SignalSource for Source<'_, '_, C, O> {
    fn policy(&mut self) -> Result<bool, Error> {
        let motorway = &mut self.runtime.motorway;
        let traffic_control = self.traffic_control
            || self
                .runtime
                .junction_probe
                .as_ref()
                .is_some_and(prepare::Prepare::confirmed);
        let paused = suspended(
            self.views,
            self.clock.monotonic(),
            motorway,
            traffic_control,
        )
        .unwrap_or_else(|_| {
            *motorway = MotorwayContinuity::default();
            false
        });
        if !motorway.extending() {
            self.runtime.junction_probe = None;
        }
        Ok(paused)
    }
    fn start(&mut self) -> Result<StartRead, Error> {
        let now = self.clock.monotonic();
        self.runtime.ensure_params()?;
        let params = self
            .runtime
            .params
            .as_ref()
            .ok_or(Error::Contract("missing signal params"))?;
        let cache = &mut self.runtime.mode;
        let vehicle = vehicle(self.views)?;
        let (observation, context) = self.runtime.start.read(
            now,
            || current_mode(cache, params, self.clock.monotonic()).enabled(),
            &self.runtime.start_path,
            &vehicle,
        );
        #[cfg(feature = "signal-validation")]
        self.output.event(
            "signalStartAcquisition",
            serde_json::json!({
                "context":context,"observation":observation,"reader":self.runtime.start.snapshot(),
                "services":validation_services(self.views.0),
            }),
        )?;
        Ok(StartRead {
            context,
            observation,
        })
    }
    fn prepare(&mut self) -> Result<PrepareRead<'_>, Error> {
        let now = self.clock.monotonic();
        self.runtime.ensure_params()?;
        let params = self
            .runtime
            .params
            .as_ref()
            .ok_or(Error::Contract("missing signal params"))?;
        let cache = &mut self.runtime.mode;
        let vehicle = vehicle(self.views)?;
        let (mut observation, mut context) = self.runtime.prepare.read(
            now,
            || current_mode(cache, params, self.clock.monotonic()).enabled(),
            &self.runtime.prepare_path,
            &vehicle,
        );
        let mode = self.runtime.mode(self.clock.monotonic())?;
        let mode_changed = self.runtime.prepare_mode != Some(mode);
        if mode_changed {
            self.runtime.prepare_mode = Some(mode);
            self.runtime.mode_since = context.now;
        }
        if observation
            .as_ref()
            .and_then(|v| v.get("timestamp"))
            .and_then(transport::numeric)
            .is_none_or(|t| t < self.runtime.mode_since)
        {
            observation = None;
        }
        let mut turning = true;
        let mut yaw = None;
        let mut rate_uncertain = true;
        if self.runtime.prepare.enabled() {
            if self.runtime.extra.is_none() {
                self.runtime.extra = Some(SubMaster::for_runtime(
                    &["liveCalibration", "roadCameraState", "deviceState"],
                    Options::default(),
                )?);
            }
            let extra = self
                .runtime
                .extra
                .as_mut()
                .ok_or(Error::Contract("missing signal geometry subscriber"))?;
            extra.update(Duration::ZERO)?;
            context.now = self.clock.monotonic();
            context.valid =
                context.valid && vehicle.services.iter().all(|s| s.fresh(context.now, 0.25));
            let current = geometry(&extra.state, self.views, context.now)
                .ok()
                .flatten();
            if let Some(g) = current {
                turning = g.turning;
                yaw = g.yaw.is_finite().then_some(g.yaw);
                rate_uncertain = g.rate_uncertain;
                self.geometry.0 = Some(Geometry {
                    focal: g.focal,
                    rpy: g.rpy,
                    edges: self.model.road_edges.clone(),
                    edge_stds: self.model.road_edge_stds.clone(),
                    lanes: self.model.lane_lines.clone(),
                    lane_probs: self.model.lane_line_probs.clone(),
                    lane_stds: self.model.lane_line_stds.clone(),
                });
            } else {
                context.valid = false;
            }
        } else {
            context.valid = false;
        }
        #[cfg(feature = "signal-validation")]
        self.output.event(
            "signalPrepareAcquisition",
            serde_json::json!({
                "read_now":now,"context":context,"observation":observation,
                "reader":self.runtime.prepare.snapshot(),"mode_since":self.runtime.mode_since,
                "actuate":mode.actuate(),"turning":turning,"mode_changed":mode_changed,
                "services":validation_services(self.views.0),
                "extra":self.runtime.extra.as_ref().map(|v|validation_services(&v.state)),
            }),
        )?;
        // carrot-wip `course_observation`: mode 2, an enabled, valid driving
        // context and a certain yaw rate.
        let course_now = self.clock.monotonic();
        let course = crate::signal::course::Frame {
            actuate: mode.actuate(),
            observation: (mode.actuate()
                && context.enabled
                && context.valid
                && context.drive
                && yaw.is_some()
                && !rate_uncertain)
                .then(|| observation.clone())
                .flatten(),
            yaw_deg_s: yaw,
            fresh: [
                "carState",
                "carControl",
                "radarState",
                "modelV2",
                "selfdriveState",
                "controlsState",
            ]
            .iter()
            .all(|s| service(self.views.0, s).fresh(course_now, crate::signal::course::MAX_GAP_S)),
        };
        Ok(PrepareRead {
            context,
            observation,
            junction_probe: self
                .runtime
                .motorway
                .extending()
                .then(|| self.runtime.junction_probe.get_or_insert_default()),
            actuate: mode.actuate(),
            turning,
            mode_changed,
            geometry: &mut self.geometry,
            course,
        })
    }
    fn record_start(
        &mut self,
        decision: &crate::signal::start::Decision,
        speed: f64,
        distance: f64,
    ) -> Result<(), Error> {
        if !self.runtime.start.enabled() && self.runtime.last_start.is_none() {
            return Ok(());
        }
        let now = self.clock.monotonic();
        #[cfg(feature = "signal-validation")]
        self.output.event(
            "signalStartRecordInput",
            serde_json::json!({"now":now,"speed":speed,"model_stop_distance":distance}),
        )?;
        let key = serde_json::json!([
            decision.hold,
            decision.warn,
            decision.released,
            decision.reason,
            decision.green_confirmed
        ]);
        if self.runtime.last_start.as_ref() != Some(&key) || now - self.runtime.last_start_log >= 1.
        {
            let mut fields = serde_json::to_value(decision)?;
            fields["speed"] = serde_json::json!(speed);
            fields["model_stop_distance"] = serde_json::json!(distance);
            fields["enabled"] = serde_json::json!(self.runtime.start.enabled());
            self.output.event("signalStartGuard", fields)?;
            self.runtime.last_start = Some(key);
            self.runtime.last_start_log = now;
        }
        Ok(())
    }
    fn record_prepare(&mut self, decision: &crate::signal::prepare::Decision) -> Result<(), Error> {
        if !self.runtime.prepare.enabled() && self.runtime.last_prepare.is_none() {
            return Ok(());
        }
        let mut fields = serde_json::to_value(decision)?;
        let mode = self.runtime.prepare_mode.unwrap_or_default();
        fields["mode"] = serde_json::json!(match mode {
            Mode::Off => 0,
            Mode::Observe => 1,
            Mode::Prepare => 2,
        });
        fields["control_active"] = serde_json::json!(decision.active && mode.actuate());
        if self.runtime.last_prepare.as_ref() != Some(&fields) {
            self.output.event("signalStopPrepare", fields.clone())?;
            self.runtime.last_prepare = Some(fields);
        }
        Ok(())
    }
}

// This observation-only trace is compiled for isolated validation, never for
// production daemon selection. It preserves actual receipt times for source
// replay instead of replacing freshness with a synthetic latest value.
#[cfg(feature = "signal-validation")]
fn validation_services(state: &State) -> serde_json::Value {
    serde_json::json!(state
        .topics()
        .iter()
        .map(|topic| serde_json::json!({
            "name":topic.service.name,"seen":topic.seen,"valid":topic.valid,
            "alive":topic.alive,"receive_time":topic.receive_time,
        }))
        .collect::<Vec<_>>())
}

#[cfg(test)]
mod constructor_tests {
    use super::*;
    #[test]
    fn fresh_mode_reads_use_source_decimal_prefix() {
        let root = tempfile::tempdir().unwrap();
        let params = Params::for_runtime_at(root.path()).unwrap();
        for (raw, expected) in [
            (b"  +1suffix".as_slice(), Mode::Observe),
            (b"2.5".as_slice(), Mode::Prepare),
            (b"1\0tail".as_slice(), Mode::Observe),
            (b"0x2".as_slice(), Mode::Off),
            (b"3".as_slice(), Mode::Off),
            (b"invalid".as_slice(), Mode::Off),
            (b"2147483648".as_slice(), Mode::Off),
        ] {
            params.put("SignalAssistMode", raw).unwrap();
            assert_eq!(
                current_mode(&mut ModeCache::default(), &params, 1.),
                expected,
                "{raw:?}"
            );
        }
    }
    #[test]
    fn injected_construction_time_primes_shared_runtime_mode() {
        let mut runtime = RuntimeSignals::new_at(Mode::Observe, 100.);
        assert_eq!(
            runtime.mode.read(100.2, || -> Result<i64, ()> {
                panic!("constructor cache must cover the first phase")
            }),
            Mode::Observe
        );
        assert_eq!(runtime.mode.read(100.5, || Ok::<_, ()>(2)), Mode::Prepare);
        assert!(runtime.start.enabled());
        assert!(runtime.prepare.enabled());
    }
}
