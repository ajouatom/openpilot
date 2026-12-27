//! 이벤트 바이트에서 화면이 쓰는 값만 꺼낸다. 읽기만 하고 판단은 `derive`가 한다.

mod car;
mod control;
mod device;
mod driver;
mod model;
mod navigation;
mod obd;
mod plot;
mod pose;
mod radar;
mod vision;

pub(crate) use car::{CarControl, CarOutput, CarParams, CarState, Gear};
pub(crate) use control::{ControlsState, LateralPlan, LiveParameters, LongitudinalPlan, SelfdriveState};
pub(crate) use device::{Calibration, DeviceState, Exposure, Gps, Ignition, Peripheral, RoadCamera};
pub(crate) use driver::{DriverCamera, DriverMonitoring};
pub(crate) use model::{Lean, Model, Motion, ParallaxScene, SeenLead};
pub(crate) use navigation::{CarrotMan, CarrotNavi};
pub(crate) use obd::Obd;
pub(crate) use plot::Plot;
pub(crate) use pose::Pose;
pub(crate) use radar::{LeadCar, LiveTracks, Radar, TrackPoint};
pub(crate) use vision::{BlindspotSources, VisionResult};

use arrayvec::ArrayVec;
use capnp::message::{self, ReaderOptions, ReaderSegments, SegmentArray};
use capnp::serialize::NoAllocSliceSegments;

use crate::log_capnp::event;
use crate::service::Service;

/// 메시지를 읽지 못한 까닭.
#[derive(Debug)]
pub enum DecodeError {
    /// 스키마와 맞지 않거나 잘린 바이트
    Malformed(capnp::Error),
    /// 다른 서비스의 메시지
    WrongService,
}

impl std::fmt::Display for DecodeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Malformed(error) => write!(f, "메시지를 읽지 못했다: {error}"),
            Self::WrongService => f.write_str("다른 서비스의 메시지다"),
        }
    }
}

impl std::error::Error for DecodeError {}

impl From<capnp::Error> for DecodeError {
    fn from(error: capnp::Error) -> Self {
        Self::Malformed(error)
    }
}

impl From<capnp::NotInSchema> for DecodeError {
    fn from(error: capnp::NotInSchema) -> Self {
        Self::Malformed(error.into())
    }
}

/// 보통 메시지는 한두 조각이다. 이보다 많으면 펴 두지 않고 읽는다.
const MAX_PIECES: usize = 4;

pub(crate) struct Header {
    pub logged_ns: u64,
    pub valid: bool,
}

/// 서비스별 마지막 값. 받은 적 없는 서비스는 스키마 기본값이다.
#[derive(Default)]
pub(crate) struct Messages {
    pub model: Model,
    pub car: CarState,
    pub control: CarControl,
    pub output: CarOutput,
    pub params: CarParams,
    pub controls: ControlsState,
    pub selfdrive: SelfdriveState,
    pub plan: LongitudinalPlan,
    pub lateral_plan: LateralPlan,
    pub live_parameters: LiveParameters,
    pub calibration: Calibration,
    pub pose: Pose,
    pub radar: Radar,
    pub tracks: LiveTracks,
    pub man: CarrotMan,
    pub navi: CarrotNavi,
    pub monitoring: DriverMonitoring,
    pub driver_camera: DriverCamera,
    pub road_camera: RoadCamera,
    pub exposure: Exposure,
    pub device: DeviceState,
    pub ignition: Ignition,
    pub peripheral: Peripheral,
    pub gps: Gps,
    pub obd: Obd,
    pub vision: VisionResult,
    pub blindspot: BlindspotSources,
    /// 디버그 그래프를 켰을 때만 채운다
    pub plot: Plot,
}

impl Messages {
    /// 한 이벤트를 읽어 그 서비스의 값을 제자리에서 바꾼다.
    pub fn read(&mut self, service: Service, mut bytes: &[u8]) -> Result<Header, DecodeError> {
        let options = ReaderOptions::new();
        let segments = NoAllocSliceSegments::from_slice(&mut bytes, options)?;
        // 조각이 여럿이면 `segments`는 값을 찾을 때마다 머리를 다시 읽는다. modelV2 가 늘 두 조각이다.
        if segments.len() <= MAX_PIECES {
            let pieces = (0..segments.len() as u32).filter_map(|i| segments.get_segment(i));
            let pieces: ArrayVec<&[u8], MAX_PIECES> = pieces.collect();
            return self.read_event(service, &message::Reader::new(SegmentArray::new(&pieces), options));
        }
        self.read_event(service, &message::Reader::new(segments, options))
    }

    fn read_event(
        &mut self,
        service: Service,
        message: &message::Reader<impl ReaderSegments>,
    ) -> Result<Header, DecodeError> {
        let event = message.get_root::<event::Reader>()?;
        self.read_body(service, event)?;
        self.plot.read(service, event)?;
        Ok(Header { logged_ns: event.get_log_mono_time(), valid: event.get_valid() })
    }

    fn read_body(&mut self, service: Service, event: event::Reader) -> Result<(), DecodeError> {
        use event::Which as E;
        match (service, event.which()?) {
            (Service::ModelV2, E::ModelV2(m)) => self.model.read(m?)?,
            (Service::CarState, E::CarState(m)) => self.car.read(m?)?,
            (Service::CarControl, E::CarControl(m)) => self.control.read(m?)?,
            (Service::CarOutput, E::CarOutput(m)) => self.output.read(m?)?,
            (Service::CarParams, E::CarParams(m)) => self.params.read(m?),
            (Service::ControlsState, E::ControlsState(m)) => self.controls.read(m?)?,
            (Service::SelfdriveState, E::SelfdriveState(m)) => self.selfdrive.read(m?)?,
            (Service::LongitudinalPlan, E::LongitudinalPlan(m)) => self.plan.read(m?)?,
            (Service::LateralPlan, E::LateralPlan(m)) => self.lateral_plan.read(m?)?,
            (Service::LiveParameters, E::LiveParameters(m)) => self.live_parameters.read(m?),
            (Service::LiveCalibration, E::LiveCalibration(m)) => self.calibration.read(m?)?,
            (Service::LivePose, E::LivePose(m)) => self.pose.read(m?)?,
            (Service::RadarState, E::RadarState(m)) => self.radar.read(m?)?,
            (Service::LiveTracks, E::LiveTracks(m)) => self.tracks.read(m?)?,
            (Service::CarrotMan, E::CarrotMan(m)) => self.man.read(m?)?,
            (Service::CarrotNavi, E::CarrotNavi(m)) => self.navi.read(m?)?,
            (Service::DriverMonitoringState, E::DriverMonitoringState(m)) => self.monitoring.read(m?)?,
            (Service::DriverStateV2, E::DriverStateV2(m)) => self.driver_camera.read(m?)?,
            (Service::RoadCameraState, E::RoadCameraState(m)) => self.road_camera.read(m?),
            (Service::WideRoadCameraState, E::WideRoadCameraState(m)) => self.exposure.read(m?),
            (Service::DeviceState, E::DeviceState(m)) => self.device.read(m?)?,
            (Service::PandaStates, E::PandaStates(m)) => self.ignition.read(m?),
            (Service::PeripheralState, E::PeripheralState(m)) => self.peripheral.read(m?),
            (Service::GpsLocationExternal, E::GpsLocationExternal(m)) => self.gps.read(m?),
            (Service::ObdData, E::ObdData(m)) => self.obd.read(m?)?,
            (Service::VisionResult, E::CustomReservedRawData0(m)) => self.vision.read(m?),
            (Service::BlindspotSources, E::CustomReservedRawData1(m)) => self.blindspot.read(m?),
            _ => return Err(DecodeError::WrongService),
        }
        Ok(())
    }
}

/// 글자를 제자리에서 바꾼다. 깨진 글자는 뺀다.
fn read_text(into: &mut String, text: capnp::text::Reader) {
    into.clear();
    for chunk in text.as_bytes().utf8_chunks() {
        into.push_str(chunk.valid());
    }
}

/// NaN 이나 무한대는 읽지 못한 값으로 친다. 받은 실수는 모두 이것을 거치므로 그 뒤로는 유한한 수만 있다.
pub(crate) fn finite(value: f32) -> Option<f32> {
    value.is_finite().then_some(value)
}

/// 목록의 그 칸. 목록이 짧으면 없다.
fn number_at(list: capnp::primitive_list::Reader<f32>, index: u32) -> Option<f32> {
    if index < list.len() { finite(list.get(index)) } else { None }
}

fn read_three(list: capnp::primitive_list::Reader<f32>) -> Option<[f32; 3]> {
    if list.len() != 3 {
        return None;
    }
    Some([finite(list.get(0))?, finite(list.get(1))?, finite(list.get(2))?])
}

macro_rules! service_of {
    ($event:expr, $($variant:ident => $service:ident),* $(,)?) => {
        match $event.which().ok()? {
            $(event::Which::$variant(_) => Some(Service::$service),)*
            _ => None,
        }
    };
}

/// 이벤트가 화면이 쓰는 서비스의 것이면 그 이름.
pub(crate) fn service_of(event: event::Reader) -> Option<Service> {
    service_of!(event,
        ModelV2 => ModelV2, CarState => CarState, CarControl => CarControl, CarOutput => CarOutput,
        CarParams => CarParams, ControlsState => ControlsState, SelfdriveState => SelfdriveState,
        LongitudinalPlan => LongitudinalPlan, LateralPlan => LateralPlan, LiveParameters => LiveParameters,
        LiveCalibration => LiveCalibration, LivePose => LivePose, RadarState => RadarState,
        LiveTracks => LiveTracks,
        CarrotMan => CarrotMan, CarrotNavi => CarrotNavi, DriverMonitoringState => DriverMonitoringState,
        DriverStateV2 => DriverStateV2, RoadCameraState => RoadCameraState,
        WideRoadCameraState => WideRoadCameraState, DeviceState => DeviceState, PandaStates => PandaStates,
        PeripheralState => PeripheralState, GpsLocationExternal => GpsLocationExternal, ObdData => ObdData,
        CustomReservedRawData0 => VisionResult, CustomReservedRawData1 => BlindspotSources,
    )
}
