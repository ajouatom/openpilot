//! 읽은 값과 설정으로 화면 값을 정한다. 파일도 시계도 읽지 않는 순수한 셈이다.
//! 함수마다 어느 레거시 함수의 뜻을 옮겼는지 적는다. 경로는 `openpilot/selfdrive/ui` 기준이다.

mod alert;
mod blinker;
mod car;
mod device;
mod driver;
mod guide;
mod hazard;
mod motion;
mod plot;
mod road;
mod session;
mod shell;
mod speed_source;
mod steady;

pub(crate) use driver::DriverCameraWatch;
pub(crate) use session::Session;
pub(crate) use steady::Steady;

use crate::decode::Messages;
use crate::inputs::Inputs;
use crate::link::Links;
use crate::service::{Service as S, ServiceSet};
use model::UiSnapshot;

/// 한 프레임을 셈하는 데 드는 것.
pub(crate) struct Frame<'a> {
    pub msg: &'a Messages,
    pub link: &'a Links,
    pub inputs: &'a Inputs,
    pub session: &'a Session,
}

impl Frame<'_> {
    fn changed(&self, sources: &[S]) -> bool {
        self.link.changed().touches(ServiceSet::of(sources)) || self.session.restarted
    }

    /// 이번 주행에서 받은 값인가. 앞 주행의 값을 다시 보이지 않게 한다.
    fn this_drive(&self, service: S) -> bool {
        self.link.since(service, self.session.started_frame)
    }
}

/// 바뀐 것만 다시 셈한다. 나이를 따지는 값은 메시지가 없어도 바뀌므로 늘 본다.
pub(crate) fn update(out: &mut UiSnapshot, frame: &Frame, watch: &DriverCameraWatch, steady: &Steady) {
    if frame.changed(&[S::SelfdriveState, S::DeviceState, S::PandaStates, S::CarControl, S::LongitudinalPlan])
    {
        car::drive(&mut out.drive, frame);
    }
    alert::update(&mut out.drive.alert, frame);
    if frame.changed(&[S::CarState, S::CarControl, S::ControlsState, S::LongitudinalPlan, S::SelfdriveState])
    {
        car::update(&mut out.car, frame);
    }
    if frame.changed(&[S::CarOutput, S::ControlsState, S::LiveParameters, S::ModelV2]) {
        out.lateral = car::lateral(frame);
    }
    // 선은 깔린 장면에 맞춰 옮기므로 장면이 바뀌면 메시지가 없어도 다시 셈한다.
    if frame.inputs.shown_ns.is_some()
        || frame.changed(&[S::ModelV2, S::LiveCalibration, S::ControlsState, S::CarState])
    {
        road::geometry(&mut out.road, frame, steady);
        road::calibration(&mut out.road.calibration, frame);
    }
    if frame.changed(&[S::CarState, S::ModelV2, S::RadarState]) {
        out.car.lane_change_assist = hazard::lane_change_assist(frame);
    }
    // 놓친 앞차는 모델이 올 때마다 이어 간다.
    if frame.changed(&[S::RadarState, S::ModelV2]) {
        out.road.lead = steady.lead();
        out.road.second_lead = road::radar_lead(frame, &frame.msg.radar.lead_two);
    }
    road::radar_targets(&mut out.road.radar, frame);
    out.road.stop_object = hazard::stop_object(frame);
    out.car.blindspot = hazard::blindspot(frame);
    out.car.obd = device::obd(frame);
    if frame.changed(&[S::CarrotMan, S::CarrotNavi, S::ControlsState, S::CarState, S::LongitudinalPlan]) {
        guide::update(&mut out.navigation, frame);
    }
    guide::lanes(&mut out.navigation.lanes, frame);
    guide::signals(&mut out.navigation, frame);
    out.plan = car::plan(frame);
    out.monitor.state = driver::monitor(frame, watch);
    device::update(out, frame);
    shell::update(&mut out.shell, frame);
    out.plot = plot::sample(frame);
}
