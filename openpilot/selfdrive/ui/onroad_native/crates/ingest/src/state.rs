//! 메시지를 모아 화면 값 한 벌을 만든다.

use model::UiSnapshot;

use crate::decode::{DecodeError, Messages};
use crate::derive::{self, DriverCameraWatch, Frame, Session, Steady};
use crate::inputs::Inputs;
use crate::link::Links;
use crate::service::Service;

/// 서비스별 마지막 값과 도착 시각을 들고 [`UiSnapshot`]을 고쳐 나간다.
///
/// 한 프레임은 `apply` 여러 번과 `snapshot` 한 번이다. 시각은 모두 `CLOCK_MONOTONIC` 나노초다.
/// 그리지 않는 동안에도 `snapshot`을 불러야 한다. 주행이 끝나고 시작한 것을 여기서 알아채기 때문이다.
pub struct SnapshotBuilder {
    messages: Messages,
    links: Links,
    inputs: Inputs,
    session: Session,
    driver_camera: DriverCameraWatch,
    steady: Steady,
    snapshot: UiSnapshot,
}

impl Default for SnapshotBuilder {
    fn default() -> Self {
        Self::new()
    }
}

impl SnapshotBuilder {
    pub fn new() -> Self {
        Self {
            messages: Messages::default(),
            links: Links::new(),
            inputs: Inputs::default(),
            session: Session::default(),
            driver_camera: DriverCameraWatch::default(),
            steady: Steady::default(),
            snapshot: UiSnapshot::default(),
        }
    }

    /// 받은 메시지 하나를 넣는다. 읽지 못하면 받지 않은 것으로 친다.
    pub fn apply(&mut self, service: Service, bytes: &[u8], received_ns: u64) -> Result<(), DecodeError> {
        let header = self.messages.read(service, bytes)?;
        self.links.receive(service, header.logged_ns, header.valid, received_ns);
        Ok(())
    }

    /// 메시지가 아닌 곳에서 오는 값.
    pub fn inputs_mut(&mut self) -> &mut Inputs {
        &mut self.inputs
    }

    /// 마지막으로 정한 값.
    pub fn last(&self) -> &UiSnapshot {
        &self.snapshot
    }

    /// 지금까지 받은 것으로 이번 프레임의 값을 정한다.
    pub fn snapshot(&mut self, now_ns: u64) -> &UiSnapshot {
        self.links.check(now_ns);
        self.messages.plot.choose(self.inputs.plot_mode());
        self.session.update(&self.messages, &self.links);
        self.driver_camera.update(&self.messages, &self.links);
        let frame =
            Frame { msg: &self.messages, link: &self.links, inputs: &self.inputs, session: &self.session };
        self.steady.update(&frame);
        derive::update(&mut self.snapshot, &frame, &self.driver_camera, &self.steady);
        self.links.finish_frame();
        &self.snapshot
    }
}
