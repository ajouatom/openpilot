use model::ControlState;

use crate::decode::Messages;
use crate::link::Links;
use crate::service::Service as S;

/// 한 번의 주행. 언제 시작했고 지금 얼마나 관여하는지 기억한다.
#[derive(Debug, Default)]
pub(crate) struct Session {
    pub started: bool,
    pub started_frame: u64,
    pub started_ns: u64,
    /// 이번 프레임에 시작하거나 끝났다
    pub restarted: bool,
    pub state: ControlState,
    /// 계기판 속도를 한 번이라도 받은 차. 그 뒤로는 계기판 속도만 쓴다
    pub cluster_speed: bool,
}

impl Session {
    /// `ui_state.py` `_update_state` · `_update_status`
    pub fn update(&mut self, msg: &Messages, link: &Links) {
        let started = msg.device.started && msg.ignition.on;
        if started && link.updated(S::SelfdriveState) {
            self.state = match (msg.selfdrive.overriding, msg.selfdrive.enabled) {
                (true, _) => ControlState::Override,
                (false, true) => ControlState::Engaged,
                (false, false) => ControlState::Disengaged,
            };
        }
        self.restarted = started != self.started;
        if self.restarted {
            // 시작한 프레임에 들어 있던 상태는 앞 주행의 것일 수 있어 다음 소식을 기다린다.
            self.state = ControlState::Disengaged;
            self.started_frame = link.frame();
            self.started_ns = link.now_ns();
        }
        self.started = started;
        self.cluster_speed |= msg.car.v_ego_cluster != 0.0;
    }
}
