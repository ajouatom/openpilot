//! 메시지가 아닌 곳에서 오는 값. 기기에서는 `FileReader`가 채우고, 시험에서는 바로 넣는다.

use model::{AssistColor, BridgeLink, Clock, Compute, Device, ImpactNotice, Indicator, Settings};

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Inputs {
    /// 화면이 알려 주는 기기. 기존 UI 의 두 화면이 다르게 판단하는 곳에만 쓴다
    pub device: Device,
    /// 화면을 녹화하는 중. 녹화하는 쪽이 알려 준다
    pub recording: bool,
    /// 카메라를 그리는 쪽이 재어 준다
    pub brightness: Option<Brightness>,
    /// 화면에 깔 카메라 장면을 찍은 시각(ns). 모델이 본 것보다 새 장면이면 도로 위 선을 그만큼 옮긴다.
    /// 없으면 모델이 준 자리에 그대로 둔다
    pub shown_ns: Option<u64>,
    pub files: FileValues,
}

impl Inputs {
    /// 그릴 디버그 그래프. 0 이면 끈 것이다. C4 는 클러스터가 이어지면 쉰다. `mici/onroad/debug_plot.py` `effective_plot_mode`
    pub(crate) fn plot_mode(&self) -> i32 {
        match self.device {
            Device::C4 if self.files.cluster_connected => 0,
            Device::C3 | Device::C4 => self.files.settings.show_plot_mode,
        }
    }
}

/// 화면에 보이는 카메라 영상의 평균 밝기 0 ~ 1.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Brightness {
    pub sky: f32,
    pub ground: f32,
}

/// 설정과, 다른 프로그램이 파일로 남기는 상태.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FileValues {
    pub settings: Settings,
    pub clock: Clock,
    /// 크루즈를 켜지 않아도 운전자를 살피도록 설정했다
    pub always_on_monitor: bool,
    /// 지난 주행에서 저장해 둔 차 정보
    pub saved_max_lateral_accel: Option<f32>,
    pub signal_light: SignalLight,
    pub indicator: Option<Indicator>,
    pub compute: Option<Compute>,
    /// 가려야 하는지는 메시지를 보고 정한다
    pub impact: Option<ImpactNotice>,
    /// 주행 중 소리도 녹음하도록 설정했다
    pub record_audio: bool,
    pub bridge: Option<BridgeLink>,
    pub hide_road: bool,
    /// 클러스터 화면이 이어져 있다
    pub cluster_connected: bool,
}

/// 신호 보조가 카메라에서 본 색.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SignalLight {
    /// 신호 보조를 켜 두었다
    pub wanted: bool,
    pub color: AssistColor,
    /// 지금 본 것이 아니라 조금 전의 색을 붙잡아 둔 것
    pub held: bool,
}
