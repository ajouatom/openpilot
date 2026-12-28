use arrayvec::ArrayString;

/// 충격 안내마다 다른 이름. 답할 때 그대로 돌려준다.
pub type ImpactToken = ArrayString<32>;

/// 충격이 의심돼 대시캠 모드로 재부팅하려는 중.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ImpactNotice {
    pub token: ImpactToken,
    /// 이미 재부팅하기로 정해져 취소할 수 없다
    pub rebooting: bool,
    /// 더 급한 경고가 떠 있거나 주행 상태를 믿을 수 없다. 이때 그리면 보지 못한 안내로 재부팅할 수 있다
    pub blocked: bool,
}

/// 안내를 띄운 쪽에 돌려주는 답.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ImpactReply {
    /// 화면에 나간 시각(`CLOCK_MONOTONIC` 초). 이 답이 10초 이어져야 재부팅한다
    Visible(f64),
    Cancel,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImpactFeedback {
    pub token: ImpactToken,
    pub reply: ImpactReply,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Network {
    #[default]
    None,
    Wifi,
    Ethernet,
    Cell2G,
    Cell3G,
    Cell4G,
    Cell5G,
    /// 이 화면이 모르는 새 종류
    Unknown,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Thermal {
    #[default]
    Good,
    Warm,
    Hot,
}

/// comma 서버와의 연결.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ServerLink {
    #[default]
    Offline,
    Online,
    /// 이어졌다가 소식이 끊김
    Lost,
}

/// C3 사이드바에 적는 것.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SidebarStatus {
    pub network: Network,
    /// 켤 점의 수 0 ~ 5
    pub signal: u8,
    pub thermal: Thermal,
    pub panda_missing: bool,
    pub server: ServerLink,
    pub recording_audio: bool,
}

/// B1/S3 장치와의 연결. 이름은 상태 파일의 값과 같다.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BridgeLink {
    Updating,
    Offline,
    Auth,
    Missing,
    Ready,
    Waiting,
    Sending,
    DriverOverride,
    Error,
}

/// 도로 그림과 상관없이 화면 겉에 놓이는 것.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Shell {
    pub impact: Option<ImpactNotice>,
    pub sidebar: SidebarStatus,
    /// 등록한 장치가 없으면 `None`
    pub bridge: Option<BridgeLink>,
    /// 클러스터 화면이 도로를 대신 보여주는 중. 카메라와 도로 그림을 비운다
    pub hide_road: bool,
}
