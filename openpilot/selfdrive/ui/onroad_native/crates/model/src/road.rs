use arrayvec::ArrayVec;

/// 차 기준 좌표: 앞 `x`, 오른쪽 `y`, 아래 `z` (미터).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Point3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

/// 가까운 곳에서 먼 곳으로 이어지는 도로 위 선.
pub type Line = ArrayVec<Point3, 40>;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Road {
    pub path: Line,
    /// 왼쪽 옆 차로부터 오른쪽 옆 차로까지 네 줄
    pub lanes: [Line; 4],
    pub lane_probs: [f32; 4],
    /// 차선마다 지금 보일 정도 0 ~ 1. 나타나고 사라질 때 서서히 바뀐다
    pub lane_show: [f32; 4],
    pub edges: [Line; 2],
    pub edge_stds: [f32; 2],
    /// 도로 끝마다 지금 보일 정도 0 ~ 1
    pub edge_show: [f32; 2],
    pub curve: Curve,
    /// 앞으로 끼어들 것으로 보이는 차
    pub cut_in: Option<CutIn>,
    /// 내 차로 왼쪽·오른쪽 차선의 종류 번호. 모르면 음수
    pub lane_kinds: [i32; 2],
    /// 차선을 보고 달리는 중(lanemode)
    pub lane_mode: bool,
    pub lead: Option<Lead>,
    pub second_lead: Option<Lead>,
    pub radar: ArrayVec<RadarTarget, 48>,
    /// 멈춰 있는 물체까지의 거리
    pub stop_object: Option<f32>,
    pub calibration: Calibration,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Lead {
    pub distance: f32,
    /// 왼쪽이 양수
    pub lateral: f32,
    pub relative_speed: Option<f32>,
    pub speed: Option<f32>,
    pub source: LeadSource,
}

/// 앞차를 무엇으로 알았는지.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum LeadSource {
    /// 카메라로만 본 차
    #[default]
    Vision,
    /// 차에 달린 레이더(SCC)
    Scc,
    /// 레이더 트랙
    Track,
}

/// 모델이 본 앞길에서 몸이 쏠리는 세기.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Curve {
    /// 주행을 시작하고 달린 거리(m). 도로에 붙은 그림이 이 값으로 자리를 지킨다
    pub travelled: f32,
    /// `travelled`를 내린 1 m 칸부터 앞으로 한 칸씩의 쏠림(m/s²). 오른쪽으로 굽으면 양수. 모르면 비어 있다
    pub lateral: ArrayVec<f32, 80>,
}

/// 끼어들기 예고. 쪽과 거리만 안다.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CutIn {
    /// 오른쪽에서 들어온다. 아니면 왼쪽이다
    pub from_right: bool,
    /// 내 길에 들어올 자리까지의 거리(m)
    pub distance: f32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RadarTarget {
    pub distance: f32,
    /// 왼쪽이 양수
    pub lateral: f32,
    pub speed: f32,
    pub lateral_speed: f32,
}

/// 카메라가 차에 달린 자세(라디안).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Calibration {
    /// 보정이 끝났을 때만 있다
    pub rpy: Option<[f32; 3]>,
    pub wide_from_device: Option<[f32; 3]>,
}

/// 앞차를 따라가는 계획.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Plan {
    /// 유지하려는 앞차 거리(m)
    pub follow_distance: Option<f32>,
    pub traffic_state: i32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RoadSensor {
    #[default]
    Unknown,
    Ar0231,
    Ox03c10,
    Os04c10,
}

/// 주행 중 바뀌지 않는 차와 카메라 정보.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vehicle {
    pub road_sensor: RoadSensor,
    pub max_lateral_accel: Option<f32>,
}

/// 밖의 밝기.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Light {
    /// 화면에 보이는 카메라 영상 위쪽의 평균 밝기 0 ~ 1
    pub sky: f32,
    /// 화면에 보이는 도로 바닥의 평균 밝기 0 ~ 1
    pub ground: f32,
    /// 광각 카메라 노출값 0 ~ 100
    pub exposure: f32,
}
