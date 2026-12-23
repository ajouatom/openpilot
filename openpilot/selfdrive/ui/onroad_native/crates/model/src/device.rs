use arrayvec::ArrayString;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DeviceStatus {
    pub cpu_temp_c: Option<f32>,
    pub memory_pct: Option<f32>,
    pub free_space_pct: Option<f32>,
    pub voltage: Option<f32>,
}

/// 운전자 살피기.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MonitorState {
    #[default]
    None,
    Searching,
    Waiting,
    Tracking,
    /// 핸들을 잡아야 함
    Wheel,
    Warning,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Monitor {
    pub state: MonitorState,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ComputeState {
    #[default]
    Active,
    Ready,
    Loading,
    CompilePending,
    NotCompiled,
    Error,
}

/// 외부 연산 장치(eGPU · Jetson).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Compute {
    pub label: String,
    pub state: ComputeState,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Vision {
    pub state: String,
}

/// 화면에 적을 지금 시각. 기기의 지역 시각이다.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Clock {
    pub hour: u8,
    pub minute: u8,
    pub month: u8,
    pub day: u8,
    /// 0 일요일 ~ 6 토요일
    pub weekday: u8,
}

impl Clock {
    pub fn hm(&self) -> ArrayString<8> {
        use core::fmt::Write;
        let mut out = ArrayString::new();
        // 여덟 칸이면 `23:59` 가 늘 들어간다.
        let _ = write!(out, "{}:{:02}", self.hour, self.minute);
        out
    }
}
