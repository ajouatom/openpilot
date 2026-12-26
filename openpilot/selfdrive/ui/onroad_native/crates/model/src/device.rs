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
    /// 얼굴은 보이는데 두 눈을 모두 알아보지 못함(선글라스 등)
    EyesUnknown,
    /// 핸들을 잡아야 함
    Wheel,
    Warning,
    /// 경고를 너무 많이 받아 한동안 켤 수 없음
    Lockout,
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
    /// 기존 화면의 `%H:%M`. 시도 두 자리로 적는다.
    pub fn hm(&self) -> ArrayString<8> {
        use core::fmt::Write;
        let mut out = ArrayString::new();
        // 여덟 칸이면 `23:59` 가 늘 들어간다.
        let _ = write!(out, "{:02}:{:02}", self.hour, self.minute);
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_hour_has_two_digits() {
        assert_eq!(Clock { hour: 9, minute: 5, ..Clock::default() }.hm().as_str(), "09:05");
    }
}
