//! 값에서 화면이 쓰는 상태를 정하는 곳. 같은 판단을 컴포넌트마다 따로 하지 않는다.

use model::{
    Alert, AlertSize, AlertStatus, Blindspot, ControlState, Lead, Navigation, Signal, SignalAssist,
    SpeedLimits, TireReading, UiSnapshot,
};
use scene::Rgba;

use crate::round;
use crate::tokens::color;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum DriveState {
    /// 시동 전
    #[default]
    Waiting,
    Off,
    Engaged,
    /// 운전자가 개입하는 중
    Override,
}

impl DriveState {
    pub fn of(now: &UiSnapshot) -> Self {
        let drive = &now.drive;
        if !drive.started {
            Self::Waiting
        } else if drive.state == ControlState::Override || (now.car.steering_pressed && drive.engaged) {
            Self::Override
        } else if drive.engaged || drive.state == ControlState::Engaged {
            Self::Engaged
        } else {
            Self::Off
        }
    }

    pub fn is_driving(self) -> bool {
        matches!(self, Self::Engaged | Self::Override)
    }

    /// 당근이 운전 중이면 당근색, 운전자가 개입하면 아이보리, 꺼지면 흐리게.
    pub fn color(self) -> Rgba {
        match self {
            Self::Override => color::status::OVERRIDE,
            Self::Engaged => color::status::ENGAGED,
            Self::Off | Self::Waiting => color::text::DIM,
        }
    }
}

/// 스스로 차선을 떠나는 중. 한쪽 방향지시등을 켰거나 당근이 차선을 옮기고 있다. 비상등은 아니다.
pub fn is_leaving_lane(now: &UiSnapshot) -> bool {
    let blinker = now.car.blinker;
    now.car.lane_changing || blinker.left != blinker.right
}

/// 조향만 본 상태. 차 소식이 끊기면 켜져 있다고 하지 않는다.
pub fn steer_state(now: &UiSnapshot) -> DriveState {
    if now.car.lost {
        return DriveState::Off;
    }
    match (now.car.steering_pressed, now.drive.lat_active) {
        (true, _) => DriveState::Override,
        (false, true) => DriveState::Engaged,
        (false, false) => DriveState::Off,
    }
}

/// 가감속만 본 상태.
pub fn cruise_state(now: &UiSnapshot) -> DriveState {
    if now.car.lost {
        return DriveState::Off;
    }
    match now.drive.state {
        ControlState::Override => DriveState::Override,
        ControlState::Engaged => DriveState::Engaged,
        ControlState::Disengaged => DriveState::Off,
    }
}

/// 보여줄 설정속도. 운전자가 개입해도 설정속도는 유효하므로 계속 보여준다.
pub fn set_speed(now: &UiSnapshot) -> Option<f32> {
    let valid = now.drive.engaged || DriveState::of(now) == DriveState::Override;
    now.car.set_speed_kph.filter(|_| valid)
}

/// 앞차까지의 거리가 있을 때만 앞차가 있다고 본다.
pub fn lead(now: &UiSnapshot) -> Option<&Lead> {
    now.road.lead.as_ref().filter(|lead| lead.distance.is_finite())
}

pub fn is_full_alert(now: &UiSnapshot) -> bool {
    now.drive.alert.as_ref().is_some_and(|alert| alert.size == AlertSize::Full)
}

pub fn alert_color(alert: &Alert) -> Rgba {
    match alert.status {
        AlertStatus::Critical => color::status::DANGER,
        AlertStatus::UserPrompt => color::status::CAUTION,
        AlertStatus::Normal => color::text::PRIMARY,
    }
}

/// 차량 센서와 카메라가 함께 잡으면 위험, 하나만 잡으면 주의.
pub fn blindspot_color(source: Blindspot) -> Rgba {
    if source.oem && source.vision { color::status::DANGER } else { color::status::CAUTION }
}

/// 화면에 보일 제한속도.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SpeedLimit {
    pub kph: i32,
    /// 단속 카메라 때문에 뜬 값. 아니면 도로 제한속도
    pub camera: bool,
}

/// 과속방지턱은 카메라가 아니다.
const SPEED_BUMP: i32 = 22;

impl SpeedLimit {
    pub fn of(limits: &SpeedLimits) -> Option<Self> {
        let camera = limits.camera_kph > 0.0 && limits.camera_kind != SPEED_BUMP;
        let kph = if camera { limits.camera_kph } else { limits.road_kph };
        (kph > 0.0).then(|| Self { kph: round(kph), camera })
    }
}

/// 신호등이 보일 이유가 있을 때의 상태.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TrafficSignal {
    pub signal: Signal,
    pub paused: bool,
    pub assist: Option<SignalAssist>,
}

impl TrafficSignal {
    pub fn of(navigation: &Navigation) -> Option<Self> {
        // 둘이 엇갈리면 빨강을 믿는다. 기존 UI 와 같다.
        let signal = match (navigation.signal, navigation.carrot_signal) {
            (Signal::Red, _) | (_, Signal::Red) => Signal::Red,
            (Signal::None, other) => other,
            (seen, _) => seen,
        };
        let out = Self { signal, paused: navigation.signal_paused, assist: navigation.signal_assist };
        (out.paused || out.signal != Signal::None || out.assist.is_some()).then_some(out)
    }
}

/// OBD 장치가 읽은 바퀴. 하나도 읽지 못했으면 없고, 그때는 차가 보낸 공기압을 쓴다.
pub fn obd_tires(now: &UiSnapshot) -> Option<&[TireReading; 4]> {
    let tires = &now.car.obd.as_ref()?.tires;
    tires.iter().any(|tire| tire.pressure_psi.is_some()).then_some(tires)
}

/// 공기압을 보여줄지.
pub fn shows_tire_pressure(now: &UiSnapshot) -> bool {
    obd_tires(now).is_some() || now.car.tires.is_some() && now.settings.show_tpms > 0
}

#[cfg(test)]
mod tests {
    use super::*;

    fn snapshot(started: bool, engaged: bool, state: ControlState, steering: bool) -> UiSnapshot {
        let mut now = UiSnapshot::default();
        (now.drive.started, now.drive.engaged, now.drive.state) = (started, engaged, state);
        now.car.steering_pressed = steering;
        now
    }

    #[test]
    fn touching_the_wheel_is_an_override_only_while_engaged() {
        use ControlState::{Disengaged, Engaged, Override};
        for (now, expected) in [
            (snapshot(false, true, Engaged, false), DriveState::Waiting),
            (snapshot(true, false, Disengaged, true), DriveState::Off),
            (snapshot(true, true, Engaged, false), DriveState::Engaged),
            (snapshot(true, true, Engaged, true), DriveState::Override),
            (snapshot(true, false, Override, false), DriveState::Override),
        ] {
            assert_eq!(DriveState::of(&now), expected);
        }
    }

    #[test]
    fn camera_limit_wins_except_for_speed_bumps() {
        let of = |camera_kph, camera_kind, road_kph| {
            SpeedLimit::of(&SpeedLimits { camera_kph, camera_kind, road_kph })
                .map(|limit| (limit.kph, limit.camera))
        };
        assert_eq!(of(60.0, 1, 80.0), Some((60, true)));
        assert_eq!(of(30.0, SPEED_BUMP, 80.0), Some((80, false)));
        assert_eq!(of(0.0, 0, 0.0), None);
    }
}
