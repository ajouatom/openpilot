//! [`UiSnapshot`]을 줄여 담고 되돌린다.
//!
//! 구조체는 칸을 하나도 빠짐없이 적어야 컴파일된다. 온로드 화면에 값이 늘면 여기도 늘려야 한다.

use arrayvec::{ArrayString, ArrayVec};
use model::*;

use crate::bytes::{Broken, Reader, put_signed, put_small, put_varint};

/// 값의 모양이 바뀌면 달라진다. 웹이 바뀐 뒤 열려 있던 옛 페이지가 새 값을 잘못 읽지 않게 한다.
pub const SCHEMA: u32 = hash(&[
    include_str!("values.rs"),
    include_str!("bytes.rs"),
    include_str!("../../../../../ui/onroad_native/crates/model/src/snapshot.rs"),
    include_str!("../../../../../ui/onroad_native/crates/model/src/drive.rs"),
    include_str!("../../../../../ui/onroad_native/crates/model/src/car.rs"),
    include_str!("../../../../../ui/onroad_native/crates/model/src/road.rs"),
    include_str!("../../../../../ui/onroad_native/crates/model/src/guide.rs"),
    include_str!("../../../../../ui/onroad_native/crates/model/src/device.rs"),
    include_str!("../../../../../ui/onroad_native/crates/model/src/shell.rs"),
]);

const fn hash(files: &[&str]) -> u32 {
    let mut out = 0x811c_9dc5u32;
    let mut i = 0;
    while i < files.len() {
        let bytes = files[i].as_bytes();
        let mut k = 0;
        while k < bytes.len() {
            // 줄 끝은 받은 컴퓨터마다 다를 수 있다.
            if bytes[k] != b'\r' {
                out = (out ^ bytes[k] as u32).wrapping_mul(0x0100_0193);
            }
            k += 1;
        }
        i += 1;
    }
    out
}

/// `out` 뒤에 붙인다.
pub fn encode(device: Device, snapshot: &UiSnapshot, out: &mut Vec<u8>) {
    out.extend(SCHEMA.to_le_bytes());
    device.put(out);
    snapshot.put(out);
}

/// 값과, 그것을 보낸 기기.
pub fn decode(bytes: &[u8]) -> Result<(Device, UiSnapshot), Broken> {
    let mut from = Reader(bytes);
    if from.u32()? != SCHEMA {
        return Err(Broken);
    }
    let out = (Device::take(&mut from)?, UiSnapshot::take(&mut from)?);
    if from.0.is_empty() { Ok(out) } else { Err(Broken) }
}

trait Wire: Sized {
    fn put(&self, out: &mut Vec<u8>);
    fn take(from: &mut Reader<'_>) -> Result<Self, Broken>;
}

/// 구조체의 칸을 적힌 차례로.
macro_rules! fields {
    ($($type:ty { $($field:ident),* $(,)? })*) => {$(
        impl Wire for $type {
            fn put(&self, out: &mut Vec<u8>) {
                let Self { $($field),* } = self;
                $($field.put(out);)*
            }

            fn take(from: &mut Reader<'_>) -> Result<Self, Broken> {
                Ok(Self { $($field: Wire::take(from)?),* })
            }
        }
    )*};
}

/// 값이 딸리지 않은 갈래.
macro_rules! choices {
    ($($type:ident { $($name:ident),* $(,)? })*) => {$(
        impl Wire for $type {
            fn put(&self, out: &mut Vec<u8>) {
                const ALL: &[$type] = &[$($type::$name),*];
                // 갈래가 늘면 여기서 컴파일되지 않는다.
                match self { $($type::$name)|* => {} }
                out.push(ALL.iter().position(|one| one == self).unwrap_or(0) as u8);
            }

            fn take(from: &mut Reader<'_>) -> Result<Self, Broken> {
                const ALL: &[$type] = &[$($type::$name),*];
                ALL.get(usize::from(from.u8()?)).copied().ok_or(Broken)
            }
        }
    )*};
}

fields! {
    UiSnapshot {
        drive, car, lateral, road, plan, navigation, monitor, device, compute, vision, gps_fix, recording,
        light, clock, vehicle, settings, shell, plot,
    }
    Settings {
        metric, show_device_state, show_date_time, show_tpms, show_radar_info, show_model_view,
        show_debug_ui, show_plot_mode, show_tire_trajectory, obd_paired, share_data,
    }
    PlotSample { mode, values }
    Drive {
        started, ignition, engaged, state, engageable, lat_active, long_active, experimental_mode, x_state,
        alert,
    }
    Alert { system, text1, text2, size, status, kind, steer_required }
    SpeedOverride { label, speed_kph, kind }
    Lateral {
        angle_control, torque, curvature, desired_curvature, roll, steer_ratio, brake_disengage,
        steer_override,
    }
    Blindspot { oem, vision }
    Car {
        speed_kph, set_speed_kph, v_ego_mps, lost, gear, steering_angle_deg, steering_pressed, blinker,
        blindspot, corner_blocked, lane_changing, brake_lights, brake_hold, soft_hold, carrot_cruise_state, driving_mode, gap,
        tires, obd,
    }
    TirePressure { front, rear }
    TireReading { pressure_psi, temperature_c }
    Obd {
        profile, pack_voltage, pack_power_kw, available_charge_kw, available_discharge_kw, battery_temp_c,
        tires,
    }
    Road {
        path, lanes, lane_probs, lane_show, edges, edge_stds, edge_show, curve, cut_in, lane_kinds, lane_mode,
        lead, second_lead, radar, stop_object, calibration,
    }
    Lead { distance, lateral, relative_speed, speed, source }
    Curve { travelled, lateral }
    CutIn { from_right, distance }
    Calibration { rpy, wide_from_device }
    Plan { follow_distance, traffic_state, slowdown_kph }
    Vehicle { road_sensor, max_lateral_accel }
    Light { sky, ground, exposure }
    SignalAssist { color, action, stale }
    SpeedLimits { camera_kph, camera_kind, road_kph }
    TurnGuide {
        turn, turn_distance, goal_distance, goal_seconds, atc, camera_text, road_name, main_text,
    }
    LaneGuide { count, turns, open, flags }
    Indicator { text1, text2, status }
    Navigation {
        signal, carrot_signal, signal_paused, signal_assist, speed_limits, turn, lanes, indicator, junction,
        source, vehicle_navi, route_active, active_carrot, road_name, curve_speed_kph, curve_is_ramp,
        speed_override,
    }
    DeviceStatus { cpu_temp_c, memory_pct, free_space_pct, voltage }
    Monitor { state }
    Compute { label, state }
    Vision { state }
    Clock { hour, minute, month, day, weekday }
    ImpactNotice { token, rebooting, blocked }
    SidebarStatus { network, signal, thermal, panda_missing, server, recording_audio }
    Shell { impact, sidebar, bridge, hide_road }
}

choices! {
    Device { C3, C4 }
    ControlState { Disengaged, Engaged, Override }
    AlertSize { Small, Mid, Full }
    AlertStatus { Normal, UserPrompt, Critical }
    SystemAlert { StartupPending, TakeControl, Unresponsive, Blindspot }
    SpeedOverrideKind { Normal, Eco, Slowdown, VehicleNavi, ExternalNavi }
    DrivingMode { Eco, Safe, Normal, High }
    CarrotCruiseState { None, Waiting, Active, Steering }
    ObdProfile { Other, Electric }
    LeadSource { Vision, Scc, Track }
    RoadSensor { Unknown, Ar0231, Ox03c10, Os04c10 }
    Signal { None, Red, Green }
    AssistColor { None, Red, Green, Amber }
    AssistAction { None, Stop, Caution, Go }
    IndicatorStatus { Pending, Confirmed, Ended }
    ActiveCarrot { Off, Apm, Apn }
    MonitorState { None, Searching, Waiting, Tracking, EyesUnknown, Wheel, Warning, Lockout }
    ComputeState { Active, Ready, Loading, CompilePending, NotCompiled, Error }
    Network { None, Wifi, Ethernet, Cell2G, Cell3G, Cell4G, Cell5G, Unknown }
    Thermal { Good, Warm, Hot }
    ServerLink { Offline, Online, Lost }
    BridgeLink { Updating, Offline, Auth, Missing, Ready, Waiting, Sending, DriverOverride, Error }
}

impl Wire for bool {
    fn put(&self, out: &mut Vec<u8>) {
        out.push(u8::from(*self));
    }

    fn take(from: &mut Reader<'_>) -> Result<Self, Broken> {
        Ok(from.u8()? != 0)
    }
}

impl Wire for u8 {
    fn put(&self, out: &mut Vec<u8>) {
        out.push(*self);
    }

    fn take(from: &mut Reader<'_>) -> Result<Self, Broken> {
        from.u8()
    }
}

impl Wire for i32 {
    fn put(&self, out: &mut Vec<u8>) {
        put_signed(out, *self);
    }

    fn take(from: &mut Reader<'_>) -> Result<Self, Broken> {
        from.signed()
    }
}

impl Wire for f32 {
    fn put(&self, out: &mut Vec<u8>) {
        out.extend(self.to_le_bytes());
    }

    fn take(from: &mut Reader<'_>) -> Result<Self, Broken> {
        from.array().map(f32::from_le_bytes)
    }
}

impl Wire for String {
    fn put(&self, out: &mut Vec<u8>) {
        put_varint(out, self.len() as u32);
        out.extend(self.as_bytes());
    }

    fn take(from: &mut Reader<'_>) -> Result<Self, Broken> {
        let len = from.varint()? as usize;
        core::str::from_utf8(from.take(len)?).map(Into::into).map_err(|_| Broken)
    }
}

impl<const N: usize> Wire for ArrayString<N> {
    fn put(&self, out: &mut Vec<u8>) {
        put_varint(out, self.len() as u32);
        out.extend(self.as_bytes());
    }

    fn take(from: &mut Reader<'_>) -> Result<Self, Broken> {
        let len = from.varint()? as usize;
        core::str::from_utf8(from.take(len)?).ok().and_then(|text| Self::from(text).ok()).ok_or(Broken)
    }
}

impl<T: Wire> Wire for Option<T> {
    fn put(&self, out: &mut Vec<u8>) {
        self.is_some().put(out);
        if let Some(value) = self {
            value.put(out);
        }
    }

    fn take(from: &mut Reader<'_>) -> Result<Self, Broken> {
        if bool::take(from)? { T::take(from).map(Some) } else { Ok(None) }
    }
}

impl<T: Wire> Wire for Sides<T> {
    fn put(&self, out: &mut Vec<u8>) {
        self.left.put(out);
        self.right.put(out);
    }

    fn take(from: &mut Reader<'_>) -> Result<Self, Broken> {
        Ok(Self { left: T::take(from)?, right: T::take(from)? })
    }
}

impl<T: Wire, const N: usize> Wire for [T; N] {
    fn put(&self, out: &mut Vec<u8>) {
        self.iter().for_each(|value| value.put(out));
    }

    fn take(from: &mut Reader<'_>) -> Result<Self, Broken> {
        let mut values = ArrayVec::<T, N>::new();
        while !values.is_full() {
            values.push(T::take(from)?);
        }
        values.into_inner().map_err(|_| Broken)
    }
}

/// 개수를 먼저 적는다.
macro_rules! lists {
    ($($type:ty),*) => {$(
        impl<const N: usize> Wire for ArrayVec<$type, N> {
            fn put(&self, out: &mut Vec<u8>) {
                out.push(self.len() as u8);
                self.iter().for_each(|value| value.put(out));
            }

            fn take(from: &mut Reader<'_>) -> Result<Self, Broken> {
                let len = from.u8()?;
                let mut values = Self::new();
                for _ in 0..len {
                    values.try_push(Wire::take(from)?).map_err(|_| Broken)?;
                }
                Ok(values)
            }
        }
    )*};
}
lists!(i32, RadarTarget);

/// 1 cm 와 1 cm/s.
const CENTI: f32 = 100.0;

impl Wire for RadarTarget {
    fn put(&self, out: &mut Vec<u8>) {
        let Self { distance, lateral, speed, lateral_speed } = self;
        for value in [distance, lateral, speed, lateral_speed] {
            put_signed(out, (value * CENTI).round() as i32);
        }
    }

    fn take(from: &mut Reader<'_>) -> Result<Self, Broken> {
        let mut next = || from.signed().map(|value| value as f32 / CENTI);
        Ok(Self { distance: next()?, lateral: next()?, speed: next()?, lateral_speed: next()? })
    }
}

/// 한 줄에 이어지는 값의 가장 많은 수
const LONGEST: usize = 80;

/// 값을 정수로 담는 눈금.
#[derive(Clone, Copy)]
struct Grain {
    /// 1 을 이만큼으로 나눈다
    fine: f32,
    /// 이만큼 뒤의 값마다 눈금이 하나씩 굵어진다. 멀수록 화면에서 작기 때문이다. 0 이면 늘 같다
    coarser: usize,
}

impl Grain {
    fn at(self, i: usize) -> i32 {
        1 + i.checked_div(self.coarser).unwrap_or(0) as i32
    }
}

/// 이어지는 값들. 곧게 이어질 때 올 값과의 차이만 담아 매끄러운 선은 값마다 몇 비트다.
fn put_run(values: impl Iterator<Item = f32>, grain: Grain, out: &mut Vec<u8>) {
    let (mut last, mut step) = (0i32, 0i32);
    let turns: ArrayVec<i32, LONGEST> = values
        .enumerate()
        .map(|(i, value)| {
            // 32 비트를 넘지 않게 막는다. 도로 위의 값은 이만큼 크지 않다.
            let wanted = (value * grain.fine).round().clamp(-1e8, 1e8) as i32;
            let unit = grain.at(i);
            let turn = (f64::from(wanted - last - step) / f64::from(unit)).round() as i32;
            // 받는 쪽이 알게 되는 값에서 이어 간다. 그래야 틀린 만큼이 쌓이지 않는다.
            step += turn * unit;
            last += step;
            turn
        })
        .collect();
    put_small(out, &turns);
}

fn take_run(
    len: usize,
    grain: Grain,
    from: &mut Reader<'_>,
    mut each: impl FnMut(usize, f32),
) -> Result<(), Broken> {
    let mut turns = [0; LONGEST];
    let turns = turns.get_mut(..len).ok_or(Broken)?;
    from.small(turns)?;
    let (mut last, mut step) = (0i32, 0i32);
    for (i, turn) in turns.iter().enumerate() {
        step = step.wrapping_add(turn.wrapping_mul(grain.at(i)));
        last = last.wrapping_add(step);
        each(i, last as f32 / grain.fine);
    }
    Ok(())
}

/// 앞쪽 거리는 1/200 m, 옆과 높이는 1/2000 m 부터 담는다. 화면에서 0.3 px 안쪽이다.
const AHEAD: Grain = Grain { fine: 200.0, coarser: 4 };
const ACROSS: Grain = Grain { fine: 2000.0, coarser: 4 };
/// 쏠림은 1/200 m/s² 로 담는다.
const PULL: Grain = Grain { fine: 200.0, coarser: 0 };

/// 모델이 차선과 도로 끝을 보는 앞쪽 거리(`ModelConstants.X_IDXS`). 늘 같으므로 적지 않는다.
fn ahead(i: usize) -> f32 {
    192.0 * (i as f32 / 32.0).powi(2)
}

impl Wire for Line {
    fn put(&self, out: &mut Vec<u8>) {
        out.push(self.len() as u8);
        let usual = self.iter().enumerate().all(|(i, p)| p.x == ahead(i));
        usual.put(out);
        if !usual {
            put_run(self.iter().map(|p| p.x), AHEAD, out);
        }
        put_run(self.iter().map(|p| p.y), ACROSS, out);
        put_run(self.iter().map(|p| p.z), ACROSS, out);
    }

    fn take(from: &mut Reader<'_>) -> Result<Self, Broken> {
        let len = usize::from(from.u8()?);
        let mut line = Self::new();
        if len > line.capacity() {
            return Err(Broken);
        }
        line.extend(core::iter::repeat_n(Point3::default(), len));
        if bool::take(from)? {
            line.iter_mut().enumerate().for_each(|(i, p)| p.x = ahead(i));
        } else {
            take_run(len, AHEAD, from, |i, value| line[i].x = value)?;
        }
        take_run(len, ACROSS, from, |i, value| line[i].y = value)?;
        take_run(len, ACROSS, from, |i, value| line[i].z = value)?;
        Ok(line)
    }
}

impl<const N: usize> Wire for ArrayVec<f32, N> {
    fn put(&self, out: &mut Vec<u8>) {
        out.push(self.len() as u8);
        put_run(self.iter().copied(), PULL, out);
    }

    fn take(from: &mut Reader<'_>) -> Result<Self, Broken> {
        let len = usize::from(from.u8()?);
        let mut values = Self::new();
        if len > N {
            return Err(Broken);
        }
        take_run(len, PULL, from, |_, value| values.push(value))?;
        Ok(values)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(side: f32) -> Line {
        let at = |i| 192.0 * (i as f32 / 32.0).powi(2);
        (0..33).map(|i| Point3 { x: at(i), y: side + 4e-4 * at(i) * at(i), z: 1.22 }).collect()
    }

    fn full() -> UiSnapshot {
        let mut now = UiSnapshot::default();
        now.drive.state = ControlState::Override;
        now.drive.alert = Some(Alert {
            system: Some(SystemAlert::Blindspot),
            text1: "핸들을 잡으세요".into(),
            size: AlertSize::Full,
            ..Alert::default()
        });
        now.car.speed_kph = 83.4;
        now.car.gear = ArrayString::from("D").unwrap();
        now.car.blindspot.right.vision = true;
        now.car.corner_blocked = [true, false];
        now.car.carrot_cruise_state = CarrotCruiseState::Steering;
        now.car.obd = Some(Obd { pack_voltage: Some(691.5), ..Obd::default() });
        now.road.path = line(0.0);
        now.road.lanes = [-5.2, -1.7, 1.8, 5.3].map(line);
        now.road.edges = [-7.0, 7.2].map(line);
        now.road.curve.lateral = (0..60).map(|i| (i as f32 * 0.1).sin()).collect();
        now.road.radar =
            (0..48).map(|i| RadarTarget { distance: i as f32 * 3.3, ..RadarTarget::default() }).collect();
        now.navigation.lanes =
            Some(LaneGuide { count: 3, turns: [1, -2, 300].into_iter().collect(), ..LaneGuide::default() });
        now.shell.bridge = Some(BridgeLink::Error);
        now
    }

    /// 줄여 담는 값은 조금 달라진다. 한 번 지난 값은 다시 지나도 같아야 한다.
    fn passed(now: &UiSnapshot) -> (UiSnapshot, usize) {
        let mut out = Vec::new();
        encode(Device::C4, now, &mut out);
        let (device, back) = decode(&out).unwrap();
        assert_eq!(device, Device::C4);
        (back, out.len())
    }

    #[test]
    fn values_come_back() {
        let (now, empty) = (full(), UiSnapshot::default());
        assert_eq!(passed(&empty).0, empty);
        let (once, len) = passed(&now);
        assert_eq!(passed(&once).0, once);
        assert_eq!(once.drive, now.drive);
        assert_eq!(once.car, now.car);
        assert_eq!(once.navigation, now.navigation);
        assert_eq!(once.shell, now.shell);
        for (a, b) in once.road.lanes[3].iter().zip(&now.road.lanes[3]) {
            // 화면에서 1 px 은 거리의 1/3000 쯤이다.
            let near = 3e-4 + b.x * 1e-4;
            assert_eq!(a.x, b.x);
            assert!((a.y - b.y).abs() < near && (a.z - b.z).abs() < near, "{a:?} {b:?}");
        }
        assert!(len < 1100, "{len}");
    }

    #[test]
    fn a_cut_or_foreign_message_is_refused() {
        let mut out = Vec::new();
        encode(Device::C3, &full(), &mut out);
        for len in 0..out.len() {
            assert!(decode(&out[..len]).is_err());
        }
        out[0] ^= 1;
        assert!(decode(&out).is_err());
    }
}
