//! 조향 힘을 얼마나 쓰고 있는지(-1 ~ 1). 기존 C4 화면의 계산과 같다.

use crate::Ui;
use crate::lerp;

const GRAVITY: f32 = 9.81;
/// 20 Hz 한 화면에 따라가는 비율
const FOLLOW: f32 = 1.0 / 3.0;
const FRAME_RATE: f64 = 20.0;
/// 이보다 많은 화면을 건너뛰면 새로 시작한다
const MAX_STEPS: f64 = 12.0;
const DEFAULT_LATERAL_ACCEL: f32 = 3.0;

fn target(ui: &Ui<'_>) -> f32 {
    let lateral = &ui.now.lateral;
    let (true, Some(curvature), Some(desired)) =
        (lateral.angle_control, lateral.curvature, lateral.desired_curvature)
    else {
        return -lateral.torque;
    };
    if !ui.now.drive.lat_active {
        return 0.0;
    }
    let v = ui.now.car.v_ego_mps;
    let actual = curvature * v * v;
    let missing = desired * v * v - actual;
    // 느릴 때는 도로 기울기가 조향에 거의 걸리지 않는다.
    let roll = lateral.roll * GRAVITY * ((v - 5.0) / 10.0).clamp(0.0, 1.0);
    let limit = ui.now.vehicle.max_lateral_accel.filter(|limit| *limit != 0.0);
    ((actual - roll + missing) / limit.unwrap_or(DEFAULT_LATERAL_ACCEL)).clamp(-1.0, 1.0)
}

#[derive(Clone, Copy, Debug, Default)]
pub struct SteerLoad {
    last: Option<(f64, f32)>,
}

impl SteerLoad {
    pub fn follow(&mut self, ui: &Ui<'_>) -> f32 {
        let goal = target(ui);
        let steps = self.last.map(|(time, _)| ((ui.time - time) * FRAME_RATE + 0.5).floor());
        let value = match (self.last, steps) {
            (Some((_, value)), Some(0.0)) => return value,
            (Some((_, value)), Some(steps)) if (0.0..=MAX_STEPS).contains(&steps) => {
                lerp(goal, value, (1.0 - FOLLOW).powi(steps as i32))
            }
            _ => goal,
        };
        self.last = Some((ui.time, value));
        value
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, UiSnapshot};

    fn load(change: impl FnOnce(&mut UiSnapshot)) -> f32 {
        let mut now = UiSnapshot::default();
        change(&mut now);
        target(&ui(&now, Device::C4, 0.0, &fonts()))
    }

    #[test]
    fn torque_cars_show_the_torque() {
        assert_eq!(load(|now| now.lateral.torque = 0.4), -0.4);
    }

    #[test]
    fn angle_cars_show_the_lateral_acceleration() {
        let angle = |now: &mut UiSnapshot| {
            now.lateral.angle_control = true;
            now.lateral.curvature = Some(0.002);
            now.lateral.desired_curvature = Some(0.003);
            now.car.v_ego_mps = 20.0;
            now.drive.lat_active = true;
        };
        // 0.003 × 20² ÷ 3
        assert!((load(angle) - 0.4).abs() < 1e-6);
        let off = |now: &mut UiSnapshot| {
            angle(now);
            now.drive.lat_active = false;
        };
        assert_eq!(load(off), 0.0);
        let limited = |now: &mut UiSnapshot| {
            angle(now);
            now.vehicle.max_lateral_accel = Some(1.0);
        };
        assert_eq!(load(limited), 1.0);
    }

    #[test]
    fn the_value_follows_a_third_per_frame() {
        let fonts = fonts();
        let mut memory = SteerLoad::default();
        let mut at = |torque: f32, time| {
            let mut now = UiSnapshot::default();
            now.lateral.torque = torque;
            memory.follow(&ui(&now, Device::C4, time, &fonts))
        };
        assert_eq!(at(0.0, 1.0), 0.0);
        assert!((at(-0.9, 1.05) - 0.3).abs() < 1e-6);
        // 같은 화면을 다시 그려도 더 나아가지 않는다.
        assert!((at(-0.9, 1.06) - 0.3).abs() < 1e-6);
        assert_eq!(at(-0.9, 3.0), 0.9);
    }
}
