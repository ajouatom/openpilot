//! C3 가장자리 빛. 위는 조향, 아래는 크루즈이고 켜져 있는 동안 당근색으로 빛난다.

use core::f32::consts::PI;

use scene::{Painter, Point};

use crate::state::{DriveState, cruise_state, steer_state};
use crate::tokens::{motion, state_glow};
use crate::{Phase, Shown, Ui, ease_out};

/// 당근색과 아이보리의 밝기를 따로 따라가게 해 상태가 바뀔 때 섞이며 넘어간다.
#[derive(Clone, Copy, Debug, Default)]
struct Levels {
    last: Option<f64>,
    on: f32,
    taken_over: f32,
    /// 꺼지기 전 마지막 상태. 꺼지며 모이는 빛의 색이 된다
    lit: DriveState,
}

impl Levels {
    fn follow(&mut self, time: f64, state: DriveState) {
        let goal = |wanted| f32::from(u8::from(state == wanted));
        let (on, taken_over) = (goal(DriveState::Engaged), goal(DriveState::Override));
        let dt = self.last.map_or(f32::INFINITY, |last| (time - last) as f32);
        self.last = Some(time);
        if !(-0.02..=motion::GAP).contains(&dt) {
            (self.on, self.taken_over, self.lit) = (on, taken_over, state);
            return;
        }
        self.on = approach(self.on, on, dt);
        self.taken_over = approach(self.taken_over, taken_over, dt);
        if state != DriveState::Off {
            self.lit = state;
        }
    }
}

fn approach(value: f32, goal: f32, dt: f32) -> f32 {
    let t = state_glow::C3;
    let pace = if goal > value { t.rise } else { t.fall };
    value + (goal - value) * (1.0 - (-dt.max(0.0) / pace).exp())
}

#[derive(Debug, Default)]
struct EdgeGlow {
    levels: Levels,
    phase: Phase,
}

impl EdgeGlow {
    fn draw(&mut self, ui: &Ui<'_>, y: f32, state: DriveState, p: &mut Painter<'_>) {
        let t = state_glow::C3;
        self.levels.follow(ui.time, state);
        let shown = self.phase.follow(ui, state != DriveState::Off);
        let (width, center) = (ui.width(), Point::new(ui.width() / 2.0, y));
        let wide = match shown.flow {
            None => 1.0,
            Some(flow) if shown.on => 0.22 + 0.78 * ease_out(flow),
            Some(flow) => 1.0 - 0.72 * ease_out(flow),
        };
        let levels = [(t.on, self.levels.on), (t.override_, self.levels.taken_over * t.override_strength)];
        for (color, level) in levels.into_iter().filter(|(_, level)| *level >= 0.01) {
            p.glow(center, width * t.wide_x * wide, t.wide_y, color, t.wide_alpha * level);
            p.glow(center, width * t.rim_x * wide, t.rim_y, color, t.rim_alpha * level);
        }
        self.draw_flow(ui, center, shown, p);
    }

    /// 켜지면 빛이 가운데에서 양쪽으로 한 번 퍼지고, 꺼지면 가운데로 모이며 사라진다.
    fn draw_flow(&self, ui: &Ui<'_>, center: Point, shown: Shown, p: &mut Painter<'_>) {
        let Some(flow) = shown.flow else { return };
        let t = state_glow::C3;
        let u = if shown.on { ease_out(flow) } else { 1.0 - ease_out(flow) };
        let strength = (PI * (flow * 0.92 + 0.08).min(1.0)).sin();
        let color = match self.levels.lit {
            DriveState::Override => t.override_,
            _ if shown.on => t.sweep,
            _ => t.on,
        };
        for side in [-1.0, 1.0] {
            let at = Point::new(center.x + side * u * ui.width() * t.travel, center.y);
            p.glow(at, t.sweep_x, t.sweep_y, color, t.sweep_alpha * strength);
            p.glow(at, t.core_x, t.core_y, t.core, t.core_alpha * strength);
        }
    }
}

#[derive(Debug, Default)]
pub struct StateGlow {
    steer: EdgeGlow,
    cruise: EdgeGlow,
}

impl StateGlow {
    pub fn draw(&mut self, ui: &Ui<'_>, p: &mut Painter<'_>) {
        self.steer.draw(ui, 0.0, steer_state(ui.now), p);
        self.cruise.draw(ui, ui.height(), cruise_state(ui.now), p);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn taking_over_blends_from_carrot_to_ivory() {
        let mut levels = Levels::default();
        levels.follow(0.0, DriveState::Engaged);
        assert_eq!((levels.on, levels.taken_over), (1.0, 0.0));
        levels.follow(0.05, DriveState::Override);
        assert!(levels.on > 0.8 && levels.taken_over > 0.3 && levels.taken_over < 0.4);
        levels.follow(0.10, DriveState::Off);
        assert_eq!(levels.lit, DriveState::Override);
    }

    #[test]
    fn a_long_gap_starts_over() {
        let mut levels = Levels::default();
        levels.follow(0.0, DriveState::Engaged);
        levels.follow(3.0, DriveState::Off);
        assert_eq!((levels.on, levels.lit), (0.0, DriveState::Off));
    }
}
