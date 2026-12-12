//! Reverse screen (gear R), carrot `_ev6_draw_reverse_screen` (v15).
//!
//! The guide lines are an illustrative EV6 reference (opendbc `CarSpecs`:
//! wheelbase 2.90 m, steer ratio 16), not a calibrated camera overlay.
use super::{vehicle::reverse_camera, Palette, DESIGN_HEIGHT, DESIGN_WIDTH};
use crate::models::ClusterUiState;
use crate::renderer::{
    display::{display_speed, speed_unit},
    Anchor, ClusterUiRenderer, Point, Result,
};
use crate::scene::Vec3;
use num_traits::ToPrimitive;

const STEER_RATIO: f64 = 16.0;
const WHEELBASE_M: f64 = 2.90;
const REAR_AXLE_Y_M: f64 = -1.44;
const REAR_BUMPER_Y_M: f64 = -2.34;
const HALF_WIDTH_M: f64 = 0.95;
const PATH_LENGTH_M: f64 = 5.0;
const PATH_STEPS: usize = 60;
const MARKS: [(f64, [u8; 3]); 3] = [
    (1.0, [255, 59, 48]),
    (2.0, [255, 159, 10]),
    (3.0, [52, 199, 89]),
];
const WARN: [u8; 3] = [255, 149, 0];

/// `ev6_reverse_path`: rear-axle path while reversing (kinematic bicycle),
/// x right, y forward, heading clockwise from +y. A positive steering angle
/// (wheel turned left) swings the rear to the car's left.
pub(super) fn reverse_path(steering_angle_deg: f64) -> Vec<(f64, f64, f64)> {
    let curvature = (steering_angle_deg / STEER_RATIO).to_radians().tan() / WHEELBASE_M;
    let step = PATH_LENGTH_M / f64::from(u8::try_from(PATH_STEPS).unwrap_or(60));
    let (mut x, mut y, mut heading) = (0.0, REAR_AXLE_Y_M, 0.0f64);
    let mut points = Vec::with_capacity(PATH_STEPS + 1);
    for _ in 0..=PATH_STEPS {
        points.push((x, y, heading));
        x -= heading.sin() * step;
        y -= heading.cos() * step;
        heading += curvature * step;
    }
    points
}

/// `_ev6_reverse_mark_index`: metres behind the bumper to a path index.
fn mark_index(distance_m: f64) -> usize {
    let travelled = distance_m + REAR_AXLE_Y_M - REAR_BUMPER_Y_M;
    let steps = PATH_STEPS.to_f64().unwrap_or(60.0);
    (travelled / PATH_LENGTH_M * steps)
        .round_ties_even()
        .clamp(0.0, steps)
        .to_usize()
        .unwrap_or(0)
}

fn side((x, y, heading): (f64, f64, f64), offset: f64, z: f64) -> Vec3 {
    Vec3 {
        x: x + heading.cos() * offset,
        y: y - heading.sin() * offset,
        z,
    }
}

fn rgba(color: [u8; 3], alpha: u8) -> [u8; 4] {
    [color[0], color[1], color[2], alpha]
}

impl ClusterUiRenderer {
    /// Both windings, so culling never hides a quad.
    fn reverse_quad(&mut self, corners: [Vec3; 4], color: [u8; 4]) -> Result<()> {
        let [a, b, c, d] = corners;
        for (p, q, r) in [(a, b, c), (a, c, d), (a, c, b), (a, d, c)] {
            self.gfx.triangle3d(p, q, r, color)?;
        }
        Ok(())
    }

    fn draw_reverse_geometry(
        &mut self,
        points: &[(f64, f64, f64)],
        accent: [u8; 3],
        dark: bool,
        blind_spots: (bool, bool),
    ) -> Result<()> {
        let fill = rgba(accent, if dark { 46 } else { 34 });
        for pair in points.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            self.reverse_quad(
                [
                    side(a, -HALF_WIDTH_M, 0.01),
                    side(a, HALF_WIDTH_M, 0.01),
                    side(b, HALF_WIDTH_M, 0.01),
                    side(b, -HALF_WIDTH_M, 0.01),
                ],
                fill,
            )?;
        }
        let line = rgba(accent, 230);
        for offset in [-HALF_WIDTH_M, HALF_WIDTH_M] {
            for pair in points.windows(2) {
                let (a, b) = (pair[0], pair[1]);
                self.reverse_quad(
                    [
                        side(a, offset - 0.07, 0.02),
                        side(a, offset + 0.07, 0.02),
                        side(b, offset + 0.07, 0.02),
                        side(b, offset - 0.07, 0.02),
                    ],
                    line,
                )?;
            }
        }
        for (distance_m, color) in MARKS {
            let point = points[mark_index(distance_m)];
            let (ahead_x, ahead_y) = (-point.2.sin() * 0.12, -point.2.cos() * 0.12);
            let a = side(point, -HALF_WIDTH_M - 0.05, 0.03);
            let b = side(point, HALF_WIDTH_M + 0.05, 0.03);
            let shift = |v: Vec3| Vec3 {
                x: v.x + ahead_x,
                y: v.y + ahead_y,
                z: 0.03,
            };
            self.reverse_quad([a, b, shift(b), shift(a)], rgba(color, 235))?;
        }
        let (left, right) = blind_spots;
        for (active, sign) in [(right, 1.0), (left, -1.0)] {
            if !active {
                continue;
            }
            // amber band fading outward along that side of the car
            for i in 0..6u8 {
                let step = f64::from(i);
                let inner = sign * (1.15 + step * 0.12);
                let outer = sign * (1.27 + step * 0.12);
                let alpha = (170.0 * (1.0 - step / 6.0)).trunc().to_u8().unwrap_or(0);
                let at = |x: f64, y: f64| Vec3 { x, y, z: 0.01 };
                self.reverse_quad(
                    [
                        at(inner, 2.2),
                        at(outer, 2.2),
                        at(outer, -2.5),
                        at(inner, -2.5),
                    ],
                    rgba(WARN, alpha),
                )?;
            }
        }
        Ok(())
    }

    pub(super) fn draw_reverse_screen(&mut self, state: &ClusterUiState) -> Result<()> {
        let colors = self.palette();
        let dark = self.current_theme().is_dark;
        self.gear_background(colors)?;
        let (sx, sy) = (self.width / DESIGN_WIDTH, self.height / DESIGN_HEIGHT);
        let steering_deg = state.steering_angle_deg.unwrap_or(0.0);
        let blind_spots = (state.left_blindspot, state.right_blindspot);
        let points = reverse_path(steering_deg);
        let camera = reverse_camera();

        self.gfx.backend()?.begin_mode3d(&camera);
        let geometry = self.draw_reverse_geometry(&points, colors.accent, dark, blind_spots);
        let end = self.gfx.end_mode3d();
        geometry.and(end)?;

        let sprite = match &self.gear.reverse_sprite {
            Some((_, Some(sprite))) => Some((
                Self::texture_view(&sprite.texture),
                (sprite.width, sprite.height),
                sprite.placement,
            )),
            _ => None,
        };
        if let Some((view, size, placement)) = sprite {
            self.draw_sprite(view, size, placement)?;
        }

        let (width, height) = (self.options.width, self.options.height);
        let mut labels = Vec::with_capacity(MARKS.len());
        for (distance_m, _) in MARKS {
            let point = points[mark_index(distance_m)];
            let anchor = side(point, -HALF_WIDTH_M - 0.45, 0.0);
            let screen = self.gfx.backend()?.world_to_screen(
                openpilot_startup_ui::renderer::Vector3 {
                    x: anchor.x.to_f32().unwrap_or(0.0),
                    y: anchor.y.to_f32().unwrap_or(0.0),
                    z: 0.0,
                },
                &camera,
                [width, height],
            );
            labels.push((
                format!("{distance_m:.0}m"),
                f64::from(screen.x) / sx,
                f64::from(screen.y) / sy,
            ));
        }

        self.gfx.push_matrix()?;
        let result = self.gfx.scale(sx, sy, 1.0).and_then(|()| {
            self.draw_reverse_text(state, colors, &labels, steering_deg, blind_spots)
        });
        let pop = self.gfx.pop_matrix();
        result.and(pop)
    }

    fn draw_reverse_text(
        &mut self,
        state: &ClusterUiState,
        colors: Palette,
        labels: &[(String, f64, f64)],
        steering_deg: f64,
        (left, right): (bool, bool),
    ) -> Result<()> {
        let rgb = |color: [u8; 3]| rgba(color, 255);
        for (label, x, y) in labels {
            self.draw_text(label, *x, *y, 24.0, rgb(colors.muted), Anchor::Center)?;
        }
        let korean = self.korean();
        self.draw_text("R", 70.0, 150.0, 140.0, rgb(colors.text), Anchor::Left)?;
        self.draw_text(
            if korean { "후진" } else { "Reverse" },
            190.0,
            180.0,
            34.0,
            rgb(colors.muted),
            Anchor::Left,
        )?;
        let speed = display_speed(state.speed_kph.abs(), self.is_metric);
        self.draw_text(
            &format!("{speed:.0}"),
            70.0,
            330.0,
            84.0,
            rgb(colors.text),
            Anchor::Left,
        )?;
        self.draw_text(
            speed_unit(self.is_metric),
            if speed < 9.5 { 150.0 } else { 190.0 },
            350.0,
            30.0,
            rgb(colors.muted),
            Anchor::Left,
        )?;

        self.draw_reverse_side(colors, steering_deg, (left, right))
    }

    fn draw_reverse_side(
        &mut self,
        colors: Palette,
        steering_deg: f64,
        (left, right): (bool, bool),
    ) -> Result<()> {
        let rgb = |color: [u8; 3]| rgba(color, 255);
        let korean = self.korean();
        let (x0, x1) = (1500.0, 1860.0);
        let steer_text = if steering_deg.abs() < 5.0 {
            (if korean { "가운데" } else { "Centre" }).to_owned()
        } else if korean {
            format!(
                "{} {:.0}°",
                if steering_deg > 0.0 {
                    "왼쪽"
                } else {
                    "오른쪽"
                },
                steering_deg.abs()
            )
        } else {
            format!(
                "{} {:.0}°",
                if steering_deg > 0.0 { "Left" } else { "Right" },
                steering_deg.abs()
            )
        };
        self.draw_text(
            if korean { "핸들" } else { "Wheel" },
            x0,
            110.0,
            28.0,
            rgb(colors.muted),
            Anchor::Left,
        )?;
        self.draw_text(
            &steer_text,
            x1,
            110.0,
            40.0,
            rgb(colors.text),
            Anchor::Right,
        )?;
        self.gfx.line(
            Point { x: x0, y: 150.0 },
            Point { x: x1, y: 150.0 },
            2.0,
            rgb(colors.line),
        )?;
        self.draw_text(
            if korean { "후측방" } else { "Blind spot" },
            x0,
            200.0,
            28.0,
            rgb(colors.muted),
            Anchor::Left,
        )?;
        let sides = [
            (if korean { "좌" } else { "L" }, left),
            (if korean { "우" } else { "R" }, right),
        ];
        for (i, (label, active)) in sides.into_iter().enumerate() {
            let cx = 1700.0 + 130.0 * f64::from(u8::try_from(i).unwrap_or(0));
            self.gfx.circle(
                Point { x: cx, y: 200.0 },
                14.0,
                rgb(if active { WARN } else { colors.line }),
            )?;
            self.draw_text(
                label,
                cx + 26.0,
                200.0,
                28.0,
                rgb(if active { colors.text } else { colors.muted }),
                Anchor::Left,
            )?;
        }
        self.draw_text(
            if korean {
                "후방 카메라와 주변을 함께 확인하세요"
            } else {
                "Check the rear camera and surroundings"
            },
            x0,
            420.0,
            24.0,
            rgb(colors.muted),
            Anchor::Left,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn path_and_marks_follow_carrot() {
        let straight = reverse_path(0.0);
        assert_eq!(straight.len(), PATH_STEPS + 1);
        assert!((straight[PATH_STEPS].1 - (REAR_AXLE_Y_M - PATH_LENGTH_M)).abs() < 1e-9);
        // wheel turned left swings the rear to the car's left (negative x)
        let left = reverse_path(360.0);
        assert!(left[PATH_STEPS].0 < -0.1);
        assert_eq!(mark_index(1.0), 23);
        assert_eq!(mark_index(3.0), 47);
    }
}
