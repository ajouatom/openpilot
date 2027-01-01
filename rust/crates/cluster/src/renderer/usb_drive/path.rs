//! C4 path tint and edge lighting on the wide USB panel (carrot `usb_path.py`).
use super::super::{ClusterUiRenderer, Point, Rect, Result};
use crate::{
    config::{DESIGN_HEIGHT, EGO_FORWARD_M},
    models::ClusterUiState,
    renderer::camera_overlay::{screen_xy_within, CameraOverlayProjection},
    scene::{MeshStrip, Vec3},
};
use num_traits::AsPrimitive;

const ON: [u8; 3] = [245, 138, 69];
const OFF: [u8; 3] = [212, 207, 197];
const HELD: [u8; 3] = [243, 178, 133];
const BRAKE: [u8; 3] = [240, 56, 78];
pub(super) const BLINK: [u8; 3] = [66, 194, 133];

fn smooth(x: f64) -> f64 {
    let x = x.clamp(0., 1.);
    x * x * (3. - 2. * x)
}

#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
fn byte(value: f64) -> u8 {
    value.round_ties_even().clamp(0., 255.) as u8
}

/// Same elapsed-time transitions as `onroad_native` `road/path_tint.rs`.
pub(in crate::renderer) struct PathTint {
    last: Option<f64>,
    driving: bool,
    switched: Option<f64>,
    /// Centre, strength and colour of the light that runs along the path.
    pub sweep: Option<(f64, f64, [u8; 3])>,
    own: f64,
    red: f64,
    touch: f64,
    taken: bool,
    lit: bool,
    run: f64,
}

impl Default for PathTint {
    fn default() -> Self {
        Self {
            last: None,
            driving: false,
            switched: None,
            sweep: None,
            own: 1.,
            red: 0.,
            touch: 0.,
            taken: false,
            lit: false,
            run: 0.,
        }
    }
}

impl PathTint {
    pub fn update(&mut self, state: &ClusterUiState, now: f64) {
        let dt = self.last.map_or(1., |last| now - last);
        self.last = Some(now);
        let driving = state.path_driving();
        let held = driving && state.usb.driver_override;
        let drop = if driving && !held {
            state.usb.path_slowdown_kph.unwrap_or(0.)
        } else {
            0.
        };
        let reset = !(-0.02..=0.6).contains(&dt);
        if reset {
            self.switched = None;
            self.touch = 0.;
            self.run = 0.;
            self.taken = held;
            self.lit = drop > 3.;
            self.own = if held { 0. } else { 1. };
        } else {
            if driving != self.driving {
                self.switched = Some(now);
            }
            let dt = dt.max(0.);
            self.touch = if held { self.touch + dt } else { 0. };
            self.taken = held && (self.taken || state.usb.pedal_override || self.touch >= 0.199);
            let step = if self.taken { -dt / 0.3 } else { dt / 0.75 };
            self.own = (self.own + step).clamp(0., 1.);
            let turns = if self.lit { drop < 1.2 } else { drop > 3. };
            self.run = if turns { self.run + dt } else { 0. };
            if self.run >= if self.lit { 0.299 } else { 0.149 } {
                self.lit = !self.lit;
                self.run = 0.;
            }
        }
        let goal = if self.lit {
            0.3 + 0.48 * ((drop - 3.) / 15.).clamp(0., 1.)
        } else {
            0.
        };
        let tau = if goal > self.red { 0.35 } else { 0.45 };
        self.red = if reset {
            goal
        } else {
            goal + (self.red - goal) * (-dt / tau).exp()
        };
        if self.red < 0.004 {
            self.red = 0.;
        }
        // On engagement and retake the light moves away from the car, on
        // disengagement it returns. Never resume an old sweep on reconnect.
        self.driving = driving;
        self.sweep = None;
        let mut flow = self.switched.map_or(1., |switched| {
            (now - switched) / if driving { 0.7 } else { 0.5 }
        });
        if flow >= 1. && driving && !held {
            flow = self.own;
        }
        if (0. ..1.).contains(&flow) {
            let away = (1. - flow).powi(3);
            let center = if driving { 1. - away } else { away };
            let strength = 0.72 * (std::f64::consts::PI * (flow * 0.92 + 0.08)).sin();
            let color = if driving { HELD } else { [230, 226, 218] };
            self.sweep = Some((center, strength, color));
        }
    }

    /// `u` is screen height above the near end, 0..1.
    #[must_use]
    pub fn paint(&self, u: f64, driving: bool) -> ([u8; 3], f64) {
        let (near, mid, far) = if driving {
            (0.24, 0.18, 0.07)
        } else {
            (0.12, 0.09, 0.03)
        };
        let base = if u < 0.55 {
            near + (mid - near) * u / 0.55
        } else {
            mid + (far - mid) * (u - 0.55) / 0.45
        };
        let lane = if driving { ON } else { OFF };
        if self.own.to_bits() == 1_f64.to_bits() && self.red == 0. {
            return (lane, base);
        }
        let own = smooth(((1. - (1. - self.own).powi(3)) * 1.22 - u) / 0.22);
        let slow = smooth((u - 1. + self.red * 1.5) / 0.5);
        let held = if u < 0.55 {
            0.2 - 0.05 * u / 0.55
        } else {
            0.15 - 0.09 * (u - 0.55) / 0.45
        };
        let mut alpha = held + (base - held) * own;
        alpha += (0.2 + 0.02 * u - alpha).max(0.) * slow;
        let rgb = std::array::from_fn(|i| {
            let (a, b, r) = (f64::from(HELD[i]), f64::from(lane[i]), f64::from(BRAKE[i]));
            byte((a + (b - a) * own) * (1. - slow) + r * slow)
        });
        (rgb, alpha)
    }
}

type Vertex = ([f64; 3], [u8; 4]);

fn lerp(a: [f64; 3], b: [f64; 3], amount: f64) -> [f64; 3] {
    std::array::from_fn(|i| a[i] + (b[i] - a[i]) * amount)
}

/// Quads with interpolated vertex colours in one batch; a clipped row is never
/// bridged. Without `view` the vertices stay in the 3D scene.
#[allow(clippy::too_many_lines)] // one pass over the rows, as the source
fn path_quads(
    strips: &[MeshStrip],
    state: &ClusterUiState,
    tint: &PathTint,
    view: Option<(&CameraOverlayProjection, f64, f64)>,
) -> Vec<Vertex> {
    let mut quads = Vec::new();
    let Some(body) = strips.first() else {
        return quads;
    };
    let rails = strips.len() == 3;
    let driving = state.path_driving();
    let scene = |strip: &MeshStrip, p: Vec3| [p.x + strip.x_offset_m, p.y, p.z];
    let mut rows = Vec::new();
    for (i, (a, b)) in body.left.iter().zip(body.right.iter()).enumerate() {
        let (a, b) = (*a, *b);
        if let Some((view, shift, z_offset)) = view {
            // Keep the first off-screen row: the scissor trims the quad at the
            // panel edge even when the samples are several metres apart.
            let project = |p: Vec3| {
                let p = Vec3::new(p.x + body.x_offset_m, p.y, p.z);
                screen_xy_within(p, view, shift, z_offset, 2. * view.dest.height)
            };
            let (Some(left), Some(right)) = (project(a), project(b)) else {
                continue;
            };
            let y = (left.y + right.y) * 0.5;
            rows.push((i, [left.x, left.y, 0.], [right.x, right.y, 0.], y));
        } else {
            let y = 1. / (a.y - EGO_FORWARD_M).max(1.);
            rows.push((i, scene(body, a), scene(body, b), y));
        }
    }
    if rows.len() < 2 {
        return quads;
    }
    let far = rows.iter().map(|row| row.3).fold(f64::INFINITY, f64::min);
    let mut near = rows
        .iter()
        .map(|row| row.3)
        .fold(f64::NEG_INFINITY, f64::max);
    if let Some((view, ..)) = view {
        near = near.min(view.dest.y + view.dest.height);
    }
    let mut previous: Option<(usize, Vec<Vertex>)> = None;
    for (i, left, right, y) in rows {
        let u = ((near - y) / (near - far).max(0.0001)).max(0.);
        let (color, alpha) = tint.paint(u, driving);
        // C4 edge falloff without fourteen stacked transparent strips.
        let edge = 1. - (1. - alpha) * (1. - alpha * 0.15).powi(14);
        let gap = left
            .iter()
            .zip(right)
            .map(|(a, b)| (a - b) * (a - b))
            .sum::<f64>()
            .sqrt();
        let reach = if rails {
            0.294
        } else {
            (0.658 / (body.right[i].x - body.left[i].x).max(0.5)).min(0.5)
        };
        let with = |rgb: [u8; 3], a: f64| [rgb[0], rgb[1], rgb[2], byte(a * 255.)];
        let mid = with(color, alpha);
        let outer = with(color, edge);
        let mut row = vec![
            (left, outer),
            (lerp(left, right, reach), mid),
            (lerp(right, left, reach), mid),
            (right, outer),
        ];
        if let Some((center, strength, light)) = tint.sweep {
            let radius = (1. - center) * 0.34
                + if view.is_some() {
                    19. / (near - far).max(1.)
                } else {
                    0.07
                };
            let fade = (1. - (u - center).abs() / radius).max(0.);
            let glow = with(
                light,
                strength * (std::f64::consts::FRAC_PI_2 * fade).sin().powi(2),
            );
            row.push((left, glow));
            row.push((right, glow));
        }
        if rails {
            let strength = if driving { 1. } else { 0.72 };
            let mut opacity = if u < 0.75 {
                strength * (1. - 0.16 * u / 0.75)
            } else {
                0.34 + (strength * 0.84 - 0.34) * (1. - u) / 0.25
            };
            opacity *= if view.is_some() {
                (y - far) / 65.
            } else {
                (1. - u) * 4.
            }
            .min(1.);
            let rail = with(if state.usb.brake_lights { BRAKE } else { color }, opacity);
            if view.is_some() {
                let half = (gap * 0.0275).clamp(1.15, 4.68);
                for [x, y, z] in [left, right] {
                    row.push(([x - half, y, z], rail));
                    row.push(([x + half, y, z], rail));
                }
            } else {
                for strip in &strips[1..] {
                    row.push((scene(strip, strip.left[i]), rail));
                    row.push((scene(strip, strip.right[i]), rail));
                }
            }
        }
        if let Some((last, previous)) = &previous {
            if i == last + 1 {
                for k in [0, 1, 2].into_iter().chain((4..row.len()).step_by(2)) {
                    quads.extend([previous[k], previous[k + 1], row[k + 1], row[k]]);
                }
            }
        }
        previous = Some((i, row));
    }
    quads
}

impl ClusterUiRenderer {
    pub(in crate::renderer) fn draw_usb_path(
        &mut self,
        strips: &[MeshStrip],
        state: &ClusterUiState,
        view: Option<(&CameraOverlayProjection, f64)>,
    ) -> Result<()> {
        let Some(tint) = &self.usb.tint else {
            return Ok(());
        };
        let z_offset = self.camera_overlay.z_offset_m;
        let quads = path_quads(
            strips,
            state,
            tint,
            view.map(|(view, shift)| (view, shift, z_offset)),
        );
        self.gfx.quads(&quads)
    }

    /// C4 side light: wash, rim and outward sweep at the left edge (`x` 0) or
    /// the right edge of the driving panel.
    pub(super) fn draw_side_light(
        &mut self,
        x: f64,
        color: [u8; 3],
        phase: Option<f64>,
    ) -> Result<()> {
        let height: f64 = DESIGN_HEIGHT.as_();
        let paint = |opacity: f64| [color[0], color[1], color[2], byte(255. * opacity)];
        let clear = paint(0.);
        let pulse = phase.map_or(1., |p| (p * std::f64::consts::PI).sin());
        let strength = if phase.is_some() { 0.62 } else { 0.5 } * pulse;
        let reach = height * (78. / 240.);
        self.glow(
            x,
            [reach, height * 0.56],
            paint(strength * if phase.is_some() { 0.95 } else { 1.05 }),
        )?;
        if let Some(phase) = phase {
            let inside = (1. - phase).powi(3) * reach * 1.5;
            self.glow(
                if x == 0. { inside } else { x - inside },
                [reach * 0.55, height * 0.3],
                paint(0.42 * pulse),
            )?;
        }
        let bright = paint((strength * 2.1).min(1.));
        let rim = (height * 4. / 240.).round_ties_even();
        let left = if x == 0. { 0. } else { x - rim };
        let y = (height * 0.12).round_ties_even();
        let fade = (height * 0.21).round_ties_even();
        self.gfx
            .gradient_v(Rect::new(left, y, rim, fade), clear, bright)?;
        self.gfx.rectangle(
            Rect::new(left, y + fade, rim, height - 2. * (y + fade)),
            bright,
        )?;
        self.gfx
            .gradient_v(Rect::new(left, height - y - fade, rim, fade), bright, clear)
    }

    fn glow(&mut self, x: f64, [rx, ry]: [f64; 2], color: [u8; 4]) -> Result<()> {
        let height: f64 = DESIGN_HEIGHT.as_();
        self.gfx.push_matrix()?;
        let result = self
            .gfx
            .translate(x, height / 2., 0.)
            .and_then(|()| self.gfx.scale(1., ry / rx, 1.))
            .and_then(|()| {
                self.gfx.circle_gradient(
                    Point::new(0., 0.),
                    rx.trunc(),
                    color,
                    [color[0], color[1], color[2], 0],
                )
            });
        let cleanup = self.gfx.pop_matrix();
        result.and(cleanup)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Expected values from `usb_path.PathTint` (carrot-wip baff0a86b).
    #[test]
    fn tint_follows_the_source_through_engage_touch_and_slowdown() {
        let mut tint = PathTint::default();
        let mut state = ClusterUiState::default();
        let mut got = Vec::new();
        for step in 0..SCRIPT_STEPS {
            let (engaged, held, drop) = script(step);
            state.usb.path_engaged = Some(engaged);
            state.usb.driver_override = held;
            state.usb.path_slowdown_kph = Some(drop);
            tint.update(&state, 10. + 0.1 * f64::from(step));
            if step % 5 == 4 {
                let (rgb, alpha) = tint.paint(0.3, engaged);
                let sweep = tint.sweep.map_or((-1., 0.), |s| (s.0, s.1));
                got.push((rgb, alpha, sweep));
            }
        }
        assert_eq!(got.len(), EXPECTED.len());
        for (got, want) in got.iter().zip(EXPECTED) {
            assert_eq!(got.0, want.0, "{got:?} {want:?}");
            for (a, b) in [
                (got.1, want.1),
                ((got.2).0, (want.2).0),
                ((got.2).1, (want.2).1),
            ] {
                assert!((a - b).abs() < 1e-9, "{got:?} {want:?}");
            }
        }
    }

    const SCRIPT_STEPS: u32 = 60;
    fn script(step: u32) -> (bool, bool, f64) {
        (
            (5..50).contains(&step),
            (15..22).contains(&step),
            if (28..42).contains(&step) { 14. } else { 0. },
        )
    }
    include!("path_expected.rs");
}
