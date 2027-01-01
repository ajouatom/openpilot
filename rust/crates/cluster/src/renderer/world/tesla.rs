//! Mode 8 (`CLUSTER_SCREEN_MODE_TESLA_WORLDVIEW`): original Tesla FSD-inspired
//! 3D `WorldView` scene — deep graphite studio atmosphere, full-height road with
//! unobstructed ego framing, animated cyan-blue FSD trajectory tentacle with
//! lane-change highlight carpet, 3D floating intersection traffic light & glowing
//! red stop bar, studio-lit ego EV with blindspot arcs, and depth-sorted vehicles.
#![allow(
    clippy::cast_precision_loss,
    clippy::too_many_arguments,
    clippy::too_many_lines
)]
use super::obj::ObjMesh;
use crate::{
    config::{CLUSTER_SCREEN_MODE_TESLA_WORLDVIEW, EGO_FORWARD_M},
    models::ClusterUiState,
    renderer::{ClusterUiRenderer, FrameClock, ModelResource, Rect, Result},
    scene::{CameraSpec, Vec3},
};
use num_traits::ToPrimitive;
use std::path::Path;

const MODELS_DIR: &str = "openpilot/selfdrive/carrot/cluster/assets/models";
const STUDIO_BG: [u8; 3] = [9, 12, 18];
const STUDIO_LIGHT: [f64; 3] = [-0.24, -0.46, 0.85];

fn ego_model_key(fingerprint: &str) -> &'static str {
    match fingerprint {
        "HYUNDAI_IONIQ_5" | "HYUNDAI_IONIQ_5_PE" | "HYUNDAI_IONIQ_5_N" => "ioniq5",
        "HYUNDAI_STARIA_4TH_GEN" | "HYUNDAI_STARIA_EV" => "staria",
        "HYUNDAI_TUCSON_4TH_GEN" => "tucson",
        "KIA_CARNIVAL_4TH_GEN" => "carnival",
        "KIA_EV9" => "ev9",
        "KIA_SPORTAGE_5TH_GEN" => "sportage",
        _ => "ev6",
    }
}

fn ego_model_relpath(key: &str) -> String {
    if key == "ev6" {
        format!("{MODELS_DIR}/ev6/ev6_cluster.obj")
    } else {
        format!("{MODELS_DIR}/others/{key}_cluster.obj")
    }
}

fn ego_material(name: &str) -> [u8; 4] {
    match name {
        "body" => [244, 247, 252, 255],
        "wheel" | "Material.003" | "Material.004" | "Material.005" | "Material.006" => {
            [18, 21, 27, 255]
        }
        "besi_roda" => [66, 74, 86, 255],
        "light" => [206, 232, 255, 255],
        "stop_light" => [255, 42, 46, 255],
        "riting" => [255, 166, 28, 255],
        "Material" => [186, 194, 206, 255],
        "Material.002" => [72, 78, 90, 255],
        "other_body" => [190, 198, 210, 255],
        "cabin" => [20, 26, 36, 255],
        _ => name
            .strip_prefix("rgb_")
            .filter(|hex| hex.len() == 6)
            .and_then(|hex| {
                let ch = |at: usize| u8::from_str_radix(hex.get(at..at + 2)?, 16).ok();
                Some([ch(0)?, ch(2)?, ch(4)?, 255])
            })
            .unwrap_or([208, 216, 226, 255]),
    }
}

fn traffic_material(name: &str) -> [u8; 4] {
    match name {
        "body" | "other_body" => [138, 148, 164, 255],
        "cabin" => [24, 30, 40, 255],
        "wheel" | "Material.003" | "Material.004" | "Material.005" | "Material.006" => {
            [16, 19, 24, 255]
        }
        "stop_light" => [196, 48, 48, 255],
        "light" => [178, 206, 234, 255],
        _ => [108, 118, 134, 255],
    }
}

fn normalize3(v: [f64; 3]) -> [f64; 3] {
    let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if len <= 1e-6 {
        [0.0, 0.0, 1.0]
    } else {
        [v[0] / len, v[1] / len, v[2] / len]
    }
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn lerp_rgb(bg: [u8; 3], fg: [u8; 3], t: f64) -> [u8; 4] {
    let k = t.clamp(0.0, 1.0);
    let mix = |a: u8, b: u8| {
        (f64::from(a) + (f64::from(b) - f64::from(a)) * k)
            .round()
            .to_u8()
            .unwrap_or(a)
    };
    [mix(bg[0], fg[0]), mix(bg[1], fg[1]), mix(bg[2], fg[2]), 255]
}

fn bake_studio_shading(mesh: &mut ObjMesh) {
    let light = normalize3(STUDIO_LIGHT);
    let view = normalize3([0.0, -0.82, 0.57]);
    let half = normalize3([light[0] + view[0], light[1] + view[1], light[2] + view[2]]);
    let count = mesh.colors.len() / 4;
    for i in 0..count {
        let base = [
            f64::from(mesh.colors[i * 4]) / 255.0,
            f64::from(mesh.colors[i * 4 + 1]) / 255.0,
            f64::from(mesh.colors[i * 4 + 2]) / 255.0,
        ];
        if base[0] > 0.72 && base[1] < 0.25 && base[2] < 0.25 {
            continue;
        }
        let n = normalize3([
            f64::from(mesh.normals[i * 3]),
            f64::from(mesh.normals[i * 3 + 1]),
            f64::from(mesh.normals[i * 3 + 2]),
        ]);
        let ndl = dot3(n, light).max(0.0);
        let rim = (1.0 - dot3(n, view).abs()).powf(2.6);
        let spec = dot3(n, half).max(0.0).powf(26.0);
        let lum = 0.2126 * base[0] + 0.7152 * base[1] + 0.0722 * base[2];
        let shade = 0.58 + 0.44 * ndl;
        // Subtle cool-blue Tesla studio rim highlight
        let rim_tint = [0.76, 0.88, 1.0];
        for (c, &base_c) in base.iter().enumerate() {
            let v = base_c * shade
                + spec * (0.12 + 0.28 * lum)
                + rim * 0.16 * lum * rim_tint[c];
            mesh.colors[i * 4 + c] = (v.clamp(0.0, 1.0) * 255.0)
                .round()
                .to_u8()
                .unwrap_or(255);
        }
    }
}

fn load_shaded_model(
    gfx: &mut crate::renderer::Graphics,
    path: &Path,
    mat: fn(&str) -> [u8; 4],
) -> Option<ModelResource> {
    if !path.is_file() {
        return None;
    }
    let mut obj = ObjMesh::load_with(path, mat).ok()?;
    bake_studio_shading(&mut obj);
    let mesh = gfx.mesh(&obj.vertices, &obj.normals, &obj.colors).ok()?;
    gfx.upload_mesh(&mesh, false).ok()?;
    gfx.model_from_mesh(mesh).ok()
}

/// Evaluate road centerline curvature `x(y_fwd)` in meters (right-positive in cluster 3D space).
fn road_center_x(state: &ClusterUiState, y_fwd: f64) -> f64 {
    if !state.worldview_traj_x.is_empty()
        && state.worldview_traj_x.len() == state.worldview_traj_y.len()
    {
        let xs = &state.worldview_traj_x;
        let ys = &state.worldview_traj_y;
        if y_fwd <= xs[0] {
            return -ys[0];
        }
        for i in 0..xs.len().saturating_sub(1) {
            let (x0, x1) = (xs[i], xs[i + 1]);
            if y_fwd <= x1 && (x1 - x0).abs() > 1e-3 {
                let t = ((y_fwd - x0) / (x1 - x0)).clamp(0.0, 1.0);
                return -(ys[i] + (ys[i + 1] - ys[i]) * t);
            }
        }
    }
    if state.model_path.len() >= 2 {
        let pts = &state.model_path;
        if y_fwd <= pts[0].forward_m {
            return pts[0].lateral_m;
        }
        for i in 0..pts.len() - 1 {
            let (a, b) = (&pts[i], &pts[i + 1]);
            if y_fwd <= b.forward_m && (b.forward_m - a.forward_m).abs() > 1e-3 {
                let t = ((y_fwd - a.forward_m) / (b.forward_m - a.forward_m)).clamp(0.0, 1.0);
                return a.lateral_m + (b.lateral_m - a.lateral_m) * t;
            }
        }
        return pts[pts.len() - 1].lateral_m;
    }
    let curv = state
        .planned_curvature_m_inv
        .unwrap_or(state.steering * 0.008)
        .clamp(-0.04, 0.04);
    0.5 * curv * y_fwd * y_fwd
}

fn eval_lane_x(
    state: &ClusterUiState,
    offset_lanes: f64,
    points: &[crate::models::ModelPathPoint],
    shift_m: f64,
    y_fwd: f64,
) -> f64 {
    if points.len() >= 2 {
        if y_fwd <= points[0].forward_m {
            return points[0].lateral_m + shift_m;
        }
        for i in 0..points.len() - 1 {
            let (a, b) = (&points[i], &points[i + 1]);
            if y_fwd <= b.forward_m && (b.forward_m - a.forward_m).abs() > 1e-3 {
                let t = ((y_fwd - a.forward_m) / (b.forward_m - a.forward_m)).clamp(0.0, 1.0);
                return a.lateral_m + (b.lateral_m - a.lateral_m) * t + shift_m;
            }
        }
    }
    let lane_w = state.lane_width_m.clamp(3.0, 4.2);
    road_center_x(state, y_fwd) + offset_lanes * lane_w
}

impl ClusterUiRenderer {
    pub(crate) fn is_tesla_worldview_mode(&self, state: &ClusterUiState) -> bool {
        self.effective_screen_mode(state) == CLUSTER_SCREEN_MODE_TESLA_WORLDVIEW
    }

    fn ensure_tesla_models(&mut self, fingerprint: &str) {
        let key = ego_model_key(fingerprint);
        if self
            .world
            .tesla_ego
            .as_ref()
            .is_none_or(|(loaded, _)| loaded != key)
        {
            let primary = self.root.join(ego_model_relpath(key));
            let fallback = self.root.join(ego_model_relpath("ev6"));
            let model = load_shaded_model(&mut self.gfx, &primary, ego_material)
                .or_else(|| load_shaded_model(&mut self.gfx, &fallback, ego_material));
            self.world.tesla_ego = Some((key.to_owned(), model));
        }
        if !self.world.tesla_traffic_attempted {
            self.world.tesla_traffic_attempted = true;
            let path = self.root.join(ego_model_relpath("ev6"));
            self.world.tesla_traffic = load_shaded_model(&mut self.gfx, &path, traffic_material);
        }
    }

    /// Renders the original Tesla FSD-inspired 3D `WorldView` scene for Mode 8.
    pub(crate) fn render_tesla_world(
        &mut self,
        state: &ClusterUiState,
        clock: FrameClock,
        lights: (bool, bool),
    ) -> Result<()> {
        self.ensure_tesla_models(&state.car_fingerprint);
        self.gfx.clear(STUDIO_BG)?;

        // Soft Tesla twilight horizon backdrop (all opaque RGB bands, FBO alpha stays 255).
        self.draw_studio_backdrop()?;

        // Elevated Tesla FSD chase camera: spacious forward vista with ego planted low-center.
        let camera = CameraSpec {
            position: Vec3::new(0.0, -7.8, 4.45),
            target: Vec3::new(0.0, 21.0, 0.30),
            fovy_deg: 36.5,
        };
        let lane_w = state.lane_width_m.clamp(3.0, 4.2);

        self.gfx.begin_mode3d(&camera)?;
        let res = (|| -> Result<()> {
            self.draw_tesla_asphalt(state, lane_w)?;
            self.draw_tesla_lane_change_carpet(state, lane_w)?;
            self.draw_tesla_lane_lines(state, lane_w, clock.perf_counter)?;
            self.draw_tesla_crosswalk_and_stopline(state, lane_w)?;
            self.draw_tesla_floor_arrows(state, lane_w)?;
            self.draw_tesla_fsd_tentacle(state, lane_w, clock.perf_counter)?;
            self.draw_tesla_overhead_traffic_light(state)?;
            self.draw_tesla_ego(state, lights, clock.perf_counter)?;
            self.draw_tesla_surrounding_agents(state, lane_w)?;
            Ok(())
        })();
        let end = self.gfx.end_mode3d();
        res.and(end)
    }

    fn draw_studio_backdrop(&mut self) -> Result<()> {
        self.gfx.push_matrix()?;
        let res = (|| -> Result<()> {
            self.gfx
                .scale(self.width / 1920.0, self.height / 480.0, 1.0)?;
            // Silky-smooth 48-step twilight horizon glow band (all opaque RGB, FBO alpha=255).
            let horizon_y = 112.0_f64;
            let spread = 78.0_f64;
            let steps = 48usize;
            let step_h = 224.0 / (steps as f64);
            for i in 0..steps {
                let y = (i as f64) * step_h;
                let dy = (y + step_h * 0.5 - horizon_y) / spread;
                let glow = (-dy * dy * 1.8).exp();
                let col = lerp_rgb(STUDIO_BG, [19, 29, 48], glow);
                self.gfx
                    .rectangle(Rect::new(0.0, y, 1920.0, step_h + 1.0), col)?;
            }
            Ok(())
        })();
        let pop = self.gfx.pop_matrix();
        res.and(pop)
    }

    fn draw_quad_flat(&mut self, pts: [Vec3; 4], color: [u8; 4]) -> Result<()> {
        self.gfx.triangle3d(pts[0], pts[1], pts[2], color)?;
        self.gfx.triangle3d(pts[0], pts[2], pts[3], color)
    }

    fn draw_tesla_asphalt(&mut self, state: &ClusterUiState, lane_w: f64) -> Result<()> {
        let half_road = lane_w * 3.1;
        // Soft matte Tesla dark-slate road smoothly dissolving into studio horizon.
        let bands: [(f64, f64, [u8; 4]); 7] = [
            (-5.0, 14.0, [21, 26, 35, 255]),
            (14.0, 28.0, [19, 24, 33, 255]),
            (28.0, 46.0, [17, 21, 30, 255]),
            (46.0, 68.0, [14, 18, 27, 255]),
            (68.0, 96.0, [12, 16, 24, 255]),
            (96.0, 128.0, [10, 14, 21, 255]),
            (128.0, 165.0, [9, 12, 18, 255]),
        ];
        for (y0, y1, col) in bands {
            let cx0 = road_center_x(state, y0.max(0.0));
            let cx1 = road_center_x(state, y1);
            self.draw_quad_flat(
                [
                    Vec3::new(cx0 - half_road, y0, 0.0),
                    Vec3::new(cx0 + half_road, y0, 0.0),
                    Vec3::new(cx1 + half_road, y1, 0.0),
                    Vec3::new(cx1 - half_road, y1, 0.0),
                ],
                col,
            )?;
        }
        Ok(())
    }

    /// Highlights the target adjacent lane in soft Tesla cyan-blue during lane change intent.
    fn draw_tesla_lane_change_carpet(&mut self, state: &ClusterUiState, lane_w: f64) -> Result<()> {
        let dir = if state.worldview_intent == 1 || state.left_signal {
            -1.0_f64
        } else if state.worldview_intent == 2 || state.right_signal {
            1.0_f64
        } else {
            return Ok(());
        };
        let steps = 18usize;
        let y_start = 4.0;
        let y_end = 42.0;
        let dy = (y_end - y_start) / (steps as f64);
        let hw = lane_w * 0.44;
        for i in 0..steps {
            let t = (i as f64) / (steps as f64);
            let y0 = y_start + dy * (i as f64);
            let y1 = y0 + dy;
            let fade = (1.0 - t * t) * 0.34;
            let col = lerp_rgb([18, 23, 32], [44, 138, 255], fade);
            let x0 = road_center_x(state, y0) + dir * lane_w;
            let x1 = road_center_x(state, y1) + dir * lane_w;
            self.draw_quad_flat(
                [
                    Vec3::new(x0 - hw, y0, 0.008),
                    Vec3::new(x0 + hw, y0, 0.008),
                    Vec3::new(x1 + hw, y1, 0.008),
                    Vec3::new(x1 - hw, y1, 0.008),
                ],
                col,
            )?;
        }
        Ok(())
    }

    fn draw_ribbon(
        &mut self,
        y_start: f64,
        y_end: f64,
        steps: usize,
        half_w: f64,
        z: f64,
        color: [u8; 3],
        strength_max: f64,
        dashed: bool,
        scroll_m: f64,
        mut x_at: impl FnMut(f64) -> f64,
    ) -> Result<()> {
        let dy = (y_end - y_start) / (steps as f64);
        for i in 0..steps {
            let y0 = y_start + dy * (i as f64);
            let y1 = y0 + dy;
            if dashed {
                let phase = (y0 + scroll_m).rem_euclid(11.0);
                if phase > 4.4 {
                    continue;
                }
            }
            let fade = if y0 < 40.0 {
                1.0
            } else {
                (1.0 - (y0 - 40.0) / (y_end - 40.0).max(1.0)).clamp(0.0, 1.0)
            };
            let s = strength_max * fade;
            if s < 0.04 {
                continue;
            }
            let x0 = x_at(y0);
            let x1 = x_at(y1);
            let c = lerp_rgb([16, 20, 29], color, s);
            self.draw_quad_flat(
                [
                    Vec3::new(x0 - half_w, y0, z),
                    Vec3::new(x0 + half_w, y0, z),
                    Vec3::new(x1 + half_w, y1, z),
                    Vec3::new(x1 - half_w, y1, z),
                ],
                c,
            )?;
        }
        Ok(())
    }

    fn draw_tesla_lane_lines(
        &mut self,
        state: &ClusterUiState,
        lane_w: f64,
        t_sec: f64,
    ) -> Result<()> {
        let yellow = [232, 182, 58];
        let ego_edge = [188, 206, 232];
        let outer_edge = [98, 112, 134];
        let scroll = (state.speed_kph.max(0.0) / 3.6) * t_sec * 0.4;

        let left_is_yellow = state.noo_left_line == 3
            || state
                .lanes
                .iter()
                .any(|l| l.visible && l.offset < 0.0 && l.color[0] > 180 && l.color[2] < 100);

        if state.lanes.is_empty() {
            // Subtle crisp multi-lane Tesla layout when standby/no lane_lines yet.
            for delta in [-0.13, 0.13] {
                self.draw_ribbon(-4.0, 108.0, 42, 0.055, 0.014, yellow, 0.85, false, 0.0, |y| {
                    road_center_x(state, y) - 1.5 * lane_w + delta
                })?;
            }
            for (offset, strength) in [(-0.5_f64, 0.82), (0.5, 0.82), (1.5, 0.50), (2.5, 0.34)] {
                let dashed = offset.abs() < 2.0;
                self.draw_ribbon(
                    -4.0,
                    108.0,
                    44,
                    0.068,
                    0.014,
                    if offset.abs() < 1.0 { ego_edge } else { outer_edge },
                    strength,
                    dashed,
                    scroll,
                    |y| road_center_x(state, y) + offset * lane_w,
                )?;
            }
        } else {
            for lane in &state.lanes {
                if !lane.visible {
                    continue;
                }
                let is_yellow = (lane.offset < -0.25 && lane.offset > -0.85 && left_is_yellow)
                    || (lane.color[0] > 180 && lane.color[2] < 100);
                let dashed = lane.style.eq_ignore_ascii_case("dashed") && !is_yellow;
                let col = if is_yellow {
                    yellow
                } else if lane.offset.abs() <= 0.75 {
                    ego_edge
                } else {
                    outer_edge
                };
                if is_yellow {
                    for delta in [-0.13, 0.13] {
                        self.draw_ribbon(
                            -4.0,
                            108.0,
                            42,
                            0.058,
                            0.014,
                            col,
                            0.88,
                            false,
                            0.0,
                            |y| {
                                eval_lane_x(
                                    state,
                                    lane.offset,
                                    &lane.model_points,
                                    lane.model_lateral_shift_m,
                                    y,
                                ) + delta
                            },
                        )?;
                    }
                } else {
                    self.draw_ribbon(
                        -4.0,
                        108.0,
                        44,
                        if dashed { 0.072 } else { 0.065 },
                        0.014,
                        col,
                        if lane.offset.abs() <= 0.75 { 0.85 } else { 0.48 },
                        dashed,
                        scroll,
                        |y| {
                            eval_lane_x(
                                state,
                                lane.offset,
                                &lane.model_points,
                                lane.model_lateral_shift_m,
                                y,
                            )
                        },
                    )?;
                }
            }
        }
        Ok(())
    }

    fn draw_tesla_crosswalk_and_stopline(
        &mut self,
        state: &ClusterUiState,
        lane_w: f64,
    ) -> Result<()> {
        let stop_m = state.noo_stop_line_m.or_else(|| {
            state
                .navi_live
                .as_ref()
                .and_then(|n| n.traffic_light.as_ref())
                .and_then(|tl| tl.distance_m)
                .map(|d| d as f64)
                .filter(|&d| d > 2.5 && d < 65.0)
        });
        let cw_m = state
            .noo_crosswalk_m
            .or_else(|| stop_m.map(|d| d + 2.5));

        if let Some(d) = stop_m.filter(|&d| (2.5..=72.0).contains(&d)) {
            let cx = road_center_x(state, d);
            let span = lane_w * 2.2;
            let red_stop = state.noo_light == 1 || state.traffic_state == 1;
            // Tesla signature: active red stop bar illuminates across ego's lane in coral-red!
            let base_col = [168, 180, 198, 255];
            self.draw_quad_flat(
                [
                    Vec3::new(cx - span, d - 0.18, 0.018),
                    Vec3::new(cx + span, d - 0.18, 0.018),
                    Vec3::new(cx + span, d + 0.18, 0.018),
                    Vec3::new(cx - span, d + 0.18, 0.018),
                ],
                base_col,
            )?;
            if red_stop {
                // Illuminated Tesla crimson stop bar on ego lane
                self.draw_quad_flat(
                    [
                        Vec3::new(cx - lane_w * 0.52, d - 0.42, 0.020),
                        Vec3::new(cx + lane_w * 0.52, d - 0.42, 0.020),
                        Vec3::new(cx + lane_w * 0.52, d + 0.42, 0.020),
                        Vec3::new(cx - lane_w * 0.52, d + 0.42, 0.020),
                    ],
                    [110, 28, 32, 255],
                )?;
                self.draw_quad_flat(
                    [
                        Vec3::new(cx - lane_w * 0.50, d - 0.22, 0.022),
                        Vec3::new(cx + lane_w * 0.50, d - 0.22, 0.022),
                        Vec3::new(cx + lane_w * 0.50, d + 0.22, 0.022),
                        Vec3::new(cx - lane_w * 0.50, d + 0.22, 0.022),
                    ],
                    [255, 68, 62, 255],
                )?;
            }
        }
        if let Some(d) = cw_m.filter(|&d| (4.0..=78.0).contains(&d)) {
            let cx = road_center_x(state, d);
            let col = [148, 160, 178, 255];
            for k in -6..=6 {
                let x = cx + f64::from(k) * 1.15;
                self.draw_quad_flat(
                    [
                        Vec3::new(x - 0.26, d, 0.017),
                        Vec3::new(x + 0.26, d, 0.017),
                        Vec3::new(x + 0.26, d + 3.2, 0.017),
                        Vec3::new(x - 0.26, d + 3.2, 0.017),
                    ],
                    col,
                )?;
            }
        }
        Ok(())
    }

    fn draw_tesla_floor_arrows(&mut self, state: &ClusterUiState, lane_w: f64) -> Result<()> {
        let Some(lane_info) = state
            .navi_live
            .as_ref()
            .and_then(|n| n.lane_current.as_ref().or_else(|| n.lane_ahead.first()))
        else {
            return Ok(());
        };
        let count = lane_info
            .count
            .max(i64::try_from(lane_info.turn_info.len()).unwrap_or(0))
            .clamp(0, 6);
        if count <= 0 {
            return Ok(());
        }
        let ego_idx = if (1..=count).contains(&lane_info.current_lane) {
            lane_info.current_lane - 1
        } else {
            count / 2
        };
        let y = 13.5;
        let col = [112, 126, 146, 255];
        for idx in 0..count {
            let rel = (idx - ego_idx) as f64;
            if rel.abs() > 2.2 {
                continue;
            }
            let cx = road_center_x(state, y) + rel * lane_w;
            let code = usize::try_from(idx)
                .ok()
                .and_then(|i| lane_info.turn_info.get(i))
                .copied()
                .unwrap_or(2);
            self.draw_floor_arrow(cx, y, code, col)?;
        }
        Ok(())
    }

    fn draw_floor_arrow(&mut self, cx: f64, y: f64, code: i64, col: [u8; 4]) -> Result<()> {
        self.gfx.culling(false)?;
        let res = (|| -> Result<()> {
            self.draw_quad_flat(
                [
                    Vec3::new(cx - 0.12, y - 1.4, 0.019),
                    Vec3::new(cx + 0.12, y - 1.4, 0.019),
                    Vec3::new(cx + 0.12, y + 1.2, 0.019),
                    Vec3::new(cx - 0.12, y + 1.2, 0.019),
                ],
                col,
            )?;
            let (has_left, has_straight, has_right) = decode_lane_turn_bits(code);
            if has_straight {
                self.gfx.triangle3d(
                    Vec3::new(cx, y + 2.55, 0.020),
                    Vec3::new(cx - 0.48, y + 1.15, 0.020),
                    Vec3::new(cx + 0.48, y + 1.15, 0.020),
                    col,
                )?;
            }
            if has_left {
                self.draw_quad_flat(
                    [
                        Vec3::new(cx - 0.72, y + 0.55, 0.019),
                        Vec3::new(cx + 0.10, y + 0.55, 0.019),
                        Vec3::new(cx + 0.10, y + 0.96, 0.019),
                        Vec3::new(cx - 0.72, y + 0.96, 0.019),
                    ],
                    col,
                )?;
                self.gfx.triangle3d(
                    Vec3::new(cx - 1.22, y + 0.76, 0.020),
                    Vec3::new(cx - 0.58, y + 1.44, 0.020),
                    Vec3::new(cx - 0.58, y + 0.08, 0.020),
                    col,
                )?;
            }
            if has_right {
                self.draw_quad_flat(
                    [
                        Vec3::new(cx - 0.10, y + 0.55, 0.019),
                        Vec3::new(cx + 0.72, y + 0.55, 0.019),
                        Vec3::new(cx + 0.72, y + 0.96, 0.019),
                        Vec3::new(cx - 0.10, y + 0.96, 0.019),
                    ],
                    col,
                )?;
                self.gfx.triangle3d(
                    Vec3::new(cx + 1.22, y + 0.76, 0.020),
                    Vec3::new(cx + 0.58, y + 0.08, 0.020),
                    Vec3::new(cx + 0.58, y + 1.44, 0.020),
                    col,
                )?;
            }
            Ok(())
        })();
        let cull = self.gfx.culling(true);
        res.and(cull)
    }

    /// Signature Tesla FSD v12/v13 single-spline luminous cyan-blue trajectory "tentacle".
    fn draw_tesla_fsd_tentacle(
        &mut self,
        state: &ClusterUiState,
        lane_w: f64,
        t_sec: f64,
    ) -> Result<()> {
        let mut max_y = 52.0_f64;
        for v in &state.detected_vehicles {
            if v.primary && v.longitudinal_m > 3.5 {
                max_y = max_y.min((v.longitudinal_m - 2.3).max(6.0));
            }
        }
        if let Some(stop_m) = state.noo_stop_line_m {
            if (state.noo_light == 1 || state.should_stop) && stop_m > 5.0 {
                max_y = max_y.min(stop_m - 0.15);
            }
        }
        let engaged = matches!(
            state.cruise_display_state,
            crate::models::CruiseDisplayState::Engaged
        ) || state.lfa_active.unwrap_or(false)
            || state.worldview_active;
        let danger = state.longitudinal_plan_fcw;
        let (halo_rgb, beam_rgb, core_rgb) = if !engaged {
            ([44, 60, 84], [84, 112, 148], [148, 176, 212])
        } else if danger {
            ([185, 42, 38], [248, 72, 62], [255, 198, 186])
        } else {
            // Iconic Tesla FSD cyan-blue luminous spline
            ([24, 92, 212], [58, 152, 255], [176, 232, 255])
        };

        let y_start = EGO_FORWARD_M + 2.35;
        let steps = 32usize;
        if max_y <= y_start + 1.0 {
            return Ok(());
        }
        let road_bg = [19, 24, 33];
        // Narrower, sleeker Tesla FSD tentacle (tapers gently toward horizon)
        let base_half_w = (lane_w * 0.14).clamp(0.42, 0.56);
        let lc_shift = if state.worldview_intent == 1 {
            -lane_w
        } else if state.worldview_intent == 2 {
            lane_w
        } else {
            0.0
        };
        let path_x = |y: f64| {
            let t = ((y - y_start) / 28.0).clamp(0.0, 1.0);
            let s = t * t * (3.0 - 2.0 * t);
            road_center_x(state, y) + lc_shift * s
        };

        for (scale_w, rgb, strength, z) in [
            (2.15, halo_rgb, 0.28_f64, 0.023),
            (1.00, beam_rgb, 0.86_f64, 0.026),
            (0.40, core_rgb, 0.96_f64, 0.029),
        ] {
            let dy = (max_y - y_start) / (steps as f64);
            for i in 0..steps {
                let t0 = (i as f64) / (steps as f64);
                let t1 = ((i + 1) as f64) / (steps as f64);
                let y0 = y_start + dy * (i as f64);
                let y1 = y0 + dy;
                // Subtle animated pulse flowing forward along the tentacle
                let pulse = 0.88 + 0.12 * ((y0 * 0.28 - t_sec * 4.5).sin());
                let fade = (1.0 - t0 * t0 * 0.82).clamp(0.0, 1.0) * strength * pulse;
                let col = lerp_rgb(road_bg, rgb, fade);
                let hw0 = base_half_w * scale_w * (1.0 - 0.36 * t0);
                let hw1 = base_half_w * scale_w * (1.0 - 0.36 * t1);
                let x0 = path_x(y0);
                let x1 = path_x(y1);
                self.draw_quad_flat(
                    [
                        Vec3::new(x0 - hw0, y0, z),
                        Vec3::new(x0 + hw0, y0, z),
                        Vec3::new(x1 + hw1, y1, z),
                        Vec3::new(x1 - hw1, y1, z),
                    ],
                    col,
                )?;
            }
        }
        Ok(())
    }

    /// Signature Tesla FSD 3D floating intersection traffic light suspended over the stop line.
    fn draw_tesla_overhead_traffic_light(&mut self, state: &ClusterUiState) -> Result<()> {
        let (red_on, yellow_on, green_on, left_arrow) =
            super::super::hud::tesla::resolve_traffic_light(state);
        if !red_on && !yellow_on && !green_on && !left_arrow {
            return Ok(());
        }
        let d = state
            .noo_stop_line_m
            .filter(|&v| (8.0..=62.0).contains(&v))
            .unwrap_or(28.0);
        let cx = road_center_x(state, d);
        let housing_z = 4.6;

        // Sleek dark suspended horizontal Tesla FSD traffic light gantry bar
        self.gfx.cube_v(
            Vec3::new(cx, d, housing_z),
            Vec3::new(2.15, 0.28, 0.68),
            [20, 24, 32, 255],
        )?;
        // Thin vertical suspension mast fading up
        self.gfx.cube_v(
            Vec3::new(cx, d + 0.05, housing_z + 0.95),
            Vec3::new(0.10, 0.10, 1.35),
            [36, 42, 54, 255],
        )?;

        let lenses = [
            (cx - 0.66, red_on, [255, 62, 58, 255]),
            (cx, yellow_on, [255, 204, 42, 255]),
            (cx + 0.66, green_on || left_arrow, [48, 224, 114, 255]),
        ];
        for (lx, active, col) in lenses {
            let c = if active { col } else { [46, 52, 64, 255] };
            let r = if active { 0.24 } else { 0.19 };
            self.gfx
                .sphere(Vec3::new(lx, d - 0.16, housing_z), r, 10, 12, c)?;
        }
        Ok(())
    }

    fn draw_tesla_ego(
        &mut self,
        state: &ClusterUiState,
        lights: (bool, bool),
        _t: f64,
    ) -> Result<()> {
        let ego_y = EGO_FORWARD_M;
        let ego_x = 0.0;

        // Clean tapered studio ground shadow directly beneath the tires & chassis
        self.draw_quad_flat(
            [
                Vec3::new(ego_x - 1.18, ego_y - 2.35, 0.018),
                Vec3::new(ego_x + 1.18, ego_y - 2.35, 0.018),
                Vec3::new(ego_x + 1.18, ego_y + 2.35, 0.018),
                Vec3::new(ego_x - 1.18, ego_y + 2.35, 0.018),
            ],
            [11, 14, 20, 255],
        )?;
        self.draw_quad_flat(
            [
                Vec3::new(ego_x - 1.02, ego_y - 2.15, 0.020),
                Vec3::new(ego_x + 1.02, ego_y - 2.15, 0.020),
                Vec3::new(ego_x + 1.02, ego_y + 2.15, 0.020),
                Vec3::new(ego_x - 1.02, ego_y + 2.15, 0.020),
            ],
            [6, 8, 12, 255],
        )?;

        // 3D Tesla Blindspot red arc beside ego rear quarter
        if state.left_blindspot {
            self.draw_quad_flat(
                [
                    Vec3::new(ego_x - 2.1, ego_y - 2.4, 0.025),
                    Vec3::new(ego_x - 1.35, ego_y - 2.4, 0.025),
                    Vec3::new(ego_x - 1.35, ego_y + 1.2, 0.025),
                    Vec3::new(ego_x - 2.1, ego_y + 1.2, 0.025),
                ],
                [225, 48, 48, 255],
            )?;
        }
        if state.right_blindspot {
            self.draw_quad_flat(
                [
                    Vec3::new(ego_x + 1.35, ego_y - 2.4, 0.025),
                    Vec3::new(ego_x + 2.1, ego_y - 2.4, 0.025),
                    Vec3::new(ego_x + 2.1, ego_y + 1.2, 0.025),
                    Vec3::new(ego_x + 1.35, ego_y + 1.2, 0.025),
                ],
                [225, 48, 48, 255],
            )?;
        }

        if let Some((key, Some(model))) = self.world.tesla_ego.as_ref() {
            let scale = if key == "ev6" {
                Vec3::new(2.14, 4.68, 1.46)
            } else {
                Vec3::new(1.94, 4.58, 1.48)
            };
            self.gfx.culling(false)?;
            let draw = self.gfx.draw_model_ex(
                model,
                Vec3::new(ego_x, ego_y, 0.04),
                Vec3::new(0.0, 0.0, 1.0),
                0.0,
                scale,
                [255, 255, 255, 255],
            );
            let cull = self.gfx.culling(true);
            draw.and(cull)?;
        } else {
            self.gfx.cube_v(
                Vec3::new(ego_x, ego_y, 0.72),
                Vec3::new(1.92, 4.55, 1.38),
                [230, 236, 244, 255],
            )?;
        }

        // Illuminated rear LED brake bar
        let braking = state.brake > 0.04
            || state.should_stop
            || state.longitudinal_plan_should_stop
            || state.speed_kph < 1.5;
        let rear_y = ego_y - 2.26;
        let outer_col = if braking {
            [185, 20, 26, 255]
        } else {
            [110, 18, 22, 255]
        };
        let core_col = if braking {
            [255, 48, 48, 255]
        } else {
            [216, 38, 42, 255]
        };
        self.gfx.cube_v(
            Vec3::new(ego_x, rear_y - 0.015, 0.90),
            Vec3::new(1.72, 0.07, 0.15),
            outer_col,
        )?;
        self.gfx.cube_v(
            Vec3::new(ego_x, rear_y - 0.03, 0.90),
            Vec3::new(1.64, 0.06, 0.08),
            core_col,
        )?;
        if lights.0 {
            self.gfx.cube_v(
                Vec3::new(ego_x - 0.76, rear_y - 0.04, 0.78),
                Vec3::new(0.28, 0.08, 0.10),
                [255, 174, 24, 255],
            )?;
        }
        if lights.1 {
            self.gfx.cube_v(
                Vec3::new(ego_x + 0.76, rear_y - 0.04, 0.78),
                Vec3::new(0.28, 0.08, 0.10),
                [255, 174, 24, 255],
            )?;
        }
        Ok(())
    }

    fn draw_tesla_surrounding_agents(
        &mut self,
        state: &ClusterUiState,
        lane_w: f64,
    ) -> Result<()> {
        let mut drawn: Vec<(f64, f64)> = Vec::new();
        for v in &state.detected_vehicles {
            if !v.longitudinal_m.is_finite()
                || !v.lateral_m.is_finite()
                || v.longitudinal_m < 2.8
                || v.longitudinal_m > 95.0
                || v.lateral_m.abs() > lane_w * 3.5
            {
                continue;
            }
            let y = EGO_FORWARD_M + v.longitudinal_m;
            let x = road_center_x(state, y) + v.lateral_m;
            drawn.push((x, y));

            let fade = (1.0 - (v.longitudinal_m - 32.0).max(0.0) / 68.0).clamp(0.35, 1.0);
            let lbl = v.label.to_ascii_lowercase();

            // Subtle Tesla cyan target floor bracket under the primary tracked lead vehicle
            if v.primary {
                self.draw_quad_flat(
                    [
                        Vec3::new(x - 1.38, y - 2.65, 0.018),
                        Vec3::new(x + 1.38, y - 2.65, 0.018),
                        Vec3::new(x + 1.38, y + 2.45, 0.018),
                        Vec3::new(x - 1.38, y + 2.45, 0.018),
                    ],
                    lerp_rgb([18, 23, 32], [58, 162, 255], 0.55 * fade),
                )?;
            }

            // Ground shadow
            self.draw_quad_flat(
                [
                    Vec3::new(x - 1.10, y - 2.25, 0.020),
                    Vec3::new(x + 1.10, y - 2.25, 0.020),
                    Vec3::new(x + 1.10, y + 2.25, 0.020),
                    Vec3::new(x - 1.10, y + 2.25, 0.020),
                ],
                [8, 10, 15, 255],
            )?;

            if lbl.contains("ped") || lbl.contains("person") {
                self.draw_stylized_pedestrian(x, y, fade)?;
            } else if lbl.contains("moto") || lbl.contains("bike") || lbl.contains("cyc") {
                self.draw_stylized_motorcycle(x, y, fade)?;
            } else if lbl.contains("truck") || lbl.contains("bus") {
                let c = lerp_rgb([14, 18, 26], [158, 168, 184], fade);
                self.gfx
                    .cube_v(Vec3::new(x, y, 1.48), Vec3::new(2.44, 6.4, 2.75), c)?;
                self.gfx.cube_v(
                    Vec3::new(x, y - 3.22, 0.65),
                    Vec3::new(2.15, 0.08, 0.16),
                    [235, 52, 52, 255],
                )?;
            } else if let Some(model) = self.world.tesla_traffic.as_ref() {
                let tint = if v.primary {
                    lerp_rgb([16, 20, 28], [228, 236, 248], fade)
                } else {
                    lerp_rgb([16, 20, 28], [164, 174, 190], fade)
                };
                self.gfx.culling(false)?;
                let draw = self.gfx.draw_model_ex(
                    model,
                    Vec3::new(x, y, 0.04),
                    Vec3::new(0.0, 0.0, 1.0),
                    0.0,
                    Vec3::new(1.98, 4.46, 1.40),
                    tint,
                );
                let cull = self.gfx.culling(true);
                draw.and(cull)?;
            } else {
                let c = lerp_rgb([16, 20, 28], [170, 180, 196], fade);
                self.gfx
                    .cube_v(Vec3::new(x, y, 0.72), Vec3::new(1.88, 4.35, 1.36), c)?;
            }
        }

        // Additional radar-only tracks beyond detected_vehicles
        let mut extra = 0usize;
        for pt in &state.radar_points {
            if extra >= 8 || pt.longitudinal_m < 4.0 || pt.longitudinal_m > 75.0 {
                continue;
            }
            let y = EGO_FORWARD_M + pt.longitudinal_m;
            let x = road_center_x(state, y) + pt.lateral_m;
            if drawn
                .iter()
                .any(|(dx, dy)| (dx - x).abs() < 2.2 && (dy - y).abs() < 4.2)
            {
                continue;
            }
            drawn.push((x, y));
            extra += 1;
            let fade = (1.0 - (pt.longitudinal_m - 25.0).max(0.0) / 55.0).clamp(0.32, 0.88);
            if let Some(model) = self.world.tesla_traffic.as_ref() {
                self.gfx.culling(false)?;
                let draw = self.gfx.draw_model_ex(
                    model,
                    Vec3::new(x, y, 0.04),
                    Vec3::new(0.0, 0.0, 1.0),
                    0.0,
                    Vec3::new(1.92, 4.30, 1.36),
                    lerp_rgb([16, 20, 28], [156, 166, 182], fade),
                );
                let cull = self.gfx.culling(true);
                draw.and(cull)?;
            }
        }
        Ok(())
    }

    fn draw_stylized_pedestrian(&mut self, x: f64, y: f64, fade: f64) -> Result<()> {
        let body = lerp_rgb([16, 20, 28], [176, 186, 202], fade);
        let head = lerp_rgb([16, 20, 28], [202, 212, 226], fade);
        self.gfx
            .cube_v(Vec3::new(x, y, 0.92), Vec3::new(0.42, 0.28, 0.72), body)?;
        self.gfx
            .cube_v(Vec3::new(x - 0.10, y, 0.32), Vec3::new(0.14, 0.16, 0.64), body)?;
        self.gfx
            .cube_v(Vec3::new(x + 0.10, y, 0.32), Vec3::new(0.14, 0.16, 0.64), body)?;
        self.gfx
            .sphere(Vec3::new(x, y, 1.48), 0.16, 10, 12, head)
    }

    fn draw_stylized_motorcycle(&mut self, x: f64, y: f64, fade: f64) -> Result<()> {
        let body = lerp_rgb([16, 20, 28], [156, 166, 182], fade);
        let rider = lerp_rgb([16, 20, 28], [188, 198, 214], fade);
        self.gfx
            .cube_v(Vec3::new(x, y, 0.52), Vec3::new(0.68, 1.95, 0.74), body)?;
        self.gfx
            .cube_v(Vec3::new(x, y - 0.12, 1.12), Vec3::new(0.54, 0.45, 0.68), rider)?;
        self.gfx
            .sphere(Vec3::new(x, y - 0.10, 1.62), 0.19, 10, 12, rider)
    }
}

/// Decodes TMAP lane turn bitmask/code into `(left, straight, right)`.
#[must_use]
pub(crate) fn decode_lane_turn_bits(code: i64) -> (bool, bool, bool) {
    match code {
        1 | 8 | 12 | 14 | 16 => (true, false, false),
        2 | 0 => (false, true, false),
        3 => (true, true, false),
        4 | 13 | 19 => (false, false, true),
        5 => (true, false, true),
        6 => (false, true, true),
        7 => (true, true, true),
        other => {
            let l = (other & 0x01) != 0;
            let s = (other & 0x02) != 0;
            let r = (other & 0x04) != 0;
            if l || s || r {
                (l, s, r)
            } else {
                (false, true, false)
            }
        }
    }
}
