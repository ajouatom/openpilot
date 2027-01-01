//! Mode 8 (`CLUSTER_SCREEN_MODE_TESLA_WORLDVIEW`): studio-lit 3D `WorldView` scene
//! inspired by Tesla FSD visualization — pure obsidian horizon fade, crisp lane
//! markings (double yellow, dashed/solid white), 3D crosswalk & stop line,
//! painted lane arrows, reflective bollards along yellow dividers, glowing blue
//! autopilot path carpet, studio-shaded ego EV with glowing LED brake bar, and
//! 3D surrounding vehicles.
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
const OBSIDIAN_BG: [u8; 3] = [5, 6, 9];
const STUDIO_LIGHT: [f64; 3] = [-0.28, -0.52, 0.81];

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
        "body" => [246, 248, 252, 255],
        "wheel" | "Material.003" | "Material.004" | "Material.005" | "Material.006" => {
            [18, 20, 24, 255]
        }
        "besi_roda" => [58, 64, 72, 255],
        "light" => [212, 236, 255, 255],
        "stop_light" => [255, 36, 40, 255],
        "riting" => [255, 162, 28, 255],
        "Material" => [186, 192, 202, 255],
        "Material.002" => [72, 76, 86, 255],
        "other_body" => [188, 194, 204, 255],
        "cabin" => [22, 26, 34, 255],
        _ => name
            .strip_prefix("rgb_")
            .filter(|hex| hex.len() == 6)
            .and_then(|hex| {
                let ch = |at: usize| u8::from_str_radix(hex.get(at..at + 2)?, 16).ok();
                Some([ch(0)?, ch(2)?, ch(4)?, 255])
            })
            .unwrap_or([210, 216, 224, 255]),
    }
}

fn traffic_material(name: &str) -> [u8; 4] {
    match name {
        "body" | "other_body" => [132, 140, 152, 255],
        "cabin" => [24, 28, 35, 255],
        "wheel" | "Material.003" | "Material.004" | "Material.005" | "Material.006" => {
            [16, 18, 22, 255]
        }
        "stop_light" => [186, 46, 46, 255],
        "light" => [170, 198, 224, 255],
        _ => [102, 110, 122, 255],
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
        // Keep emissive crimson tail lights vivid and un-darkened.
        if base[0] > 0.72 && base[1] < 0.25 && base[2] < 0.25 {
            continue;
        }
        let n = normalize3([
            f64::from(mesh.normals[i * 3]),
            f64::from(mesh.normals[i * 3 + 1]),
            f64::from(mesh.normals[i * 3 + 2]),
        ]);
        let ndl = dot3(n, light).max(0.0);
        let fill = (-dot3(n, [0.55, 0.35, -0.45])).max(0.0);
        let spec = dot3(n, half).max(0.0).powf(24.0);
        let fresnel = (1.0 - dot3(n, view).abs()).powf(3.0);
        let lum = 0.2126 * base[0] + 0.7152 * base[1] + 0.0722 * base[2];
        let shade = 0.62 + 0.44 * ndl + 0.16 * fill;
        for (c, &base_c) in base.iter().enumerate() {
            let v = base_c * shade + spec * (0.10 + 0.30 * lum) + fresnel * 0.14 * lum;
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
        // WorldView traj is rear-axle x-forward, y-left -> cluster 3D x is right-positive (-y).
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
        let last = &pts[pts.len() - 1];
        return last.lateral_m;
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

    /// Renders the full-width 3D Tesla `WorldView` scene for Mode 8.
    pub(crate) fn render_tesla_world(
        &mut self,
        state: &ClusterUiState,
        clock: FrameClock,
        lights: (bool, bool),
    ) -> Result<()> {
        self.ensure_tesla_models(&state.car_fingerprint);
        self.gfx.clear(OBSIDIAN_BG)?;

        let camera = CameraSpec {
            position: Vec3::new(0.0, -7.2, 4.05),
            target: Vec3::new(0.0, 18.0, 0.35),
            fovy_deg: 37.5,
        };
        let lane_w = state.lane_width_m.clamp(3.0, 4.2);

        self.gfx.begin_mode3d(&camera)?;
        let res = (|| -> Result<()> {
            self.draw_tesla_asphalt(state, lane_w)?;
            self.draw_tesla_lane_lines(state, lane_w)?;
            self.draw_tesla_crosswalk_and_stopline(state, lane_w)?;
            self.draw_tesla_floor_arrows(state, lane_w)?;
            self.draw_tesla_autopilot_carpet(state, lane_w)?;
            self.draw_tesla_bollards(state, lane_w)?;
            self.draw_tesla_ego(state, lights, clock.perf_counter)?;
            self.draw_tesla_surrounding_agents(state, lane_w)?;
            Ok(())
        })();
        let end = self.gfx.end_mode3d();
        res.and(end)?;

        // Soft 2D horizon & side vignette so distant road dissolves cleanly into obsidian black.
        self.draw_tesla_vignette()
    }

    fn draw_quad_flat(&mut self, pts: [Vec3; 4], color: [u8; 4]) -> Result<()> {
        self.gfx.triangle3d(pts[0], pts[1], pts[2], color)?;
        self.gfx.triangle3d(pts[0], pts[2], pts[3], color)
    }

    fn draw_tesla_asphalt(&mut self, state: &ClusterUiState, lane_w: f64) -> Result<()> {
        let half_road = lane_w * 2.8;
        // Pure opaque RGB fade into OBSIDIAN_BG so FBO alpha always stays 255.
        let bands: [(f64, f64, [u8; 4]); 6] = [
            (-5.0, 16.0, [13, 15, 19, 255]),
            (16.0, 34.0, [11, 13, 17, 255]),
            (34.0, 56.0, [9, 10, 14, 255]),
            (56.0, 82.0, [7, 8, 11, 255]),
            (82.0, 112.0, [6, 7, 10, 255]),
            (112.0, 145.0, [5, 6, 9, 255]),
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

    fn draw_ribbon(
        &mut self,
        y_start: f64,
        y_end: f64,
        steps: usize,
        half_w: f64,
        z: f64,
        color: [u8; 3],
        base_alpha: u8,
        dashed: bool,
        mut x_at: impl FnMut(f64) -> f64,
    ) -> Result<()> {
        let dy = (y_end - y_start) / (steps as f64);
        for i in 0..steps {
            let y0 = y_start + dy * (i as f64);
            let y1 = y0 + dy;
            if dashed {
                let phase = y0.rem_euclid(11.0);
                if phase > 4.6 {
                    continue;
                }
            }
            let fade = if y0 < 38.0 {
                1.0
            } else {
                (1.0 - (y0 - 38.0) / (y_end - 38.0).max(1.0)).clamp(0.0, 1.0)
            };
            let strength = (f64::from(base_alpha) / 255.0) * fade;
            if strength < 0.03 {
                continue;
            }
            let x0 = x_at(y0);
            let x1 = x_at(y1);
            let bg = [10.0_f64, 12.0, 16.0];
            let c = [
                (bg[0] + (f64::from(color[0]) - bg[0]) * strength).round().to_u8().unwrap_or(10),
                (bg[1] + (f64::from(color[1]) - bg[1]) * strength).round().to_u8().unwrap_or(12),
                (bg[2] + (f64::from(color[2]) - bg[2]) * strength).round().to_u8().unwrap_or(16),
                255,
            ];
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

    fn draw_tesla_lane_lines(&mut self, state: &ClusterUiState, lane_w: f64) -> Result<()> {
        let yellow = [235, 178, 42];
        let white = [228, 234, 244];
        let muted_white = [152, 162, 178];

        let left_is_yellow = state.noo_left_line == 3
            || state
                .lanes
                .iter()
                .any(|l| l.visible && l.offset < 0.0 && l.color[0] > 180 && l.color[2] < 100);

        if state.lanes.is_empty() {
            // Clean default multi-lane fallback when standby/no lane_lines yet.
            for delta in [-0.14, 0.14] {
                self.draw_ribbon(-4.0, 96.0, 36, 0.065, 0.014, yellow, 220, false, |y| {
                    road_center_x(state, y) - 1.5 * lane_w + delta
                })?;
            }
            for offset in [-0.5, 0.5, 1.5] {
                self.draw_ribbon(-4.0, 96.0, 38, 0.08, 0.014, white, 210, true, |y| {
                    road_center_x(state, y) + offset * lane_w
                })?;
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
                    white
                } else {
                    muted_white
                };
                if is_yellow {
                    for delta in [-0.14, 0.14] {
                        self.draw_ribbon(
                            -4.0,
                            96.0,
                            40,
                            0.065,
                            0.014,
                            col,
                            235,
                            false,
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
                        96.0,
                        42,
                        if dashed { 0.085 } else { 0.075 },
                        0.014,
                        col,
                        if lane.offset.abs() <= 0.75 { 225 } else { 150 },
                        dashed,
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

        // Subtle outer road boundaries.
        let left_edge = state.left_road_edge_offset.unwrap_or(-2.2);
        let right_edge = state.right_road_edge_offset.unwrap_or(2.2);
        for (edge_off, pts, shift) in [
            (
                left_edge,
                state.left_road_edge_points.as_slice(),
                state.left_road_edge_lateral_shift_m,
            ),
            (
                right_edge,
                state.right_road_edge_points.as_slice(),
                state.right_road_edge_lateral_shift_m,
            ),
        ] {
            self.draw_ribbon(-4.0, 92.0, 32, 0.055, 0.011, [74, 86, 102], 140, false, |y| {
                eval_lane_x(state, edge_off, pts, shift, y)
            })?;
        }
        Ok(())
    }

    fn draw_tesla_bollards(&mut self, state: &ClusterUiState, lane_w: f64) -> Result<()> {
        let left_yellow = state.noo_left_line == 3
            || state
                .lanes
                .iter()
                .any(|l| l.visible && l.offset < 0.0 && l.color[0] > 180 && l.color[2] < 100);
        if !left_yellow {
            return Ok(());
        }
        let target_lane = state
            .lanes
            .iter()
            .find(|l| l.visible && l.offset < -0.25 && l.offset > -0.95);
        let orange = [242, 106, 36, 255];
        let band = [244, 246, 250, 255];
        for i in 0..8 {
            let y = 1.8 + f64::from(i) * 5.2;
            let x = match target_lane {
                Some(lane) => eval_lane_x(
                    state,
                    lane.offset,
                    &lane.model_points,
                    lane.model_lateral_shift_m,
                    y,
                ),
                None => road_center_x(state, y) - 0.5 * lane_w,
            };
            self.gfx
                .cube_v(Vec3::new(x, y, 0.44), Vec3::new(0.11, 0.11, 0.88), orange)?;
            self.gfx
                .cube_v(Vec3::new(x, y, 0.66), Vec3::new(0.125, 0.125, 0.12), band)?;
            self.gfx
                .cube_v(Vec3::new(x, y, 0.36), Vec3::new(0.125, 0.125, 0.10), band)?;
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
                .filter(|&d| (3.0..=68.0).contains(&d))
        });
        let cw_m = state
            .noo_crosswalk_m
            .or_else(|| stop_m.map(|s| s + 4.8).filter(|&d| d < 72.0));

        if let Some(d) = stop_m.filter(|&d| (2.5..=68.0).contains(&d)) {
            let cx = road_center_x(state, d);
            let span = lane_w * 2.1;
            let bar_col = if state.noo_light == 1 || state.traffic_state == 1 {
                [242, 245, 252, 245]
            } else {
                [215, 224, 236, 200]
            };
            self.draw_quad_flat(
                [
                    Vec3::new(cx - span, d - 0.24, 0.018),
                    Vec3::new(cx + span, d - 0.24, 0.018),
                    Vec3::new(cx + span, d + 0.24, 0.018),
                    Vec3::new(cx - span, d + 0.24, 0.018),
                ],
                bar_col,
            )?;
        }
        if let Some(d) = cw_m.filter(|&d| (4.0..=76.0).contains(&d)) {
            let cx = road_center_x(state, d);
            let col = [212, 220, 232, 210];
            for k in -6..=6 {
                let x = cx + f64::from(k) * 1.15;
                self.draw_quad_flat(
                    [
                        Vec3::new(x - 0.30, d, 0.017),
                        Vec3::new(x + 0.30, d, 0.017),
                        Vec3::new(x + 0.30, d + 3.4, 0.017),
                        Vec3::new(x - 0.30, d + 3.4, 0.017),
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
        let y = 12.5;
        let col = [218, 226, 238, 175];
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
        // Keep floor arrows crisp and opaque against dark asphalt.
        let c = [col[0], col[1], col[2], 255];
        self.gfx.culling(false)?;
        let res = (|| -> Result<()> {
            // Stem
            self.draw_quad_flat(
                [
                    Vec3::new(cx - 0.14, y - 1.5, 0.019),
                    Vec3::new(cx + 0.14, y - 1.5, 0.019),
                    Vec3::new(cx + 0.14, y + 1.3, 0.019),
                    Vec3::new(cx - 0.14, y + 1.3, 0.019),
                ],
                c,
            )?;
            let (has_left, has_straight, has_right) = decode_lane_turn_bits(code);
            if has_straight {
                self.gfx.triangle3d(
                    Vec3::new(cx, y + 2.7, 0.020),
                    Vec3::new(cx - 0.54, y + 1.20, 0.020),
                    Vec3::new(cx + 0.54, y + 1.20, 0.020),
                    c,
                )?;
            }
            if has_left {
                self.draw_quad_flat(
                    [
                        Vec3::new(cx - 0.78, y + 0.60, 0.019),
                        Vec3::new(cx + 0.10, y + 0.60, 0.019),
                        Vec3::new(cx + 0.10, y + 1.05, 0.019),
                        Vec3::new(cx - 0.78, y + 1.05, 0.019),
                    ],
                    c,
                )?;
                self.gfx.triangle3d(
                    Vec3::new(cx - 1.30, y + 0.82, 0.020),
                    Vec3::new(cx - 0.62, y + 1.55, 0.020),
                    Vec3::new(cx - 0.62, y + 0.10, 0.020),
                    c,
                )?;
            }
            if has_right {
                self.draw_quad_flat(
                    [
                        Vec3::new(cx - 0.10, y + 0.60, 0.019),
                        Vec3::new(cx + 0.78, y + 0.60, 0.019),
                        Vec3::new(cx + 0.78, y + 1.05, 0.019),
                        Vec3::new(cx - 0.10, y + 1.05, 0.019),
                    ],
                    c,
                )?;
                self.gfx.triangle3d(
                    Vec3::new(cx + 1.30, y + 0.82, 0.020),
                    Vec3::new(cx + 0.62, y + 0.10, 0.020),
                    Vec3::new(cx + 0.62, y + 1.55, 0.020),
                    c,
                )?;
            }
            Ok(())
        })();
        let cull = self.gfx.culling(true);
        res.and(cull)
    }

    fn draw_tesla_autopilot_carpet(&mut self, state: &ClusterUiState, lane_w: f64) -> Result<()> {
        let mut max_y = 44.0_f64;
        for v in &state.detected_vehicles {
            if v.primary && v.longitudinal_m > 3.0 {
                max_y = max_y.min((v.longitudinal_m - 2.4).max(5.5));
            }
        }
        if let Some(stop_m) = state.noo_stop_line_m {
            if (state.noo_light == 1 || state.should_stop) && stop_m > 4.0 {
                max_y = max_y.min(stop_m);
            }
        }
        let engaged = matches!(
            state.cruise_display_state,
            crate::models::CruiseDisplayState::Engaged
        ) || state.lfa_active.unwrap_or(false)
            || state.worldview_active;
        let danger = state.longitudinal_plan_fcw;
        // Tesla FSD keeps the autopilot path vivid luminous blue even while holding at a stop line;
        // only switch to red on active FCW warning.
        let (outer_rgb, body_rgb, core_rgb) = if !engaged {
            ([44, 62, 88], [76, 102, 138], [136, 166, 204])
        } else if danger {
            ([215, 52, 42], [242, 82, 58], [255, 196, 172])
        } else {
            ([14, 72, 176], [28, 128, 248], [116, 196, 255])
        };

        let y_start = EGO_FORWARD_M + 2.35;
        let steps = 28usize;
        if max_y <= y_start + 1.0 {
            return Ok(());
        }
        // Blend RGB cleanly into dark asphalt with opaque alpha=255 so FBO alpha never degrades.
        let bg = [11.0_f64, 13.0, 17.0];
        let base_half_w = (lane_w * 0.28).clamp(0.86, 1.12);
        for (layer_scale, rgb, strength, z) in [
            (1.32, outer_rgb, 0.34_f64, 0.024),
            (0.98, body_rgb, 0.72_f64, 0.027),
            (0.46, core_rgb, 0.88_f64, 0.030),
        ] {
            let dy = (max_y - y_start) / (steps as f64);
            for i in 0..steps {
                let t0 = (i as f64) / (steps as f64);
                let t1 = ((i + 1) as f64) / (steps as f64);
                let y0 = y_start + dy * (i as f64);
                let y1 = y0 + dy;
                let fade = ((1.0 - t0 * t0) * strength).clamp(0.0, 1.0);
                if fade < 0.04 {
                    continue;
                }
                let col = [
                    (bg[0] + (f64::from(rgb[0]) - bg[0]) * fade).round().to_u8().unwrap_or(11),
                    (bg[1] + (f64::from(rgb[1]) - bg[1]) * fade).round().to_u8().unwrap_or(13),
                    (bg[2] + (f64::from(rgb[2]) - bg[2]) * fade).round().to_u8().unwrap_or(17),
                    255,
                ];
                let hw0 = base_half_w * layer_scale * (1.0 - 0.16 * t0);
                let hw1 = base_half_w * layer_scale * (1.0 - 0.16 * t1);
                let x0 = road_center_x(state, y0);
                let x1 = road_center_x(state, y1);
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

    fn draw_tesla_ego(
        &mut self,
        state: &ClusterUiState,
        lights: (bool, bool),
        _t: f64,
    ) -> Result<()> {
        let ego_y = EGO_FORWARD_M;
        let ego_x = 0.0;
        // Soft ground shadow directly beneath ego car.
        self.draw_quad_flat(
            [
                Vec3::new(ego_x - 1.24, ego_y - 2.55, 0.022),
                Vec3::new(ego_x + 1.24, ego_y - 2.55, 0.022),
                Vec3::new(ego_x + 1.24, ego_y + 2.55, 0.022),
                Vec3::new(ego_x - 1.24, ego_y + 2.55, 0.022),
            ],
            [0, 0, 0, 195],
        )?;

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
                [228, 232, 238, 255],
            )?;
        }

        // Signature EV continuous glowing crimson rear light bar (brighter when braking/stopped).
        let braking = state.brake > 0.04
            || state.should_stop
            || state.longitudinal_plan_should_stop
            || state.speed_kph < 1.5;
        let rear_y = ego_y - 2.26;
        // Opaque luminous crimson core + deep crimson outer bevel (keeps FBO alpha=255)
        let outer_col = if braking {
            [180, 18, 24, 255]
        } else {
            [115, 16, 20, 255]
        };
        let core_col = if braking {
            [255, 42, 46, 255]
        } else {
            [218, 36, 40, 255]
        };
        self.gfx.cube_v(
            Vec3::new(ego_x, rear_y - 0.015, 0.90),
            Vec3::new(1.74, 0.07, 0.16),
            outer_col,
        )?;
        self.gfx.cube_v(
            Vec3::new(ego_x, rear_y - 0.03, 0.90),
            Vec3::new(1.66, 0.06, 0.085),
            core_col,
        )?;
        // Animated amber turn-signal bars on left/right rear corners.
        if lights.0 {
            self.gfx.cube_v(
                Vec3::new(ego_x - 0.76, rear_y - 0.04, 0.78),
                Vec3::new(0.28, 0.08, 0.10),
                [255, 172, 24, 255],
            )?;
        }
        if lights.1 {
            self.gfx.cube_v(
                Vec3::new(ego_x + 0.76, rear_y - 0.04, 0.78),
                Vec3::new(0.28, 0.08, 0.10),
                [255, 172, 24, 255],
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
            if v.longitudinal_m < -6.0 || v.longitudinal_m > 92.0 || v.lateral_m.abs() > 14.0 {
                continue;
            }
            let y = EGO_FORWARD_M + v.longitudinal_m;
            let x = v.lateral_m;
            drawn.push((x, y));

            let fade = if v.longitudinal_m < 42.0 {
                1.0
            } else {
                (1.0 - (v.longitudinal_m - 42.0) / 55.0).clamp(0.25, 1.0)
            };
            let a = (255.0 * fade).round().to_u8().unwrap_or(255);
            let label = v.label.to_ascii_lowercase();
            if label.contains("ped") || label.contains("person") {
                self.draw_stylized_pedestrian(x, y, a)?;
                continue;
            }
            if label.contains("moto") || label.contains("bike") || label.contains("cycle") {
                self.draw_stylized_motorcycle(x, y, a)?;
                continue;
            }
            let is_truck = label.contains("truck") || label.contains("bus");

            // Ground shadow
            self.draw_quad_flat(
                [
                    Vec3::new(x - 1.15, y - 2.4, 0.021),
                    Vec3::new(x + 1.15, y - 2.4, 0.021),
                    Vec3::new(x + 1.15, y + 2.4, 0.021),
                    Vec3::new(x - 1.15, y + 2.4, 0.021),
                ],
                [0, 0, 0, (165.0 * fade).round().to_u8().unwrap_or(0)],
            )?;

            if is_truck {
                self.gfx.cube_v(
                    Vec3::new(x, y, 1.38),
                    Vec3::new(2.35, 6.2, 2.55),
                    [126, 134, 146, a],
                )?;
                self.gfx.cube_v(
                    Vec3::new(x, y - 3.12, 0.72),
                    Vec3::new(2.10, 0.08, 0.14),
                    [220, 56, 52, a],
                )?;
            } else if let Some(model) = self.world.tesla_traffic.as_ref() {
                let tint = if v.cut_in {
                    [255, 206, 160, a]
                } else if v.primary {
                    [228, 236, 248, a]
                } else {
                    [196, 204, 218, a]
                };
                self.gfx.culling(false)?;
                let draw = self.gfx.draw_model_ex(
                    model,
                    Vec3::new(x, y, 0.04),
                    Vec3::new(0.0, 0.0, 1.0),
                    0.0,
                    Vec3::new(2.04, 4.52, 1.44),
                    tint,
                );
                let cull = self.gfx.culling(true);
                draw.and(cull)?;
                // Lead braking tail glow when decelerating
                if v.primary && v.acceleration_mps2.is_some_and(|acc| acc < -0.6) {
                    self.gfx.cube_v(
                        Vec3::new(x, y - 2.26, 0.86),
                        Vec3::new(1.52, 0.08, 0.11),
                        [255, 52, 48, a],
                    )?;
                }
            } else {
                self.gfx.cube_v(
                    Vec3::new(x, y, 0.70),
                    Vec3::new(1.88, 4.45, 1.36),
                    [140, 148, 160, a],
                )?;
            }
        }

        // Render unmerged adjacent radar tracks cleanly as subtle matte silver cars.
        let mut extra = 0usize;
        for pt in &state.radar_points {
            if extra >= 8 || pt.longitudinal_m < 2.5 || pt.longitudinal_m > 75.0 {
                continue;
            }
            let y = EGO_FORWARD_M + pt.longitudinal_m;
            let x = pt.lateral_m;
            if x.abs() > lane_w * 2.6 {
                continue;
            }
            if drawn
                .iter()
                .any(|(dx, dy)| (dx - x).hypot(dy - y) < 3.4)
            {
                continue;
            }
            drawn.push((x, y));
            extra += 1;
            let fade = (1.0 - (pt.longitudinal_m - 25.0).max(0.0) / 55.0).clamp(0.28, 0.88);
            let a = (225.0 * fade).round().to_u8().unwrap_or(160);
            if let Some(model) = self.world.tesla_traffic.as_ref() {
                self.gfx.culling(false)?;
                let draw = self.gfx.draw_model_ex(
                    model,
                    Vec3::new(x, y, 0.04),
                    Vec3::new(0.0, 0.0, 1.0),
                    0.0,
                    Vec3::new(1.94, 4.32, 1.38),
                    [172, 180, 194, a],
                );
                let cull = self.gfx.culling(true);
                draw.and(cull)?;
            }
        }
        Ok(())
    }

    fn draw_stylized_pedestrian(&mut self, x: f64, y: f64, a: u8) -> Result<()> {
        let body = [164, 172, 184, a];
        self.gfx
            .cube_v(Vec3::new(x, y, 0.92), Vec3::new(0.42, 0.28, 0.72), body)?;
        self.gfx
            .cube_v(Vec3::new(x - 0.10, y, 0.32), Vec3::new(0.14, 0.16, 0.64), body)?;
        self.gfx
            .cube_v(Vec3::new(x + 0.10, y, 0.32), Vec3::new(0.14, 0.16, 0.64), body)?;
        self.gfx
            .sphere(Vec3::new(x, y, 1.48), 0.16, 10, 12, [186, 194, 206, a])
    }

    fn draw_stylized_motorcycle(&mut self, x: f64, y: f64, a: u8) -> Result<()> {
        let body = [148, 156, 168, a];
        self.gfx
            .cube_v(Vec3::new(x, y, 0.52), Vec3::new(0.68, 1.95, 0.74), body)?;
        self.gfx
            .cube_v(Vec3::new(x, y - 0.12, 1.12), Vec3::new(0.54, 0.45, 0.68), [172, 180, 194, a])?;
        self.gfx
            .sphere(Vec3::new(x, y - 0.10, 1.62), 0.19, 10, 12, [190, 198, 210, a])
    }

    fn draw_tesla_vignette(&mut self) -> Result<()> {
        self.gfx.push_matrix()?;
        let res = (|| -> Result<()> {
            self.gfx
                .scale(self.width / 1920.0, self.height / 480.0, 1.0)?;
            // Pure opaque obsidian curtains behind left/right HUD telemetry columns.
            // (Avoid semi-transparent overlays on FBO so alpha channel always stays 255.)
            self.gfx
                .rectangle(Rect::new(0.0, 0.0, 404.0, 480.0), [5, 6, 9, 255])?;
            self.gfx
                .rectangle(Rect::new(1504.0, 0.0, 416.0, 480.0), [5, 6, 9, 255])?;
            // Clean obsidian top band behind the lane guidance pills.
            self.gfx
                .rectangle(Rect::new(404.0, 0.0, 1100.0, 82.0), [5, 6, 9, 255])?;
            Ok(())
        })();
        let pop = self.gfx.pop_matrix();
        res.and(pop)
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
