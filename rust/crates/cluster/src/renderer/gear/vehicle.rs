//! Car models for the P/R screens: carrot `cluster_vehicle_models`,
//! `_prepare_park_model_texture`, `_ev6_prepare_reverse_sprite` and the
//! vehicle shader, evaluated per vertex (see the module docs of `gear`).
use super::{ClusterUiRenderer, Sprite};
use crate::renderer::{world::obj::ObjMesh, Result};
use crate::scene::Vec3;
use num_traits::ToPrimitive;
use openpilot_startup_ui::{
    draw::PixelBuffer,
    renderer::{Camera3D, DecodedImage, TextureFilter, Vector3},
};
use std::path::{Path, PathBuf};

const MODELS: &str = "openpilot/selfdrive/carrot/cluster/assets/models";
const REVERSE_CAR_IMAGE: &str = "/data/ev6_reverse_car.png";
const REVERSE_SPRITE_SUPERSAMPLE: i32 = 2;

/// `EV6_EGO_*`: the EV6 OBJ is a unit box whose width includes the mirrors.
const EV6_SCALE: [f64; 3] = [1.88 / 0.878, 4.68, 1.55 / 1.065];
const OTHER_SCALE: [f64; 3] = [1.82, 4.35, 1.35];

/// `VEHICLE_LIGHT_DIR`, towards the light (x right, y forward, z up).
const LIGHT_DIR: [f64; 3] = [-0.35, -0.45, 0.82];

/// `EGO_MODEL_FINGERPRINTS`: explicit families, EV6 for everything else.
pub(super) fn ego_model_name(fingerprint: &str) -> &'static str {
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

/// `vehicle_material_color` (P/R materials: Snow White Pearl body).
fn park_material(name: &str) -> [u8; 4] {
    match name {
        "body" => [238, 239, 235, 255],
        "wheel" | "Material.003" | "Material.004" | "Material.005" | "Material.006" => {
            [18, 20, 22, 255]
        }
        "besi_roda" => [36, 38, 42, 255],
        "light" => [184, 222, 255, 255],
        "stop_light" => [226, 34, 28, 255],
        "riting" => [255, 146, 20, 255],
        "Material" => [136, 142, 148, 255],
        "Material.002" => [68, 72, 78, 255],
        "other_body" => [128, 136, 146, 255],
        "cabin" => [24, 27, 31, 255],
        _ => name
            .strip_prefix("rgb_")
            .filter(|hex| hex.len() == 6)
            .and_then(|hex| {
                let channel = |at: usize| u8::from_str_radix(hex.get(at..at + 2)?, 16).ok();
                Some([channel(0)?, channel(2)?, channel(4)?, 255])
            })
            .unwrap_or([142, 150, 156, 255]),
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum View {
    Park,
    Reverse,
}

/// `_ev6_reverse_camera`: top view, car front to the left.
pub(super) fn reverse_camera() -> Camera3D {
    Camera3D {
        position: Vector3 {
            x: -2.6,
            y: -3.3,
            z: 12.5,
        },
        target: Vector3 {
            x: 0.0,
            y: -3.3,
            z: 0.0,
        },
        up: Vector3 {
            x: 1.0,
            y: 0.0,
            z: 0.0,
        },
        fovy: 27.0,
        projection: 0,
    }
}

fn park_camera() -> Camera3D {
    Camera3D {
        position: Vector3 {
            x: -6.5,
            y: 7.5,
            z: 4.0,
        },
        target: Vector3 {
            x: 0.0,
            y: 0.0,
            z: 0.75,
        },
        up: Vector3 {
            x: 0.0,
            y: 0.0,
            z: 1.0,
        },
        fovy: 32.0,
        projection: 0,
    }
}

fn normalize(v: [f64; 3]) -> [f64; 3] {
    let length = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if length <= 1e-12 {
        [0.0, 0.0, 1.0]
    } else {
        [v[0] / length, v[1] / length, v[2] / length]
    }
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// The vehicle fragment shader for one vertex: `position`/`normal` in model
/// space, drawn at `origin` with `scale`, seen from `view`.
fn shade(
    color: [u8; 4],
    position: [f64; 3],
    normal: [f64; 3],
    placement: ([f64; 3], [f64; 3]),
    view: [f64; 3],
) -> [u8; 4] {
    let (origin, scale) = placement;
    let world = [
        position[0] * scale[0] + origin[0],
        position[1] * scale[1] + origin[1],
        position[2] * scale[2] + origin[2],
    ];
    // matNormal = transpose(inverse(matModel)) for a diagonal scale.
    let mut n = normalize([
        normal[0] / scale[0],
        normal[1] / scale[1],
        normal[2] / scale[2],
    ]);
    let v = normalize([view[0] - world[0], view[1] - world[1], view[2] - world[2]]);
    if dot(n, v) < 0.0 {
        n = [-n[0], -n[1], -n[2]];
    }
    let base = [color[0], color[1], color[2]].map(|c| f64::from(c) / 255.0);
    let l = normalize(LIGHT_DIR);
    let diffuse = dot(n, l).max(0.0);
    let fill = dot(n, normalize([0.6, 0.2, 0.4])).max(0.0);
    let half = normalize([l[0] + v[0], l[1] + v[1], l[2] + v[2]]);
    let spec = dot(n, half).max(0.0).powf(40.0);
    let fresnel = (1.0 - dot(n, v).max(0.0)).powf(3.0);
    let luminance = dot(base, [0.299, 0.587, 0.114]);
    let light = 0.46 + 0.50 * diffuse + 0.12 * fill;
    let specular = [1.0, 0.99, 0.97];
    let rim = [0.96, 0.97, 1.0];
    let mut out = [0u8; 4];
    for i in 0..3 {
        let value = base[i] * light
            + specular[i] * spec * (0.10 + 0.30 * luminance)
            + rim[i] * fresnel * 0.10 * luminance;
        out[i] = (value.clamp(0.0, 1.0) * 255.0)
            .round()
            .to_u8()
            .unwrap_or(255);
    }
    out[3] = color[3];
    out
}

/// Writes the lit colours into `mesh.colors` for the camera at `view`.
fn bake(mesh: &mut ObjMesh, placement: ([f64; 3], [f64; 3]), view: [f64; 3]) {
    let count = mesh.colors.len() / 4;
    for i in 0..count {
        let at = |values: &[f32]| {
            [
                f64::from(values[i * 3]),
                f64::from(values[i * 3 + 1]),
                f64::from(values[i * 3 + 2]),
            ]
        };
        let color = [
            mesh.colors[i * 4],
            mesh.colors[i * 4 + 1],
            mesh.colors[i * 4 + 2],
            mesh.colors[i * 4 + 3],
        ];
        let lit = shade(
            color,
            at(&mesh.vertices),
            at(&mesh.normals),
            placement,
            view,
        );
        mesh.colors[i * 4..i * 4 + 4].copy_from_slice(&lit);
    }
}

/// Alpha bounds of an RGBA frame: `(x, y, width, height)`.
fn alpha_bounds(rgba: &[u8], width: usize) -> Option<(usize, usize, usize, usize)> {
    let height = rgba.len() / 4 / width.max(1);
    let (mut x0, mut y0, mut x1, mut y1) = (width, height, 0, 0);
    for (index, pixel) in rgba.chunks_exact(4).enumerate() {
        if pixel[3] > 0 {
            let (x, y) = (index % width, index / width);
            x0 = x0.min(x);
            y0 = y0.min(y);
            x1 = x1.max(x);
            y1 = y1.max(y);
        }
    }
    (x0 <= x1 && y0 <= y1).then(|| (x0, y0, x1 - x0 + 1, y1 - y0 + 1))
}

fn crop(rgba: &[u8], width: usize, bounds: (usize, usize, usize, usize)) -> Vec<u8> {
    let (x, y, w, h) = bounds;
    let mut out = Vec::with_capacity(w * h * 4);
    for row in y..y + h {
        let start = (row * width + x) * 4;
        out.extend_from_slice(&rgba[start..start + w * 4]);
    }
    out
}

/// Box-filters the supersampled sprite down by `factor`, alpha weighted so
/// the transparent clear colour never bleeds into the edges.
fn downsample(rgba: &[u8], width: usize, height: usize, factor: usize) -> (Vec<u8>, usize, usize) {
    let out_w = width.div_ceil(factor);
    let out_h = height.div_ceil(factor);
    let mut out = vec![0u8; out_w * out_h * 4];
    for oy in 0..out_h {
        for ox in 0..out_w {
            let mut sum = [0.0f64; 4];
            let mut samples = 0.0;
            for sy in oy * factor..((oy + 1) * factor).min(height) {
                for sx in ox * factor..((ox + 1) * factor).min(width) {
                    let p = &rgba[(sy * width + sx) * 4..(sy * width + sx) * 4 + 4];
                    let alpha = f64::from(p[3]);
                    for c in 0..3 {
                        sum[c] += f64::from(p[c]) * alpha;
                    }
                    sum[3] += alpha;
                    samples += 1.0;
                }
            }
            let at = (oy * out_w + ox) * 4;
            if sum[3] > 0.0 {
                for c in 0..3 {
                    out[at + c] = (sum[c] / sum[3]).round().to_u8().unwrap_or(255);
                }
                out[at + 3] = (sum[3] / samples).round().to_u8().unwrap_or(255);
            }
        }
    }
    (out, out_w, out_h)
}

fn vector(value: [f64; 3]) -> Vec3 {
    Vec3 {
        x: value[0],
        y: value[1],
        z: value[2],
    }
}

impl ClusterUiRenderer {
    /// `_ego_model`: the family's OBJ when shipped, else the EV6.
    fn ego_model_path(&self, name: &str) -> (PathBuf, &'static str) {
        let models = self.root.join(MODELS);
        if name != "ev6" {
            let path = models.join("others").join(format!("{name}_cluster.obj"));
            if path.exists() {
                return (path, "other");
            }
        }
        (models.join("ev6").join("ev6_cluster.obj"), "ev6")
    }

    /// Renders the car into an offscreen target and keeps the cropped image.
    pub(super) fn render_vehicle_sprite(&mut self, name: &str, view: View) -> Option<Sprite> {
        match self.try_render_vehicle_sprite(name, view) {
            Ok(sprite) => sprite,
            Err(error) => {
                eprintln!("P/R car image unavailable: {error}");
                None
            }
        }
    }

    /// Draws the lit model with the sprite camera into an offscreen target
    /// and returns its upright RGBA pixels and width.
    fn render_vehicle_pixels(
        &mut self,
        path: &Path,
        key: &str,
        view: View,
    ) -> Result<(Vec<u8>, i32)> {
        let scale = if key == "ev6" { EV6_SCALE } else { OTHER_SCALE };
        let (camera, origin, size, clear) = match view {
            View::Park => (park_camera(), [0.0, 0.0, 0.0], (800, 480), [0, 0, 0, 0]),
            View::Reverse => (
                reverse_camera(),
                [0.0, 0.0, 0.035],
                (
                    self.options.width * REVERSE_SPRITE_SUPERSAMPLE,
                    self.options.height * REVERSE_SPRITE_SUPERSAMPLE,
                ),
                [214, 216, 220, 0],
            ),
        };
        let eye = [
            f64::from(camera.position.x),
            f64::from(camera.position.y),
            f64::from(camera.position.z),
        ];
        let mut mesh = ObjMesh::load_with(path, park_material)?;
        bake(&mut mesh, (origin, scale), eye);
        let resource = self
            .gfx
            .backend()?
            .mesh(&mesh.vertices, &mesh.normals, &mesh.colors)?;
        drop(mesh);
        self.gfx.upload_mesh(&resource, false)?;
        let model = self.gfx.model_from_mesh(resource)?;
        let target = self.gfx.backend()?.render_target(size)?;
        self.gfx.backend()?.begin_target(&target)?;
        let drawn = (|| -> Result<()> {
            self.gfx.clear(clear)?;
            self.gfx.backend()?.begin_mode3d(&camera);
            let result = self.gfx.culling(false).and_then(|()| {
                self.gfx.draw_model_ex(
                    &model,
                    vector(origin),
                    vector([0.0, 0.0, 1.0]),
                    0.0,
                    vector(scale),
                    [255, 255, 255, 255],
                )
            });
            let culling = self.gfx.culling(true);
            let end = self.gfx.end_mode3d();
            result.and(culling).and(end)
        })();
        self.gfx.backend()?.end_target();
        drawn?;
        let pixels = self.gfx.backend()?.target_pixels(&target, true)?;
        Ok((pixels, size.0))
    }

    fn try_render_vehicle_sprite(&mut self, name: &str, view: View) -> Result<Option<Sprite>> {
        let (path, key) = self.ego_model_path(name);
        if !path.exists() {
            return Ok(None);
        }
        let (pixels, frame_width) = self.render_vehicle_pixels(&path, key, view)?;
        let width = usize::try_from(frame_width)
            .map_err(|_| crate::renderer::Error::Contract("sprite width"))?;
        let Some(bounds) = alpha_bounds(&pixels, width) else {
            return Ok(None);
        };
        let mut rgba = crop(&pixels, width, bounds);
        let (mut w, mut h) = (bounds.2, bounds.3);
        let factor = match view {
            View::Park => 1,
            View::Reverse => usize::try_from(REVERSE_SPRITE_SUPERSAMPLE).unwrap_or(1),
        };
        if view == View::Reverse && name == "ev6" && Path::new(REVERSE_CAR_IMAGE).is_file() {
            // Optional replacement photo at the same angle, in the same box.
            let image = DecodedImage::load(Path::new(REVERSE_CAR_IMAGE))?;
            rgba = image.rgba;
            w = usize::try_from(image.width).unwrap_or(0);
            h = usize::try_from(image.height).unwrap_or(0);
        } else if factor > 1 {
            (rgba, w, h) = downsample(&rgba, w, h, factor);
        }
        let dimensions = (
            i32::try_from(w).map_err(|_| crate::renderer::Error::Contract("sprite width"))?,
            i32::try_from(h).map_err(|_| crate::renderer::Error::Contract("sprite height"))?,
        );
        let texture = self.gfx.backend()?.dynamic_filtered_image(
            PixelBuffer {
                dimensions,
                rgba: &rgba,
            },
            TextureFilter::Bilinear,
        )?;
        let ratio = f64::from(REVERSE_SPRITE_SUPERSAMPLE);
        let place = |value: usize| value.to_f64().unwrap_or(0.0);
        let placement = match view {
            View::Park => (
                place(bounds.0),
                place(bounds.1),
                place(bounds.2),
                place(bounds.3),
            ),
            View::Reverse => (
                place(bounds.0) / ratio,
                place(bounds.1) / ratio,
                place(bounds.2) / ratio,
                place(bounds.3) / ratio,
            ),
        };
        Ok(Some(Sprite {
            texture,
            width: f64::from(dimensions.0),
            height: f64::from(dimensions.1),
            placement,
        }))
    }

    /// `_ev6_park_car_texture`: the optional EV6 photo, its dark variant with
    /// the ground shadow turned black (grey reads as haze on black).
    pub(super) fn park_photo(&mut self, dark: bool) -> Option<usize> {
        if self.gear.photo.is_none() {
            if !super::retry_due(self.gear.photo_retry) {
                return None;
            }
            self.gear.photo_retry = Some(super::retry_later());
            let path = std::env::var("EV6_PARK_CAR_IMAGE")
                .unwrap_or_else(|_| "/data/ev6_park_car.png".into());
            if !Path::new(&path).is_file() {
                return None;
            }
            match self.load_park_photo(Path::new(&path)) {
                Ok(textures) => self.gear.photo = Some(textures),
                Err(error) => {
                    eprintln!("EV6 parked screen: could not load {path}: {error}");
                    return None;
                }
            }
        }
        Some(usize::from(dark))
    }

    fn load_park_photo(
        &mut self,
        path: &Path,
    ) -> Result<[openpilot_startup_ui::renderer::DynamicTexture; 2]> {
        let image = DecodedImage::load(path)?;
        if image.width <= 0 || image.height <= 0 {
            return Err(crate::renderer::Error::Contract("empty park photo"));
        }
        let width = usize::try_from(image.width).unwrap_or(0);
        let height = usize::try_from(image.height).unwrap_or(0);
        let mut dark = image.rgba.clone();
        // EV6_PARK_DARK_SHADOW_FROM = 0.72 of the photo height.
        let floor = (height.to_f64().unwrap_or(0.0) * 0.72)
            .to_usize()
            .unwrap_or(0);
        for pixel in dark[floor * width * 4..].chunks_exact_mut(4) {
            if pixel[3] < 250 {
                pixel[..3].fill(0);
                pixel[3] = (f64::from(pixel[3]) * 0.85).to_u8().unwrap_or(0);
            }
        }
        let mut upload = |rgba: &[u8]| -> Result<_> {
            Ok(self.gfx.backend()?.dynamic_filtered_image(
                PixelBuffer {
                    dimensions: (image.width, image.height),
                    rgba,
                },
                TextureFilter::Bilinear,
            )?)
        };
        let light = upload(&image.rgba)?;
        let dark = upload(&dark)?;
        Ok([light, dark])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fingerprints_follow_carrot() {
        assert_eq!(ego_model_name("HYUNDAI_IONIQ_5_PE"), "ioniq5");
        assert_eq!(ego_model_name("HYUNDAI_IONIQ_6"), "ev6");
        assert_eq!(ego_model_name(""), "ev6");
        assert_eq!(park_material("rgb_cf2e2f"), [0xcf, 0x2e, 0x2f, 255]);
        assert_eq!(park_material("rgb_zz2e2f"), [142, 150, 156, 255]);
        assert_eq!(park_material("body"), [238, 239, 235, 255]);
    }

    #[test]
    fn crop_and_downsample_keep_edges_clean() {
        // 2x2 frame: one opaque red pixel, the rest transparent light grey.
        let mut rgba = [214, 216, 220, 0].repeat(4);
        rgba[0..4].copy_from_slice(&[255, 0, 0, 255]);
        assert_eq!(alpha_bounds(&rgba, 2), Some((0, 0, 1, 1)));
        let (out, w, h) = downsample(&rgba, 2, 2, 2);
        assert_eq!((w, h), (1, 1));
        assert_eq!(&out[..3], &[255, 0, 0]);
        assert_eq!(out[3], 64);
    }
}
