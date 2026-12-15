//! Jetlink-offloaded YOLOX detector (`carrot_aux_v1`) for `ccnc-visiond`.
//!
//! Runs zero neural inference on the comma device: prepares the letterboxed NCHW
//! tensor and dispatches it via `openpilot_xiaoge::remote::Remote` to Jetson or
//! Jetlink App over `/dev/shm/carrot-jetlink-aux.sock`.

use crate::{
    calib,
    night::Clahe,
    nv12::Layout,
    pre, remap, wcam, yolox,
};
use ccnc_vision_msg::{
    Calibration, KindResult, View, VisionBox, KIND_BUS, KIND_CAR, KIND_TRUCK,
};
use openpilot_opencv_runtime::TensorView;
use openpilot_xiaoge::remote::Remote;
use serde::Deserialize;
use std::{
    path::{Path, PathBuf},
    time::{Duration, Instant},
};

/// Road camera crop height above bonnet (rows `0..620` of 1344x760).
pub const FRONT_CROP_Y: usize = 620;
const FRONT_CUT_TOL: f64 = 6.0;
const NUM_CLASSES: usize = 80;
const KEEP_SCORE: f32 = 0.25;
const KIND_MIN_SCORE: f32 = 0.45;
const NMS_IOU: f32 = 0.45;
const NIGHT_MEAN: f64 = 35.0;
const CLAHE: Clahe = Clahe {
    clip: 3.0,
    tiles: 8,
};

const STEADY_TIMEOUT: Duration = Duration::from_millis(950);
const COLD_TIMEOUT: Duration = Duration::from_millis(1800);
const SOCKET_SLACK: Duration = Duration::from_millis(150);

/// COCO classes relevant to CCNC surrounding-vehicle and VRU visualization:
/// 0=person, 1=bicycle, 2=car, 3=motorcycle, 5=bus, 7=truck.
fn is_road_class(cls: usize) -> bool {
    matches!(cls, 0 | 1 | 2 | 3 | 5 | 7)
}

fn coco_to_kind(cls: usize) -> Option<u8> {
    match cls {
        2 => Some(KIND_CAR),
        7 => Some(KIND_TRUCK),
        5 => Some(KIND_BUS),
        _ => None,
    }
}

#[derive(Clone, Debug, Deserialize)]
struct ModelManifest {
    #[serde(default)]
    input_hw: Option<[usize; 2]>,
    #[serde(default)]
    output: Option<String>,
    #[serde(default)]
    decoded: Option<bool>,
}

#[derive(Clone, Debug)]
pub struct ModelSpec {
    pub path: PathBuf,
    pub input_h: usize,
    pub input_w: usize,
    pub output_name: String,
    pub decoded: bool,
}

impl ModelSpec {
    /// Discover a YOLOX ONNX model under `openpilot/selfdrive/carrot/xiaoge/assets/`
    /// (the directory allowed by `jetlinkd-rs`'s auxiliary model bridge).
    pub fn discover() -> Option<Self> {
        let mut dirs: Vec<PathBuf> = Vec::new();
        if let Ok(dir) = std::env::var("CCNC_VISION_ASSETS") {
            dirs.push(PathBuf::from(dir));
        }
        if let Ok(root) = std::env::var("OPENPILOT_ROOT") {
            dirs.push(Path::new(&root).join("openpilot/selfdrive/carrot/xiaoge/assets"));
        }
        if let Ok(cwd) = std::env::current_dir() {
            dirs.push(cwd.join("openpilot/selfdrive/carrot/xiaoge/assets"));
        }
        dirs.push(PathBuf::from(
            "/data/openpilot/openpilot/selfdrive/carrot/xiaoge/assets",
        ));

        let custom = std::env::var("CCNC_VISION_MODEL").ok();
        let candidates: Vec<(&str, usize, usize)> = if let Some(ref name) = custom {
            vec![(name.as_str(), 640, 640)]
        } else {
            vec![("yolox_s.onnx", 640, 640), ("yolox_tiny.onnx", 416, 416)]
        };

        for dir in dirs {
            for &(file, def_h, def_w) in &candidates {
                let path = dir.join(file);
                if !path.is_file() {
                    continue;
                }
                let canonical = path.canonicalize().unwrap_or(path);
                let mut spec = Self {
                    path: canonical.clone(),
                    input_h: def_h,
                    input_w: def_w,
                    output_name: "output".to_owned(),
                    decoded: false,
                };
                let manifest_path = canonical.with_extension("json");
                if let Ok(bytes) = std::fs::read(&manifest_path) {
                    if let Ok(m) = serde_json::from_slice::<ModelManifest>(&bytes) {
                        if let Some([h, w]) = m.input_hw {
                            if h >= 64 && w >= 64 && h % 32 == 0 && w % 32 == 0 {
                                spec.input_h = h;
                                spec.input_w = w;
                            }
                        }
                        if let Some(output) = m.output.filter(|s| !s.is_empty()) {
                            spec.output_name = output;
                        }
                        if let Some(decoded) = m.decoded {
                            spec.decoded = decoded;
                        }
                    }
                }
                return Some(spec);
            }
        }
        None
    }
}

fn is_night_rows(image: &pre::Img, rows: usize) -> bool {
    let rows = rows.min(image.h);
    let upper = &image.data[..rows * image.w * 3];
    let sum: u64 = upper.iter().map(|&v| u64::from(v)).sum();
    !upper.is_empty() && (sum as f64 / upper.len() as f64) < NIGHT_MEAN
}

struct SideViews {
    maps: [remap::Map; 2],
    calibration: Calibration,
}

pub struct FrameDetections {
    pub night: bool,
    pub boxes: Vec<VisionBox>,
    pub kinds: Vec<KindResult>,
    pub calibration: Calibration,
    pub elapsed_ms: f32,
}

pub struct RemoteDetector {
    spec: Option<ModelSpec>,
    last_discover: Instant,
    remote: Remote,
    warm: bool,
    views: Option<SideViews>,
}

impl RemoteDetector {
    pub fn new() -> Self {
        let spec = ModelSpec::discover();
        if let Some(ref s) = spec {
            eprintln!(
                "ccnc_visiond: remote model {} ({}x{}, output={})",
                s.path.display(),
                s.input_w,
                s.input_h,
                s.output_name
            );
        } else {
            eprintln!(
                "ccnc_visiond: no yolox_s.onnx/yolox_tiny.onnx in openpilot/selfdrive/carrot/xiaoge/assets; idling until installed"
            );
        }
        Self {
            spec,
            last_discover: Instant::now(),
            remote: Remote::default(),
            warm: false,
            views: None,
        }
    }

    pub fn has_model(&mut self) -> bool {
        if self.spec.is_some() {
            return true;
        }
        if self.last_discover.elapsed() >= Duration::from_secs(5) {
            self.last_discover = Instant::now();
            self.spec = ModelSpec::discover();
            if let Some(ref s) = self.spec {
                eprintln!(
                    "ccnc_visiond: discovered remote model {} ({}x{})",
                    s.path.display(),
                    s.input_w,
                    s.input_h
                );
            }
        }
        self.spec.is_some()
    }

    pub fn peer_available(&mut self) -> bool {
        let live = self.remote.available();
        if !live {
            self.warm = false;
        }
        live
    }

    pub fn ensure_side_views(&mut self, cal: &Calibration) {
        let rebuild = match &self.views {
            Some(v) => calib::needs_rebuild(&v.calibration, cal),
            None => true,
        };
        if rebuild {
            let start = Instant::now();
            let maps = [wcam::side_map(cal, 0), wcam::side_map(cal, 1)];
            eprintln!(
                "ccnc_visiond: built wide side remap tables in {:.1} ms",
                start.elapsed().as_secs_f64() * 1e3
            );
            self.views = Some(SideViews {
                maps,
                calibration: *cal,
            });
        }
    }

    fn infer(&mut self, img: &pre::Img, night: bool) -> Result<Vec<yolox::Det>, String> {
        let spec = self.spec.clone().ok_or_else(|| "no model".to_owned())?;
        let (lb, ratio) = pre::letterbox(
            img,
            spec.input_h,
            spec.input_w,
            night.then_some(&CLAHE),
        );
        let chw = pre::to_chw_raw(&lb);
        let shape = [
            1,
            3,
            i32::try_from(spec.input_h).map_err(|_| "bad height".to_owned())?,
            i32::try_from(spec.input_w).map_err(|_| "bad width".to_owned())?,
        ];
        let view = TensorView::new(&shape, &chw).map_err(|e| e.to_string())?;
        let names = [spec.output_name.clone()];
        let timeout = if self.warm {
            STEADY_TIMEOUT
        } else {
            COLD_TIMEOUT
        };
        let mut outputs = self
            .remote
            .run_timed(&spec.path, view, &names, timeout, SOCKET_SLACK)?;
        let tensor = outputs
            .pop()
            .ok_or_else(|| "empty remote detector output".to_owned())?;
        let (out_shape, mut data) = tensor.into_parts();
        self.warm = true;

        let (rows, cols) = match out_shape.as_slice() {
            [1, r, c] if *r > 0 && *c > 5 => (*r as usize, *c as usize),
            [r, c] if *r > 0 && *c > 5 => (*r as usize, *c as usize),
            other => {
                return Err(format!("unexpected YOLOX output shape {other:?}"));
            }
        };
        let nc = cols - 5;
        let expected_rows = (spec.input_h / 8) * (spec.input_w / 8)
            + (spec.input_h / 16) * (spec.input_w / 16)
            + (spec.input_h / 32) * (spec.input_w / 32);
        if data.len() != rows * cols {
            return Err("YOLOX output buffer length mismatch".to_owned());
        }
        if !spec.decoded {
            if rows != expected_rows {
                return Err(format!(
                    "YOLOX rows {rows} != grid {expected_rows} for {}x{}",
                    spec.input_w, spec.input_h
                ));
            }
            yolox::grid_decode(&mut data, nc, spec.input_h, spec.input_w);
        }
        let cands = yolox::candidates(&data, nc.min(NUM_CLASSES), KEEP_SCORE);
        let kept = yolox::nms(&cands, KEEP_SCORE, NMS_IOU);
        let dets = yolox::to_image(&cands, &kept, ratio, img.w, img.h)
            .into_iter()
            .filter(|d| is_road_class(d.cls))
            .collect();
        Ok(dets)
    }

    pub fn detect_front(
        &mut self,
        layout: Layout,
        nv12: &[u8],
        frame_mono_time: u64,
        calibration: Calibration,
    ) -> Result<FrameDetections, String> {
        let start = Instant::now();
        let crop_rows = FRONT_CROP_Y.min(layout.height) & !1;
        let bgr = layout.to_bgr_rows(nv12, crop_rows)?;
        let night = is_night_rows(&bgr, layout.height / 2);
        let dets = self.infer(&bgr, night)?;
        let mut boxes = Vec::with_capacity(dets.len());
        let mut kinds = Vec::new();
        for det in dets {
            let xyxy = det.b.map(|v| v as f32);
            let cut = det.b[3] >= (crop_rows as f64) - FRONT_CUT_TOL;
            boxes.push(VisionBox {
                xyxy,
                confidence: det.score,
                class_id: det.cls as u8,
                cut,
            });
            if det.score >= KIND_MIN_SCORE {
                if let Some(kind) = coco_to_kind(det.cls) {
                    kinds.push(KindResult {
                        frame_mono_time,
                        view: View::CropFront,
                        xyxy,
                        kind,
                        prob: det.score,
                    });
                }
            }
        }
        Ok(FrameDetections {
            night,
            boxes,
            kinds,
            calibration,
            elapsed_ms: start.elapsed().as_secs_f32() * 1e3,
        })
    }

    pub fn detect_side(
        &mut self,
        side: usize,
        layout: Layout,
        nv12: &[u8],
        calibration: Calibration,
    ) -> Result<FrameDetections, String> {
        if (layout.width, layout.height) != wcam::WIDE_SIZE {
            return Err(format!(
                "unsupported wide size {}x{}",
                layout.width, layout.height
            ));
        }
        let start = Instant::now();
        self.ensure_side_views(&calibration);
        let full_bgr = layout.to_bgr(nv12)?;
        let night = is_night_rows(&full_bgr, full_bgr.h / 2);
        let (view_img, view_cal) = {
            let views = self
                .views
                .as_ref()
                .ok_or_else(|| "missing side views".to_owned())?;
            (
                remap::remap_linear(&full_bgr, &views.maps[side]),
                Calibration {
                    height: calibration.height,
                    ..views.calibration
                },
            )
        };
        let dets = self.infer(&view_img, night)?;
        let boxes = dets
            .into_iter()
            .map(|det| VisionBox {
                xyxy: det.b.map(|v| v as f32),
                confidence: det.score,
                class_id: det.cls as u8,
                cut: false,
            })
            .collect();
        Ok(FrameDetections {
            night,
            boxes,
            kinds: Vec::new(),
            calibration: view_cal,
            elapsed_ms: start.elapsed().as_secs_f32() * 1e3,
        })
    }
}
