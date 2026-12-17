//! StripNet v4 manifest, Jetlink auxiliary inference, and result decoding.
//!
//! Only the product contract is accepted: a 5-type v4 manifest (OUTPUTS_V4) whose sha256 matches the ONNX file. A
//! 4-type manifest (OUTPUTS_V4_4) and the replay switches HOLD_COLOR / HOLD_BY_FAMILY are not ported.

use openpilot_opencv_runtime::TensorView;
use openpilot_xiaoge::remote::Remote;
use serde::Deserialize;
use sha2::{Digest, Sha256};
use std::{
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        Mutex,
    },
    time::Duration,
};

use crate::strip::{StripShape, DEFAULT_STRIP};

pub const TYPES_V4: [&str; 5] = ["dashed", "solid", "dbl_near", "dbl_far", "unknown"];
pub const COLORS_V4: [&str; 3] = ["white", "yellow", "blue"];
/// Total per-frame remote inference budget across both sides (two 50 ms Jetlink after_reply slots + margin).
pub const FRAME_INFER_BUDGET: Duration = Duration::from_millis(150);
const COLD_START_TIMEOUT: Duration = Duration::from_millis(400);
const STEADY_SLACK: Duration = Duration::from_millis(25);
const COLD_START_SLACK: Duration = Duration::from_millis(30);

#[derive(Deserialize)]
struct Input {
    name: String,
    shape: Vec<usize>,
}

#[derive(Deserialize)]
struct Outputs {
    color: Vec<String>,
    #[serde(rename = "type")]
    kind: Vec<String>,
}

#[derive(Deserialize, Default)]
struct Strip {
    half_m: Option<f64>,
    cols: Option<usize>,
    rows: Option<usize>,
}

#[derive(Deserialize)]
struct Manifest {
    version: serde_json::Value,
    model_sha256: String,
    outputs: Outputs,
    #[serde(default)]
    mirror_right: bool,
    #[serde(default)]
    strip: Option<Strip>,
    input: Input,
    threshold: f64,
}

/// One side's decide4 result (the dict strip_model returns; `typeClass` etc. are the v4 extras).
#[derive(Clone, Debug, PartialEq)]
pub struct Decision {
    pub reason: &'static str,
    pub kind: &'static str,
    pub type_confidence: f64,
    pub type_candidate: &'static str,
    pub color: &'static str,
    pub color_confidence: f64,
    pub color_candidate: &'static str,
    pub type_class: &'static str,
    pub color_class: &'static str,
    pub double: bool,
    pub blue: bool,
    pub p_unknown: f64,
}

pub struct StripModel {
    pub name: String,
    pub version: serde_json::Value,
    pub sha256: String,
    pub mirror_right: bool,
    pub strip: StripShape,
    pub threshold: f64,
    model: PathBuf,
    peer: Mutex<Remote>,
    warm: AtomicBool,
}

fn softmax(x: &[f32]) -> Vec<f64> {
    let max = x.iter().copied().fold(f32::NEG_INFINITY, f32::max) as f64;
    let e: Vec<f64> = x.iter().map(|&v| (v as f64 - max).exp()).collect();
    let sum = e.iter().fold(0., |a, b| a + b);
    e.iter().map(|v| v / sum).collect()
}

fn argmax(p: &[f64]) -> usize {
    let mut best = 0;
    for (i, &v) in p.iter().enumerate() {
        if v > p[best] {
            best = i;
        }
    }
    best
}

impl StripModel {
    pub fn load(manifest: &[u8], path: &Path) -> crate::Result<Self> {
        let path = path.canonicalize()?;
        let data = std::fs::read(&path)?;
        let name = "lane_strip_v4";
        let manifest: Manifest = serde_json::from_slice(manifest)?;
        let digest = format!("{:x}", Sha256::digest(&data));
        if digest != manifest.model_sha256
            || manifest.outputs.color != COLORS_V4
            || manifest.outputs.kind != TYPES_V4
        {
            return Err("lane strip model artifact contract mismatch".into());
        }
        let given = manifest.strip.unwrap_or_default();
        let strip = StripShape {
            half_m: given.half_m.unwrap_or(DEFAULT_STRIP.half_m),
            cols: given.cols.unwrap_or(DEFAULT_STRIP.cols),
            rows: given.rows.unwrap_or(DEFAULT_STRIP.rows),
        };
        if manifest.input.shape != [3, strip.rows, strip.cols] {
            return Err(format!(
                "lane strip manifest input shape {:?} does not match its strip",
                manifest.input.shape
            )
            .into());
        }
        let _ = &manifest.input.name;
        Ok(StripModel {
            name: name.into(),
            version: manifest.version,
            sha256: manifest.model_sha256,
            mirror_right: manifest.mirror_right,
            strip,
            threshold: manifest.threshold,
            model: path,
            peer: Mutex::new(Remote::default()),
            warm: AtomicBool::new(false),
        })
    }

    pub fn is_warm(&self) -> bool {
        self.warm.load(Ordering::Relaxed)
    }

    pub fn reset_warm(&self) {
        self.warm.store(false, Ordering::Relaxed);
    }

    /// Warms the remote auxiliary peer while parked so ONNX Runtime import and
    /// session setup complete before the first road lane line triggers inference.
    pub(crate) fn warmup(&self) -> crate::Result<()> {
        let len = 3usize
            .checked_mul(self.strip.rows)
            .and_then(|n| n.checked_mul(self.strip.cols))
            .ok_or("StripNet warmup tensor size overflow")?;
        let zeros = vec![0.0f32; len];
        // This loop also consumes carState. If the driver shifts out of Park
        // during a request, don't wait out the longer real-frame cold timeout.
        self.infer(&zeros, FRAME_INFER_BUDGET, STEADY_SLACK)?;
        Ok(())
    }

    pub fn forward(&self, strip: &[f32]) -> crate::Result<(Vec<f32>, Vec<f32>)> {
        self.forward_timed(strip, FRAME_INFER_BUDGET)
    }

    pub fn forward_side(&self, _side: usize, strip: &[f32]) -> crate::Result<(Vec<f32>, Vec<f32>)> {
        self.forward_timed(strip, FRAME_INFER_BUDGET)
    }

    pub fn forward_timed(
        &self,
        strip: &[f32],
        budget: Duration,
    ) -> crate::Result<(Vec<f32>, Vec<f32>)> {
        if self.is_warm() {
            self.infer(strip, budget, STEADY_SLACK)
        } else {
            self.infer(strip, COLD_START_TIMEOUT, COLD_START_SLACK)
        }
    }

    fn infer(
        &self,
        strip: &[f32],
        timeout: Duration,
        slack: Duration,
    ) -> crate::Result<(Vec<f32>, Vec<f32>)> {
        let shape = [
            1,
            3,
            i32::try_from(self.strip.rows)?,
            i32::try_from(self.strip.cols)?,
        ];
        let names = ["type".to_owned(), "color".to_owned()];
        let mut peer = self.peer.lock().map_err(|_| "StripNet peer lock")?;
        let outputs = peer.run_timed(
            &self.model,
            TensorView::new(&shape, strip)?,
            &names,
            timeout,
            slack,
        )?;
        let mut kind = None;
        let mut color = None;
        for tensor in outputs {
            let (shape, data) = tensor.into_parts();
            if data.iter().any(|v| !v.is_finite()) {
                return Err("non-finite StripNet output".into());
            }
            match shape.as_slice() {
                [1, 5] if kind.is_none() => kind = Some(data),
                [1, 3] if color.is_none() => color = Some(data),
                _ => return Err("unexpected StripNet output shape".into()),
            }
        }
        let pair = kind.zip(color).ok_or("missing StripNet output")?;
        self.warm.store(true, Ordering::Relaxed);
        Ok(pair)
    }

    /// strip_model.StripModel.decide4 for the 5-type head.
    pub fn decide4(&self, type_logits: &[f32], color_logits: &[f32]) -> Decision {
        decide4(self.threshold, type_logits, color_logits)
    }
}

pub fn decide4(threshold: f64, type_logits: &[f32], color_logits: &[f32]) -> Decision {
    let (pt, pc) = (softmax(type_logits), softmax(color_logits));
    let (t, c) = (argmax(&pt), argmax(&pc));
    let u = pt[4];
    let base = Decision {
        reason: "unknown",
        kind: "unknown",
        type_confidence: 0.,
        type_candidate: "unknown",
        color: "unknown",
        color_confidence: 0.,
        color_candidate: "unknown",
        type_class: TYPES_V4[t],
        color_class: COLORS_V4[c],
        double: t == 2 || t == 3,
        blue: c == 2,
        p_unknown: u,
    };
    if t == 4 {
        return base;
    }
    let dashed = 1f64.min((pt[0] + pt[2]) / (1. - u));
    let yellow = pc[1];
    // decide(): argmax of the two-class vectors (ties: the first), confident at >= threshold.
    let tp = [dashed, 1. - dashed];
    let cp = [1. - yellow, yellow];
    let (ti, ci) = (argmax(&tp), argmax(&cp));
    let (types, colors) = (["dashed", "solid"], ["white", "yellow"]);
    Decision {
        reason: "strip_model",
        kind: if tp[ti] >= threshold {
            types[ti]
        } else {
            "unknown"
        },
        type_confidence: tp[ti],
        type_candidate: types[ti],
        color: if cp[ci] >= threshold {
            colors[ci]
        } else {
            "unknown"
        },
        color_confidence: cp[ci],
        color_candidate: colors[ci],
        ..base
    }
}
