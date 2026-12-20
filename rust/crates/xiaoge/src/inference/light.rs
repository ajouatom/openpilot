//! The NOO traffic light recognizer (`NooLightVision`, md test 12-15): a small FCOS
//! detector over the top band of the road and wide cameras, then a crop classifier,
//! both on the Jetlink App (`Remote`), then "my light" picked as on the training PC
//! (noo/tl_merge_v3.py with rule R2). drivingd uses its colour instead of the NOO
//! head's when it is fresh (`noo_aux`).
//!
//! Everything here mirrors the training PC's `noo/tl_deploy.py`, the reference that was
//! scored on 1,216 recorded segments; the unit tests use its fixture.
//! - Detector input: per camera one band (road: full width, rows 0-58 %; wide: columns
//!   8-92 %, rows 2-56 %, where the evaluation's two tiles were), scaled like the
//!   evaluation (tile to 960 wide, then FCOS to 544 rows) with per-axis area averaging
//!   (bilinear when enlarging), as NV12: Y 1664x544 then UV 1664x272, the rest padded
//!   with the colour that normalises to 0. The model converts NV12 to RGB itself
//!   (BT.601 limited range, as ffmpeg decoded the recordings).
//! - Detector output: per location `[x0, y0, x1, y1, score]` in band pixels; here:
//!   score >= 0.3, clipped to the band, NMS 0.6, the best 100, back to camera pixels,
//!   then boxes covering 40 % of a smaller kept box dropped (the evaluation's tile merge).
//! - Classifier input: boxes with score >= 0.4 centred in the top 52 % of the image
//!   (the only ones "my light" can be), the 24 widest; each crop with a 15 % margin,
//!   turned 90° anticlockwise when tall, 96x32 BGR / 255. Outputs six sigmoids: red,
//!   yellow, green, left arrow, other arrow, X.
//! - My light: the lit box with the largest angular width x centre weight; another
//!   lit box at least 60 % of it in another colour makes it unsure (-1). R2: of red,
//!   yellow and green above 0.5 the highest wins, and a red counts only when the
//!   previous result was red too.
use super::remote::Remote;
use crate::nv12::Frame;
pub use crate::vision::Light;
use openpilot_opencv_runtime::Tensor;
use std::{
    path::{Path, PathBuf},
    time::{Duration, Instant},
};

/// Beside xiaoge's other models, unpacked from `device-inputs/tlight.tar.zst.*`.
pub const DET_FILE: &str = "tlight/tl_det_v1.onnx";
pub const CLS_FILE: &str = "tlight/tl_cls_v1.onnx";
/// The detector's input: a Y plane this size, then its UV rows.
const YW: usize = 1664;
const YH: usize = 544;
/// Y, U, V of the ImageNet mean (normalised to 0 in the model).
const PAD: [u8; 3] = [117, 121, 132];
/// FCOS locations at 544x1664 (strides 8, 16, 32).
pub const LOCATIONS: usize = 68 * 208 + 34 * 104 + 17 * 52;
pub const NCROP: usize = 24;
const CROP_W: usize = 96;
const CROP_H: usize = 32;
const DET_SCORE: f64 = 0.3;
const NMS_IOU: f64 = 0.6;
const MAX_BOXES: usize = 100;
const PICK_SCORE: f64 = 0.4;
/// Box centres below this fraction of the image height are not a traffic light ahead.
const TOP: f64 = 0.52;
const DET_TIMEOUT: Duration = Duration::from_millis(1200);
const CLS_TIMEOUT: Duration = Duration::from_millis(800);
/// After a refused or failed frame (App busy, hot, shedding, no App).
const RETRY: Duration = Duration::from_secs(1);
/// R2: a red counts when the previous result, at most this much older, was red too.
const R2_GAP: Duration = Duration::from_millis(1000);

pub const UNSURE: i8 = -1;
pub const NONE: i8 = 0;
pub const RED: i8 = 1;
pub const GREEN: i8 = 2;
pub const YELLOW: i8 = 3;

/// The camera's focal length over its width (angular sizes), by width and camera.
fn focal_ratio(width: usize, wide: bool) -> f64 {
    match (width, wide) {
        (1344, false) => 1141.5 / 1344.0,
        (1344, true) => 425.25 / 1344.0,
        (_, false) => 2648.0 / 1928.0,
        (_, true) => 567.0 / 1928.0,
    }
}

/// A band of the camera image and its size in the detector's input.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Band {
    pub x0: usize,
    pub y0: usize,
    pub x1: usize,
    pub y1: usize,
    pub ow: usize,
    pub oh: usize,
}

fn round_half_up(value: f64) -> usize {
    (value + 0.5).floor().max(0.0) as usize
}

/// The band for a camera of `width` x `height`: the evaluation's tiles' area at the
/// evaluation's scale (a tile to 960 wide, then FCOS's 544 rows / 960 columns).
pub fn band(width: usize, height: usize, wide: bool) -> Band {
    let (tx0, tx1, ty0, ty1, bx0, bx1) = if wide {
        (0.08, 0.54, 0.02, 0.56, 0.08, 0.92)
    } else {
        (0.0, 0.6, 0.0, 0.58, 0.0, 1.0)
    };
    let (w, h) = (width as f64, height as f64);
    let tile_w = ((w * tx1) as usize - (w * tx0) as usize) as f64;
    let tile_h = ((h * ty1) as usize - (h * ty0) as usize) as f64;
    let s1 = 960.0 / tile_w;
    let h1 = round_half_up(tile_h * s1) as f64;
    let s = s1 * (544.0 / h1.min(960.0)).min(960.0 / h1.max(960.0));
    let x0 = (w * bx0) as usize / 2 * 2;
    let x1 = (w * bx1) as usize / 2 * 2;
    let y0 = (h * ty0) as usize / 2 * 2;
    let y1 = (h * ty1) as usize / 2 * 2;
    Band {
        x0,
        y0,
        x1,
        y1,
        ow: YW.min(round_half_up((x1 - x0) as f64 * s / 2.0) * 2),
        oh: YH.min(round_half_up((y1 - y0) as f64 * s / 2.0) * 2),
    }
}

/// One axis of a resize: each output's source indices and weights, `taps` per output
/// (unused ones weigh 0 on index 0). Shrinking averages the covered area (fractional
/// weights), enlarging is linear between half-pixel centres.
#[derive(Debug)]
struct Taps {
    taps: usize,
    index: Vec<usize>,
    weight: Vec<f64>,
}

impl Taps {
    fn new(n_in: usize, n_out: usize) -> Self {
        let s = n_out as f64 / n_in as f64;
        let rows: Vec<Vec<(usize, f64)>> = (0..n_out)
            .map(|o| {
                let mut row = Vec::new();
                if s <= 1.0 {
                    let (a, b) = (o as f64 / s, (o + 1) as f64 / s);
                    let mut i = a.floor() as usize;
                    while i < n_in && (i as f64) < b {
                        let w = b.min((i + 1) as f64) - a.max(i as f64);
                        row.push((i, w));
                        i += 1;
                    }
                    let sum: f64 = row.iter().map(|&(_, w)| w).sum();
                    row.iter_mut().for_each(|(_, w)| *w /= sum);
                } else {
                    let x = ((o as f64 + 0.5) / s - 0.5).max(0.0).min((n_in - 1) as f64);
                    let i = x.floor() as usize;
                    let f = x - i as f64;
                    row.push((i, 1.0 - f));
                    if f > 0.0 {
                        let j = (i + 1).min(n_in - 1);
                        match row.iter_mut().find(|(k, _)| *k == j) {
                            Some(tap) => tap.1 += f,
                            None => row.push((j, f)),
                        }
                    }
                }
                row.retain(|&(_, w)| w > 0.0);
                row
            })
            .collect();
        let taps = rows.iter().map(Vec::len).max().unwrap_or(1).max(1);
        let mut index = vec![0; n_out * taps];
        let mut weight = vec![0.0; n_out * taps];
        for (o, row) in rows.iter().enumerate() {
            for (t, &(i, w)) in row.iter().enumerate() {
                index[o * taps + t] = i;
                weight[o * taps + t] = w;
            }
        }
        Self {
            taps,
            index,
            weight,
        }
    }
}

fn to_byte(value: f64) -> u8 {
    (value + 0.5).floor().clamp(0.0, 255.0) as u8
}

/// Resizes `channels` interleaved planes read through `at(row, column, channel)` from
/// `in_w` x `in_h` to `out_w` x `out_h`: rows first, then columns, in f64, rounded once.
fn resize(
    in_w: usize,
    in_h: usize,
    channels: usize,
    out_w: usize,
    out_h: usize,
    at: impl Fn(usize, usize, usize) -> u8,
) -> Vec<u8> {
    let rows = Taps::new(in_h, out_h);
    let columns = Taps::new(in_w, out_w);
    let mut mid = vec![0.0f64; out_h * in_w * channels];
    for o in 0..out_h {
        let line = &mut mid[o * in_w * channels..(o + 1) * in_w * channels];
        for t in 0..rows.taps {
            let (r, w) = (
                rows.index[o * rows.taps + t],
                rows.weight[o * rows.taps + t],
            );
            for c in 0..in_w {
                for k in 0..channels {
                    line[c * channels + k] += w * f64::from(at(r, c, k));
                }
            }
        }
    }
    let mut out = vec![0u8; out_h * out_w * channels];
    for o in 0..out_h {
        let line = &mid[o * in_w * channels..(o + 1) * in_w * channels];
        for q in 0..out_w {
            for k in 0..channels {
                let mut sum = 0.0;
                for t in 0..columns.taps {
                    let (c, w) = (
                        columns.index[q * columns.taps + t],
                        columns.weight[q * columns.taps + t],
                    );
                    sum += w * line[c * channels + k];
                }
                out[(o * out_w + q) * channels + k] = to_byte(sum);
            }
        }
    }
    out
}

/// The detector's input for one camera: (816 x 1664 bytes, the band).
pub fn det_bytes(frame: &Frame<'_>, wide: bool) -> Result<(Vec<u8>, Band), super::Error> {
    let layout = frame.layout();
    let b = band(layout.width, layout.height, wide);
    if b.ow < 2 || b.oh < 2 || b.x1 <= b.x0 + 2 || b.y1 <= b.y0 + 2 {
        return Err(super::Error::Contract(
            "camera too small for the light band",
        ));
    }
    let stride = layout.stride;
    let (y_plane, uv_plane) = frame.planes()?;
    let mut out = vec![PAD[0]; YW * YH * 3 / 2];
    for row in out[YW * YH..].chunks_exact_mut(2) {
        row[0] = PAD[1];
        row[1] = PAD[2];
    }
    let y = resize(b.x1 - b.x0, b.y1 - b.y0, 1, b.ow, b.oh, |r, c, _| {
        y_plane[(b.y0 + r) * stride + b.x0 + c]
    });
    for r in 0..b.oh {
        out[r * YW..r * YW + b.ow].copy_from_slice(&y[r * b.ow..(r + 1) * b.ow]);
    }
    let uv = resize(
        (b.x1 - b.x0) / 2,
        (b.y1 - b.y0) / 2,
        2,
        b.ow / 2,
        b.oh / 2,
        |r, c, k| uv_plane[(b.y0 / 2 + r) * stride + b.x0 + 2 * c + k],
    );
    for r in 0..b.oh / 2 {
        let at = YW * YH + r * YW;
        out[at..at + b.ow].copy_from_slice(&uv[r * b.ow..(r + 1) * b.ow]);
    }
    Ok((out, b))
}

fn tensor(bytes: &[u8], shape: Vec<i32>) -> Result<Tensor, String> {
    Tensor::from_parts(shape, bytes.iter().map(|&b| f32::from(b) / 255.0).collect())
        .map_err(|e| e.to_string())
}

/// A detection in camera pixels.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Detection {
    pub x0: f64,
    pub y0: f64,
    pub x1: f64,
    pub y1: f64,
    pub score: f64,
}

impl Detection {
    fn area(&self) -> f64 {
        (self.x1 - self.x0) * (self.y1 - self.y0)
    }
    fn overlap(&self, other: &Self) -> f64 {
        (self.x1.min(other.x1) - self.x0.max(other.x0)).max(0.0)
            * (self.y1.min(other.y1) - self.y0.max(other.y0)).max(0.0)
    }
}

/// The detector's `[LOCATIONS, 5]` output to camera-pixel boxes, best first.
pub fn decode(out: &[f32], b: Band) -> Vec<Detection> {
    let mut found: Vec<Detection> = out
        .chunks_exact(5)
        .map(|v| [v[0], v[1], v[2], v[3], v[4]].map(f64::from))
        .filter(|v| v[4] >= DET_SCORE)
        .map(|v| Detection {
            x0: v[0].clamp(0.0, b.ow as f64),
            y0: v[1].clamp(0.0, b.oh as f64),
            x1: v[2].clamp(0.0, b.ow as f64),
            y1: v[3].clamp(0.0, b.oh as f64),
            score: v[4],
        })
        .collect();
    found.sort_by(|p, q| q.score.total_cmp(&p.score));
    let mut kept: Vec<Detection> = Vec::new();
    let mut gone = vec![false; found.len()];
    for i in 0..found.len() {
        if gone[i] {
            continue;
        }
        let p = found[i];
        kept.push(p);
        for (j, q) in found.iter().enumerate().skip(i + 1) {
            let inter = p.overlap(q);
            if inter / (p.area() + q.area() - inter) > NMS_IOU {
                gone[j] = true;
            }
        }
    }
    kept.truncate(MAX_BOXES);
    let (sx, sy) = (
        b.ow as f64 / (b.x1 - b.x0) as f64,
        b.oh as f64 / (b.y1 - b.y0) as f64,
    );
    let mut out: Vec<Detection> = Vec::new();
    for d in kept {
        let d = Detection {
            x0: d.x0 / sx + b.x0 as f64,
            y0: d.y0 / sy + b.y0 as f64,
            x1: d.x1 / sx + b.x0 as f64,
            y1: d.y1 / sy + b.y0 as f64,
            score: d.score,
        };
        if out
            .iter()
            .all(|k| d.overlap(k) < 0.4 * d.area().min(k.area()))
        {
            out.push(d);
        }
    }
    out
}

/// RGB of one NV12 pixel, BT.601 limited range (ffmpeg's reading of the recordings).
fn rgb(y: u8, u: u8, v: u8) -> [f64; 3] {
    let l = (f64::from(y) - 16.0) * 1.164383;
    let (u, v) = (f64::from(u) - 128.0, f64::from(v) - 128.0);
    [
        l + 1.596027 * v,
        l - 0.391762 * u - 0.812968 * v,
        l + 2.017232 * u,
    ]
}

/// The classifier's crop of `d`: 15 % margin, turned 90° anticlockwise when tall,
/// 96x32 BGR bytes (row-major, interleaved).
pub fn crop(frame: &Frame<'_>, d: &Detection) -> Result<Vec<u8>, super::Error> {
    let layout = frame.layout();
    let (w, h, stride) = (layout.width as i64, layout.height as i64, layout.stride);
    let (bw, bh) = (d.x1 - d.x0, d.y1 - d.y0);
    let (px, py) = ((bw * 0.15) as i64 + 1, (bh * 0.15) as i64 + 1);
    let cx0 = (d.x0 as i64 - px).max(0);
    let cy0 = (d.y0 as i64 - py).max(0);
    let cx1 = (d.x1 as i64 + px).min(w);
    let cy1 = (d.y1 as i64 + py).min(h);
    if cx1 <= cx0 || cy1 <= cy0 {
        return Ok(vec![0; CROP_W * CROP_H * 3]);
    }
    let (cw, ch) = ((cx1 - cx0) as usize, (cy1 - cy0) as usize);
    let (y_plane, uv_plane) = frame.planes()?;
    let mut patch = vec![0u8; cw * ch * 3];
    for r in 0..ch {
        let sy = cy0 as usize + r;
        for c in 0..cw {
            let sx = cx0 as usize + c;
            let uv = (sy / 2) * stride + (sx / 2) * 2;
            let [red, green, blue] = rgb(y_plane[sy * stride + sx], uv_plane[uv], uv_plane[uv + 1]);
            let at = (r * cw + c) * 3;
            patch[at..at + 3].copy_from_slice(&[to_byte(blue), to_byte(green), to_byte(red)]);
        }
    }
    let tall = bh > bw * 1.3;
    let (pw, ph) = if tall { (ch, cw) } else { (cw, ch) };
    Ok(resize(pw, ph, 3, CROP_W, CROP_H, |r, c, k| {
        // numpy rot90(k=1): out[r][c] = in[c][W - 1 - r]
        let (sr, sc) = if tall { (c, cw - 1 - r) } else { (r, c) };
        patch[(sr * cw + sc) * 3 + k]
    }))
}

/// A box of either camera, normalised to its image, with the classifier's sigmoids.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Lamp {
    pub wide: bool,
    pub x0: f64,
    pub y0: f64,
    pub x1: f64,
    pub y1: f64,
    pub score: f64,
    pub probs: [f32; 6],
    /// Focal length over image width.
    pub focal: f64,
}

impl Lamp {
    /// Angular width (rad) and its weight with the centre preference.
    fn weight(&self) -> (f64, f64) {
        let ang = (self.x1 - self.x0) / self.focal;
        let lat = ((self.x0 + self.x1) / 2.0 - 0.5).abs() / self.focal;
        let w = ang * (1.0 - 0.8 * lat).clamp(0.2, 1.0);
        (ang, if self.score >= PICK_SCORE { w } else { 0.0 })
    }

    /// R2's colour: the highest of red, yellow, green when at least 0.5.
    fn colour(&self) -> i8 {
        let [r, y, g] = [self.probs[0], self.probs[1], self.probs[2]];
        let best = r.max(y).max(g);
        if best < 0.5 {
            NONE
        } else if r == best {
            RED
        } else if y == best {
            YELLOW
        } else {
            GREEN
        }
    }
}

/// Which lamps to classify: score >= 0.4 centred in the top 52 %, widest first, 24.
pub fn pick(lamps: &[Lamp]) -> Vec<usize> {
    let mut order: Vec<(f64, usize)> = lamps
        .iter()
        .enumerate()
        .filter(|(_, l)| l.score >= PICK_SCORE && (l.y0 + l.y1) / 2.0 < TOP)
        .map(|(i, l)| (-l.weight().1, i))
        .collect();
    order.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    order.into_iter().take(NCROP).map(|(_, i)| i).collect()
}

/// "My light" in one frame before R2: (state, left arrow, angular size, wide camera).
pub fn merge(lamps: &[Lamp]) -> (i8, f32, f64, bool) {
    let lit: Vec<(usize, i8, f64, f64)> = lamps
        .iter()
        .enumerate()
        .filter_map(|(i, l)| {
            let (ang, w) = l.weight();
            let s = l.colour();
            (s > 0 && w > 0.0 && (l.y0 + l.y1) / 2.0 < TOP).then_some((i, s, w, ang))
        })
        .collect();
    let Some(&(k, state, best, ang)) =
        lit.iter()
            .fold(None, |top: Option<&(usize, i8, f64, f64)>, c| match top {
                Some(t) if t.2 >= c.2 => Some(t),
                _ => Some(c),
            })
    else {
        return (NONE, 0.0, 0.0, false);
    };
    let big: Vec<&(usize, i8, f64, f64)> = lit.iter().filter(|c| c.2 >= 0.6 * best).collect();
    let state = if big.iter().all(|c| c.1 == state) {
        state
    } else {
        UNSURE
    };
    let arrow = big
        .iter()
        .map(|c| lamps[c.0].probs[3])
        .fold(f32::MIN, f32::max);
    (state, arrow, ang, lamps[k].wide)
}

/// R2's memory: the previous result's colour before R2 and when it came.
#[derive(Debug, Default, Clone, Copy)]
pub struct Confirm {
    last: Option<(i8, Instant)>,
}

impl Confirm {
    /// A red only after a red; the rest as they are.
    pub fn apply(&mut self, raw: i8, at: Instant) -> i8 {
        let confirmed = self
            .last
            .is_some_and(|(s, t)| s == RED && at.saturating_duration_since(t) <= R2_GAP);
        self.last = Some((raw, at));
        if raw == RED && !confirmed {
            UNSURE
        } else {
            raw
        }
    }

    pub fn forget(&mut self) {
        self.last = None;
    }
}

/// A camera frame for one recognition.
pub struct View<'a> {
    pub frame: Frame<'a>,
    pub wide: bool,
}

pub struct LightRecognizer {
    det: PathBuf,
    cls: PathBuf,
    remote: Remote,
    retry_at: Option<Instant>,
    confirm: Confirm,
    pub frames: u64,
}

impl LightRecognizer {
    /// `None` when the bundle is not installed.
    pub fn find(assets: &Path) -> Option<Self> {
        let (det, cls) = (assets.join(DET_FILE), assets.join(CLS_FILE));
        (det.is_file() && cls.is_file()).then(|| Self {
            det,
            cls,
            remote: Remote::default(),
            retry_at: None,
            confirm: Confirm::default(),
            frames: 0,
        })
    }

    /// Whether to send a frame now: not while backing off from a refusal.
    pub fn due(&self) -> bool {
        self.retry_at.is_none_or(|at| Instant::now() >= at)
    }

    /// One recognition over the cameras' frames taken at `at`.
    pub fn run(&mut self, views: &[View<'_>], frame_id: u32, at: Instant) -> Result<Light, String> {
        let started = Instant::now();
        let result = self.recognize(views);
        match result {
            Ok((raw, arrow, size, wide, boxes, classified)) => {
                self.retry_at = None;
                self.frames += 1;
                Ok(Light {
                    state: self.confirm.apply(raw, at),
                    raw,
                    arrow,
                    size: size as f32,
                    wide,
                    boxes,
                    classified,
                    frame_id,
                    run_ms: (started.elapsed().as_secs_f64() * 10000.0).round() / 10.0,
                    device: self.remote.device().unwrap_or_default().to_owned(),
                })
            }
            Err(error) => {
                self.retry_at = Some(Instant::now() + RETRY);
                self.confirm.forget();
                Err(error)
            }
        }
    }

    #[allow(clippy::type_complexity)]
    fn recognize(
        &mut self,
        views: &[View<'_>],
    ) -> Result<(i8, f32, f64, bool, usize, usize), String> {
        let mut lamps: Vec<(Lamp, usize, Detection)> = Vec::new();
        for (v, view) in views.iter().enumerate() {
            let (bytes, b) = det_bytes(&view.frame, view.wide).map_err(|e| e.to_string())?;
            let input = tensor(&bytes, vec![1, 1, (YH * 3 / 2) as i32, YW as i32])?;
            let outputs = self.remote.run_with_timeout(
                &self.det,
                input.view(),
                &["boxes".to_owned()],
                DET_TIMEOUT,
            )?;
            let out = outputs.first().ok_or("detector without output")?.view();
            if out.values().len() != LOCATIONS * 5 {
                return Err(format!("detector output {} values", out.values().len()));
            }
            let layout = view.frame.layout();
            let (w, h) = (layout.width as f64, layout.height as f64);
            let focal = focal_ratio(layout.width, view.wide);
            lamps.extend(decode(out.values(), b).into_iter().map(|d| {
                (
                    Lamp {
                        wide: view.wide,
                        x0: d.x0 / w,
                        y0: d.y0 / h,
                        x1: d.x1 / w,
                        y1: d.y1 / h,
                        score: d.score,
                        probs: [0.0; 6],
                        focal,
                    },
                    v,
                    d,
                )
            }));
        }
        let plain: Vec<Lamp> = lamps.iter().map(|(l, _, _)| *l).collect();
        let chosen = pick(&plain);
        if !chosen.is_empty() {
            let mut bytes = vec![0u8; NCROP * 3 * CROP_H * CROP_W];
            for (k, &i) in chosen.iter().enumerate() {
                let (_, v, d) = &lamps[i];
                let hwc = crop(&views[*v].frame, d).map_err(|e| e.to_string())?;
                let plane = CROP_H * CROP_W;
                for (p, px) in hwc.chunks_exact(3).enumerate() {
                    for (ch, &value) in px.iter().enumerate() {
                        bytes[(k * 3 + ch) * plane + p] = value;
                    }
                }
            }
            let input = tensor(&bytes, vec![NCROP as i32, 3, CROP_H as i32, CROP_W as i32])?;
            let outputs = self.remote.run_with_timeout(
                &self.cls,
                input.view(),
                &["probs".to_owned()],
                CLS_TIMEOUT,
            )?;
            let probs = outputs.first().ok_or("classifier without output")?.view();
            if probs.values().len() != NCROP * 6 {
                return Err(format!("classifier output {} values", probs.values().len()));
            }
            for (k, &i) in chosen.iter().enumerate() {
                lamps[i]
                    .0
                    .probs
                    .copy_from_slice(&probs.values()[k * 6..(k + 1) * 6]);
            }
        }
        let plain: Vec<Lamp> = lamps.iter().map(|(l, _, _)| *l).collect();
        let (raw, arrow, size, wide) = merge(&plain);
        Ok((raw, arrow, size, wide, plain.len(), chosen.len()))
    }

    pub fn status(&self) -> serde_json::Value {
        let mut status = self.remote.status();
        status["model"] = serde_json::json!(self.det.to_string_lossy());
        status["classifier"] = serde_json::json!(self.cls.to_string_lossy());
        status
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nv12::Layout;
    use serde_json::Value;

    /// From the training PC: `noo/tl_deploy.py fixture` (12-15).
    const FIXTURE: &str = include_str!("light_fixture.json");

    fn fixture() -> Value {
        serde_json::from_str(FIXTURE).unwrap()
    }

    /// The fixture's synthetic 1928x1208 NV12 frame, packed (stride = width).
    fn synthetic() -> (Vec<u8>, Layout) {
        let (w, h) = (1928usize, 1208usize);
        let mut data = vec![0u8; w * h * 3 / 2];
        for y in 0..h {
            for x in 0..w {
                data[y * w + x] = ((x * 7 + y * 13 + (x * y) % 61) % 256) as u8;
            }
        }
        for r in 0..h / 2 {
            for c in 0..w / 2 {
                let (x, y) = (2 * c, 2 * r);
                data[w * h + r * w + 2 * c] = ((x * 3 + y * 5) % 256) as u8;
                data[w * h + r * w + 2 * c + 1] = ((x * 11 + y * 2 + 40) % 256) as u8;
            }
        }
        let layout = Layout {
            width: w,
            height: h,
            stride: w,
            uv_offset: w * h,
        };
        (data, layout)
    }

    #[test]
    fn bands_match_the_reference() {
        let f = fixture();
        for (key, wide) in [
            ("1928x1208/0", (1928, 1208, false)),
            ("1928x1208/1", (1928, 1208, true)),
            ("1344x760/0", (1344, 760, false)),
            ("1344x760/1", (1344, 760, true)),
        ] {
            let b = band(wide.0, wide.1, wide.2);
            let want: Vec<usize> = f["band"][key]
                .as_array()
                .unwrap()
                .iter()
                .map(|v| v.as_u64().unwrap() as usize)
                .collect();
            assert_eq!(vec![b.x0, b.y0, b.x1, b.y1, b.ow, b.oh], want, "{key}");
        }
    }

    #[test]
    fn resize_weights_match_the_reference() {
        let f = fixture();
        for (key, (n_in, n_out)) in [
            ("1928->1500", (1928, 1500)),
            ("652->544", (652, 544)),
            ("12->96", (12, 96)),
            ("40->32", (40, 32)),
            ("7->3", (7, 3)),
        ] {
            let taps = Taps::new(n_in, n_out);
            let want = f["weights"][key].as_array().unwrap();
            let mut got = Vec::new();
            for o in 0..n_out.min(6) {
                for t in 0..taps.taps {
                    let w = taps.weight[o * taps.taps + t];
                    if w > 0.0 {
                        got.push((taps.index[o * taps.taps + t], w));
                    }
                }
            }
            for (pair, (i, w)) in want.iter().zip(&got) {
                assert_eq!(pair[0].as_u64().unwrap() as usize, *i, "{key}");
                assert!((pair[1].as_f64().unwrap() - w).abs() < 1e-12, "{key}");
            }
            assert_eq!(want.len() - 1, got.len(), "{key}");
            let last: f64 = (0..taps.taps)
                .map(|t| taps.weight[(n_out - 1) * taps.taps + t])
                .sum();
            assert!((want.last().unwrap()[1].as_f64().unwrap() - last).abs() < 1e-12);
        }
    }

    #[test]
    fn detector_input_matches_the_reference() {
        let f = fixture();
        let (data, layout) = synthetic();
        let frame = Frame::new(&data, layout).unwrap();
        for (cam, wide) in [(0, false), (1, true)] {
            let (bytes, b) = det_bytes(&frame, wide).unwrap();
            let want = &f[format!("det_input/{cam}")];
            let geo: Vec<usize> = want["geo"]
                .as_array()
                .unwrap()
                .iter()
                .map(|v| v.as_u64().unwrap() as usize)
                .collect();
            assert_eq!(vec![b.x0, b.y0, b.x1, b.y1, b.ow, b.oh], geo);
            for s in want["samples"].as_array().unwrap() {
                let (r, c, v) = (
                    s[0].as_u64().unwrap() as usize,
                    s[1].as_u64().unwrap() as usize,
                    s[2].as_i64().unwrap(),
                );
                let got = i64::from(bytes[r * YW + c]);
                assert!((got - v).abs() <= 1, "cam {cam} ({r}, {c}): {got} vs {v}");
            }
            let sum: i64 = bytes.iter().map(|&b| i64::from(b)).sum();
            let want_sum = want["sum"].as_i64().unwrap();
            // Rounding at exact halves may differ by one in a few bytes.
            assert!(
                (sum - want_sum).abs() <= 64,
                "cam {cam}: {sum} vs {want_sum}"
            );
        }
    }

    #[test]
    fn crops_match_the_reference() {
        let f = fixture();
        let (data, layout) = synthetic();
        let frame = Frame::new(&data, layout).unwrap();
        for case in f["crop"].as_array().unwrap() {
            let b: Vec<f64> = case["box"]
                .as_array()
                .unwrap()
                .iter()
                .map(|v| v.as_f64().unwrap())
                .collect();
            let d = Detection {
                x0: b[0],
                y0: b[1],
                x1: b[2],
                y1: b[3],
                score: b[4],
            };
            let hwc = crop(&frame, &d).unwrap();
            for s in case["samples"].as_array().unwrap() {
                let (r, c, ch, v) = (
                    s[0].as_u64().unwrap() as usize,
                    s[1].as_u64().unwrap() as usize,
                    s[2].as_u64().unwrap() as usize,
                    s[3].as_i64().unwrap(),
                );
                let got = i64::from(hwc[(r * CROP_W + c) * 3 + ch]);
                assert!((got - v).abs() <= 1, "{b:?} ({r}, {c}, {ch}): {got} vs {v}");
            }
            let sum: i64 = hwc.iter().map(|&b| i64::from(b)).sum();
            assert!((sum - case["sum"].as_i64().unwrap()).abs() <= 16, "{b:?}");
        }
    }

    #[test]
    fn decoding_matches_the_reference() {
        let f = fixture();
        let geo: Vec<usize> = f["decode"]["geo"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_u64().unwrap() as usize)
            .collect();
        let b = Band {
            x0: geo[0],
            y0: geo[1],
            x1: geo[2],
            y1: geo[3],
            ow: geo[4],
            oh: geo[5],
        };
        let out: Vec<f32> = f["decode"]["out"]
            .as_array()
            .unwrap()
            .iter()
            .flat_map(|row| {
                row.as_array()
                    .unwrap()
                    .iter()
                    .map(|v| v.as_f64().unwrap() as f32)
                    .collect::<Vec<_>>()
            })
            .collect();
        let got = decode(&out, b);
        let want = f["decode"]["boxes"].as_array().unwrap();
        assert_eq!(got.len(), want.len());
        for (g, w) in got.iter().zip(want) {
            let w: Vec<f64> = w
                .as_array()
                .unwrap()
                .iter()
                .map(|v| v.as_f64().unwrap())
                .collect();
            for (a, b) in [g.x0, g.y0, g.x1, g.y1, g.score].iter().zip(&w) {
                assert!((a - b).abs() < 1e-3, "{g:?} vs {w:?}");
            }
        }
    }

    #[test]
    fn my_light_and_r2_match_the_reference() {
        let f = fixture();
        let m = &f["merge"];
        let width = m["width"].as_u64().unwrap() as usize;
        let mut confirm = Confirm::default();
        let start = Instant::now();
        for (i, frame) in m["frames"].as_array().unwrap().iter().enumerate() {
            let lamps: Vec<Lamp> = frame
                .as_array()
                .unwrap()
                .iter()
                .map(|row| {
                    let v: Vec<f64> = row
                        .as_array()
                        .unwrap()
                        .iter()
                        .map(|x| x.as_f64().unwrap())
                        .collect();
                    let wide = v[0] > 0.5;
                    Lamp {
                        wide,
                        x0: v[1],
                        y0: v[2],
                        x1: v[3],
                        y1: v[4],
                        score: v[5],
                        probs: std::array::from_fn(|k| v[6 + k] as f32),
                        focal: focal_ratio(width, wide),
                    }
                })
                .collect();
            let (raw, arrow, _, _) = merge(&lamps);
            let at = start + Duration::from_millis(400 * i as u64);
            let state = confirm.apply(raw, at);
            assert_eq!(
                i64::from(raw),
                m["raw"][i].as_i64().unwrap(),
                "frame {i} raw"
            );
            assert_eq!(
                i64::from(state),
                m["state"][i].as_i64().unwrap(),
                "frame {i}"
            );
            let want_arrow = m["arrow"][i].as_f64().unwrap();
            if raw != NONE {
                assert!(
                    (f64::from(arrow) - want_arrow).abs() < 1e-3,
                    "frame {i} arrow"
                );
            }
        }
    }

    #[test]
    fn a_red_after_a_long_gap_waits_for_a_second_one() {
        let mut confirm = Confirm::default();
        let t = Instant::now();
        assert_eq!(confirm.apply(RED, t), UNSURE);
        assert_eq!(confirm.apply(RED, t + Duration::from_millis(400)), RED);
        assert_eq!(confirm.apply(RED, t + Duration::from_millis(2000)), UNSURE);
        confirm.forget();
        assert_eq!(confirm.apply(GREEN, t + Duration::from_millis(2400)), GREEN);
        assert_eq!(confirm.apply(RED, t + Duration::from_millis(2800)), UNSURE);
    }
}
