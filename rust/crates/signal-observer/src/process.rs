//! Causal image correspondence; previous pixels establish identity, never color.
mod confirm;
mod road_pixels;
use crate::{
    detector::{detect_with_buffers, gray_view, roi, DayBuffers, Detection},
    pixels::{
        arrow_beside, deep_red, illuminated_green, lamp_evidence_with, red_beside, red_row, Rgb,
    },
};
pub use confirm::Confirm;
use openpilot_opencv_runtime as cv;
use openpilot_plannerd::signal::tracker::{overlap, Frame, Tracker};
pub use road_pixels::RoadPixels;
use serde_json::{json, Value};
use sha2::{Digest, Sha256};
#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error(transparent)]
    Image(#[from] cv::Error),
    #[error(transparent)]
    Json(#[from] serde_json::Error),
}
#[derive(Debug, Default)]
pub struct Process {
    tracker: Tracker,
    previous_gray: Option<(u32, u32, Vec<u8>)>,
    day: DayBuffers,
    template_end: usize,
    search_end: usize,
    /// For the screen and the waiting pace only; a new Process forgets it too.
    pub confirm: Confirm,
}
/// sin(0.5 deg). A signal hangs above the camera, a car's lamps and their
/// reflections do not: in 89 labelled segments (12-20..12-22) 149 of 158 false
/// red/green episodes began lower than this and none of 46 real ones.
const MIN_SIN_ELEVATION: f64 = 0.008727;
/// A red signal hangs high for its size, a car's red lights and most signs do not:
/// degrees above the horizon per pixel of the box height. On 25 city drives
/// (12-14..12-22) 53 of 152 wrong reds at standstill had less and none of 471
/// signals (the lowest 0.21). On 90 approaches to a red two first saw it later,
/// 129 and 95 m before the line; at 0.20 a dip in the road would cost 87 m of sight.
const MIN_RED_DEG_PER_PX: f64 = 0.16;
const ROAD_FOCAL: f64 = 1141.5;
/// The wide camera's view is as large in pixels and 2.7 times as wide.
const WIDE_FOCAL: f64 = 425.25;
/// `down`: the calibrated road's vertical in camera axes (x forward, y right,
/// z down). Calibration is the camera's mounting angle, so a grade is not in it.
fn below_horizon(down: [f64; 3], b: [i32; 4], red: bool, focal: f64) -> bool {
    let ray = [
        1.,
        (f64::from(b[0] + b[2]) / 2. - 672.) / focal,
        (f64::from(b[1] + b[3]) / 2. - 380.) / focal,
    ];
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let for_size = (MIN_RED_DEG_PER_PX * f64::from(b[3] - b[1]) * ROAD_FOCAL / focal).to_radians();
    let least = if red { for_size.sin() } else { 0. }.max(MIN_SIN_ELEVATION);
    -dot(down, ray) < least * dot(ray, ray).sqrt()
}
fn padding(w: i32, h: i32) -> (i32, i32) {
    (6.max(h / 2), 10.max(w / 5))
}
impl Process {
    /// The same tracker as process(), with cropped computation on a C4 road frame.
    /// `horizon`: the road's down vector in camera axes; None judges every lamp,
    /// as process() does.
    pub fn process_road(
        &mut self,
        pixels: &mut RoadPixels,
        raw: &[u8],
        stride: usize,
        uv: usize,
        timestamp: f64,
        horizon: Option<[f64; 3]>,
        wide: bool,
    ) -> Result<Value, Error> {
        pixels.ready = 0;
        pixels.prepare(
            raw,
            stride,
            uv,
            road_pixels::SEARCH_ROWS.max(self.search_end),
        )?;
        let result =
            self.process_gray(&pixels.rgb, &pixels.gray, timestamp, true, horizon, wide)?;
        // Newly detected boxes at the lower edge can need additional template
        // padding next frame. Fill it before this frame's NV12 buffer is reused.
        pixels.prepare(raw, stride, uv, self.template_end)?;
        let previous = self
            .previous_gray
            .get_or_insert_with(|| (1344, 760, Vec::new()));
        previous.0 = 1344;
        previous.1 = 760;
        std::mem::swap(&mut previous.2, &mut pixels.gray);
        pixels.gray.resize(1344 * 760, 0);
        Ok(result)
    }

    pub fn snapshot(&self) -> Value {
        let mut state = self.tracker.snapshot();
        state["previous_gray"] = self.previous_gray.as_ref().map_or(Value::Null, |(width,height,data)| json!({"width":width,"height":height,"sha256":format!("{:x}",Sha256::digest(data))}));
        state
    }
    pub fn process(
        &mut self,
        rgb: &Rgb,
        timestamp: f64,
        allow_green: bool,
    ) -> Result<Value, Error> {
        let gray = cv::rgb_to_gray(rgb.view()?)?;
        let result =
            self.process_gray(rgb, gray.view().data(), timestamp, allow_green, None, false)?;
        self.previous_gray = Some((rgb.width, rgb.height, gray.into_data()));
        Ok(result)
    }
    fn process_gray(
        &mut self,
        rgb: &Rgb,
        gray: &[u8],
        timestamp: f64,
        allow_green: bool,
        horizon: Option<[f64; 3]>,
        wide: bool,
    ) -> Result<Value, Error> {
        let focal = if wide { WIDE_FOCAL } else { ROAD_FOCAL };
        let mut detections = detect_with_buffers(rgb, gray, true, false, &mut self.day, wide)?;
        let state = self.tracker.snapshot();
        if let (Some((width, height, previous)), Some(last)) =
            (&self.previous_gray, state["last_timestamp"].as_f64())
        {
            if *width == rgb.width
                && *height == rgb.height
                && timestamp > last
                && timestamp - last <= 0.5
            {
                let bridge = timestamp - last > 0.25;
                for track in state["tracks"].as_array().into_iter().flatten() {
                    let pending_red = track["pending"] == "red"
                        && track["observations"].as_u64().unwrap_or(0) >= 2
                        && track["evidence"]["source"] == "night_lamp_core";
                    if (!track["seen_red"].as_bool().unwrap_or(false) && !pending_red)
                        || track["last_seen"].as_f64() != Some(last)
                    {
                        continue;
                    }
                    let b: [f64; 4] = serde_json::from_value(track["box"].clone())?;
                    if !bridge && detections.iter().any(|d| overlap(b, d.bounds_f64()) > 0.25) {
                        continue;
                    }
                    let [x1, y1, x2, y2] = b.map(|v| v as i32);
                    let w = x2 - x1;
                    let h = y2 - y1;
                    let (pad, margin) = padding(w, h);
                    let [ax, ay, bx, by] = [
                        (x1 - pad).max(0),
                        (y1 - pad).max(0),
                        (x2 + pad).min(*width as i32),
                        (y2 + pad).min(*height as i32),
                    ];
                    let [sx, sy, ex, ey] = [
                        (ax - margin).max(0),
                        (ay - margin).max(0),
                        (bx + margin).min(*width as i32),
                        (by + margin).min(*height as i32),
                    ];
                    let Some(template) = roi(
                        previous,
                        *width as usize,
                        *height as usize,
                        [ax, ay, bx, by],
                    ) else {
                        continue;
                    };
                    if ey - sy < by - ay || ex - sx < bx - ax {
                        continue;
                    }
                    let tw = (bx - ax) as usize;
                    let th = (by - ay) as usize;
                    let mut mask = vec![1_u8; tw * th];
                    for y in (y1 - ay).max(0)..(y2 - ay).min(th as i32) {
                        for x in (x1 - ax).max(0)..(x2 - ax).min(tw as i32) {
                            mask[y as usize * tw + x as usize] = 0;
                        }
                    }
                    let selected = template
                        .iter()
                        .zip(&mask)
                        .filter_map(|(v, m)| (*m != 0).then_some(f64::from(*v)))
                        .collect::<Vec<_>>();
                    let mean = selected.iter().sum::<f64>() / selected.len().max(1) as f64;
                    let std = (selected
                        .iter()
                        .map(|v| (v - mean) * (v - mean))
                        .sum::<f64>()
                        / selected.len().max(1) as f64)
                        .sqrt();
                    let masked = selected.len() >= 24 && std >= 8.;
                    if !masked && bridge {
                        continue;
                    }
                    let Some(search) =
                        roi(gray, *width as usize, *height as usize, [sx, sy, ex, ey])
                    else {
                        continue;
                    };
                    let mask_view = if masked {
                        Some(gray_view(&mask, tw as u32, th as u32)?)
                    } else {
                        None
                    };
                    let mut scores = cv::match_template(
                        gray_view(&search, (ex - sx) as u32, (ey - sy) as u32)?,
                        gray_view(&template, tw as u32, th as u32)?,
                        mask_view,
                    )?;
                    for score in &mut scores {
                        if !score.is_finite() {
                            *score = -1.;
                        }
                    }
                    let mut best = 0;
                    for i in 1..scores.len() {
                        if scores[i] > scores[best] {
                            best = i;
                        }
                    }
                    let score = f64::from(scores[best]);
                    if score < if masked { 0.85 } else { 0.75 } {
                        continue;
                    }
                    let sw = (ex - sx) as usize - tw + 1;
                    let (lx, ly) = (best % sw, best / sw);
                    let dx = sx + lx as i32 - ax;
                    let dy = sy + ly as i32 - ay;
                    let bounds = [x1 + dx, y1 + dy, x2 + dx, y2 + dy];
                    let evidence = lamp_evidence_with(rgb, bounds, false)?;
                    let mut red_motion = false;
                    if !bridge
                        && evidence.raw == "red"
                        && track["pending"] == "red"
                        && score >= 0.9
                        && track["evidence"]["source"] == "night_lamp_core"
                    {
                        for y in ly.saturating_sub(2)..(ly + 3).min(scores.len() / sw) {
                            for x in lx.saturating_sub(2)..(lx + 3).min(sw) {
                                scores[y * sw + x] = -1.;
                            }
                        }
                        red_motion = score
                            - f64::from(scores.iter().copied().fold(f32::NEG_INFINITY, f32::max))
                            >= 0.05;
                    }
                    if bridge {
                        detections
                            .retain(|d| overlap(bounds.map(f64::from), d.bounds_f64()) <= 0.35);
                    }
                    let mut d = Detection::new(bounds, evidence, "causal_template");
                    d.match_score = Some(score);
                    if bridge || red_motion {
                        d.continuity_id = track["ident"].as_u64();
                    }
                    if red_motion {
                        d.red_motion_verified = Some(true);
                    }
                    detections.push(d);
                }
            }
        }
        if !allow_green {
            for d in &mut detections {
                if d.evidence.raw == "green" {
                    d.evidence.raw = "unknown";
                    d.green_rejected = Some("motion_context");
                }
            }
            self.tracker.reject_green();
        }
        for d in &mut detections {
            if d.evidence.raw == "green" && !illuminated_green(rgb, d.bounds)? {
                d.evidence.raw = "unknown";
                d.green_rejected = Some("unlit_or_border");
            }
        }
        // Before the tracker: a tail light then never earns seen_red, so no
        // image template carries it on. Its box stays, only without a colour.
        if let Some(down) = horizon {
            for d in &mut detections {
                let raw = d.evidence.raw;
                if raw != "unknown" && below_horizon(down, d.bounds, raw == "red", focal) {
                    d.evidence.raw = "unknown";
                    d.horizon_rejected = Some(true);
                } else if raw == "red" && !deep_red(rgb, d.bounds) {
                    d.evidence.raw = "unknown";
                    d.red_rejected = Some("dull");
                } else if raw == "red" && red_row(rgb, d.bounds) {
                    d.evidence.raw = "unknown";
                    d.red_rejected = Some("row");
                } else if d.evidence.raw == "green" && red_beside(rgb, d.bounds) {
                    // A red with the left arrow was read green for 6.7 of
                    // 7.5 s at a stop line (12-14 route 3d, segments 52-53).
                    // A tail light's red often held the stop then; without it
                    // such a green could release one. The lit lamp is red.
                    d.evidence.raw = "red";
                    d.green_rejected = Some("red_beside");
                }
                // Lit for the left-turn lane only; the red stays a red.
                if d.green_rejected == Some("red_beside")
                    || (d.evidence.raw == "red" || d.source == "causal_template")
                        && arrow_beside(rgb, d.bounds, d.evidence.raw == "red")
                {
                    d.left_arrow = Some(true);
                }
            }
        }
        // Only tracks seen in this frame can be matched on the next one.
        // Use the very same padding as the matching code, including moving boxes.
        self.template_end = 0;
        self.search_end = 0;
        for d in &detections {
            let [x1, y1, x2, y2] = d.bounds;
            let (pad, margin) = padding(x2 - x1, y2 - y1);
            self.template_end = self.template_end.max((y2 + pad).max(0) as usize);
            self.search_end = self.search_end.max((y2 + pad + margin).max(0) as usize);
        }
        Ok(self.tracker.update(&Frame {
            timestamp,
            detections: detections
                .iter()
                .map(serde_json::to_value)
                .collect::<Result<_, _>>()?,
        })?)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    type Horizon = Option<[f64; 3]>;
    const LEVEL: Horizon = Some([0., 0., 1.]);

    /// A lit lamp: a bright core and a coloured halo, by their squared radii.
    fn lamp(image: &mut Rgb, (cx, cy): (i32, i32), core: (i32, [u8; 3]), halo: (i32, [u8; 3])) {
        for y in cy - 10..=cy + 10 {
            for x in cx - 10..=cx + 10 {
                let r = (x - cx).pow(2) + (y - cy).pow(2);
                let i = (y * 1344 + x) as usize * 3;
                if r <= halo.0 {
                    let colour = if r <= core.0 { core.1 } else { halo.1 };
                    image.data[i..i + 3].copy_from_slice(&colour);
                }
            }
        }
    }

    /// A dark frame with lit red lamps at `lamps`.
    fn night(lamps: &[(i32, i32)]) -> Rgb {
        let mut image = Rgb {
            width: 1344,
            height: 760,
            data: vec![0; 1344 * 760 * 3],
        };
        for &at in lamps {
            lamp(&mut image, at, (6, [255, 180, 180]), (49, [255, 0, 0]));
        }
        image
    }

    fn drive(frames: &[(&[(i32, i32)], Horizon)]) -> Vec<Value> {
        cv::initialize(1).unwrap();
        let mut p = Process::default();
        frames
            .iter()
            .enumerate()
            .map(|(i, (lamps, horizon))| {
                let rgb = night(lamps);
                let gray = cv::rgb_to_gray(rgb.view().unwrap()).unwrap();
                let out = p
                    .process_gray(
                        &rgb,
                        gray.view().data(),
                        1. + i as f64 / 10.,
                        true,
                        *horizon,
                        false,
                    )
                    .unwrap();
                p.previous_gray = Some((1344, 760, gray.into_data()));
                out
            })
            .collect()
    }

    #[test]
    fn a_red_lamp_under_the_horizon_is_no_colour_evidence() {
        let low: &[(i32, i32)] = &[(700, 376)];
        let last = |frames: &[_]| drive(frames).pop().unwrap();
        // Without a calibration the tail light confirms a red, as before.
        assert_eq!(last(&[(low, None); 4])["state"], "red");
        let out = last(&[(low, LEVEL); 4]);
        assert_eq!(out["state"], "unknown");
        let track = &out["tracks"][0];
        assert_eq!(track["seen_red"], false);
        assert_eq!(track["evidence"]["raw"], "unknown");
        assert_eq!(track["evidence"]["horizon_rejected"], true);
        // A signal above it is untouched and decides alone.
        let both: &[(i32, i32)] = &[(700, 300), (900, 376)];
        let out = last(&[(both, LEVEL); 4]);
        assert_eq!(out["state"], "red");
        assert_eq!(
            out["tracks"][0]["evidence"],
            last(&[(both, None); 4])["tracks"][0]["evidence"]
        );
    }

    #[test]
    fn a_red_with_the_left_arrow_is_red() {
        cv::initialize(1).unwrap();
        // raw colours and why a green was refused, over all boxes of one frame
        let read = |red: bool, horizon| {
            let mut rgb = night(&[]);
            if red {
                // overexposed: white, with the red only around it
                let core = (30, [255, 255, 255]);
                lamp(&mut rgb, (682, 200), core, (100, [230, 10, 30]));
            }
            let core = (6, [120, 255, 230]);
            lamp(&mut rgb, (700, 200), core, (49, [0, 200, 150]));
            let gray = cv::rgb_to_gray(rgb.view().unwrap()).unwrap();
            let out = Process::default()
                .process_gray(&rgb, gray.view().data(), 1., true, horizon, false)
                .unwrap();
            let tracks = out["tracks"].as_array().unwrap().clone();
            let any = |key: &str, value: &str| tracks.iter().any(|t| t["evidence"][key] == value);
            if any("green_rejected", "red_beside") {
                assert!(tracks.iter().all(|t| t["evidence"]["raw"] == "red"));
            }
            (any("raw", "green"), any("green_rejected", "red_beside"))
        };
        assert_eq!(read(true, None), (true, false));
        assert_eq!(read(true, LEVEL), (false, true));
        assert_eq!(read(false, LEVEL), (true, false));
    }

    #[test]
    fn a_track_confirmed_before_the_calibration_ends_with_it() {
        let low: &[(i32, i32)] = &[(700, 376)];
        let mut frames = vec![(low, None); 4];
        frames.extend([(low, LEVEL); 3]);
        let out = drive(&frames);
        assert_eq!(out[3]["state"], "red");
        assert_eq!(out[6]["state"], "unknown");
    }

    #[test]
    fn half_a_degree_is_measured_from_the_calibrated_horizon() {
        let at = |x: i32, y: i32| [x - 20, y - 10, x + 20, y + 10];
        // tan(0.5 deg) * 1141.5 = 9.96 px above the principal point.
        assert!(!below_horizon(
            [0., 0., 1.],
            at(672, 370),
            false,
            ROAD_FOCAL
        ));
        assert!(below_horizon([0., 0., 1.], at(672, 371), false, ROAD_FOCAL));
        // Camera 1 deg nose down: the horizon is 19.9 px higher in the image.
        let a = 1_f64.to_radians();
        let down = [a.sin(), 0., a.cos()];
        assert!(!below_horizon(down, at(672, 350), false, ROAD_FOCAL));
        assert!(below_horizon(down, at(672, 351), false, ROAD_FOCAL));
        // A red of 20 px needs 3.2 deg, 63.8 px; one of 6 px a small angle, 19.1 px.
        assert!(!below_horizon([0., 0., 1.], at(672, 316), true, ROAD_FOCAL));
        assert!(below_horizon([0., 0., 1.], at(672, 317), true, ROAD_FOCAL));
        let far = |y: i32| [669, y - 3, 675, y + 3];
        assert!(!below_horizon([0., 0., 1.], far(360), true, ROAD_FOCAL));
        assert!(below_horizon([0., 0., 1.], far(361), true, ROAD_FOCAL));
        // 8 px of the wide view are 21.5 px here: 3.4 deg, 25.5 px over its centre.
        assert!(!below_horizon(
            [0., 0., 1.],
            [668, 349, 676, 357],
            true,
            WIDE_FOCAL
        ));
        assert!(below_horizon(
            [0., 0., 1.],
            [668, 354, 676, 362],
            true,
            WIDE_FOCAL
        ));
    }
}
