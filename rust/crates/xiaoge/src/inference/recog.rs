//! The carrot recognizer (AI Hub trained) on the Jetlink App's GPU, as two
//! models: lanes (colour and type, crosswalk, stop line) on every reply, and
//! road obstacles on one frame every `OBSTACLE_EVERY`. One combined model
//! took 1.1 s a frame on a phone GPU (most replies timed out) and the GPU
//! broke its top-300 selection (scores of 1.62); the obstacle model now
//! returns every candidate and the comma picks them.
//! Both tasks are opt-in; neither is required for visual BSD.
//! A refused frame waits 1 s and nothing runs instead. Obstacles and vehicles
//! are reported only, nothing acts on them.
use super::remote::Remote;
use crate::{
    lane::{Obstacle, Recognition, ResultData},
    nv12::Frame,
};
use openpilot_opencv_runtime::Tensor;
use std::{
    path::{Path, PathBuf},
    time::{Duration, Instant},
};

/// Beside xiaoge's other models, unpacked from `device-inputs/recog.tar.zst.*`.
pub const FILE: &str = "recog/carrot_lane_v2.onnx";
pub const OBSTACLE_FILE: &str = "recog/carrot_obst_v3.onnx";
const WIDTH: usize = 960;
const HEIGHT: usize = 540;
/// The model's input height: 540 rows and 4 it ignores.
const ROWS: usize = 544;
/// The lane class map: 1/5 of 960x540, rows past 108 are padding.
const MAP_W: usize = 192;
const MAP_H: usize = 112;
const MAP_ROWS: usize = 108;
/// FCOS locations at 960x544 (strides 8 to 128).
const DET_ROWS: usize = 68 * 120 + 34 * 60 + 17 * 30 + 9 * 15 + 5 * 8;
/// 10 AI Hub road classes, then 11 car, 12 bus/truck, 13 motorbike/bicycle
/// (v3: taught vehicles so far cars are no longer called boxes or rocks).
const DET_CLASSES: usize = 13;
const FIRST_VEHICLE: usize = 11;
const PERSON: usize = 2;
/// Longest wait for one reply; a slower App simply runs it less often.
const TIMEOUT: Duration = Duration::from_millis(1000);
/// The obstacle model is the heavy one: one frame in this, with its own wait.
const OBSTACLE_EVERY: Duration = Duration::from_secs(2);
const OBSTACLE_TIMEOUT: Duration = Duration::from_millis(2500);
// Slow requests can monopolize the auxiliary slot. Back off each detector
// independently from the reply, leaving normal scheduling refusals alone.
fn retry_delay(
    previous: Duration,
    error: Option<&str>,
    first: Duration,
    cap: Duration,
) -> Duration {
    match error {
        None => Duration::ZERO,
        Some(reason) if reason.starts_with("timeout:") => (previous * 2).clamp(first, cap),
        Some(_) => previous,
    }
}

fn obstacle_retry(previous: Duration, error: Option<&str>) -> Duration {
    retry_delay(
        previous,
        error,
        Duration::from_secs(10),
        Duration::from_secs(60),
    )
}

fn road_retry(previous: Duration, error: Option<&str>) -> Duration {
    retry_delay(previous, error, RETRY, Duration::from_secs(10))
}

/// After a refused or failed frame (App busy, hot, shedding, old App).
const RETRY: Duration = Duration::from_secs(1);
const OBSTACLE_SCORE: f32 = 0.4;
/// v3 still puts a few 0.4-0.5 person boxes on walls and empty road; at 0.6
/// the NAS drives showed real people.
const PERSON_SCORE: f32 = 0.6;
const OBSTACLE_IOU: f64 = 0.5;
/// Each, for obstacles and for vehicles.
const MAX_OBSTACLES: usize = 16;
/// A side's colour changes only after this many agreeing results.
const COLOR_RESULTS: u8 = 3;

/// Lane map classes: 1 white solid, 2 white dashed, 3 yellow solid,
/// 4 yellow dashed, 5 blue solid, 6 blue dashed, 7 crosswalk, 8 stop line.
const CROSSWALK: u8 = 7;
const STOP_LINE: u8 = 8;

/// The model's input: the road camera's centre 16:9 at 960x540, RGB bytes
/// / 255 (so jetlinkd sends it as uint8), 4 zero rows below.
pub fn tensor(frame: &Frame<'_>) -> Result<Tensor, super::Error> {
    let rgb = frame.rgb_planes_16x9(WIDTH, HEIGHT)?;
    let mut values = vec![0.0f32; 3 * ROWS * WIDTH];
    for channel in 0..3 {
        let source = &rgb[channel * WIDTH * HEIGHT..(channel + 1) * WIDTH * HEIGHT];
        let target = &mut values[channel * ROWS * WIDTH..][..WIDTH * HEIGHT];
        for (value, &byte) in target.iter_mut().zip(source) {
            *value = f32::from(byte) / 255.0;
        }
    }
    Ok(Tensor::from_parts(
        vec![1, 3, ROWS as i32, WIDTH as i32],
        values,
    )?)
}

/// One side's boundary: the first marking met going out from the image
/// centre in each road row, the class most rows agree on.
fn side(map: &[u8], left: bool) -> (i8, i8, f64) {
    const FIRST: usize = 62;
    const LAST: usize = 104;
    const REACH: usize = 80;
    const MIN_ROWS: usize = 6;
    let centre = MAP_W / 2;
    let mut votes = [0usize; 7];
    for row in FIRST..LAST {
        let line = &map[row * MAP_W..(row + 1) * MAP_W];
        let hit = (1..REACH).find_map(|step| {
            let x = if left {
                centre.checked_sub(step)?
            } else {
                Some(centre + step).filter(|&x| x < MAP_W)?
            };
            Some(line[x]).filter(|class| (1..=6).contains(class))
        });
        if let Some(class) = hit {
            votes[usize::from(class)] += 1;
        }
    }
    let (class, &count) = votes
        .iter()
        .enumerate()
        .max_by_key(|(_, &count)| count)
        .unwrap_or((0, &0));
    if count < MIN_ROWS {
        return (-1, 0, 0.0);
    }
    let class = class as i8;
    // Odd classes are solid (OEM type 1), even dashed (0).
    let kind = class % 2;
    let colour = (class + 1) / 2;
    (kind, colour, count as f64 / (LAST - FIRST) as f64)
}

/// The nearest band of `class` across the lane ahead (the centre 80
/// columns): rows with at least `row_min_pixels` of it, the lowest run of
/// them (one missing row still joins), as its mean image row in 960x540.
/// Averaging every row let the far line across an intersection pull the stop
/// line 10-25 m away once the near one was close (NAS drives, 2026-12-05).
fn band(map: &[u8], class: u8, row_min_pixels: usize) -> Option<f64> {
    let hit = |row: usize| {
        let line = &map[row * MAP_W + 56..row * MAP_W + 136];
        line.iter().filter(|&&c| c == class).count() >= row_min_pixels
    };
    let (mut rows, mut sum, mut gap) = (0usize, 0usize, 0usize);
    for row in (30..MAP_ROWS).rev() {
        if hit(row) {
            rows += 1;
            sum += row;
            gap = 0;
        } else if rows > 0 {
            gap += 1;
            if gap > 1 {
                break;
            }
        }
    }
    (rows > 0).then(|| (sum as f64 / rows as f64 + 0.5) * HEIGHT as f64 / MAP_ROWS as f64)
}

/// A row of the 960x540 view in the full camera frame: the view is the
/// centred 16:9 crop scaled down (`Frame::rgb_planes_16x9`).
fn source_row(width: usize, height: usize, view_row: f64) -> f64 {
    let crop_h = if width * 9 >= height * 16 {
        height
    } else {
        width * 9 / 16
    };
    let top = (height - crop_h.min(height)) / 2;
    top as f64 + view_row * crop_h as f64 / HEIGHT as f64
}

fn iou(a: &[f64; 4], b: &[f64; 4]) -> f64 {
    let w = (a[2].min(b[2]) - a[0].max(b[0])).max(0.0);
    let h = (a[3].min(b[3]) - a[1].max(b[1])).max(0.0);
    let union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - w * h;
    if union > 0.0 {
        w * h / union
    } else {
        0.0
    }
}

pub fn is_vehicle(class: u8) -> bool {
    usize::from(class) >= FIRST_VEHICLE
}

/// Every location's box `[x0, y0, x1, y1]` and per-class scores: the best
/// class over its threshold, best first, per-class NMS, at most
/// `MAX_OBSTACLES` obstacles and as many vehicles. A score outside 0..1 is a
/// broken reply, not an obstacle.
fn obstacles(boxes: &[f32], scores: &[f32]) -> Vec<Obstacle> {
    let mut best: Vec<(f32, usize, usize)> = scores
        .chunks_exact(DET_CLASSES)
        .enumerate()
        .filter_map(|(index, row)| {
            let (class, &score) = row.iter().enumerate().max_by(|a, b| a.1.total_cmp(b.1))?;
            let least = if class + 1 == PERSON {
                PERSON_SCORE
            } else {
                OBSTACLE_SCORE
            };
            (score >= least && score <= 1.0).then_some((score, class + 1, index))
        })
        .collect();
    best.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut kept: Vec<Obstacle> = Vec::new();
    let mut counts = [0usize; 2];
    for (score, class, index) in best {
        let kind = usize::from(class >= FIRST_VEHICLE);
        if counts[kind] >= MAX_OBSTACLES {
            continue;
        }
        let Some(row) = boxes.get(index * 4..index * 4 + 4) else {
            continue;
        };
        let candidate = Obstacle {
            class: class as u8,
            score: (f64::from(score) * 1000.0).round() / 1000.0,
            bbox: [row[0], row[1], row[2], row[3]].map(|v| f64::from(v).round()),
        };
        if kept
            .iter()
            .all(|o| o.class != candidate.class || iou(&o.bbox, &candidate.bbox) < OBSTACLE_IOU)
        {
            kept.push(candidate);
            counts[kind] += 1;
        }
    }
    kept
}

/// The obstacle model's reply.
pub fn decode_obstacles(outputs: &[Tensor]) -> Result<Vec<Obstacle>, String> {
    let boxes = outputs
        .iter()
        .find(|t| t.view().shape() == [1, DET_ROWS as i32, 4])
        .ok_or("no obstacle boxes in the reply")?;
    let scores = outputs
        .iter()
        .find(|t| t.view().shape() == [1, DET_ROWS as i32, DET_CLASSES as i32])
        .ok_or("no obstacle scores in the reply")?;
    Ok(obstacles(boxes.view().values(), scores.view().values()))
}

/// The lane model's reply (obstacles come from the other model).
#[cfg(test)]
fn decode(outputs: &[Tensor]) -> Result<(ResultData, Recognition), String> {
    decode_road(outputs, true)
}

fn decode_road(outputs: &[Tensor], classify: bool) -> Result<(ResultData, Recognition), String> {
    let lane = outputs
        .iter()
        .find(|t| t.view().shape() == [1, MAP_H as i32, MAP_W as i32])
        .ok_or("no lane map in the reply")?;
    let map: Vec<u8> = lane
        .view()
        .values()
        .iter()
        .map(|&v| {
            if (0.0..=8.0).contains(&v) {
                v.round() as u8
            } else {
                0
            }
        })
        .collect();
    let boundary = |left| {
        if classify {
            side(&map, left)
        } else {
            (-1, 0, 0.)
        }
    };
    let (left_line, left_color, left_conf) = boundary(true);
    let (right_line, right_color, right_conf) = boundary(false);
    let stop = band(&map, STOP_LINE, 12);
    let crosswalk = band(&map, CROSSWALK, 20);
    let lane = ResultData {
        left_line,
        right_line,
        left_color,
        right_color,
        left_conf: (left_conf * 1000.0).round() / 1000.0,
        right_conf: (right_conf * 1000.0).round() / 1000.0,
        valid: classify,
        error: String::new(),
        candidates_count: 0,
    };
    let recognition = Recognition {
        stop_line: stop.is_some(),
        stop_line_y: stop.unwrap_or(-1.0),
        crosswalk: crosswalk.is_some(),
        crosswalk_y: crosswalk.unwrap_or(-1.0),
        ..Recognition::default()
    };
    Ok((lane, recognition))
}

/// A side's line type: solid (1) shows at once, dashed (0) only after
/// `COLOR_RESULTS` dashed results in a row, so a solid line that flickers to
/// dashed (14-26 % of 0.5 s steps on NAS drives) does not open a lane change
/// for a moment. A result with no marking (-1) passes through and keeps the
/// count.
#[derive(Debug, Default, Clone, Copy)]
struct Kind {
    solid: bool,
    dashed: u8,
}

impl Kind {
    fn update(&mut self, line: i8) -> i8 {
        match line {
            1 => {
                *self = Self {
                    solid: true,
                    dashed: 0,
                };
                1
            }
            0 if self.solid => {
                self.dashed += 1;
                if self.dashed >= COLOR_RESULTS {
                    *self = Self::default();
                    0
                } else {
                    1
                }
            }
            other => other,
        }
    }
}

/// A side's colour holds until a new one is seen `COLOR_RESULTS` times in a
/// row; a side with no marking keeps no colour.
#[derive(Debug, Default, Clone, Copy)]
struct Colour {
    shown: i8,
    candidate: i8,
    count: u8,
}

impl Colour {
    fn update(&mut self, line: i8, colour: i8) -> i8 {
        if line < 0 {
            *self = Self::default();
            return 0;
        }
        if colour == self.shown {
            self.count = 0;
        } else if colour == self.candidate {
            self.count += 1;
            if self.count >= COLOR_RESULTS {
                self.shown = colour;
                self.count = 0;
            }
        } else {
            self.candidate = colour;
            self.count = 1;
        }
        self.shown
    }
}

// The two sides can disappear independently. Track the last observation
// supporting each held value. A blank frame or a conflicting dash must
// never refresh an earlier solid, even if the other side is continuous.
#[derive(Default, Clone, Copy)]
struct Boundary {
    kind: Kind,
    paint: Colour,
    line_at: u64,
    paint_at: u64,
}
impl Boundary {
    fn update(&mut self, line: &mut i8, paint: &mut i8, captured: u64, now: u64) -> u64 {
        use crate::vision::{fresh, LANE_TIMEOUT_NS};
        if !fresh(self.line_at, now, LANE_TIMEOUT_NS) {
            self.kind = Kind::default();
        }
        if !fresh(self.paint_at, now, LANE_TIMEOUT_NS) {
            self.paint = Colour::default();
        }
        let raw = (*line, *paint);
        *paint = self.paint.update(raw.0, raw.1);
        *line = self.kind.update(raw.0);
        if raw.0 < 0 {
            return captured;
        }
        if *line == raw.0 {
            self.line_at = captured;
        }
        if *paint == raw.1 || *paint == 0 {
            self.paint_at = captured;
        }
        self.line_at.min(self.paint_at)
    }
}

pub struct Recognizer {
    path: Option<PathBuf>,
    classify: bool,
    obstacle_path: Option<PathBuf>,
    remote: Remote,
    retry_at: Option<Instant>,
    road_backoff: Duration,
    obstacle_at: Instant,
    obstacle_backoff: Duration,
    boundaries: [Boundary; 2],
    pub frames: u64,
}

impl Recognizer {
    /// `None` when the bundle is not installed.
    pub fn find(lane_model: &Path, options: crate::service::front::Front) -> Option<Self> {
        let assets = lane_model.parent()?;
        let path = options
            .road
            .then(|| assets.join(FILE))
            .filter(|p| p.is_file());
        let obstacle_path = options
            .obstacles
            .then(|| assets.join(OBSTACLE_FILE))
            .filter(|p| p.is_file());
        (path.is_some() || obstacle_path.is_some()).then(|| Self {
            path,
            classify: !options.uses_ccnc(),
            obstacle_path,
            remote: Remote::default(),
            retry_at: None,
            road_backoff: Duration::ZERO,
            obstacle_at: Instant::now(),
            obstacle_backoff: Duration::ZERO,
            boundaries: [Boundary::default(); 2],
            frames: 0,
        })
    }

    pub fn available(&self) -> [bool; 2] {
        [self.path.is_some(), self.obstacle_path.is_some()]
    }

    /// xiaogeVision has a single lane stamp. Use the oldest evidence on
    /// either side while leaving the stop-line observation time independent.
    pub fn confirm_lane(&mut self, lane: &mut ResultData, captured: u64, now: u64) -> u64 {
        if !self.classify
            || !lane.valid
            || !crate::vision::fresh(captured, now, crate::vision::LANE_TIMEOUT_NS)
        {
            lane.valid = false;
            return 0;
        }
        let left =
            self.boundaries[0].update(&mut lane.left_line, &mut lane.left_color, captured, now);
        let right =
            self.boundaries[1].update(&mut lane.right_line, &mut lane.right_color, captured, now);
        if lane.left_line < 0 && lane.right_line < 0 {
            lane.valid = false;
        }
        left.min(right)
    }

    pub fn due(&self) -> bool {
        let now = Instant::now();
        (self.path.is_some() && self.retry_at.is_none_or(|at| now >= at))
            || (self.obstacle_path.is_some() && now >= self.obstacle_at)
    }

    /// A missing lane result identifies a separate obstacle observation.
    pub fn run(&mut self, frame: &Frame<'_>) -> Result<(Option<ResultData>, Recognition), String> {
        let started = Instant::now();
        if let Some(path) = self
            .obstacle_path
            .clone()
            .filter(|_| started >= self.obstacle_at)
        {
            let result = (|| {
                let input = tensor(frame).map_err(|e| e.to_string())?;
                let names = ["boxes".to_owned(), "scores".to_owned()];
                let outputs =
                    self.remote
                        .run_with_timeout(&path, input.view(), &names, OBSTACLE_TIMEOUT)?;
                decode_obstacles(&outputs)
            })();
            let ms = (started.elapsed().as_secs_f64() * 10000.0).round() / 10.0;
            self.obstacle_backoff = obstacle_retry(
                self.obstacle_backoff,
                result.as_ref().err().map(String::as_str),
            );
            self.obstacle_at = (started + OBSTACLE_EVERY)
                .max(Instant::now() + self.obstacle_backoff.max(Duration::from_millis(50)));
            return match result {
                Ok(found) => {
                    let (vehicles, obstacles) =
                        found.into_iter().partition(|o| is_vehicle(o.class));
                    Ok((
                        None,
                        Recognition {
                            vehicles,
                            obstacles,
                            obstacle_ms: ms,
                            ..Recognition::default()
                        },
                    ))
                }
                Err(error) => Err(format!("obstacles: {error}")),
            };
        }
        let result = (|| {
            let input = tensor(frame).map_err(|e| e.to_string())?;
            let names = ["lane".to_owned()];
            let outputs = self.remote.run_with_timeout(
                self.path.as_deref().ok_or("road disabled")?,
                input.view(),
                &names,
                TIMEOUT,
            )?;
            decode_road(&outputs, self.classify)
        })();
        self.road_backoff =
            road_retry(self.road_backoff, result.as_ref().err().map(String::as_str));
        match result {
            Ok((lane, mut recognition)) => {
                let layout = frame.layout();
                recognition.frame_width = layout.width as u32;
                recognition.frame_height = layout.height as u32;
                recognition.stop_line_row = if recognition.stop_line {
                    source_row(layout.width, layout.height, recognition.stop_line_y)
                } else {
                    -1.0
                };
                self.retry_at = None;
                self.frames += 1;
                recognition.run_ms = (started.elapsed().as_secs_f64() * 10000.0).round() / 10.0;
                recognition.device = self.remote.device().unwrap_or_default().to_owned();
                Ok((Some(lane), recognition))
            }
            Err(error) => {
                self.retry_at = Some(Instant::now() + self.road_backoff.max(RETRY));
                Err(error)
            }
        }
    }

    pub fn status(&self) -> serde_json::Value {
        let mut status = self.remote.status();
        status["model"] = serde_json::json!(self.path.as_ref().map(|p| p.to_string_lossy()));
        status["obstacle_model"] = serde_json::json!(self
            .obstacle_path
            .as_ref()
            .map(|p| p.to_string_lossy().into_owned()));
        status
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn obstacle_timeouts_back_off_until_a_valid_reply() {
        let mut delay = obstacle_retry(Duration::ZERO, Some("loading: pending"));
        assert_eq!(delay, Duration::ZERO);
        for seconds in [10, 20, 40, 60, 60] {
            delay = obstacle_retry(delay, Some("timeout: the App did not answer in time"));
            assert_eq!(delay, Duration::from_secs(seconds));
            assert_eq!(obstacle_retry(delay, Some("primary_busy: ")), delay);
        }
        assert_eq!(obstacle_retry(delay, None), Duration::ZERO);
    }

    #[test]
    fn road_timeouts_keep_the_first_retry_and_do_not_delay_obstacles() {
        let mut road = Duration::ZERO;
        for secs in [1, 2, 4, 8, 10, 10] {
            road = road_retry(road, Some("timeout: the App did not answer in time"));
            assert_eq!(road, Duration::from_secs(secs));
            assert_eq!(
                obstacle_retry(Duration::ZERO, Some("primary_busy: ")),
                Duration::ZERO
            );
        }
        assert_eq!(road_retry(road, None), Duration::ZERO);
    }

    fn map_with(paint: impl Fn(usize, usize) -> u8) -> Vec<f32> {
        (0..MAP_H * MAP_W)
            .map(|i| f32::from(paint(i / MAP_W, i % MAP_W)))
            .collect()
    }

    fn outputs(map: Vec<f32>, _unused: Vec<f32>) -> Vec<Tensor> {
        vec![Tensor::from_parts(vec![1, MAP_H as i32, MAP_W as i32], map).unwrap()]
    }

    /// The obstacle model's reply with `found` = (location, box, class 1..13, score).
    fn obstacle_outputs(found: &[(usize, [f32; 4], usize, f32)]) -> Vec<Tensor> {
        let mut boxes = vec![0.0; DET_ROWS * 4];
        let mut scores = vec![0.01; DET_ROWS * DET_CLASSES];
        for &(at, bbox, class, score) in found {
            boxes[at * 4..at * 4 + 4].copy_from_slice(&bbox);
            scores[at * DET_CLASSES + class - 1] = score;
        }
        vec![
            Tensor::from_parts(vec![1, DET_ROWS as i32, 4], boxes).unwrap(),
            Tensor::from_parts(vec![1, DET_ROWS as i32, DET_CLASSES as i32], scores).unwrap(),
        ]
    }

    #[test]
    fn yellow_solid_left_and_white_dashed_right_become_oem_codes() {
        // Left boundary at x 60 (yellow solid), a farther white line at 20
        // that must not win; right boundary at x 140 (white dashed).
        let map = map_with(|row, x| match (row, x) {
            (40..=106, 60) => 3,
            (40..=106, 20) => 1,
            (40..=106, 140) => 2,
            _ => 0,
        });
        let (lane, recognition) = decode(&outputs(map, vec![])).unwrap();
        assert_eq!((lane.left_line, lane.left_color), (1, 2));
        assert_eq!((lane.right_line, lane.right_color), (0, 1));
        assert!(lane.left_conf > 0.9 && lane.valid);
        assert!(!recognition.stop_line && !recognition.crosswalk);
        assert!(recognition.obstacles.is_empty());
    }

    #[test]
    fn ccnc_skips_the_boundary_heads_but_keeps_stop_and_crosswalk() {
        let map = map_with(|row, x| match (row, x) {
            (45..=49, 20..=155) => STOP_LINE,
            (67..=73, 20..=155) => CROSSWALK,
            (40..=106, 60) => 3,
            (40..=106, 140) => 2,
            _ => 0,
        });
        let (lane, r) = decode_road(&outputs(map, vec![]), false).unwrap();
        assert!(r.stop_line && r.crosswalk);
        assert!(!lane.valid);
        assert_eq!((lane.left_line, lane.right_line), (-1, -1));
    }
    #[test]
    fn front_models_are_independent_and_opt_in() {
        use crate::service::front::Front;
        let dir = std::env::temp_dir().join(format!("xiaoge-front-{}", std::process::id()));
        std::fs::create_dir_all(dir.join("recog")).unwrap();
        let model = dir.join("lane.onnx");
        let mut options = Front::default();
        std::fs::write(dir.join(OBSTACLE_FILE), b"x").unwrap();
        assert!(Recognizer::find(&model, options).is_none());
        options.obstacles = true;
        let r = Recognizer::find(&model, options).unwrap();
        assert!(r.due() && r.path.is_none() && r.obstacle_path.is_some());
        std::fs::write(dir.join(FILE), b"x").unwrap();
        options.road = true;
        options.obstacles = false;
        let r = Recognizer::find(&model, options).unwrap();
        assert!(r.path.is_some() && r.obstacle_path.is_none() && r.classify);
        std::fs::remove_file(dir.join(FILE)).unwrap();
        std::fs::remove_file(dir.join(OBSTACLE_FILE)).unwrap();
        options.obstacles = true;
        std::fs::write(dir.join(FILE), b"x").unwrap();
        assert_eq!(
            Recognizer::find(&model, options).unwrap().available(),
            [true, false]
        );
        std::fs::remove_file(dir.join(FILE)).unwrap();
        std::fs::remove_dir(dir.join("recog")).unwrap();
        std::fs::remove_dir(dir).unwrap();
    }
    #[test]
    fn the_view_row_maps_into_the_full_frame() {
        // 1928x1208: the 16:9 crop is rows 62..1146
        assert!((source_row(1928, 1208, 0.0) - 62.0).abs() < 1e-9);
        assert!((source_row(1928, 1208, 540.0) - 1146.0).abs() < 1e-9);
        // 1344x760: 756 rows from row 2
        assert!((source_row(1344, 760, 270.0) - 380.0).abs() < 1e-9);
    }

    #[test]
    fn missing_side_is_unknown_and_stop_line_row_is_in_image_pixels() {
        let map = map_with(|row, x| match (row, x) {
            (90, 40..=150) => 8,
            (40..=106, 140) => 1,
            _ => 0,
        });
        let (lane, recognition) = decode(&outputs(map, vec![])).unwrap();
        assert_eq!(lane.left_line, -1);
        assert_eq!(lane.left_color, 0);
        assert_eq!((lane.right_line, lane.right_color), (1, 1));
        assert!(recognition.stop_line);
        assert!((recognition.stop_line_y - 452.5).abs() < 0.01);
    }

    #[test]
    fn obstacles_keep_the_best_box_per_class_overlap_and_drop_low_scores() {
        let found = decode_obstacles(&obstacle_outputs(&[
            (9000, [105., 102., 198., 305.], 2, 0.8), // same person again
            (40, [100., 100., 200., 300.], 2, 0.9),   // person (best, later row)
            (41, [105., 102., 198., 305.], 5, 0.7),   // a cone at the same place
            (42, [400., 300., 420., 330.], 5, 0.3),   // too unsure
            (43, [500., 300., 520., 330.], 5, 1.62),  // a broken reply, not a cone
        ]))
        .unwrap();
        let classes: Vec<_> = found.iter().map(|o| o.class).collect();
        assert_eq!(classes, [2, 5]);
        assert_eq!(found[0].bbox, [100., 100., 200., 300.]);
        assert!(decode_obstacles(&outputs(map_with(|_, _| 0), vec![])).is_err());
    }

    #[test]
    fn people_need_a_surer_score_and_vehicles_are_told_apart() {
        let found = decode_obstacles(&obstacle_outputs(&[
            (10, [100., 100., 140., 200.], 2, 0.55), // person, not sure enough
            (11, [300., 100., 340., 200.], 2, 0.65), // person
            (12, [500., 200., 600., 280.], 11, 0.9), // car
            (13, [700., 200., 800., 300.], 12, 0.5), // truck
            (14, [800., 300., 820., 320.], 7, 0.45), // rock
        ]))
        .unwrap();
        let classes: Vec<_> = found.iter().map(|o| o.class).collect();
        assert_eq!(classes, [11, 2, 12, 7]);
        let vehicles: Vec<_> = found
            .iter()
            .filter(|o| is_vehicle(o.class))
            .map(|o| o.class)
            .collect();
        assert_eq!(vehicles, [11, 12]);
    }

    #[test]
    fn the_nearest_stop_line_wins_over_the_far_one() {
        // Far line across the intersection at rows 40-42, near one at 90-91
        // with a missing row at 92 and more of it at 93.
        let map = map_with(|row, x| match (row, x) {
            (40..=42 | 90 | 91 | 93, 40..=150) => 8,
            _ => 0,
        });
        let (_, recognition) = decode(&outputs(map, vec![])).unwrap();
        let expected = (274.0 / 3.0 + 0.5) * 5.0;
        assert!((recognition.stop_line_y - expected).abs() < 0.01);
    }

    #[test]
    fn missing_left_frames_do_not_renew_a_solid_or_reset_a_live_right_side() {
        let mut sides = [Boundary::default(); 2];
        let update = |side: &mut Boundary, mut line: i8, time: u64| {
            let t = time * 1_000_000;
            let support = side.update(&mut line, &mut 1, t, t);
            (line, support / 1_000_000)
        };
        assert_eq!(update(&mut sides[0], 1, 100), (1, 100));
        for ms in (200..=1100).step_by(100) {
            assert_eq!(update(&mut sides[0], -1, ms).0, -1);
            update(&mut sides[1], 1, ms);
        }
        assert_eq!(update(&mut sides[0], 0, 1200), (0, 1200));
        assert_eq!(update(&mut sides[1], 0, 1200), (1, 1100));
        assert_eq!(update(&mut sides[1], 0, 1601), (0, 1601));
    }
    #[test]
    fn solid_shows_at_once_and_dashed_after_three_results() {
        let mut kind = Kind::default();
        assert_eq!(kind.update(0), 0);
        assert_eq!(kind.update(1), 1);
        assert_eq!(kind.update(0), 1);
        assert_eq!(kind.update(-1), -1);
        assert_eq!(kind.update(0), 1);
        assert_eq!(kind.update(0), 0);
        assert_eq!(kind.update(0), 0);
        assert_eq!(kind.update(1), 1);
    }

    #[test]
    fn colour_changes_after_three_agreeing_results() {
        let mut colour = Colour::default();
        assert_eq!(colour.update(1, 1), 0);
        assert_eq!(colour.update(1, 1), 0);
        assert_eq!(colour.update(1, 1), 1);
        assert_eq!(colour.update(1, 2), 1);
        assert_eq!(colour.update(1, 2), 1);
        assert_eq!(colour.update(1, 1), 1, "a flicker restarts the count");
        assert_eq!(colour.update(-1, 0), 0, "no marking, no colour");
    }

    #[test]
    fn input_is_bytes_over_255_with_zero_padding_rows() {
        let (w, h) = (1928usize, 1208usize);
        let mut data = vec![128u8; w * h * 3 / 2];
        data[..w * h].fill(200);
        let frame = Frame::new(
            &data,
            crate::nv12::Layout {
                width: w,
                height: h,
                stride: w,
                uv_offset: w * h,
            },
        )
        .unwrap();
        let input = tensor(&frame).unwrap();
        let view = input.view();
        assert_eq!(view.shape(), [1, 3, ROWS as i32, WIDTH as i32]);
        let values = view.values();
        assert_eq!(values[0], 200.0 / 255.0);
        assert_eq!(values[ROWS * WIDTH - 1], 0.0);
        assert_eq!(values[2 * ROWS * WIDTH + 5], 200.0 / 255.0);
    }
}
