//! Display-only object tracking and slot selection.

mod barrier;
mod display;
mod object;
mod rear_display;
mod road_frame;
mod selector;
mod tracker;

pub use object::{Evidence, TrackState, TrackedObject, VehicleKind};

use crate::input::{
    live_tracks::RawPoint,
    map_events::DisplayLead,
    model_v2::{Model, ModelMeta},
};
use crate::vision::kind::{FrontCam, KindResult};
use crate::world::{Pose, PoseAt};
use barrier::BarrierMap;
use display::LateralDisplay;
use road_frame::{CornerLane, RoadBuildInput, RoadFrame, RoadFrameMemory};
use std::collections::{HashMap, VecDeque};
use tracker::Tracker;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PathSample {
    pub x: f64,
    pub y: f64,
    pub y_std: f64,
}

impl From<(f64, f64)> for PathSample {
    fn from((x, y): (f64, f64)) -> Self {
        Self { x, y, y_std: 0.35 }
    }
}

#[derive(Clone, Copy)]
pub struct RoadObservation<'a> {
    pub time: f64,
    /// Model position x/y/yStd samples in metres, right positive.
    pub path: &'a [PathSample],
    pub lines: Option<&'a Model>,
    pub road_edge_stds: [f32; 2],
    pub changing_lanes: bool,
    pub meta: ModelMeta,
}

#[derive(Clone, Copy, Debug)]
pub struct VisionObservation {
    /// Capture time in the same monotonic clock as the radar tick.
    pub time: f64,
    /// Ground point in capture coordinates, right positive.
    pub x: f64,
    pub y: f64,
    pub kind: VehicleKind,
    pub confidence: f64,
    /// Side-camera box and whether its inner horizontal bound was clipped.
    pub side_camera: Option<bool>,
    /// A classifier answer carries type only. A detector frame can also support position and existence.
    pub position: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct PedestrianObservation {
    /// Capture time in the same monotonic clock as the radar tick.
    pub time: f64,
    /// Ground point in capture coordinates, right positive.
    pub x: f64,
    pub y: f64,
    pub confidence: f64,
}

/// The model lane-change flag used by the production message reader.
pub fn model_changing_lanes(bytes: &[u8]) -> bool {
    crate::input::model_v2::road_path_state(bytes).is_none_or(|(changing, _)| changing)
}

pub struct EngineInput<'a> {
    /// Seconds in a single monotonic time base.
    pub time: f64,
    pub speed: f64,
    /// livePose yaw in rad/s, left positive as returned by Event::yaw.
    pub yaw: Option<f64>,
    pub road: Option<RoadObservation<'a>>,
    pub radar: &'a [RawPoint],
    /// radarState.leadOne and its original publication time.
    pub lead: Option<(f64, DisplayLead)>,
    /// Newly arrived camera observations only, including delayed classification.
    pub vision: &'a [VisionObservation],
    pub blind: [bool; 2],
    /// Left/right turn signals (`carState.leftBlinker`, `carState.rightBlinker`).
    pub blinkers: [bool; 2],
    /// Driver steering input (`carState.steeringPressed`).
    pub steering_pressed: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct EngineSlot {
    pub obj_id: u64,
    pub s: f64,
    pub d: f64,
    /// Cartesian position in ego coordinates, right positive.
    pub x: f64,
    pub y: f64,
    /// Road-relative lateral position drawn in the cluster, right positive.
    pub display_d: f64,
    pub(crate) rear_animated: bool,
    pub v_s: f64,
    pub kind: VehicleKind,
    pub existence_p: f64,
    pub last_track_id: Option<u64>,
    pub lane_u: f64,
    pub camera_seen: bool,
    radar_seen: bool,
}

#[derive(Debug, Default)]
pub struct EngineOutput<'a> {
    /// FF, LF, RF, LR, RR.
    pub slots: [Option<EngineSlot>; 5],
    pub objects: &'a [TrackedObject],
    pub blind: [bool; 2],
}

#[derive(Default)]
pub struct MapEngine {
    tracker: Tracker,
    pose: Pose,
    behind: VecDeque<PoseAt>,
    previous: Option<RoadFrame>,
    road_memory: RoadFrameMemory,
    barrier: BarrierMap,
    displayed: [Option<EngineSlot>; 5],
    rear_display: [rear_display::SideDisplay; 2],
    lateral: HashMap<u64, LateralDisplay>,
    road_disagreement: Option<f64>,
    last_lane_change: Option<f64>,
    pending_pedestrians: Vec<PedestrianObservation>,
    ego_lane_coord: f64,
    lane_width: f64,
    spine_locked: bool,
    lane_evidence: LaneEvidence,
    time: Option<f64>,
}

// Lane evidence for the side and rear slots. Underground car parks and building ramps have no
// lane lines; there the lane grid is a default-width guess around the planned path, and parked
// cars, walls and gate posts look alike to the radar at a crawl. Without lane evidence the side
// and rear slots show only what the camera confirmed (owner decision #305, option B).
// Thresholds from the 11-28..11-29 drives: inner lines below 0.30 at under 6 m/s for 4 s covers
// 92 % of the garage ticks; lines at or above 0.50 for 1 s, or 9 m/s, end it.
const LANE_LOST_PROB: f32 = 0.30;
const LANE_LOST_SPEED: f64 = 6.0;
const LANE_LOST_HOLD_S: f64 = 4.0;
const LANE_BACK_PROB: f32 = 0.50;
const LANE_BACK_SPEED: f64 = 9.0;
const LANE_BACK_HOLD_S: f64 = 1.0;

#[derive(Default)]
struct LaneEvidence {
    lost: bool,
    since: Option<f64>,
}

impl LaneEvidence {
    /// `inner_prob` is the larger of the two inner lane line probabilities of a fresh model.
    fn update(&mut self, now: f64, speed: f64, inner_prob: Option<f32>) -> bool {
        let Some(p) = inner_prob else {
            return self.lost;
        };
        let pending = if self.lost {
            p >= LANE_BACK_PROB
        } else {
            p < LANE_LOST_PROB && speed < LANE_LOST_SPEED
        };
        if self.lost && speed > LANE_BACK_SPEED {
            *self = Self::default();
            return false;
        }
        let since = *self.since.get_or_insert(now);
        if !pending {
            self.since = None;
        } else if now - since >= if self.lost { LANE_BACK_HOLD_S } else { LANE_LOST_HOLD_S } {
            self.lost = !self.lost;
            self.since = None;
        }
        self.lost
    }
}

impl MapEngine {
    pub fn objects(&self) -> &[TrackedObject] {
        &self.tracker.objects
    }

    pub fn ego_lane_coord(&self) -> f64 {
        self.ego_lane_coord
    }

    pub fn lane_width(&self) -> f64 {
        self.lane_width
    }

    pub fn spine_locked(&self) -> bool {
        self.spine_locked
    }

    pub fn observe_pedestrian(&mut self, obs: PedestrianObservation) {
        self.pending_pedestrians.push(obs);
    }

    pub(crate) fn display_motion(&self, vid: u64) -> Option<(bool, f64)> {
        self.lateral.get(&vid).map(LateralDisplay::diagnostic)
    }

    pub(crate) fn break_radar_continuity(&mut self) {
        self.tracker.clear_raw_radar_tick();
        for object in &mut self.tracker.objects {
            object.stationary_radar_continuous = false;
            object.radar_fresh = false;
            object.stationary_vision_cand = None;
        }
    }

    /// A road camera frame reached the map with the detector's truck and bus boxes.
    pub(crate) fn kind_frame(&mut self, time_ns: u64, camera: &FrontCam, boxes: &[crate::vision::FrontBox]) {
        self.tracker.kinds.front_frame(time_ns);
        let capture_pose = self
            .time
            .is_some()
            .then(|| self.pose.at(time_ns as f64 * 1e-9));
        self.tracker.heavy_boxes(time_ns, camera, boxes, capture_pose);
    }

    pub(crate) fn kind_wanted(&mut self, vid: u32, now: f64, range_m: f64) -> bool {
        self.tracker.kinds.wanted_at_range(vid, now, range_m)
    }

    /// Associate classifier answers with the radar objects at their capture time.
    pub fn observe_front_kinds(
        &mut self,
        published: u64,
        camera: &FrontCam,
        results: &[KindResult],
    ) {
        let has_pose = self.time.is_some();
        let pose = &self.pose;
        self.tracker.front_kinds(published, camera, results, |t| {
            has_pose.then(|| pose.at(t))
        });
    }

    /// Associate both front and side-view classifier answers with capture-time radar objects.
    pub fn observe_kinds(
        &mut self,
        published: u64,
        camera: &FrontCam,
        results: &[KindResult],
        side_cands: impl Fn(u64, crate::vision::Side) -> Option<Vec<det_rules::Cand>>,
    ) {
        let has_pose = self.time.is_some();
        let pose = &self.pose;
        self.tracker
            .observe_kinds(published, camera, results, side_cands, |t| {
                has_pose.then(|| pose.at(t))
            });
    }

    /// Body detections support a pair of currently measured slow side vehicles.
    pub fn observe_front_boxes(&mut self, capture: u64, camera: &FrontCam, boxes: &[[f64; 4]]) {
        let capture_pose = self
            .time
            .is_some()
            .then(|| self.pose.at(capture as f64 * 1e-9));
        self.tracker
            .front_boxes(capture, camera, boxes, capture_pose);
    }

    pub fn step(&mut self, input: EngineInput<'_>) -> EngineOutput<'_> {
        let now = input.time;
        let speed = input.speed.max(0.);
        if !now.is_finite() || !input.speed.is_finite() || self.time.is_some_and(|t| t >= now) {
            return EngineOutput::default();
        }
        // A radar outage breaks prediction. Identity numbers still advance within this engine.
        let dt = self.time.map_or(0., |t| now - t);
        if dt > 0.25 {
            self.tracker.reset();
            self.pose = Pose::default();
            self.behind.clear();
            self.previous = None;
            self.road_memory = RoadFrameMemory::default();
            self.barrier.reset();
            self.displayed = [None; 5];
            self.rear_display = Default::default();
            self.lateral.clear();
            self.road_disagreement = None;
            self.last_lane_change = None;
            self.pending_pedestrians.clear();
            self.ego_lane_coord = 0.;
            self.lane_width = road_frame::LANE_WIDTH;
            self.spine_locked = false;
            self.lane_evidence = LaneEvidence::default();
        }
        let previous_pose = self.pose.current();
        let previous_speed = self.pose.speed();
        self.pose.advance(now, speed, input.yaw);
        let ego = self.pose.current();
        if self.time.is_some()
            && dt <= 0.25
            && self
                .behind
                .back()
                .is_none_or(|p| previous_pose.s - p.s >= 0.6)
        {
            self.behind.push_back(previous_pose);
        }
        self.behind.retain(|p| ego.s - p.s <= 20.);

        let road = input
            .road
            .filter(|r| (0. ..=0.25).contains(&(now - r.time)));
        if road.is_some_and(|r| r.changing_lanes) {
            self.last_lane_change = Some(now);
        }
        let model_pose = road.map_or(ego, |r| self.pose.at(r.time));
        let (mut frame, co_shift_d) = RoadFrame::build(
            RoadBuildInput {
                now,
                dt: dt.min(0.25),
                speed,
                yaw: input.yaw,
                blinkers: input.blinkers,
                steering_pressed: input.steering_pressed,
                road,
                model_pose,
                ego,
                previous_pose,
                previous: self.previous.as_ref().map(|p| (p, previous_pose)),
            },
            self.behind.iter().copied(),
            &mut self.road_memory,
        );
        if let Some(previous) = self.previous.take() {
            if road.is_some() && frame.disagrees(&previous, previous_pose, ego) {
                let since = *self.road_disagreement.get_or_insert(now);
                if now - since <= 0.20 {
                    // Keep the last plausible road briefly while the new forecast is uncorroborated.
                    frame = previous.clone().advance(previous_pose, ego);
                }
            } else {
                self.road_disagreement = None;
            }
            self.tracker
                .predict(now, dt, speed, previous_speed, &previous, &frame, previous_pose, ego);
        }
        self.barrier
            .shift_longitudinal((ego.s - previous_pose.s).max(0.0));
        if co_shift_d.abs() > 0.0 {
            self.barrier.shift_lateral(-co_shift_d);
        }
        self.barrier.update(
            now,
            dt.min(0.25),
            speed,
            input.yaw,
            &frame,
            road,
            model_pose,
            ego,
            input.radar,
            input.vision,
            &self.tracker.objects,
        );
        self.ego_lane_coord = frame.ego_lane_coord();
        self.lane_width = frame.lane_width();
        self.spine_locked = frame.is_locked();
        let allow_lateral_reuse = self.road_disagreement.is_none() && co_shift_d.abs() < 1e-6;
        let visible = self.tracker.radar(
            now,
            speed,
            &frame,
            &self.barrier,
            ego,
            road,
            model_pose,
            allow_lateral_reuse,
            input.radar,
            input.vision,
            |u, rx, ry| {
                road.is_some_and(|r| {
                    road_frame::outside_stationary_boundary(r, model_pose, ego, u, rx, ry)
                })
            },
        );
        let primary = self.tracker.lead(now, speed, input.lead, &frame);
        let displayed_ids = self.displayed.map(|slot| slot.map(|s| s.obj_id));
        self.tracker.stationary_front_overlap(now, speed, &frame, ego, primary, displayed_ids, input.blind);
        for &observation in input.vision {
            let age = now - observation.time;
            if !(0. ..=1.5).contains(&age)
                || !observation.x.is_finite()
                || !observation.y.is_finite()
            {
                continue;
            }
            let capture = self.pose.at(observation.time);
            if age > 0.5 && (capture.t > observation.time || ego.s - capture.s > 1.5) {
                continue;
            }
            let (wx, wy) = capture.to_world(observation.x, -observation.y);
            let (x, y) = ego.to_ego(wx, wy);
            self.tracker.vision(
                now,
                speed,
                &frame,
                ego,
                capture,
                observation,
                x,
                -y,
                |lane, rx, ry| {
                    road.is_none_or(|r| {
                        road_frame::inside_outer_line(r, model_pose, ego, lane, rx, ry)
                    })
                },
                |lane, rx, ry| {
                    road.is_some_and(|r| {
                        road_frame::outside_stationary_boundary(r, model_pose, ego, lane, rx, ry)
                    })
                },
                |u| {
                    road.and_then(|r| {
                        r.lines.map(|m| {
                            let idx = if u < 0. { 1 } else { 2 };
                            m.lane_line_probs.get(idx).copied().unwrap_or(0.)
                        })
                    })
                },
                road.is_some_and(|r| r.meta.lane_change_state != 0),
            );
        }
        self.tracker.filter_overlap_snapshot(now);
        for ped in self.pending_pedestrians.drain(..) {
            let age = now - ped.time;
            if !(0. ..=1.5).contains(&age) || !ped.x.is_finite() || !ped.y.is_finite() {
                continue;
            }
            let capture = self.pose.at(ped.time);
            if age > 0.5 && (capture.t > ped.time || ego.s - capture.s > 1.5) {
                continue;
            }
            let (wx, wy) = capture.to_world(ped.x, -ped.y);
            let (x, y) = ego.to_ego(wx, wy);
            self.tracker
                .observe_pedestrian(ped.time, speed, &frame, ped.confidence, x, -y);
        }
        let changing = self.last_lane_change.is_some_and(|t| now - t <= 0.32);
        let corner = input
            .yaw
            .filter(|yaw| !changing && speed >= 3. && yaw.abs() >= 0.065)
            .and_then(|yaw| {
                road.map(|road| CornerLane {
                    road,
                    model_pose,
                    ego,
                    curvature: -yaw / speed,
                })
            });
        let previous_displayed = displayed_ids;
        let ff_ref = primary
            .and_then(|id| self.tracker.objects.iter().find(|o| o.obj_id == id))
            .filter(|o| o.evidence.last_radar_t == Some(now))
            .map(|o| (o.s, o.lane_u, o.evidence.last_track_id))
            .or_else(|| {
                self.displayed[0]
                    .filter(|ff| ff.radar_seen)
                    .map(|ff| (ff.s, ff.lane_u, ff.last_track_id))
            });
        self.tracker.lifecycle(
            now,
            dt.min(0.25),
            speed,
            changing,
            &frame,
            ego,
            &self.barrier,
            &visible,
            input.blind,
            previous_displayed,
            primary,
            |o| {
                let (Some(corner), Some((ff_s, ff_lu, ff_tid))) = (&corner, ff_ref) else {
                    return false;
                };
                if o.s <= ff_s || o.evidence.last_radar_t != Some(now) || o.same_track_streak < 4 {
                    return false;
                }
                let Some(lead) = input.radar.iter().find(|p| {
                    Some(p.track_id) == ff_tid && p.source == 0 && p.measured && p.track_state >= 2
                }) else {
                    return false;
                };
                let [x, y, _] = o.last_radar_motion;
                corner.same_lane_ahead(
                    (f64::from(lead.d_rel), -f64::from(lead.y_rel)),
                    (x, y),
                    ff_lu,
                    o.lane_u,
                )
            },
            |side, o| {
                road.is_some_and(|r| {
                    let (x, y) = o.cartesian(&frame);
                    road_frame::outside_road_edge(r, model_pose, ego, side, x, y)
                })
            },
        );
        let inner_prob = road.map(|r| {
            r.lines.map_or(0., |m| {
                let p = |i: usize| m.lane_line_probs.get(i).copied().unwrap_or(0.);
                p(1).max(p(2))
            })
        });
        let camera_only = self.lane_evidence.update(now, speed, inner_prob);
        let mut slots =
            selector::select(&frame, &self.tracker.objects, self.displayed, primary, camera_only);
        if let Some(ff) = &mut slots[0] {
            if primary == Some(ff.obj_id) {
                if let Some(o) = self.tracker.objects.iter().find(|o| o.obj_id == ff.obj_id) {
                    let [x, y, _] = o.last_radar_motion;
                    if (ff.x - x).abs() > 2.5 || (ff.y - y).abs() > 1.8 {
                        ff.x = x;
                        ff.y = y;
                    }
                }
            }
        }
        if let Some(ff) = slots[0] {
            if let Some(o) = self
                .tracker
                .objects
                .iter_mut()
                .find(|o| o.obj_id == ff.obj_id)
            {
                o.last_ff_t = Some(now);
            }
        }
        self.lateral.retain(|_, display| now - display.time <= 1.);
        for (index, slot) in slots.iter_mut().enumerate() {
            let Some(slot) = slot else { continue };
            let object = self
                .tracker
                .objects
                .iter()
                .find(|o| o.obj_id == slot.obj_id)
                .unwrap();
            let old = self
                .displayed
                .iter()
                .flatten()
                .find(|old| old.obj_id == slot.obj_id);
            if let Some(old) = old {
                if !object.just_crossed_origin && !object.in_rear_zone {
                    // A refreshed path can move the Cartesian projection even while radar range is
                    // steady. Allow the measured relative speed plus a bounded position innovation.
                    let predicted = old.x + old.v_s * dt;
                    slot.x = predicted + (slot.x - predicted).clamp(-1.25, 1.25);
                    if matches!(index, 1 | 2) {
                        slot.x = slot.x.min(selector::SIDE_FRONT_LIMIT);
                    }
                }
            }
            let center = frame.lane_center(slot.s, slot.lane_u.round());
            let is_adjacent = matches!(index, 1 | 2);
            let recent_ff_handoff = object.last_ff_t.is_some_and(|t| now - t <= 1.8);
            let adjacent_inner_snap = is_adjacent
                && old.is_none()
                && !recent_ff_handoff
                && slot.lane_u.round().abs() == 1.
                && object.v_d.abs() < 0.6;
            let display = self
                .lateral
                .entry(slot.obj_id)
                .or_insert_with(|| LateralDisplay::new(now, slot.d, center, adjacent_inner_snap));
            let (moving, anchor) = display.diagnostic();
            // Close, receding side vehicles can return a radar reflection from the inner corner.
            // Keep the settled anchor while the vehicle remains in the same adjacent lane.
            let corner_echo = index != 0
                && !changing
                && !moving
                && slot.s.abs() <= 5.
                && slot.v_s < -2.0
                && old.is_some_and(|old| old.lane_u.round() == slot.lane_u.round())
                && slot.lane_u.round().abs() == 1.
                && object.d * anchor > 0.
                && object.d.abs() < anchor.abs();
            let handoff = index >= 3
                && self.displayed[index - 2].is_some_and(|front| front.obj_id == slot.obj_id);
            let observed = !handoff
                && (object.evidence.last_vision_t == Some(now)
                    || object.evidence.last_radar_t == Some(now) && !corner_echo);
            slot.display_d = display.update(
                now,
                observed.then_some((object.d, object.v_d)),
                center,
                slot.x,
                is_adjacent,
            );
        }
        let selected = slots;
        for (side, display) in self.rear_display.iter_mut().enumerate() {
            display.update(now, side, input.blind[side], self.displayed, &mut slots);
        }
        self.displayed = selected;
        self.previous = Some(frame);
        self.time = Some(now);
        EngineOutput {
            slots,
            objects: &self.tracker.objects,
            blind: input.blind,
        }
    }
}

#[cfg(test)]
mod tests;
