use super::barrier::{BarrierMap, FAR_RADAR_ONLY_M};
use super::object::{
    Evidence, FrontOverlap, LastRadarMeasurement, RadarSample, StationaryVisionCandidate, TrackState,
    TrackedObject, REAR_NO_BSD_MAX_S, STATIONARY_VISION_WINDOW,
};
use super::road_frame::{
    trusted_inner_line_d, RoadFrame, LANE_WIDTH, STATIONARY_INNER_LANE_MIN_PROB,
};
use super::{selector, RoadObservation, VehicleKind, VisionObservation};
use crate::input::{live_tracks::RawPoint, map_events::DisplayLead};
use crate::vision::kind::{
    front_gate, front_height, front_stationary_gate, is_front_bottom_cut, FrontCam, KindResult,
    KindView, Kinds, COCO_BUS, COCO_TRUCK, KIND_CAR, MAX_TALL_M, SAME_CAR_LON_M, SAME_TRUCK_LON_M,
};
use crate::world::PoseAt;
use det_rules::{Track, CAM2B};
use std::collections::VecDeque;

pub(super) const CONFIRM: f64 = 0.85;
const SIDE_CONFIRM: f64 = 1.35;
const NEAR_SIDE_VISION_WINDOW_S: f64 = 0.80;
const NEAR_SIDE_APPROACH_SPEED_MPS: f64 = 0.8;
const NEAR_SIDE_MAX_SPEED_MPS: f64 = 3.;
const ONCOMING_DROP_SPEED_MPS: f64 = -0.9;
const DROP: f64 = -1.8;
const MAX_OBJECTS: usize = 80;
// Bound how long a radar ID can be reserved after the last return on the original object.
const SIDE_REFLECTION_MAX_RADAR_AGE_S: f64 = 3.5;
// Keep the capture-time radar history for asynchronous visiond classifier answers.
const CAMERA_HISTORY_NS: u64 = 4_000_000_000;
const CAMERA_MATCH_NS: u64 = 150_000_000;
// Oncoming radar ray masking window (causal) and bounded retention for delayed vision frames.
const ONCOMING_RAY_LOOKUP_S: f64 = 0.40;
const ONCOMING_RAY_RETAIN_S: f64 = 4.0;
const MAX_ONCOMING_RAYS: usize = 256;
// Minimum per-object measurement outage before radar ID reuse separation applies.
const REUSE_GAP_S: f64 = 0.300;
const FRONT_OVERLAP_VISION_S: f64 = 1.1;
const FRONT_OVERLAP_RECOVERY_S: f64 = 1.0;
// Two-frame independent stationary vision confirmation bounds.
const STATIONARY_CAND_MIN_GAP_S: f64 = 0.25;
const STATIONARY_CAND_NEAR_GAP_S: f64 = 2.2;
const STATIONARY_CAND_MAX_GAP_S: f64 = 5.8;
// Beyond the side crop's reliable reach, a queued car can depend on sparse front captures.
const STATIONARY_FRONT_RANGE_M: f64 = 10.;

fn in_adjacent_lane_center(lane_u: f64) -> bool {
    (0.75..=1.25).contains(&lane_u.abs())
}

#[derive(Clone, Copy)]
struct Measurement {
    id: u64,
    x: f64,
    y: f64,
    s: f64,
    d: f64,
    speed: f64,
    v_ground: f64,
    moving: bool,
}

#[derive(Clone, Copy)]
struct OncomingRay {
    time: f64,
    world_x: f64,
    world_y: f64,
}

#[derive(Clone, Copy)]
struct CameraTrackEntry {
    track: Track,
    v_ground: f64,
    outside_boundary: bool,
    has_radar_history: bool,
}

#[derive(Clone)]
struct CameraSnapshot {
    stamp_ns: u64,
    ego: PoseAt,
    tracks: Vec<CameraTrackEntry>,
}

#[derive(Default)]
pub(super) struct Tracker {
    pub objects: Vec<TrackedObject>,
    last_id: u64,
    camera_history: VecDeque<CameraSnapshot>,
    expired_overlaps: VecDeque<(u64, u64)>,
    oncoming_rays: VecDeque<OncomingRay>,
    raw_radar_ids: Vec<u64>,
    last_raw_radar_t: Option<f64>,
    pub(super) kinds: Kinds,
}

impl Tracker {
    fn create(&mut self, s: f64, d: f64, v_s: f64, lane_u: f64) -> Option<&mut TrackedObject> {
        if self.objects.len() >= MAX_OBJECTS {
            return None;
        }
        self.last_id += 1;
        self.objects.push(TrackedObject {
            obj_id: self.last_id,
            state: TrackState::Tentative,
            s,
            d,
            projection_remainder: (0., 0.),
            v_s,
            v_d: 0.,
            var_s: 1.4,
            var_d: 0.7,
            lane_u,
            kind: VehicleKind::Unknown,
            existence_log_odds: -1.3,
            evidence: Evidence::default(),
            lane: lane_u.round().clamp(-3., 3.) as i8,
            effective_lane: lane_u.round().clamp(-3., 3.) as i8,
            lane_filtered: lane_u,
            radar_fresh: false,
            camera_fresh: false,
            radar_hits: 0,
            radar_streak: 0,
            same_track_streak: 0,
            last_radar_motion: [0.; 3],
            last_radar_meas: None,
            motion_hits: 0,
            radar_sample: None,
            motion_time: 0.,
            verified_travel: 0.,
            moved: false,
            range_consistent: false,
            range_recovered_t: None,
            handoff_until: f64::NEG_INFINITY,
            vision_hits: 0,
            near_vision_confidence: [0.; 2],
            last_vision_conf: 0.,
            prev_vision_obs: (f64::NEG_INFINITY, 0.),
            front_box_t: None,
            stationary_vision_t: None,
            stationary_vision_cand: None,
            stationary_vision_confirmed: false,
            stationary_radar_continuous: false,
            stationary_clamped: false,
            last_lead_sample: None,
            last_ff_t: None,
            cut_in_latch: false,
            rear: s < 0.,
            in_rear_zone: s < 0.,
            just_crossed_origin: false,
            virtual_rear_until: f64::NEG_INFINITY,
            side_reflection: None,
            side_front_misses: 0,
            front_overlap: None,
            bsd_touched: false,
            split_until: f64::NEG_INFINITY,
            detector_kind: VehicleKind::Unknown,
            kind_vote: 0.,
            car_streak: 0,
            moto_hits: 0,
            ped_hits: 0,
            last_ped_t: None,
        });
        self.objects.last_mut()
    }

    pub fn reset(&mut self) {
        self.objects.clear();
        self.camera_history.clear();
        self.expired_overlaps.clear();
        self.oncoming_rays.clear();
        self.raw_radar_ids.clear();
        self.last_raw_radar_t = None;
        self.kinds = Kinds::default();
    }

    pub(super) fn clear_raw_radar_tick(&mut self) {
        self.raw_radar_ids.clear();
        self.last_raw_radar_t = None;
    }

    fn record_oncoming_ray(&mut self, now: f64, ego: PoseAt, x: f64, y: f64) {
        while self
            .oncoming_rays
            .front()
            .is_some_and(|r| now - r.time > ONCOMING_RAY_RETAIN_S || r.time > now)
        {
            self.oncoming_rays.pop_front();
        }
        if self.oncoming_rays.len() >= MAX_ONCOMING_RAYS {
            self.oncoming_rays.pop_front();
        }
        let (world_x, world_y) = ego.to_world(x, -y);
        self.oncoming_rays.push_back(OncomingRay {
            time: now,
            world_x,
            world_y,
        });
    }

    pub fn front_kinds(
        &mut self,
        published: u64,
        camera: &FrontCam,
        results: &[KindResult],
        pose_at: impl Fn(f64) -> Option<PoseAt>,
    ) {
        self.observe_kinds(published, camera, results, |_, _| None, pose_at);
    }

    pub fn observe_kinds(
        &mut self,
        published: u64,
        camera: &FrontCam,
        results: &[KindResult],
        side_cands: impl Fn(u64, crate::vision::Side) -> Option<Vec<det_rules::Cand>>,
        pose_at: impl Fn(f64) -> Option<PoseAt>,
    ) {
        let results: Vec<_> = results
            .iter()
            .copied()
            .filter(|result| {
                published >= result.time_ns && published - result.time_ns <= CAMERA_HISTORY_NS
            })
            .collect();
        let history = &self.camera_history;
        let oncoming_rays = &self.oncoming_rays;
        let objects = &self.objects;
        let expired = &self.expired_overlaps;
        let now = self.last_raw_radar_t;
        // A box votes for its best capture-time object. A nearby shadow object may
        // be a separate passenger car even when it fits within one bus length.
        self.kinds.observe_matches_filtered(
            &results,
            camera,
            |t| {
                camera_tracks(history, t)
                    .map(|snap| (snap.stamp_ns, snap.tracks.iter().map(|e| e.track).collect()))
            },
            side_cands,
            |result, opt_cand, track| {
                let Some(snap) = camera_tracks(history, result.time_ns) else {
                    return true;
                };
                let Some(entry) = snap.tracks.iter().find(|e| e.track.id == track.id) else {
                    return true;
                };
                let cap_t = result.time_ns as f64 * 1e-9;
                let cap_pose = pose_at(cap_t).unwrap_or(snap.ego);
                if expired.iter().any(|&(_, id)| id == track.id as u64) {
                    return false;
                }
                if let Some((object, pair)) = objects.iter().find(|o| o.obj_id == track.id as u64)
                    .and_then(|object| object.front_overlap.map(|pair| (object, pair)))
                {
                    let evidence = match result.view {
                        KindView::Front => front_overlap_camera(pair, cap_pose, camera, &result.xyxy),
                        KindView::Side(_) => opt_cand.map_or(OverlapCamera::None, |cand| {
                            ground_overlap_camera(pair, cap_pose, cand.x, cand.yc)
                        }),
                    };
                    if overlap_blocks_camera(object, pair, now, evidence) {
                        return false;
                    }
                }
                if !(entry.has_radar_history
                    && entry.v_ground.abs() <= 0.8 + 1e-9
                    && entry.outside_boundary)
                {
                    return true;
                }
                match result.view {
                    KindView::Front => !front_box_oncoming_masked(
                        oncoming_rays,
                        cap_t,
                        cap_pose,
                        camera,
                        entry,
                        &result.xyxy,
                    ),
                    KindView::Side(_) => opt_cand.is_none_or(|cand| {
                        !wide_obs_oncoming_masked(
                            oncoming_rays,
                            cap_t,
                            cap_pose,
                            cand.x,
                            cand.yc,
                            entry.track.d_rel,
                            -entry.track.y_rel,
                        )
                    }),
                }
            },
        );
    }

    /// Classify low-speed non-vehicle radar tracks that match size-guarded person detections (N >= 2)
    /// as Pedestrian. Never creates a new slot without radar and never overrides confirmed vehicles.
    pub fn observe_pedestrian(
        &mut self,
        obs_time: f64,
        speed: f64,
        frame: &RoadFrame,
        confidence: f64,
        x: f64,
        y: f64,
    ) {
        if !(0.45..=1.).contains(&confidence) || !x.is_finite() || !y.is_finite() {
            return;
        }
        let (s, d) = frame.project(x, y);
        let range_gate = (2.0 + 0.15 * s.abs()).min(5.0);
        let matched = self
            .objects
            .iter_mut()
            .filter(|o| {
                o.vision_hits == 0
                    && !matches!(
                        o.detector_kind,
                        VehicleKind::Car | VehicleKind::Heavy | VehicleKind::Motorcycle
                    )
                    && o.moto_hits == 0
                    && (o.v_s + speed).abs() <= 3.5
                    && (o.s - s).abs() <= range_gate
                    && (o.d - d).abs() <= 1.2
            })
            .min_by(|a, b| {
                let cost = |o: &TrackedObject| (o.s - s).abs() / range_gate + (o.d - d).abs() / 1.2;
                cost(a).total_cmp(&cost(b))
            });
        if let Some(o) = matched {
            if o.last_ped_t.is_none_or(|t| obs_time > t) {
                o.last_ped_t = Some(obs_time);
                o.ped_hits = o.ped_hits.saturating_add(1);
                if o.ped_hits >= 2 {
                    o.detector_kind = VehicleKind::Pedestrian;
                }
            }
        }
    }

    pub fn front_boxes(
        &mut self,
        capture: u64,
        camera: &FrontCam,
        boxes: &[[f64; 4]],
        capture_pose: Option<PoseAt>,
    ) {
        let Some(snapshot) = camera_tracks(&self.camera_history, capture) else {
            return;
        };
        let t = capture as f64 * 1e-9;
        let pose = capture_pose.unwrap_or(snapshot.ego);
        let tracks = snapshot.tracks.clone();
        self.observe_front_overlap(t, pose, camera, &tracks, boxes.iter());
        for bbox in boxes {
            let mut masked_ids = [0u64; 8];
            let mut n_masked = 0usize;
            let matched = tracks
                .iter()
                .filter(|entry| (1. ..=MAX_TALL_M).contains(&front_height(&entry.track, bbox)))
                .filter_map(|entry| {
                    let stationary = entry.v_ground.abs() <= 0.8 + 1e-9;
                    if stationary
                        && front_box_oncoming_masked(&self.oncoming_rays, t, pose, camera, entry, bbox)
                    {
                        if n_masked < masked_ids.len() {
                            masked_ids[n_masked] = entry.track.id as u64;
                            n_masked += 1;
                        }
                        return None;
                    }
                    if self.overlap_camera_expired(entry.track.id) {
                        return None;
                    }
                    let obj = self.objects.iter().find(|o| o.obj_id == entry.track.id as u64);
                    if obj.is_some_and(|o| o.front_overlap.is_some_and(|pair| {
                        let evidence = front_overlap_camera(pair, pose, camera, bbox);
                        overlap_blocks_camera(o, pair, self.last_raw_radar_t, evidence)
                    })) {
                        return None;
                    }
                    let cost = if stationary {
                        if !obj.is_some_and(TrackedObject::is_confirmed) || entry.outside_boundary || !is_front_bottom_cut(bbox) {
                            front_stationary_gate(camera, &entry.track, bbox)?
                        } else {
                            front_gate(camera, &entry.track, bbox)?
                        }
                    } else {
                        front_gate(camera, &entry.track, bbox)?
                    };
                    Some((
                        entry.track.id as u64,
                        entry.track,
                        stationary,
                        cost,
                        entry.outside_boundary,
                    ))
                })
                .min_by(|a, b| a.3.total_cmp(&b.3));
            for &mid in &masked_ids[..n_masked] {
                if let Some(o) = self.objects.iter_mut().find(|o| o.obj_id == mid) {
                    if !o.is_confirmed() {
                        o.stationary_vision_cand = None;
                    }
                }
            }
            if let Some((id, track, stationary, _, outside_boundary)) = matched {
                if let Some(o) = self.objects.iter_mut().find(|o| o.obj_id == id) {
                    if o.is_confirmed() {
                        if o.front_box_t.is_none_or(|last| t > last) {
                            o.front_box_t = Some(t);
                            if o.v_s.abs() <= 0.8 && (1.0..=18.5).contains(&o.s) {
                                o.support(1.2);
                                if o.evidence.last_vision_t.is_none_or(|last| t > last) {
                                    o.evidence.last_vision_t = Some(t);
                                    o.last_vision_conf = o.last_vision_conf.max(0.60);
                                }
                            }
                        }
                    } else if stationary || (!o.moved && o.v_s.abs() <= 0.8 + 1e-9) {
                        let (wx, wy) = pose.to_world(track.d_rel, track.y_rel);
                        let max_gap = stationary_capture_gap(o, || !outside_boundary);
                        if record_stationary_vision_evidence(o, t, wx, wy, max_gap) {
                            if o.front_box_t.is_none_or(|last| t > last) {
                                o.front_box_t = Some(t);
                            }
                        }
                    } else if o.front_box_t.is_none_or(|last| t > last) {
                        o.front_box_t = Some(t);
                    }
                }
            }
        }
    }

    fn observe_front_overlap<'a>(
        &mut self,
        t: f64,
        pose: PoseAt,
        camera: &FrontCam,
        tracks: &[CameraTrackEntry],
        boxes: impl Iterator<Item = &'a [f64; 4]> + Clone,
    ) {
        let Some(now) = self.last_raw_radar_t else { return };
        for o in &mut self.objects {
            let Some(pair) = o.front_overlap else { continue };
            let (front, side) = overlap_tracks(pair, pose);
            let entry = tracks.iter().find(|entry| entry.track.id == o.obj_id as i64);
            let evidence = boxes.clone().fold(OverlapCamera::None, |evidence, bbox| {
                let obs = front_overlap_camera(pair, pose, camera, bbox);
                let track = if obs == OverlapCamera::Shared { front } else { side };
                let masked = entry.is_some_and(|entry| {
                    let entry = CameraTrackEntry { track, ..*entry };
                    front_box_oncoming_masked(&self.oncoming_rays, t, pose, camera, &entry, bbox)
                });
                if masked { evidence } else { evidence.max(obs) }
            });
            record_overlap_camera(o, now, t, evidence);
        }
    }

    /// The detector's truck and bus boxes of a road frame, whatever their score: each on the track it is placed at
    /// (as `front_boxes`) for the kind vote, which measures it at that track's distance (`Kinds::observe_body`).
    pub fn heavy_boxes(
        &mut self,
        capture: u64,
        camera: &FrontCam,
        boxes: &[crate::vision::FrontBox],
        capture_pose: Option<PoseAt>,
    ) {
        let Some(snapshot) = camera_tracks(&self.camera_history, capture) else {
            return;
        };
        let t = capture as f64 * 1e-9;
        let pose = capture_pose.unwrap_or(snapshot.ego);
        for b in boxes.iter().filter(|b| matches!(b.detection.class_id, COCO_BUS | COCO_TRUCK)) {
            let detection = &b.detection;
            let Some(track) = snapshot
                .tracks
                .iter()
                .filter(|entry| !(front_height(&entry.track, &detection.xyxy) > MAX_TALL_M))
                .filter(|entry| {
                    !(entry.has_radar_history
                        && entry.v_ground.abs() <= 0.8 + 1e-9
                        && entry.outside_boundary
                        && front_box_oncoming_masked(
                            &self.oncoming_rays,
                            t,
                            pose,
                            camera,
                            entry,
                            &detection.xyxy,
                        ))
                })
                .filter(|entry| {
                    !self.overlap_camera_expired(entry.track.id)
                        && self.objects.iter().find(|o| o.obj_id == entry.track.id as u64)
                        .is_none_or(|o| o.front_overlap.is_none_or(|pair| {
                            let evidence = front_overlap_camera(pair, pose, camera, &detection.xyxy);
                            !overlap_blocks_camera(o, pair, self.last_raw_radar_t, evidence)
                        }))
                })
                .filter_map(|entry| {
                    front_gate(camera, &entry.track, &detection.xyxy)
                        .map(|cost| (entry.track, cost))
                })
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .map(|(track, _)| track)
            else {
                continue;
            };
            if let Ok(vid) = u32::try_from(track.id) {
                self.kinds.observe_detector_body(vid, t, &track, b);
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn predict(
        &mut self,
        now: f64,
        dt: f64,
        speed: f64,
        previous_speed: f64,
        old: &RoadFrame,
        new: &RoadFrame,
        past: PoseAt,
        ego: PoseAt,
    ) {
        let turning = (ego.heading - past.heading).abs() > 0.085 * dt;
        let braking = speed <= NEAR_SIDE_MAX_SPEED_MPS
            && previous_speed.is_finite()
            && previous_speed > speed;
        for o in &mut self.objects {
            if o.in_rear_zone {
                // Virtual rear physics advancement is executed in lifecycle() with BSD awareness
                // so blind-spot holding at -10.0 m never overshoots or pulls forward.
                o.stationary_clamped = false;
                o.projection_remainder = (0., 0.);
                o.v_d *= (-dt / 0.45).exp();
                o.var_s = (o.var_s + 1.8 * dt).min(3.);
                o.var_d = (o.var_d + 0.85 * dt).min(1.5);
                continue;
            }
            // Clamp stale radar-based forward stationary/low-speed tracks before prediction so
            // residual negative v_s never drifts stationary clutter across s = 0 into LR/RR.
            // Preserve genuine independently moving vehicles (verified travel + positive ground speed).
            let recent_independent_motion = o.moved
                && o.verified_travel >= 1.5
                && (o.v_s + speed) > 0.8 + 1e-9;
            let clamp_stationary = o.s >= 0.0
                && o.radar_hits > 0
                && o.radar_age(now) > 0.25 + 1e-9
                && o.v_s.abs() <= 0.8 + 1e-9
                && !recent_independent_motion
                && (speed < 0.5 - 1e-9
                    || (speed <= 1.5 + 1e-9
                        && o.is_confirmed()
                        && (0.0..=18.5).contains(&o.s)));
            if clamp_stationary {
                o.v_s = 0.0;
                o.stationary_clamped = true;
            } else {
                o.stationary_clamped = false;
            }
            if braking && o.radar_hits == 0 && o.near_vision_confidence[1] > 0. {
                let previous_ground_speed = o.v_s + previous_speed;
                if o.v_s + speed < ONCOMING_DROP_SPEED_MPS
                    && previous_ground_speed >= ONCOMING_DROP_SPEED_MPS
                {
                    // Ego braking alone must not push this track through the oncoming gate.
                    o.v_s = previous_ground_speed.max(ONCOMING_DROP_SPEED_MPS + 1e-9) - speed;
                }
            }
            let v_absolute = o.v_s + speed;
            let predicted_d = o.d + o.v_d * dt;
            let (x, y) = old.cartesian(o.s + v_absolute * dt, predicted_d);
            let (rx, ry) = o.projection_remainder;
            let (wx, wy) = past.to_world(x + rx, -(y + ry));
            let (ex, ey) = ego.to_ego(wx, wy);
            let (mut s, mut d) = new.project(ex, -ey);
            let chart_jump = (d - predicted_d).abs();
            if chart_jump > 0.95 || turning && chart_jump > 0.55 {
                let predicted_s = o.s + v_absolute * dt - (ego.s - past.s);
                if (s - predicted_s).abs() > 4.2 {
                    (s, d) = new.project_near(ex, -ey, predicted_s, 4.2);
                }
                // A refreshed forecast (including its tail) can move the road frame
                // several metres in one tick. Adopt it gradually while preserving the
                // Cartesian prediction for radar association via the remainder below.
                let step = (6. * dt).min(0.40);
                d = predicted_d + (d - predicted_d).clamp(-step, step);
            }
            (o.s, o.d) = (s, d);
            let (x, y) = new.cartesian(o.s, o.d);
            o.projection_remainder = (ex - x, -ey - y);
            o.v_d *= (-dt / 0.45).exp();
            o.var_s = (o.var_s + 1.8 * dt).min(7.);
            o.var_d += 0.85 * dt;
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn radar(
        &mut self,
        now: f64,
        speed: f64,
        frame: &RoadFrame,
        barrier: &BarrierMap,
        ego: PoseAt,
        road: Option<RoadObservation<'_>>,
        model_pose: PoseAt,
        allow_lateral_reuse: bool,
        points: &[RawPoint],
        vision: &[VisionObservation],
        outside_boundary: impl Fn(f64, f64, f64) -> bool,
    ) -> Vec<(f64, f64)> {
        let static_tol = (0.06 * speed).max(1.3);
        self.raw_radar_ids.clear();
        self.last_raw_radar_t = Some(now);
        let mut measurements = Vec::with_capacity(points.len());
        for p in points {
            let (x, y, v) = (f64::from(p.d_rel), -f64::from(p.y_rel), f64::from(p.v_rel));
            if p.track_id != 0
                && p.source == 0
                && p.measured
                && p.track_state >= 2
                && x.is_finite()
                && y.is_finite()
                && v.is_finite()
            {
                self.raw_radar_ids.push(p.track_id);
            }
            let valid_raw = p.track_id != 0
                && p.source == 0
                && p.measured
                && p.track_state >= 2
                && (0.1..=130.).contains(&x)
                && y.abs() <= 13.
                && y.is_finite()
                && v.is_finite();
            if !valid_raw {
                continue;
            }
            if v + speed < -2.0 {
                self.record_oncoming_ray(now, ego, x, y);
            }
            // Reject oncoming vehicles across all lanes (v_abs < -0.9 m/s).
            if !(-0.9..=75.).contains(&(v + speed)) {
                continue;
            }
            let (s, d) = frame.project(x, y);
            if s < -1.5 || d.abs() > 8.5 {
                continue;
            }
            let cos_theta = x / x.hypot(y).max(0.5);
            let v_ground = v + speed * cos_theta;
            let is_static = (speed > 2.5 && v_ground.abs() <= static_tol)
                || ((0.30 - 1e-9..=2.5 + 1e-9).contains(&speed) && v_ground.abs() <= 0.8 + 1e-9);
            let has_vehicle_box = vision.iter().any(|vis| {
                vis.position && vis.confidence >= 0.45 && (vis.x - x).hypot(vis.y - y) <= 1.2
            });
            // BarrierMap Rules B1 & B2: absorb static wall clutter & reject beyond-wall / mirror ghosts.
            if barrier.absorbs_static_clutter(s, d, is_static, has_vehicle_box)
                || barrier.rejects_beyond_or_mirror(s, d, v, has_vehicle_box, &self.objects)
            {
                continue;
            }
            measurements.push(Measurement {
                id: p.track_id,
                x,
                y,
                s,
                d,
                speed: v,
                v_ground,
                moving: (p.motion_state == 2 && v + speed > -0.6)
                    || (v_ground > 1.8 && v + speed > 1.8),
            });
        }

        // Detect radar ID reuse after per-object measurement outage (`gap >= 0.300 s`) paired
        // with either a trusted inner-boundary lateral jump (`|dd| > 1.2 m` & sign flip) or a
        // moving-to-stationary discontinuity (`old_v_abs > 1.0 && |new_v_ground| <= 0.6`).
        let mut reused_id = [false; 128];
        let has_reuse_candidate = self.objects.iter().any(|o| {
            o.evidence.last_track_id.is_some()
                && o.last_radar_meas
                    .is_some_and(|last| now - last.time >= REUSE_GAP_S - 1e-9)
        });
        if has_reuse_candidate {
            for (mi, m) in measurements.iter().enumerate() {
                if mi >= reused_id.len() {
                    break;
                }
                let mut is_reuse = false;
                for o in &self.objects {
                    if o.evidence.last_track_id != Some(m.id) {
                        continue;
                    }
                    let Some(last) = o.last_radar_meas else {
                        continue;
                    };
                    let gap = now - last.time;
                    if gap < REUSE_GAP_S - 1e-9 {
                        continue;
                    }
                    let speed_jump = last.v_abs > 1.0 && m.v_ground.abs() <= 0.6 + 1e-6;
                    let mut crossed_inner = false;
                    if !speed_jump && allow_lateral_reuse {
                        if let Some(r) = road {
                            let (old_ex, old_ey) = ego.to_ego(last.world_x, last.world_y);
                            let (old_s, old_d) = frame.project(old_ex, -old_ey);
                            if (m.d - old_d).abs() > 1.2 {
                                for side in 0..2 {
                                    let sigma = if side == 0 { -1.0 } else { 1.0 };
                                    if let (Some(d_in_old), Some(d_in_new)) = (
                                        trusted_inner_line_d(r, model_pose, ego, frame, side, old_s),
                                        trusted_inner_line_d(r, model_pose, ego, frame, side, m.s),
                                    ) {
                                        let e_old = sigma * (old_d - d_in_old);
                                        let e_new = sigma * (m.d - d_in_new);
                                        if e_old * e_new < 0.0 {
                                            crossed_inner = true;
                                            break;
                                        }
                                    }
                                }
                            }
                        }
                    }
                    if speed_jump || crossed_inner {
                        is_reuse = true;
                        break;
                    }
                }
                if is_reuse {
                    reused_id[mi] = true;
                    for o in &mut self.objects {
                        if o.evidence.last_track_id == Some(m.id) {
                            o.evidence.last_track_id = None;
                            o.side_reflection = None;
                        }
                    }
                }
            }
        }

        // Bounded greedy assignment on gated costs. Each observation and object is consumed once.
        // ponytail: on crowded splits, a globally optimal assignment could recover crossed matches.
        let mut pairs = Vec::new();
        for (mi, m) in measurements.iter().enumerate() {
            if mi < reused_id.len() && reused_id[mi] {
                continue;
            }
            if (0.0..=9.0).contains(&m.s)
                && self.objects.iter().any(|o| follows_side_reflection(o, *m, now))
            {
                continue;
            }
            for (oi, o) in self.objects.iter().enumerate() {
                let same = o.evidence.last_track_id == Some(m.id);
                let (mut ds, mut dd, dv) = (
                    (o.s - m.s).abs(),
                    (o.d - m.d).abs(),
                    (o.v_s - m.speed).abs(),
                );
                if frame.beyond_forecast(o.s.max(m.s))
                    || o.projection_remainder.0.hypot(o.projection_remainder.1) > 0.25
                {
                    let (x, y) = o.cartesian(frame);
                    ds = (x - m.x).abs();
                    dd = (y - m.y).abs();
                }
                if o.s < -1.0 && m.s > o.s + 0.9
                    || ds > if same { 4.2 } else { 2.8 }
                    || dd > if same { 2.5 } else { 1.6 }
                    || dv > if same { 6. } else { 3.5 }
                {
                    continue;
                }
                let score = ds * ds / (o.var_s + 0.7) + dd * dd / (o.var_d + 0.35) + dv * dv / 6.
                    - if same { 1.8 } else { 0. };
                if score <= 8.5 {
                    pairs.push((score, mi, oi));
                }
            }
        }
        pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut seen_point = vec![false; measurements.len()];
        let mut seen_object = vec![false; self.objects.len()];
        let mut camera = Vec::with_capacity(measurements.len());
        for (_, mi, oi) in pairs {
            if seen_point[mi] || seen_object[oi] {
                continue;
            }
            seen_point[mi] = true;
            seen_object[oi] = true;
            let o = &mut self.objects[oi];
            let m = measurements[mi];
            if let Some(old) = o.evidence.last_track_id.filter(|&old| old != m.id) {
                // A different, still measured return now owns that raw track. An inherited
                // classification without a supporting answer cannot follow this reassignment.
                if measurements.iter().any(|point| point.id == old) {
                    if let Ok(id) = u32::try_from(o.obj_id) {
                        self.kinds.discard_unverified_inheritance(id);
                    }
                }
            }
            update_radar(o, m, now, ego, speed);
            let outside_b = m.v_ground.abs() <= 0.8 + 1e-9
                && outside_boundary(frame.lane_u(o.s, o.d), m.x, m.y);
            camera.push(CameraTrackEntry {
                track: camera_track(o, m),
                v_ground: m.v_ground,
                outside_boundary: outside_b,
                has_radar_history: true,
            });
        }
        for (i, &m) in measurements.iter().enumerate() {
            if !seen_point[i] {
                if !(i < reused_id.len() && reused_id[i]) {
                    if let Some(owner) = self.objects.iter_mut().find(|o| {
                        follows_side_reflection(o, m, now) || starts_side_reflection(o, m, now)
                    }) {
                        // Keep the origin trajectory and remember only the radar reflection motion.
                        owner.side_reflection = Some((now, [m.x, m.y, m.speed]));
                        continue;
                    }
                    // A continuous body return outside the normal association gate still belongs
                    // to its original front object, independent of the display slot or lane.
                    if let Some((owner, seen)) = self
                        .objects
                        .iter_mut()
                        .zip(&mut seen_object)
                        .find(|(o, seen)| {
                            !**seen && !o.in_rear_zone && is_recent_body_reflection(o, m, now)
                        })
                    {
                        *seen = true;
                        update_radar(owner, m, now, ego, speed);
                        let outside_b = m.v_ground.abs() <= 0.8 + 1e-9
                            && outside_boundary(frame.lane_u(owner.s, owner.d), m.x, m.y);
                        camera.push(CameraTrackEntry {
                            track: camera_track(owner, m),
                            v_ground: m.v_ground,
                            outside_boundary: outside_b,
                            has_radar_history: true,
                        });
                        continue;
                    }
                }
                let u = frame.lane_u(m.s, m.d);
                if let Some(o) = self.create(m.s, m.d, m.speed, u) {
                    update_radar(o, m, now, ego, speed);
                    let outside_b = m.v_ground.abs() <= 0.8 + 1e-9 && outside_boundary(u, m.x, m.y);
                    camera.push(CameraTrackEntry {
                        track: camera_track(o, m),
                        v_ground: m.v_ground,
                        outside_boundary: outside_b,
                        has_radar_history: true,
                    });
                }
            }
        }
        // Keep confirmed zero-Doppler stopped vehicles (s <= 18.5 m) and pending 2-frame stationary
        // candidates in camera_history so CropFront boxes can sustain or confirm them while radar is blind.
        if speed <= 1.5 {
            for o in &self.objects {
                if o.evidence.last_radar_t != Some(now)
                    && o.v_s.abs() <= 0.8
                    && (1.0..=18.5).contains(&o.s)
                {
                    let (cx, cy) = o.cartesian(frame);
                    let (wx, wy) = ego.to_world(cx, -cy);
                    if !(o.is_confirmed() || o.pending_stationary_hold(now, speed, wx, wy)) {
                        continue;
                    }
                    let cos_theta = cx.max(0.0) / cx.hypot(cy).max(0.5);
                    let v_ground = o.v_s + speed * cos_theta;
                    let lane_u = frame.lane_u(o.s, o.d);
                    let outside_b =
                        v_ground.abs() <= 0.8 + 1e-9 && outside_boundary(lane_u, cx, cy);
                    camera.push(CameraTrackEntry {
                        track: Track {
                            id: o.obj_id as i64,
                            d_rel: cx,
                            y_rel: -cy,
                            v_rel: o.v_s,
                        },
                        v_ground,
                        outside_boundary: outside_b,
                        has_radar_history: o.radar_hits > 0,
                    });
                }
            }
        }
        self.handoff_kind(now);
        let stamp = (now * 1e9).round() as u64;
        self.camera_history
            .retain(|snap| stamp.saturating_sub(snap.stamp_ns) <= CAMERA_HISTORY_NS);
        while self.expired_overlaps.front().is_some_and(|&(time, _)| {
            stamp.saturating_sub(time) > CAMERA_HISTORY_NS
        }) {
            self.expired_overlaps.pop_front();
        }
        self.camera_history.push_back(CameraSnapshot {
            stamp_ns: stamp,
            ego,
            tracks: camera,
        });
        measurements.iter().map(|m| (m.x, m.y)).collect()
    }

    fn handoff_kind(&mut self, now: f64) {
        let mut detector_inherits: Vec<(usize, VehicleKind)> = Vec::new();
        for (idx, o) in self
            .objects
            .iter()
            .enumerate()
            .filter(|(_, o)| o.evidence.last_radar_t == Some(now) && o.same_track_streak >= 3)
        {
            let Ok(to) = u32::try_from(o.obj_id) else {
                continue;
            };
            let need_mnv3 = self.kinds.confirmed_kind(to).is_none();
            let need_det = o.detector_kind == VehicleKind::Unknown;
            if !need_mnv3 && !need_det {
                continue;
            }
            let mut donors = self.objects.iter().filter(|old| {
                let dt = old.radar_age(now);
                let [x, y, v] = o.last_radar_motion;
                let [old_x, old_y, old_v] = old.last_radar_motion;
                dt > 0.
                    && dt <= 0.25
                    && old.evidence.last_track_id == o.evidence.last_track_id
                    && (x - old_x - old_v * dt).abs() <= 1.
                    && (y - old_y).abs() <= 0.85
                    && (v - old_v).abs() <= 2.
            });
            // The raw radar return stayed continuous across a change of shadow object.
            // Use raw motion here because refreshed lane coordinates can diverge at range.
            if let Some(old) = donors.next().filter(|_| donors.next().is_none()) {
                if need_mnv3 {
                    if let Ok(from) = u32::try_from(old.obj_id) {
                        self.kinds.inherit_confirmed(from, to);
                    }
                }
                if need_det
                    && matches!(
                        old.detector_kind,
                        VehicleKind::Motorcycle | VehicleKind::Pedestrian
                    )
                {
                    detector_inherits.push((idx, old.detector_kind));
                }
            }
        }
        for (idx, kind) in detector_inherits {
            self.objects[idx].detector_kind = kind;
        }
    }

    pub fn lead(
        &mut self,
        now: f64,
        speed: f64,
        lead: Option<(f64, DisplayLead)>,
        frame: &RoadFrame,
    ) -> Option<u64> {
        let (stamp, lead) = lead.filter(|(t, l)| {
            (0. ..=0.18).contains(&(now - *t)) && (0.60..=1.).contains(&l.model_prob)
        })?;
        let (x, y, v) = lead.motion;
        // Reject oncoming lead (v_abs < -0.9 m/s) across all lanes.
        if v + speed < -0.9 {
            return None;
        }
        let (s, d) = frame.project(x, -y);
        let ids_match = |o: &TrackedObject| {
            lead.measured_track
                .map(u64::from)
                .is_some_and(|id| o.evidence.last_track_id == Some(id))
        };
        // Compare independent sensors in ego coordinates before consulting the model path.
        let strong = self.objects.iter().position(|o| {
            let [rx, ry, rv] = o.last_radar_motion;
            lead.model_prob >= 0.75
                && ids_match(o)
                && o.evidence.last_radar_t == Some(now)
                && (0. ..=100.).contains(&rx)
                && (rx - x).abs() <= 2.5
                && (ry + y).abs() <= 1.8
                && (rv - v).abs() <= 3.
                && rv + speed >= -0.9
        });
        let matched = strong.or_else(|| {
            self.objects
                .iter()
                .enumerate()
                .filter(|(_, o)| {
                    o.s > 0.
                        && o.v_s + speed >= -0.9
                        && frame.lane_u(o.s, o.d).abs() < if ids_match(o) { 0.82 } else { 0.7 }
                        && (o.s - s).abs() <= if ids_match(o) { 4. } else { 2.0 }
                        && (o.d - d).abs() <= 1.8
                        && (o.v_s - v).abs() <= 3.
                })
                .min_by(|(_, a), (_, b)| {
                    let cost = |o: &TrackedObject| {
                        (o.s - s).abs() + (o.d - d).abs() - 2. * f64::from(ids_match(o))
                    };
                    cost(a).total_cmp(&cost(b))
                })
                .map(|(i, _)| i)
        });
        if let Some(i) = matched {
            let o = &mut self.objects[i];
            // Inward Cut-in one-way FF latch (Scenario 7: only for adjacent-lane vehicles entering
            // our lane; prevents FF<->LF ping-pong at prob=0.60..0.74 without holding departing FF).
            let u = frame.lane_u(o.s, o.d);
            if o.lane != 0 && u * o.v_d < -0.15 && u.abs() <= 0.65 {
                o.cut_in_latch = true;
                o.lane = 0;
            }
            if lead.model_prob >= 0.65 && o.last_lead_sample != Some(stamp) {
                o.support(0.65 * lead.model_prob);
                o.evidence.last_lead_t = Some(now);
                o.last_lead_sample = Some(stamp);
            }
        }
        strong.map(|i| self.objects[i].obj_id)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn stationary_front_overlap(
        &mut self,
        now: f64,
        speed: f64,
        frame: &RoadFrame,
        ego: PoseAt,
        primary: Option<u64>,
        previous: [Option<u64>; 5],
        blind: [bool; 2],
    ) {
        // A measured, confirmed primary takes FF before geometric candidates. Its current
        // radar measurement also prevents the lifecycle decay used for unobserved objects.
        let front = primary.filter(|_| speed <= 1.5).and_then(|id| {
            self.objects.iter().find(|o| {
                o.obj_id == id && o.is_confirmed() && !o.in_rear_zone
                    && o.radar_streak >= 3 && o.evidence.last_radar_t == Some(now)
                    && o.var_d <= (LANE_WIDTH * 0.5).powi(2) && o.d.abs() <= 10.
                    && o.v_s.abs() <= 0.8
            }).and_then(|o| {
                let [x, y, _] = o.last_radar_motion;
                (1. ..=10.).contains(&x).then_some((id, x, y, o.v_s))
            })
        });
        for o in &mut self.objects {
            if o.in_rear_zone || o.vulnerable() || blind[usize::from(o.lane_u > 0.)] {
                o.front_overlap = None;
                continue;
            }
            // A current independent return restores display without losing the history
            // needed to compare the next camera frame.
            if let Some(pair) = &mut o.front_overlap {
                if o.evidence.last_radar_t == Some(now) {
                    pair.suppressed_at = None;
                }
            }
            let pair = front.and_then(|(id, fx, fy, fv)| {
                if o.obj_id == id || !o.is_confirmed() || o.radar_hits == 0
                    || (o.effective_lane.abs() != 1 && !previous[1..3].contains(&Some(o.obj_id)))
                    || o.v_s.abs() > 0.8 || (o.v_s - fv).abs() > 0.4
                {
                    return None;
                }
                let measured = o.last_radar_meas?;
                let (sx, sy) = o.cartesian(frame);
                if !(1. ..=18.5).contains(&sx) || !overlap_geometry((fx, fy), (sx, sy)) {
                    return None;
                }
                let prior = o.front_overlap.filter(|pair| pair.front_id == id);
                Some(FrontOverlap {
                    front_id: id,
                    front_world: ego.to_world(fx, -fy),
                    // A camera-only position update must not move the reference
                    // used to decide whether another camera box is independent.
                    side_world: (measured.world_x, measured.world_y),
                    shared_at: prior.and_then(|pair| pair.shared_at),
                    separate_at: prior.and_then(|pair| pair.separate_at),
                    suppressed_at: o.front_overlap.and_then(|pair| pair.suppressed_at),
                    active: true,
                })
            });
            if let Some(pair) = pair {
                o.front_overlap = Some(pair);
                suppress_side_overlap(o, now);
            } else if let Some(pair) = o.front_overlap.as_mut().filter(|pair| pair.suppressed_at.is_some()) {
                pair.active = false;
            } else {
                o.front_overlap = None;
            }
        }
    }

    fn overlap_camera_expired(&self, id: i64) -> bool {
        self.expired_overlaps.iter().any(|&(_, expired)| expired == id as u64)
    }

    pub fn filter_overlap_snapshot(&mut self, now: f64) {
        let mut hidden = [0_u64; MAX_OBJECTS];
        let mut count = 0;
        for o in &self.objects {
            if o.side_suppressed() && o.evidence.last_radar_t != Some(now) {
                hidden[count] = o.obj_id;
                count += 1;
            }
        }
        if count == 0 {
            return;
        }
        // IDs are monotonic in the tracker, and the current snapshot is still private to this tick.
        if let Some(snap) = self.camera_history.back_mut()
            .filter(|snap| snap.stamp_ns == (now * 1e9).round() as u64)
        {
            snap.tracks.retain(|entry| hidden[..count].binary_search(&(entry.track.id as u64)).is_err());
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn vision(
        &mut self,
        now: f64,
        speed: f64,
        frame: &RoadFrame,
        ego: PoseAt,
        capture: PoseAt,
        obs: VisionObservation,
        x: f64,
        y: f64,
        inside_outer_line: impl Fn(f64, f64, f64) -> bool,
        outside_stationary_boundary: impl Fn(f64, f64, f64) -> bool,
        inner_lane_prob: impl Fn(f64) -> Option<f32>,
        lane_change_active: bool,
    ) {
        if !(0.3..=1.).contains(&obs.confidence) {
            return;
        }
        let (s, d) = frame.project(x, y);
        let age = now - obs.time;
        let trusted_inner_lane = |u| {
            !lane_change_active
                && inner_lane_prob(u).is_some_and(|p| p >= STATIONARY_INNER_LANE_MIN_PROB)
        };
        let oncoming_rays = &self.oncoming_rays;
        let obj_stationary_ground = |o: &TrackedObject, ox: f64, oy: f64| -> bool {
            if o.radar_hits == 0 {
                return false;
            }
            let cos_theta = ox.max(0.0) / ox.hypot(oy).max(0.5);
            (o.v_s + speed * cos_theta).abs() <= 0.8 + 1e-9
        };
        let obj_masked_by_oncoming = |o: &TrackedObject, ox: f64, oy: f64| -> bool {
            if oncoming_rays.is_empty()
                || !obj_stationary_ground(o, ox, oy)
                || !outside_stationary_boundary(o.lane_u, ox, oy)
            {
                return false;
            }
            let (cwx, cwy) = ego.to_world(ox, -oy);
            let (cx, cy_left) = capture.to_ego(cwx, cwy);
            wide_obs_oncoming_masked(oncoming_rays, obs.time, capture, obs.x, obs.y, cx, -cy_left)
        };
        let mut shared = [false; MAX_OBJECTS];
        if obs.position && obs.confidence >= 0.48 && obs.time >= capture.t - 1e-6 {
            for (idx, o) in self.objects.iter_mut().enumerate() {
                let Some(pair) = o.front_overlap else { continue };
                let evidence = if obs.kind == VehicleKind::Motorcycle {
                    let (_, side) = overlap_tracks(pair, capture);
                    if ground_overlap_gate((obs.x, obs.y), &side, 0.7..=1.4, 0.55) {
                        OverlapCamera::Separate
                    } else {
                        OverlapCamera::None
                    }
                } else {
                    ground_overlap_camera(pair, capture, obs.x, obs.y)
                };
                let (ox, oy) = o.cartesian(frame);
                if evidence != OverlapCamera::None && !obj_masked_by_oncoming(o, ox, oy) {
                    record_overlap_camera(o, now, obs.time, evidence);
                    // Keep a shared box from pulling a stale track off its own bearing
                    // before the separate box from this capture can be associated.
                    shared[idx] = evidence == OverlapCamera::Shared && o.radar_age(now) > 0.12;
                }
            }
        }
        if age > 0.5 {
            // Slow camera frames can confirm a stopped vehicle that radar still sees
            // or sustain a confirmed zero-Doppler stopped vehicle (s <= 18 m).
            if !obs.position || obs.confidence < 0.48 || speed > 3. {
                return;
            }
            let vision_range = x + CAM2B;
            if vision_range <= CAM2B {
                return;
            }
            let mut best: Option<(usize, f64, f64, f64, f64)> = None;
            for (idx, o) in self.objects.iter_mut().enumerate() {
                let (rx, ry) = o.cartesian(frame);
                let (wx, wy) = ego.to_world(rx, -ry);
                if shared[idx] || o.side_suppressed() || !o.supports_stationary_vision(now, speed, wx, wy) {
                    continue;
                }
                let radar_range = rx + CAM2B;
                // Flat-road range inferred from a box bottom is noisy. Bearing
                // constrains the match without letting a close box label a distant echo.
                let ratio = vision_range / radar_range;
                let lateral_error = (y / ratio - ry).abs();
                if !((0.55..=1.6).contains(&ratio) && lateral_error <= 0.75) {
                    continue;
                }
                if obj_masked_by_oncoming(o, rx, ry) {
                    if !o.is_confirmed() {
                        o.stationary_vision_cand = None;
                    }
                    continue;
                }
                if (!o.is_confirmed() || !o.moved) && !(0.70 - 1e-9..=1.40 + 1e-9).contains(&ratio) {
                    continue;
                }
                let cost = lateral_error + ratio.ln().abs();
                if best.is_none_or(|(_, best_cost, _, _, _)| cost < best_cost) {
                    best = Some((idx, cost, ratio, wx, wy));
                }
            }
            if let Some((idx, _, ratio, wx, wy)) = best {
                let o = &mut self.objects[idx];
                if obs.kind != VehicleKind::Unknown
                    && o.evidence.last_kind_t.is_none_or(|t| obs.time > t)
                {
                    o.vote(obs.kind, obs.confidence);
                    o.evidence.last_kind_t = Some(obs.time);
                }
                if o.is_confirmed() && speed <= 1.5 && o.v_s.abs() <= 0.8 && o.s <= 18. {
                    if o.evidence.last_vision_t.is_none_or(|last| obs.time > last) {
                        o.evidence.last_vision_t = Some(obs.time);
                        o.last_vision_conf = obs.confidence;
                        o.support(1.25 * obs.confidence);
                    }
                }
                if (0.70 - 1e-9..=1.40 + 1e-9).contains(&ratio) {
                    let (ox, oy) = o.cartesian(frame);
                    let max_gap = stationary_capture_gap(o, || {
                        !outside_stationary_boundary(o.lane_u, ox, oy)
                    });
                    update_stationary_vision(o, obs, wx, wy, true, false, max_gap, &inside_outer_line);
                }
            }
            return;
        }
        let match_cost = |o: &TrackedObject| {
            // Warp the static ground contact with ego pose, then let association account for
            // the object's own travel since capture. Camera range is noticeably noisier than radar.
            let ds = (o.s - s - (o.v_s + speed) * age).abs();
            let dd = (o.d - d).abs();
            let range_gate = (1.6 + 0.12 * s.abs()).min(5.);
            // Motorcycles (0.8 m width) use a tighter lateral gate so lane-splitting bikes stay
            // separate from neighboring passenger cars.
            let lat_gate = if obs.kind == VehicleKind::Motorcycle
                || o.detector_kind == VehicleKind::Motorcycle
            {
                0.85
            } else {
                1.3
            };
            (ds <= range_gate && dd < lat_gate).then_some(ds / range_gate + dd / lat_gate)
        };
        let mut masked_any = false;
        let mut depth_rejected_any = false;
        let mut matched_idx: Option<(usize, f64)> = None;
        for (idx, o) in self.objects.iter_mut().enumerate() {
            if shared[idx] || o.side_suppressed() {
                continue;
            }
            let Some(cost) = match_cost(o) else {
                continue;
            };
            let (ox, oy) = o.cartesian(frame);
            if obj_masked_by_oncoming(o, ox, oy) {
                masked_any = true;
                if !o.is_confirmed() {
                    o.stationary_vision_cand = None;
                }
                continue;
            }
            if obs.position && obj_stationary_ground(o, ox, oy) && !o.moved {
                let ratio = (x + CAM2B) / (ox + CAM2B).max(0.5);
                if !(0.70 - 1e-9..=1.40 + 1e-9).contains(&ratio) {
                    depth_rejected_any = true;
                    continue;
                }
            }
            if matched_idx.is_none_or(|(_, best)| cost < best) {
                matched_idx = Some((idx, cost));
            }
        }
        let u = frame.lane_u(s, d);
        let obj_idx = match matched_idx {
            Some((idx, _)) => Some(idx),
            None if !shared[..self.objects.len()].contains(&true) && ((!masked_any && !depth_rejected_any) || obs.kind == VehicleKind::Motorcycle)
                && obs.position
                && (0. ..=6.).contains(&s)
                && (0.5..=1.55).contains(&u.abs())
                // SideL/SideR capture + MNN inference + 20 Hz radar tick wait is ~202-258 ms on device.
                && age <= 0.35
                && inside_outer_line(u, x, y)
                // Block no-lane stopped wide-only sidewalk false positives (Scenario 6 / 48a--3).
                && (speed > 1.5 || inner_lane_prob(u).is_none_or(|p| p >= 0.50)) =>
            {
                // While driving (> 3 m/s), a blind-spot side detection is assumed co-moving (v_s = 0)
                // rather than stationary (-speed) so it stays inside the association gate until the next wide frame.
                let initial_v_s = if speed > 3. { 0. } else { -speed };
                if self.create(s, d, initial_v_s, u).is_some() {
                    Some(self.objects.len() - 1)
                } else {
                    None
                }
            }
            None => None,
        };
        if let Some(idx) = obj_idx {
            let o = &mut self.objects[idx];
            let (ox, oy) = o.cartesian(frame);
            let stationary_radar = obj_stationary_ground(o, ox, oy) && !o.moved;
            let ratio = (x + CAM2B) / (ox + CAM2B).max(0.5);
            let depth_ok = (0.70 - 1e-9..=1.40 + 1e-9).contains(&ratio);
            if obs.kind != VehicleKind::Unknown
                && o.evidence.last_kind_t.is_none_or(|t| obs.time > t)
            {
                o.vote(obs.kind, obs.confidence);
                o.evidence.last_kind_t = Some(obs.time);
            }
            if obs.position && o.evidence.last_vision_t.is_none_or(|last| obs.time > last) {
                let (prev_t, prev_s) = o.prev_vision_obs;
                let dt_vis = obs.time - prev_t;
                let (wx, wy) = ego.to_world(ox, -oy);
                o.evidence.last_vision_t = Some(obs.time);
                o.last_vision_conf = obs.confidence;
                o.vision_hits += 1;
                if o.vision_hits >= 2 && o.detector_kind == VehicleKind::Pedestrian {
                    o.detector_kind = VehicleKind::Unknown;
                    o.ped_hits = 0;
                }
                o.support(1.25 * obs.confidence);
                if o.radar_hits == 0 && !o.is_confirmed() {
                    if obs.side_camera.is_some()
                        && obs.confidence >= 0.45
                        && speed <= NEAR_SIDE_MAX_SPEED_MPS
                        && (0.0..=6.5).contains(&o.s)
                        && (0.5..=1.55).contains(&o.lane_u.abs())
                        && !masked_any
                        && !depth_rejected_any
                        && trusted_inner_lane(o.lane_u)
                        && !outside_stationary_boundary(o.lane_u, ox, oy)
                        && inside_outer_line(o.lane_u, ox, oy)
                    {
                        if dt_vis > NEAR_SIDE_VISION_WINDOW_S + 1e-9 {
                            o.near_vision_confidence = [0.; 2];
                        }
                        let [first, second] = o.near_vision_confidence;
                        if first > 0.
                            && o.s >= 1.0
                            && speed >= NEAR_SIDE_APPROACH_SPEED_MPS
                            && f64::from(first + second) + obs.confidence >= 1.5
                        {
                            o.existence_log_odds = o.existence_log_odds.max(SIDE_CONFIRM);
                        }
                        o.near_vision_confidence = [second, obs.confidence as f32];
                    } else {
                        o.near_vision_confidence = [0.; 2];
                    }
                }
                if obs.confidence >= 0.42
                    && depth_ok
                    && ((speed <= 3. && o.supports_stationary_vision(now, speed, wx, wy))
                        || (stationary_radar && speed <= 8. && o.radar_hits >= 2))
                {
                    let strong_first_frame = !o.is_confirmed()
                        && obs.confidence >= 0.65
                        && obs.side_camera.is_none()
                        && speed <= 3.
                        && o.s >= STATIONARY_FRONT_RANGE_M
                        && (0.78..=1.28).contains(&ratio)
                        && in_adjacent_lane_center(o.lane_u)
                        && o.same_track_streak >= 10
                        && o.evidence.last_radar_t == Some(now)
                        && o.existence_log_odds >= SIDE_CONFIRM
                        && !masked_any
                        && trusted_inner_lane(o.lane_u)
                        && !outside_stationary_boundary(o.lane_u, ox, oy);
                    let clipped_side_followup = obs.confidence < 0.48
                        && obs.side_camera == Some(true)
                        && in_adjacent_lane_center(o.lane_u)
                        && (0.80..=1.25).contains(&ratio)
                        && (o.stationary_vision_cand.is_some()
                            || (o.same_track_streak >= 10 && o.vision_hits >= 3))
                        && !masked_any
                        && trusted_inner_lane(o.lane_u)
                        && !outside_stationary_boundary(o.lane_u, ox, oy);
                    if obs.confidence >= 0.48 || clipped_side_followup {
                        let max_gap = stationary_capture_gap(o, || {
                            !outside_stationary_boundary(o.lane_u, ox, oy)
                        });
                        update_stationary_vision(
                            o,
                            obs,
                            wx,
                            wy,
                            speed <= 3.,
                            strong_first_frame,
                            max_gap,
                            &inside_outer_line,
                        );
                    }
                }
                if o.evidence.last_radar_t.is_none_or(|t| now - t > 0.12) && s <= 15. {
                    let s_obs = s + speed * age;
                    let innovation = s_obs + o.v_s * age - o.s;
                    if (0.12..=1.2).contains(&dt_vis) {
                        // Decoupled velocity LPF from consecutive vision observations avoids
                        // radar-vision bias injection and eliminates alpha-beta oscillation,
                        // while clamping only the per-step delta so normal overtaking v_s is preserved.
                        let v_vis = (s_obs - prev_s) / dt_vis;
                        let mut next_v_s = o.v_s + 0.25 * (v_vis - o.v_s).clamp(-2.5, 2.5);
                        if o.is_confirmed() && (o.v_s + speed) >= ONCOMING_DROP_SPEED_MPS {
                            next_v_s = next_v_s.max(-speed - 0.7);
                        }
                        if o.stationary_clamped && next_v_s < 0.0 {
                            next_v_s = 0.0;
                        }
                        o.v_s = next_v_s;
                    }
                    let delta_s = if o.stationary_clamped && innovation < 0.0 {
                        0.0
                    } else {
                        0.32 * innovation.clamp(-1., 1.)
                    };
                    o.s += delta_s;
                    o.d += 0.32 * (d - o.d).clamp(-0.8, 0.8);
                    // Bayesian measurement variance update prevents 1 Hz vision variance divergence
                    // while keeping a floor (>= 0.60) so radar re-association slack is preserved.
                    o.var_s = (o.var_s * 1.6) / (o.var_s + 1.6);
                    o.var_d = ((o.var_d * 1.8) / (o.var_d + 1.8)).max(0.60);
                }
                o.prev_vision_obs = (obs.time, s + speed * age);
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn lifecycle(
        &mut self,
        now: f64,
        dt: f64,
        speed: f64,
        changing_lanes: bool,
        frame: &RoadFrame,
        ego: PoseAt,
        barrier: &BarrierMap,
        radar: &[(f64, f64)],
        blind: [bool; 2],
        previous_displayed: [Option<u64>; 5],
        primary: Option<u64>,
        same_lane_ahead: impl Fn(&TrackedObject) -> bool,
        outside_road_edge: impl Fn(usize, &TrackedObject) -> bool,
    ) {
        let previous_rear = [previous_displayed[3], previous_displayed[4]];
        let n_objs = self.objects.len();
        for idx in 0..n_objs {
            let (
                obj_id,
                check_raw_id_active,
            ) = {
                let o = &self.objects[idx];
                (
                    o.obj_id,
                    o.kind == VehicleKind::Heavy
                        && !o.in_rear_zone
                        && o.radar_fresh
                        && o.evidence.last_radar_t != Some(now)
                        && o.evidence.last_track_id.is_some(),
                )
            };
            let raw_id_absent_in_tick = check_raw_id_active
                && self.objects[idx].evidence.last_track_id.is_some_and(|tid| {
                    self.last_raw_radar_t == Some(now)
                        && !self.raw_radar_ids.contains(&tid)
                        && !self.objects.iter().any(|other| {
                            other.obj_id != obj_id
                                && other.evidence.last_radar_t == Some(now)
                                && other.evidence.last_track_id == Some(tid)
                        })
                });
            let o = &mut self.objects[idx];
            o.just_crossed_origin = false;
            let had_radar_prev_tick = o.radar_fresh;
            o.radar_fresh = o.evidence.last_radar_t == Some(now);
            let cam_win = if o.radar_hits == 0
                && o.vision_hits >= 3
                && o.lane_u.abs() > 0.5
                && (-1. ..=6.5).contains(&o.s)
            {
                if speed <= 3. {
                    2.2
                } else {
                    1.15
                }
            } else {
                0.45
            };
            o.camera_fresh = o.evidence.last_vision_t.is_some_and(|t| now - t <= cam_win);
            let (x, y) = o.cartesian(frame);
            o.lane_u = frame.lane_u(o.s, o.d);
            if o.cut_in_latch && (o.lane_u.abs() > 0.72 || o.s <= 0. || o.lane_u * o.v_d > 0.08) {
                o.cut_in_latch = false;
            }
            // Update filtered lane in Layer 1 (selector consumes immutable &[TrackedObject]).
            o.lane_filtered += 0.24 * (o.lane_u - o.lane_filtered);
            if o.cut_in_latch {
                o.lane = 0;
            } else {
                let lane = f64::from(o.lane);
                if (o.lane_filtered - lane).abs() > 0.59 {
                    o.lane = o.lane_filtered.round().clamp(-3., 3.) as i8;
                }
            }
            let (wx, wy) = ego.to_world(x, -y);
            o.stationary_radar_continuous &=
                speed <= 3. && o.supports_stationary_vision(now, speed, wx, wy);
            let side = o.lane_u.abs() > 0.5;
            // Drop oncoming vehicles across all lanes before promotion or selection.
            if !o.in_rear_zone && (o.v_s + speed) < ONCOMING_DROP_SPEED_MPS {
                o.existence_log_odds = DROP - 1.0;
                continue;
            }
            let has_lead =
                o.evidence.last_lead_t.is_some_and(|t| now - t <= 0.16) && o.lane_u.abs() <= 0.82;
            let confirm_thresh = if side && !has_lead {
                SIDE_CONFIRM
            } else {
                CONFIRM
            };
            // Stage 2/3: Tentative -> Confirmed one-way promotion latch (never demotes Confirmed).
            if !o.is_confirmed()
                && o.existence_log_odds >= confirm_thresh
                && (o.radar_hits >= 3 || o.vision_hits >= 3 || o.stationary_vision_confirmed)
                && (o.v_s + speed) >= ONCOMING_DROP_SPEED_MPS
            {
                let far_band = side && !o.in_rear_zone && o.s > 50.0;
                let far_ok = !far_band
                    || (o.moved
                        && o.range_consistent
                        && o.verified_travel >= 3.0
                        && (o.v_s + speed) >= 3.0);
                let cos_theta = x.max(0.) / x.hypot(y).max(0.5);
                let oblique_margin = (speed * (1. - cos_theta)).min(4.0);
                let stationary = speed > 5.0
                    && ((o.v_s + speed * cos_theta).abs() < 1.8
                        || (o.v_s + speed) < 1.5 + oblique_margin);
                let side_idx = usize::from(o.lane_u > 0.0);
                let outside_edge = side && outside_road_edge(side_idx, o);
                let stationary_ground = (o.v_s + speed * cos_theta).abs() <= 0.8 + 1e-9;
                let w4_parked = speed > 5.0
                    && !o.moved
                    && ((o.v_s + speed * cos_theta).abs() < 1.8 || (o.v_s + speed).abs() < 1.2)
                    && (speed > 8.0
                        || (!o.stationary_vision_confirmed
                            && (stationary_ground || o.vision_hits == 0 || o.last_vision_conf < 0.48)
                            && o.front_box_t.is_none_or(|t| now - t > 1.5)));
                let vision_confirmed_queue = (3.0..=8.0).contains(&speed)
                    && !outside_edge
                    && (o.stationary_vision_confirmed
                        || (!stationary_ground
                            && o.vision_hits >= 1
                            && o.last_vision_conf >= 0.48
                            && o.radar_hits >= 2)
                        || (o.front_box_t.is_some_and(|t| now - t <= 1.5) && o.radar_hits >= 3))
                    && (0.0..=35.0).contains(&o.s)
                    && o.lane_u.abs() <= 1.35;
                let moving_ok = o.moved
                    && (o.range_consistent || o.same_track_streak >= 15)
                    && (speed <= 5.0 || (o.v_s + speed) >= 1.5 || o.verified_travel >= 3.0);
                let low_speed_motion = speed <= 5.0 && o.motion_hits >= 3;
                let near_cam_only =
                    o.radar_hits == 0 && o.vision_hits >= 3 && side && (0.0..=6.5).contains(&o.s);
                let ff_motion_ok = !side
                    && (!stationary || o.verified_travel >= 3.0)
                    && (o.motion_hits >= 3 || o.vision_hits >= 3);
                let vision_moving_ok = o.camera_fresh
                    && o.last_vision_conf >= 0.48
                    && !outside_edge
                    && if speed <= 5.0 {
                        o.moved || o.motion_hits >= 3 || o.verified_travel >= 3.0
                    } else {
                        !stationary || o.verified_travel >= 3.0
                    };
                if far_ok
                    && !w4_parked
                    && (has_lead
                        || ff_motion_ok
                        || vision_moving_ok
                        || o.stationary_vision_confirmed
                        || vision_confirmed_queue
                        || moving_ok
                        || low_speed_motion
                        || near_cam_only)
                {
                    o.state = TrackState::Confirmed;
                }
            }

            // Compute effective_lane in Layer 1 (including Cut-in latch, outward FF departure,
            // lateral bounds, far-band > 50 m motion check, road-edge boundary, and curve same-lane).
            let ff_incumbent = previous_displayed[0] == Some(o.obj_id);
            let eff = if primary == Some(o.obj_id) || o.cut_in_latch {
                0
            } else if has_lead || (ff_incumbent && changing_lanes && o.lane_filtered.abs() <= 0.95)
            {
                0
            } else {
                o.lane
            };
            o.effective_lane = eff;

            // Stage 2: 0 m origin crossing & unified virtual rear simulation (s > 0 -> 0 -> s < 0).
            if !o.in_rear_zone {
                let fresh_for_crossing = o.radar_age(now) <= 0.50
                    || o.evidence.last_vision_t.is_some_and(|t| now - t <= 0.50);
                let rear_side_idx = usize::from(o.lane_u > 0.0);
                // A car drawn in this side's front slot moves on to the rear slot however old its last
                // measurement is: the radar loses a side car within about 2 m, before it reaches 0 m.
                let drawn_front = previous_displayed[1 + rear_side_idx] == Some(o.obj_id);
                let near_confirmed = drawn_front
                    || (now <= o.handoff_until || o.vision_hits >= 1) && fresh_for_crossing;
                let stationary_outside_edge = !o.moved && outside_road_edge(rear_side_idx, o);
                let normal_origin_crossing = o.is_confirmed()
                    && near_confirmed
                    && side
                    && !stationary_outside_edge
                    && !o.stationary_clamped
                    && o.s <= 0.0
                    && o.v_s < -0.25;
                let expected_side_lane = if rear_side_idx == 0 { -1 } else { 1 };
                let early_heavy_handover = o.is_confirmed()
                    && drawn_front
                    && side
                    && o.effective_lane == expected_side_lane
                    && !stationary_outside_edge
                    && !o.stationary_clamped
                    && o.kind == VehicleKind::Heavy
                    && had_radar_prev_tick
                    && !o.radar_fresh
                    && o.side_reflection.is_none_or(|(t, _)| t != now)
                    && raw_id_absent_in_tick
                    && o.last_radar_meas.is_some_and(|last| {
                        last.s > 0.0 && last.s <= 3.5 + 1e-6 && last.v_rel < -2.0 - 1e-6
                    });
                if normal_origin_crossing || early_heavy_handover {
                    o.in_rear_zone = true;
                    o.rear = true;
                    o.just_crossed_origin = true;
                    o.s = 0.0;
                    o.projection_remainder = (0.0, 0.0);
                    o.virtual_rear_until = now + REAR_NO_BSD_MAX_S;
                    o.bsd_touched = false;
                }
            } else if o.s > 0.35 {
                // Re-overtaking forward past +0.35 m exits the rear zone.
                o.in_rear_zone = false;
                o.rear = false;
                o.virtual_rear_until = f64::NEG_INFINITY;
                o.bsd_touched = false;
            } else {
                let bsd_side = usize::from(o.lane_u > 0.0);
                let limit = o.rear_exit_limit();
                if !o.bsd_touched && !o.moved && outside_road_edge(bsd_side, o) {
                    o.existence_log_odds = DROP - 1.0;
                    continue;
                }
                if blind[bsd_side] {
                    o.bsd_touched = true;
                    o.evidence.last_bsd_t = Some(now);
                    o.virtual_rear_until = now + 3.0;
                    let error = -10.0 - o.s;
                    let step = error * (1.0 - (-dt / 0.6).exp());
                    o.s = if error.abs() <= 0.05 {
                        -10.0
                    } else {
                        o.s + step.clamp(-6.0 * dt, 6.0 * dt)
                    };
                    o.support(-0.30 * dt);
                } else if now > o.virtual_rear_until || o.s <= limit {
                    o.existence_log_odds = DROP - 1.0;
                    continue;
                } else {
                    o.s = (o.s + o.v_s * dt).max(limit);
                    o.support(-0.45 * dt);
                }
                o.var_d = o.var_d.min(1.5);
                continue;
            }

            if let Some(pair) = o.front_overlap {
                if o.in_rear_zone || o.vulnerable() || blind[usize::from(o.lane_u > 0.)] {
                    o.front_overlap = None;
                } else if let Some(since) = pair.suppressed_at {
                    if now - since >= FRONT_OVERLAP_RECOVERY_S - 1e-9 {
                        o.existence_log_odds = DROP - 1.0;
                        // A delayed result can still refer to the old snapshot. Ignore
                        // its retired ID until every such snapshot has aged out.
                        self.expired_overlaps.push_back(((now * 1e9).round() as u64, o.obj_id));
                    } else {
                        let decay = if pair.active { 0.35 } else if o.s >= 6. { 22. } else { 12. };
                        // Remain eligible for a genuinely independent return until the timeout.
                        o.existence_log_odds = (o.existence_log_odds - decay * dt).max(0.);
                    }
                    continue;
                }
            }
            let near_side = side && (-1. ..=6.5).contains(&o.s);
            let stopped_cam_only = speed <= 3. && o.radar_hits == 0 && o.vision_hits >= 3;
            let vision_window = if near_side {
                if stopped_cam_only {
                    1.1
                } else if (NEAR_SIDE_APPROACH_SPEED_MPS..=NEAR_SIDE_MAX_SPEED_MPS).contains(&speed)
                    && o.radar_hits == 0
                    && o.near_vision_confidence[1] > 0.
                {
                    NEAR_SIDE_VISION_WINDOW_S
                } else {
                    0.55
                }
            } else {
                0.12
            };
            let zero_doppler_hold = speed <= 1.5
                && o.v_s.abs() <= 0.8
                && o.is_confirmed()
                && (0.0..=18.5).contains(&o.s);
            let pending_stationary_hold = o.pending_stationary_hold(now, speed, wx, wy);
            if zero_doppler_hold || pending_stationary_hold {
                o.var_d = o.var_d.min(1.5);
            }
            let observed = o.evidence.last_radar_t == Some(now)
                || o.evidence.last_lead_t == Some(now)
                || o.evidence.last_vision_t.is_some_and(|t| now - t <= vision_window);
            if observed {
                continue;
            }
            let in_bsd = side && (-8. ..=0.).contains(&o.s);
            let bsd = in_bsd && blind[usize::from(o.lane_u > 0.)];
            let occluded = x > 6.
                && radar.iter().any(|&(near_x, near_y)| {
                    let fraction = near_x / x;
                    near_x >= 3.
                        && near_x + 2. < x
                        && (y * fraction - near_y).abs() <= 0.9 - 0.7 * fraction
                });
            let visible = (6. ..=super::selector::SIDE_FRONT_LIMIT).contains(&o.s)
                && y.abs() < 1. + x * 0.55
                && !occluded;
            // A current return at the predicted location consumed by another object
            // is stronger negative evidence than the absence of a return in a blind zone.
            let replaced = radar
                .iter()
                .any(|&(rx, ry)| (x - rx).abs() < 0.65 && (y - ry).abs() < 0.55);
            let near_side_hold = if stopped_cam_only { 2.4 } else { 1.15 };
            let decay = if replaced {
                30.
            } else if zero_doppler_hold || pending_stationary_hold {
                // Zero-Doppler stationary hold (vRel ~ 0) or pending 2-frame stationary candidate
                // (up to 2.2 s): replace harsh 22/s visible decay with gentle 0.35/s retention.
                0.35
            } else if visible {
                22.
            } else if side
                && o.rear_coast(
                    now,
                    previous_rear[usize::from(o.lane_u > 0.)] == Some(o.obj_id),
                    blind[usize::from(o.lane_u > 0.)],
                )
            {
                1.5
            } else if bsd {
                o.evidence.last_bsd_t = Some(now);
                if now <= o.handoff_until {
                    0.30
                } else {
                    8.
                }
            } else if now <= o.handoff_until && o.s < 6. {
                3.2
            } else if occluded {
                8.
            } else if near_side
                && o.evidence
                    .last_vision_t
                    .is_some_and(|t| now - t <= near_side_hold)
            {
                // Bridge 2 Hz (500 ms total / 1.0 s per-side) cruise wide cadence and stopped side cadence.
                0.5
            } else {
                12.
            };
            o.support(-decay * dt);
        }
        self.objects.retain(|o| {
            let min_log_odds = if o.is_confirmed() && !o.in_rear_zone {
                0.0
            } else {
                DROP
            };
            o.existence_log_odds >= min_log_odds
                && o.var_d <= (LANE_WIDTH * 0.5).powi(2)
                && (-23. ..=155.).contains(&o.s)
                && o.d.abs() <= 10.
        });
        // Second pass on surviving objects: determine FF winner so displaced outward-departing
        // FF vehicles immediately hand off to LF/RF, then apply side bounds / road-edge / curve checks.
        let ff_winner = primary.or_else(|| {
            self.objects
                .iter()
                .filter(|o| {
                    o.is_confirmed()
                        && !o.side_suppressed()
                        && !o.in_rear_zone
                        && o.effective_lane == 0
                        && (0.0..=100.0).contains(&o.s)
                })
                .min_by(|a, b| {
                    let cost = |o: &TrackedObject| {
                        o.s - if previous_displayed[0] == Some(o.obj_id) {
                            0.8
                        } else {
                            0.0
                        }
                    };
                    cost(a).total_cmp(&cost(b))
                })
                .map(|o| o.obj_id)
        });
        let side_limit = selector::dynamic_side_limit(frame);
        let mut grace = [None; 2];
        for o in &mut self.objects {
            let previous_misses = std::mem::take(&mut o.side_front_misses);
            let mut eff = o.effective_lane;
            let displaced_ff = ff_winner.is_some_and(|wid| wid != o.obj_id);
            let side_idx = usize::from(o.lane_u > 0.0);
            let camera_supported = o.camera_fresh || o.kind != VehicleKind::Unknown;
            let narrow_corridor = !camera_supported
                && !changing_lanes
                && o.s > 0.0
                && barrier.supports_narrow_corridor(side_idx, o.s);
            let ff_handoff = o.last_ff_t.is_some_and(|t| now - t <= 1.8)
                && (0.30..0.85).contains(&o.lane_u.abs())
                && o.lane_u * o.v_d >= -0.08;
            let past_marking_displaced = (0.50..0.85).contains(&o.lane_u.abs())
                && (o.last_ff_t.is_some() || o.s <= FAR_RADAR_ONLY_M || !narrow_corridor);
            if eff == 0
                && !o.in_rear_zone
                && !o.cut_in_latch
                && displaced_ff
                && (ff_handoff || past_marking_displaced)
            {
                eff = if o.lane_u > 0.0 { 1 } else { -1 };
            }
            if eff.abs() == 1 && !o.in_rear_zone {
                let side_idx = usize::from(eff > 0);
                let was_side = previous_displayed[side_idx + 1] == Some(o.obj_id);
                let far_band = o.s > 50.0;
                let far_ok = !far_band
                    || (o.moved
                        && o.range_consistent
                        && o.verified_travel >= 3.0
                        && (o.v_s + speed) >= 3.0);
                let far_slack = (o.s - 18.0).max(0.0);
                let max_u = if far_band {
                    1.25
                } else {
                    (if was_side { 1.38 } else { 1.32 } + 0.02 * far_slack).min(1.48)
                };
                let max_d = if far_band {
                    4.40
                } else {
                    (if was_side { 4.85 } else { 4.70 } + 0.07 * far_slack).min(5.25)
                };
                let motion_or_fresh_vision = (o.moved && o.verified_travel >= 1.5)
                    || (o.camera_fresh && o.last_vision_conf >= 0.55);
                let outside_barrier = !motion_or_fresh_vision && outside_road_edge(side_idx, o);
                let outside_bounds = o.lane_u.abs() > max_u || o.d.abs() > max_d;
                let narrow_corridor = narrow_corridor
                    && usize::from(o.lane_u > 0.0) == side_idx
                    && barrier.blocks_adjacent_lane(
                        side_idx,
                        o.s,
                        frame.lane_center(o.s, side_idx as f64 - 0.5),
                    );
                let excluded = !far_ok || outside_bounds || outside_barrier || narrow_corridor;
                if excluded {
                    eff *= 2;
                } else if same_lane_ahead(o) {
                    eff = 0;
                }
                // Only bridge a slight lapse by the same adjacent-lane incumbent. Hard road-edge
                // and wall checks, far motion evidence, and a move into FF still apply immediately.
                if was_side
                    && !o.side_suppressed()
                    && o.lane == if side_idx == 0 { -1 } else { 1 }
                    && eff != 0
                    && (outside_bounds || o.s > side_limit)
                    && far_ok
                    && dt <= 0.10
                    && o.s > 0.
                    && o.s <= side_limit + 2.0
                    && o.lane_u.abs() <= max_u + 0.10
                    && o.d.abs() <= max_d + 0.35
                    && !narrow_corridor
                    && !outside_road_edge(side_idx, o)
                    && (!excluded || !same_lane_ahead(o))
                {
                    o.side_front_misses = previous_misses.saturating_add(1);
                    if o.side_front_misses <= selector::SIDE_FRONT_GRACE_TICKS {
                        grace[side_idx] = Some(o.obj_id);
                    }
                }
            }
            o.effective_lane = eff;
        }
        for id in grace.into_iter().flatten() {
            let index = self.objects.iter().position(|o| o.obj_id == id).unwrap();
            let o = &self.objects[index];
            let static_return = (o.v_s + speed).abs() <= (0.06 * speed).max(1.3);
            // Apply the wall model to the estimated position even when the raw return was lost.
            if barrier.absorbs_static_clutter(o.s, o.d, static_return, o.camera_fresh)
                || barrier.rejects_beyond_or_mirror(o.s, o.d, o.v_s, o.camera_fresh, &self.objects)
            {
                self.objects[index].side_front_misses = u8::MAX;
            }
        }
        self.kinds
            .retain(|vid| self.objects.iter().any(|o| o.obj_id == u64::from(vid)));
        for o in &mut self.objects {
            o.kind = match u32::try_from(o.obj_id)
                .ok()
                .and_then(|id| self.kinds.confirmed_kind(id))
            {
                Some(KIND_CAR) => VehicleKind::Car,
                Some(_) => VehicleKind::Heavy,
                None => o.detector_kind,
            };
        }
    }
}

// The same raw track can jump from the near end of a long vehicle to a point
// farther ahead while we are overtaking it. Reserve that return while its own
// motion remains continuous, so it cannot start a second object behind the first.
fn follows_side_reflection(o: &TrackedObject, m: Measurement, now: f64) -> bool {
    o.evidence.last_track_id == Some(m.id)
        && (0.0..=9.0).contains(&m.s)
        && m.s - o.s <= SAME_TRUCK_LON_M
        && o.radar_age(now) <= SIDE_REFLECTION_MAX_RADAR_AGE_S
        && o.side_reflection.is_some_and(|(time, [x, y, v])| {
            let dt = now - time;
            dt <= 0.25
                && (m.x - x - v * dt).abs() <= 2.0
                && (m.y - y).abs() <= 1.15
                && (m.speed - v).abs() <= 3.0
        })
}

fn starts_side_reflection(o: &TrackedObject, m: Measurement, now: f64) -> bool {
    let [_, y, _] = o.last_radar_motion;
    let heavy = o.kind == VehicleKind::Heavy;
    let separation = m.s - o.s;
    let crossing = o.just_crossed_origin
        && (heavy || o.v_s < -1.5 && o.radar_age(now) <= 0.5 && separation <= SAME_CAR_LON_M);
    let approaching = heavy && !o.in_rear_zone
        && (0.0..=3.5).contains(&o.s) && o.radar_age(now) <= 0.35;
    let continuous_near_origin = (-2.0..=3.5).contains(&o.s)
        && o.v_s < -1.5 && is_recent_body_reflection(o, m, now);
    o.is_confirmed()
        && o.evidence.last_track_id == Some(m.id)
        && o.lane.abs() == 1
        && o.radar_age(now) <= SIDE_REFLECTION_MAX_RADAR_AGE_S
        && (crossing || approaching || continuous_near_origin)
        && o.v_s < -0.25
        && (0.0..=9.0).contains(&m.s)
        && (1.5..=SAME_TRUCK_LON_M).contains(&separation)
        && (m.y - y).abs() <= 1.15
        && (m.speed - o.v_s).abs() <= 2.5
}

fn is_recent_body_reflection(o: &TrackedObject, m: Measurement, now: f64) -> bool {
    let age = o.radar_age(now);
    let [x, y, v] = o.last_radar_motion;
    let jump = (m.x - x - v * age).abs();
    let length = if o.kind == VehicleKind::Heavy {
        SAME_TRUCK_LON_M
    } else {
        SAME_CAR_LON_M
    };
    o.is_confirmed()
        && o.evidence.last_track_id == Some(m.id)
        && o.same_track_streak >= 3
        && age > 0.0 && age <= 0.15
        && (2.8..=length).contains(&jump)
        && (m.y - y).abs() <= 1.15
        && (m.speed - v).abs() <= 2.5
}

fn front_box_oncoming_masked(
    oncoming_rays: &VecDeque<OncomingRay>,
    capture_t: f64,
    capture_pose: PoseAt,
    camera: &FrontCam,
    entry: &CameraTrackEntry,
    bbox: &[f64; 4],
) -> bool {
    if !(entry.has_radar_history
        && entry.v_ground.abs() <= 0.8 + 1e-9
        && entry.outside_boundary)
    {
        return false;
    }
    let [x1, y1, x2, y2] = *bbox;
    let (w, h) = (x2 - x1, y2 - y1);
    let bottom = is_front_bottom_cut(bbox);
    let box_gx = (!bottom)
        .then(|| camera.ground_from_pixel(0.5 * (x1 + x2), y2))
        .flatten()
        .map(|(gx, _)| gx)
        .filter(|&gx| gx > 0.0);
    let cand_x = entry.track.d_rel + CAM2B;
    for ray in oncoming_rays {
        let age = capture_t - ray.time;
        if !(-1e-12..=ONCOMING_RAY_LOOKUP_S + 1e-9).contains(&age) {
            continue;
        }
        let (rx, ry_left) = capture_pose.to_ego(ray.world_x, ray.world_y);
        let ry = -ry_left;
        if rx <= 0.1 || rx < entry.track.d_rel - 1.5 {
            continue;
        }
        let Some((ray_u, ray_v)) = camera.radar_ground(rx, -ry) else {
            continue;
        };
        let ray_x = rx + CAM2B;
        let margin = (0.2 * w).max(8.0) + if ray_x < 12.0 { 0.5 * w } else { 0.0 };
        let horiz_ok = x1 - margin <= ray_u && ray_u <= x2 + margin;
        let vert_ok = y1 - 0.15 * h <= ray_v && (bottom || ray_v <= y2 + (0.45 * h).max(20.0));
        if !(horiz_ok && vert_ok) {
            continue;
        }
        if let Some(gx) = box_gx {
            if cand_x < ray_x {
                let cand_err = (gx / cand_x).ln().abs();
                let ray_err = (gx / ray_x).ln().abs();
                if (0.75..=1.30).contains(&(gx / cand_x)) && cand_err + 0.18 < ray_err {
                    continue;
                }
            }
        }
        return true;
    }
    false
}

fn wide_obs_oncoming_masked(
    oncoming_rays: &VecDeque<OncomingRay>,
    capture_t: f64,
    capture_pose: PoseAt,
    obs_x: f64,
    obs_y: f64,
    cand_x: f64,
    cand_y: f64,
) -> bool {
    let obs_x_cam = (obs_x + CAM2B).max(0.1);
    let obs_range = obs_x_cam.hypot(obs_y).max(0.5);
    let obs_bearing = obs_y.atan2(obs_x_cam);
    let cand_x_cam = (cand_x + CAM2B).max(0.1);
    let cand_range = cand_x_cam.hypot(cand_y).max(0.5);
    for ray in oncoming_rays {
        let age = capture_t - ray.time;
        if !(-1e-12..=ONCOMING_RAY_LOOKUP_S + 1e-9).contains(&age) {
            continue;
        }
        let (rx, ry_left) = capture_pose.to_ego(ray.world_x, ray.world_y);
        let ry = -ry_left;
        if rx <= 0.1 {
            continue;
        }
        let ray_x_cam = rx + CAM2B;
        let ray_range = ray_x_cam.hypot(ry).max(0.5);
        if ray_range < cand_range - 1.5 {
            continue;
        }
        let ray_bearing = ry.atan2(ray_x_cam);
        let ang_tol = 0.65_f64
            .atan2(obs_range.min(ray_range))
            .clamp(0.5_f64.to_radians(), 4.0_f64.to_radians());
        if (obs_bearing - ray_bearing).abs() > ang_tol {
            continue;
        }
        if cand_x_cam < ray_x_cam {
            let cand_err = (obs_x_cam / cand_x_cam).ln().abs();
            let ray_err = (obs_x_cam / ray_x_cam).ln().abs();
            if (0.75..=1.30).contains(&(obs_x_cam / cand_x_cam)) && cand_err + 0.18 < ray_err {
                continue;
            }
        }
        return true;
    }
    false
}

fn stationary_capture_gap(o: &TrackedObject, inside_boundary: impl FnOnce() -> bool) -> f64 {
    let sparse_front = o.s >= STATIONARY_FRONT_RANGE_M
        || o.stationary_vision_cand.is_some_and(|c| c.sparse_front_origin);
    if sparse_front && in_adjacent_lane_center(o.lane_u) && inside_boundary() {
        STATIONARY_CAND_MAX_GAP_S
    } else {
        STATIONARY_CAND_NEAR_GAP_S
    }
}

/// Record one independent depth-consistent stationary vision capture for `o`.
/// Returns `true` iff this capture completes or sustains >= 2 independent captures
/// separated by `0.25..=5.8 s` at a consistent world position and lane.
fn record_stationary_vision_evidence(
    o: &mut TrackedObject,
    obs_t: f64,
    world_x: f64,
    world_y: f64,
    max_gap: f64,
) -> bool {
    let mut next = StationaryVisionCandidate {
        first_t: obs_t,
        last_t: obs_t,
        world_x,
        world_y,
        d: o.d,
        lane: o.lane,
        frames: 1,
        sparse_front_origin: max_gap > STATIONARY_CAND_NEAR_GAP_S
            && o.s >= STATIONARY_FRONT_RANGE_M,
        last_pair_used_sparse_gap: false,
    };
    if let Some(cand) = o.stationary_vision_cand {
        let gap = obs_t - cand.last_t;
        if gap <= 1e-9 {
            return false;
        }
        if gap <= max_gap + 1e-9 && cand.matches(world_x, world_y, o.d, o.lane) {
            if gap < STATIONARY_CAND_MIN_GAP_S - 1e-9 {
                return false;
            }
            next.first_t = cand.first_t;
            next.frames = cand.frames.saturating_add(1);
            next.sparse_front_origin |= cand.sparse_front_origin;
            next.last_pair_used_sparse_gap = gap > STATIONARY_CAND_NEAR_GAP_S + 1e-9;
        }
    }
    o.stationary_vision_cand = Some(next);
    next.frames >= 2
}

fn update_stationary_vision(
    o: &mut TrackedObject,
    obs: VisionObservation,
    world_x: f64,
    world_y: f64,
    promote_now: bool,
    strong_first_frame: bool,
    max_gap: f64,
    inside_outer_line: &impl Fn(f64, f64, f64) -> bool,
) {
    let [rx, ry, _] = o.last_radar_motion;
    let adjacent = inside_outer_line(o.lane_u, rx, ry);
    if !adjacent {
        o.stationary_vision_cand = None;
        return;
    }
    if o.stationary_vision_confirmed {
        let gap = o
            .stationary_vision_t
            .map_or(f64::INFINITY, |t| obs.time - t);
        if gap >= STATIONARY_CAND_MIN_GAP_S - 1e-9 && gap <= STATIONARY_VISION_WINDOW {
            o.stationary_vision_t = Some(obs.time);
            o.stationary_radar_continuous = true;
            if promote_now {
                o.state = TrackState::Confirmed;
                o.existence_log_odds = o.existence_log_odds.max(SIDE_CONFIRM);
            }
        }
        return;
    }
    // The body match may already have counted this capture before the ground-point match.
    let counted_by_body = obs.side_camera.is_none()
        && max_gap > STATIONARY_CAND_NEAR_GAP_S
        && o.front_box_t.is_some_and(|t| (obs.time - t).abs() <= 1e-9)
        && o.stationary_vision_cand.is_some_and(|cand| {
            cand.frames >= 2
                && (obs.time - cand.last_t).abs() <= 1e-9
                && cand.last_pair_used_sparse_gap
                && cand.matches(world_x, world_y, o.d, o.lane)
        });
    if strong_first_frame
        || counted_by_body
        || record_stationary_vision_evidence(o, obs.time, world_x, world_y, max_gap)
    {
        o.stationary_vision_confirmed = true;
        o.stationary_vision_t = Some(obs.time);
        o.stationary_radar_continuous = true;
        if promote_now {
            o.state = TrackState::Confirmed;
            o.existence_log_odds = o.existence_log_odds.max(SIDE_CONFIRM);
        }
    }
}

fn camera_tracks(history: &VecDeque<CameraSnapshot>, capture: u64) -> Option<&CameraSnapshot> {
    let i = history.partition_point(|snap| snap.stamp_ns <= capture);
    [
        i.checked_sub(1).and_then(|j| history.get(j)),
        history.get(i),
    ]
    .into_iter()
    .flatten()
    .min_by_key(|snap| snap.stamp_ns.abs_diff(capture))
    .filter(|snap| snap.stamp_ns.abs_diff(capture) <= CAMERA_MATCH_NS)
}

fn overlap_geometry((fx, fy): (f64, f64), (sx, sy): (f64, f64)) -> bool {
    (-0.20..=3.20).contains(&(sx - fx))
        && (sy - fy).abs() <= 1.30
        && (sy * (fx + CAM2B) / (sx + CAM2B) - fy).abs() <= 0.55
}

fn overlap_tracks(pair: FrontOverlap, capture: PoseAt) -> (Track, Track) {
    let track = |id, (wx, wy)| {
        let (d_rel, y_rel) = capture.to_ego(wx, wy);
        Track { id, d_rel, y_rel, v_rel: 0. }
    };
    (track(pair.front_id as i64, pair.front_world), track(0, pair.side_world))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum OverlapCamera {
    None,
    Shared,
    Separate,
}

// Camera matching may preserve an independently measured track, but a stale
// track cannot take the shared box away from the measured front car.
fn overlap_blocks_camera(
    object: &TrackedObject,
    pair: FrontOverlap,
    now: Option<f64>,
    evidence: OverlapCamera,
) -> bool {
    match evidence {
        OverlapCamera::Separate => false,
        OverlapCamera::Shared if pair.active => {
            object.side_suppressed() || now.is_some_and(|now| object.radar_age(now) > 0.12)
        }
        _ => object.side_suppressed(),
    }
}

fn ground_overlap_gate(
    (x, y): (f64, f64),
    track: &Track,
    range: std::ops::RangeInclusive<f64>,
    lateral: f64,
) -> bool {
    if x <= 0. || track.d_rel <= 0. {
        return false;
    }
    let ratio = (x + CAM2B) / (track.d_rel + CAM2B);
    // Detector ground points are right-positive, Track is left-positive.
    range.contains(&ratio) && (y / ratio + track.y_rel).abs() <= lateral
}

fn ground_overlap_camera(pair: FrontOverlap, capture: PoseAt, x: f64, y: f64) -> OverlapCamera {
    let (front, side) = overlap_tracks(pair, capture);
    let front_fit = ground_overlap_gate((x, y), &front, 0.55..=1.60, 0.75);
    let side_fit = ground_overlap_gate((x, y), &side, 0.55..=1.60, 0.75);
    if front_fit && side_fit {
        OverlapCamera::Shared
    } else if !front_fit && ground_overlap_gate((x, y), &side, 0.70..=1.40, 0.55) {
        OverlapCamera::Separate
    } else {
        OverlapCamera::None
    }
}

fn front_overlap_camera(
    pair: FrontOverlap,
    capture: PoseAt,
    camera: &FrontCam,
    bbox: &[f64; 4],
) -> OverlapCamera {
    let (front, side) = overlap_tracks(pair, capture);
    let gate = |track: &Track| {
        (1. ..=MAX_TALL_M).contains(&front_height(track, bbox))
            && if is_front_bottom_cut(bbox) {
                front_gate(camera, track, bbox).is_some()
            } else {
                front_stationary_gate(camera, track, bbox).is_some()
            }
    };
    let front_fit = gate(&front);
    let front_depth_side_ray = Track {
        d_rel: front.d_rel,
        y_rel: side.y_rel * (front.d_rel + CAM2B) / (side.d_rel + CAM2B),
        ..side
    };
    if front_fit && (front_gate(camera, &side, bbox).is_some() || gate(&front_depth_side_ray)) {
        OverlapCamera::Shared
    } else if !front_fit && gate(&side) {
        OverlapCamera::Separate
    } else {
        OverlapCamera::None
    }
}

fn record_overlap_camera(o: &mut TrackedObject, now: f64, t: f64, evidence: OverlapCamera) {
    if !(-0.10..=FRONT_OVERLAP_VISION_S).contains(&(now - t)) {
        return;
    }
    let Some(pair) = &mut o.front_overlap else { return };
    match evidence {
        OverlapCamera::Shared if pair.active => {
            pair.shared_at = Some(pair.shared_at.map_or(t, |last| last.max(t)));
        }
        OverlapCamera::Separate => {
            pair.separate_at = Some(pair.separate_at.map_or(t, |last| last.max(t)));
            pair.suppressed_at = None;
        }
        _ => return,
    }
    suppress_side_overlap(o, now);
}

fn suppress_side_overlap(o: &mut TrackedObject, now: f64) {
    let radar_age = o.radar_age(now);
    let Some(pair) = &mut o.front_overlap else { return };
    let recent = |t: f64| (-0.10..=FRONT_OVERLAP_VISION_S).contains(&(now - t));
    if pair.active && pair.suppressed_at.is_none() && radar_age >= REUSE_GAP_S - 1e-9
        && pair.shared_at.is_some_and(recent) && !pair.separate_at.is_some_and(recent)
    {
        pair.suppressed_at = Some(now);
        o.stationary_vision_cand = None;
        o.side_front_misses = 0;
    }
}

fn camera_track(o: &TrackedObject, m: Measurement) -> Track {
    Track {
        id: o.obj_id as i64,
        d_rel: m.x,
        y_rel: -m.y,
        v_rel: m.speed,
    }
}

fn update_radar(o: &mut TrackedObject, m: Measurement, now: f64, ego: PoseAt, speed: f64) {
    update_motion(o, m, now, ego, speed);
    o.side_reflection = None;
    let ds = m.s - o.s;
    let dd = m.d - o.d;
    // Huber influence bounds the displacement from a single inconsistent reflection.
    // Measured relative speed, rather than the position residual, drives longitudinal prediction.
    let gain_s = o.var_s / (o.var_s + 0.55);
    // Suppress small stationary innovations while responding to lateral travel.
    let near = ((15. - m.x) / 5.).clamp(0., 1.);
    let movement = ((o.v_d.abs() - 0.22) / 0.55).clamp(0., 1.);
    let response = ((dd.abs() - 0.20) / 0.45)
        .clamp(0., 1.)
        .max(near * movement);
    let gain_d = o.var_d / (o.var_d + 0.32) * (0.40 + 0.60 * response);
    o.s += gain_s * ds.clamp(-0.40, 0.40);
    o.v_s += 0.45 * (m.speed - o.v_s).clamp(-2.6, 2.6);
    // Non-holonomic steering kinematic bound: a vehicle's lateral velocity cannot exceed
    // tan(delta_max) * |v_abs| + sensor floor, preventing stationary reflection crab-walk.
    let v_abs = (o.v_s + speed).abs();
    let standstill_inner_corner = o.is_confirmed()
        && speed < 0.35
        && v_abs < 0.35
        && !m.moving
        && o.lane.abs() == 1
        && m.d * o.d > 0.
        && m.d.abs() < o.d.abs()
        && m.d.abs() < 2.2;
    if standstill_inner_corner {
        o.v_d = 0.;
    } else {
        o.d += gain_d * dd.clamp(-0.62, 0.62);
        let max_v_d = (0.35 * v_abs + 0.05).min(2.7);
        o.v_d = (o.v_d + (0.3 + 0.3 * response) * dd.clamp(-0.8, 0.8)).clamp(-max_v_d, max_v_d);
        o.var_d *= 1. - gain_d * (0.62 / dd.abs()).min(1.);
    }
    o.var_s *= 1. - gain_s * (0.4 / ds.abs()).min(1.);
    let prior = o.evidence.last_radar_t;
    if o.radar_age(now) > 0.2 {
        o.radar_streak = 0;
    }
    o.radar_streak += 1;
    if o.radar_streak == 1 || o.evidence.last_track_id != Some(m.id) {
        o.same_track_streak = 0;
    }
    o.same_track_streak += 1;
    o.last_radar_motion = [m.x, m.y, m.speed];
    let (world_x, world_y) = ego.to_world(m.x, -m.y);
    o.last_radar_meas = Some(LastRadarMeasurement {
        time: now,
        world_x,
        world_y,
        s: m.s,
        v_rel: m.speed,
        v_abs: m.speed + speed,
    });
    o.stationary_clamped = false;
    o.evidence.last_radar_t = Some(now);
    o.evidence.last_track_id = Some(m.id);
    o.radar_hits += 1;
    if o.motion_hits < 3 {
        o.motion_hits = if m.moving {
            o.motion_hits + 1
        } else {
            o.motion_hits.saturating_sub(1)
        };
    }
    if m.s < 6. && (o.moved || speed <= 5. && o.motion_hits >= 3) {
        o.handoff_until = now + 1.15;
    }
    let quality = if m.moving {
        0.85
    } else if o.s > 1.5 && prior.is_some() {
        0.28
    } else {
        0.10
    };
    o.support(quality);
}

fn update_motion(o: &mut TrackedObject, m: Measurement, now: f64, ego: PoseAt, speed: f64) {
    let (world_x, world_y) = ego.to_world(m.x, -m.y);
    let sample = RadarSample {
        time: now,
        range: m.x.hypot(m.y),
        relative_speed: m.speed,
        world_x,
        world_y,
    };
    let interrupted = o.radar_age(now) > 0.20;
    if interrupted || o.evidence.last_track_id != Some(m.id) {
        o.stationary_vision_t = None;
        o.stationary_vision_cand = None;
        o.stationary_vision_confirmed = false;
        o.stationary_radar_continuous = false;
        o.front_box_t = None;
        o.range_recovered_t = None;
    }
    if interrupted {
        o.radar_sample = Some(sample);
        o.motion_time = 0.;
        return;
    }
    let Some(previous) = o.radar_sample else {
        o.radar_sample = Some(sample);
        return;
    };
    let interval = now - previous.time;
    if interval < 0.24 {
        return;
    }
    o.radar_sample = Some(sample);

    // Doppler must agree with the change in slant range. Use ego-compensated
    // Cartesian displacement for motion: a near static post can have a large
    // positive vRel + vEgo because the radar observes it at an oblique angle.
    let doppler = (sample.relative_speed + previous.relative_speed) * 0.5;
    let range_error = (sample.range - previous.range - doppler * interval).abs();
    let consistent = range_error <= 0.65 + 2.0 * interval;
    if o.moved && consistent && !o.range_consistent {
        o.range_recovered_t = Some(now);
    }
    o.range_consistent = consistent;
    let (previous_x, _) = ego.to_ego(previous.world_x, previous.world_y);
    let ground_speed = (m.x - previous_x) / interval;
    let min_ground_speed = if speed <= 1.0 { 0.45 } else { 1.5 };
    let doppler_ok = speed > 1.0 || (doppler + speed) > 0.30;
    if o.range_consistent
        && doppler_ok
        && ground_speed > min_ground_speed
        && (m.x >= 6. || m.speed.abs() < 0.5 * speed || o.moved || speed <= 1.0)
    {
        o.motion_time += interval;
        o.verified_travel = (o.verified_travel + ground_speed * interval).min(10.);
        let need_time = if ground_speed >= 4. { 0.24 } else { 0.48 };
        let need_travel = if speed <= 1.0 && ground_speed <= 1.5 {
            0.45
        } else {
            0.
        };
        o.moved |= o.motion_time >= need_time && o.verified_travel >= need_travel;
    } else {
        o.motion_time = 0.;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reflection_reservation_expires_with_the_original_radar_return() {
        let mut tracker = Tracker::default();
        let o = tracker.create(-4., 3.5, -3., 1.).unwrap();
        o.evidence.last_track_id = Some(11);
        o.evidence.last_radar_t = Some(1.0);
        o.side_reflection = Some((4.45, [4., 3.5, -3.]));
        let m = Measurement { id: 11, x: 3.8, y: 3.5, s: 3.8, d: 3.5, speed: -3., v_ground: -3., moving: true };

        assert!(follows_side_reflection(o, m, 4.49));
        assert!(!follows_side_reflection(o, m, 4.51));
    }

    #[test]
    fn a_continuous_body_return_is_recognized_in_left_center_and_right_lanes() {
        for y in [-3.5, 0., 3.5] {
            let mut tracker = Tracker::default();
            let o = tracker.create(3., y, -3., y / 3.5).unwrap();
            o.state = TrackState::Confirmed;
            o.same_track_streak = 3;
            o.evidence.last_track_id = Some(11);
            o.evidence.last_radar_t = Some(0.95);
            o.last_radar_motion = [3., y, -3.];
            let m = Measurement { id: 11, x: 7., y, s: 7., d: y, speed: -3., v_ground: -3., moving: true };

            assert!(is_recent_body_reflection(o, m, 1.0));
            assert!(!is_recent_body_reflection(o, Measurement { id: 12, ..m }, 1.0));
            assert!(!is_recent_body_reflection(o, Measurement { speed: 2., ..m }, 1.0));
            assert!(!is_recent_body_reflection(o, m, 1.5));
        }
    }

    #[test]
    fn slow_passenger_handoff_does_not_reserve_a_reused_radar_id() {
        let mut tracker = Tracker::default();
        let o = tracker.create(0., 3.5, -0.8, 1.).unwrap();
        o.state = TrackState::Confirmed;
        o.kind = VehicleKind::Car;
        o.in_rear_zone = true;
        o.just_crossed_origin = true;
        o.evidence.last_track_id = Some(11);
        o.evidence.last_radar_t = Some(0.9);
        o.last_radar_motion = [0.2, 3.5, -0.8];
        let m = Measurement { id: 11, x: 4., y: 3.5, s: 4., d: 3.5, speed: -0.8, v_ground: -0.8, moving: true };

        assert!(!starts_side_reflection(o, m, 1.0));
        o.kind = VehicleKind::Heavy;
        assert!(starts_side_reflection(o, m, 1.0));

        o.kind = VehicleKind::Unknown;
        o.v_s = -3.;
        let m = Measurement { speed: -3., ..m };
        assert!(starts_side_reflection(o, m, 1.0));
        assert!(!starts_side_reflection(o, m, 1.5));
        o.just_crossed_origin = false;
        o.s = -0.7;
        o.same_track_streak = 3;
        o.last_radar_motion[2] = -3.0;
        assert!(starts_side_reflection(o, m, 1.0));
    }
}
