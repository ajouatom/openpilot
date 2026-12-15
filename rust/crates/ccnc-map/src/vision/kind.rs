//! Vehicle kinds (car, truck, bus) from `ccnc_visiond`'s classifier, put on the radar vehicles (item 68).
//!
//! The detector decides whether a car is drawn, the classifier only which shape: a kind never adds, moves or
//! removes a slot. `ccnc_visiond` sends each answer with the box and frame it is for, one or two messages after the
//! frame. Here a front box is tied to the radar track it covers at the frame's time (the det-bench `xmatch` gate),
//! the track to its vehicle (vid), and the vid's answers are voted on:
//!
//! * only answers with a probability of `MIN_PROB` (car) or `MIN_PROB_TRUCK` (truck, bus) or more count; a truck or
//!   bus answer about a box at least `TALL_M` tall (at its track's distance) counts from `MIN_PROB`;
//! * two answers of the same shape at least `GAP_S` and at most `MAX_GAP_S` apart confirm it (det-light 6: no "different view" condition,
//!   a standing car never gives one). The shape is what the cluster draws: car, or truck for a truck and a bus
//!   alike, so a truck the classifier calls truck once and bus once is confirmed; the kind shown is the last one;
//! * one truck or bus answer of `SURE_TRUCK` about a box at least `SURE_TALL_M` tall confirms the truck shape alone;
//! * a truck or bus answer below `MIN_PROB_TRUCK` (but at least `MIN_PROB`) is not counted, yet it ends a run of
//!   car answers: it still says "not a car";
//! * a vid not confirmed yet is confirmed a truck (or bus) by the detector alone after `N_TALL_BODY` road frames whose
//!   truck or bus box on its track, of any score, is a whole tall body there (`tall_body`): the classifier is asked
//!   only about boxes the detector is sure of, and at night a box truck's body is a truck of 0.1-0.2 while the
//!   classifier answers car about the bumper box under it (498 segment 1, 0:16);
//! * repeated, confident uncut truck or bus detections with plausible dimensions can also confirm
//!   the heavy shape or revise weak passenger votes. Two confident classifier answers on distinct
//!   captures protect a confirmed passenger vehicle from detector-only reclassification;
//! * a weak passenger answer cannot confirm on a frame that repeats credible heavy-body evidence;
//! * a confirmed shape changes after `N_FLIP` agreeing answers of the other shape within `FLIP_WINDOW_S`;
//! * one box answers every radar track of its car (`SAME_CAR_*`): a truck the radar sees as two tracks, two vids,
//!   gets the answer on both, so the slot keeps its shape when FF moves between them;
//! * a vid the tracker starts next to a confirmed car (a radar id jump, a split, an unsure handoff) takes that
//!   car's confirmed vote (`INHERIT_GAP_S`); its own answers may flip it later. Next to no confirmed car, it takes
//!   the answers counted so far of a car not confirmed yet, so a confirmation is not split between two vids. A taken
//!   confirmed vote is passed on again only after one of the vid's own answers agrees;
//! * the vote goes when its vid goes.
//!
//! Night answers count as day answers do (item 80): `ccnc_visiond` detects night road frames through CLAHE and
//! classifies crops of the frame as captured. On 47f's night (segments 10-19, boxes checked on the frames) 1.9 % of
//! car boxes got a truck or bus answer and 0.18 % one of 0.8 or more (47d by day: 0.6 % and 0); a stricter night
//! threshold (0.9 or 0.95 for truck and bus) confirmed the 703 bus 25 s later and missed another without removing
//! the one wrong night confirmation, which came from a vote taken from that bus, not from a night answer.
//! Side view answers take the same path but are not used (`SIDE_KINDS`): nothing has measured how right they are.

use std::collections::HashMap;

use super::{FrontBox, Side};
use crate::vehicles::{Kind, Vehicle};
use det_rules::{Cand, Track, CAM2B};

/// `Kind::class` and the CcncMap / CcncVision `Kind.kind` values.
pub const KIND_CAR: u8 = 1;
pub const KIND_TRUCK: u8 = 2;
pub const KIND_BUS: u8 = 3;
pub const KIND_PEDESTRIAN: u8 = 4;
pub const KIND_MOTORCYCLE: u8 = 5;

/// Car answers count from this probability, truck and bus answers from `MIN_PROB_TRUCK` (the det-kind replay's one
/// wrong truck was a dusk SUV at 0.82 and 0.76).
pub const MIN_PROB: f64 = 0.6;
pub const MIN_PROB_TRUCK: f64 = 0.8;
pub const GAP_S: f64 = 0.45;
pub const MAX_GAP_S: f64 = 10.0;
pub const N_CONFIRM: u32 = 2;
pub const N_FLIP: u32 = 4;
/// Fast CAR -> TRUCK flip count for high-confidence, tall heavy vehicles.
pub const N_FLIP_FAST_TRUCK: u32 = 2;
pub const FAST_TRUCK_FLIP_PROB: f64 = 0.90;
/// Suppress early CAR confirmation on distant/small front boxes so trucks are not locked into RECHECK_S.
pub const FAR_CAR_MIN_BOX_H_PX: f64 = 45.0;
pub const FAR_CAR_MAX_RANGE_M: f64 = 45.0;
/// Physical height floor for heavy vehicles (trucks/buses): passenger vans such as a yellow school
/// Staria (~1.72-1.99 m) must not confirm as TRUCK even when MNv3 predicts bus with high confidence.
pub const MIN_TRUCK_HEIGHT_M: f64 = 2.05;
/// Physical height ceiling for passenger cars: boxes taller than this cannot confirm or flip to CAR
/// (prevents close heavy trucks from reverting to CAR on transient classifier misreads).
pub const MAX_CAR_CONFIRM_HEIGHT_M: f64 = 2.55;
/// A truck or bus answer counts from `MIN_PROB` when its box is this tall at its track's distance (item 68, the
/// 47d/47c/479 replays: car answers' boxes are 1.4-1.6 m tall at the median and 2.0-2.1 m at the 95th percentile,
/// truck and bus answers' 2.7-3.7 m at the median; of the 0.6-0.8 truck answers 46/50 big vehicles' boxes are this
/// tall and none of 47c's SUVs).
pub const TALL_M: f64 = 2.3;
/// One truck or bus answer this sure about a box this tall confirms the truck shape (the 47d 10 bus beside a
/// waiting ego: 0.976 at 3.0 m, then one road frame in 3 s).
pub const SURE_TRUCK: f64 = 0.95;
pub const SURE_TALL_M: f64 = 2.5;
/// A truck or bus box of the detector is a tall body (`tall_body`) when it is this tall at its track's distance, this
/// much taller than wide, the track is this close and the box is cut neither at the bonnet nor at a side of the frame.
/// The 47d/47c/479/497/498 replays: such boxes on vids confirmed as cars are 2.07 m tall at the 90th percentile and
/// reach 3 m on 22 of 209 vids, mostly once; on 3 frames, within 35 m and away from the frame's sides, only the 498
/// box truck (3.4-3.6 m) and an unconfirmed 47d bus (3.5-4.4 m) do, no car. Beyond 35 m the boxes are small and their
/// track is less sure (`NEAR_WAKE_RANGE_M`); a box at a side of the frame is cut there (a tall van beside the ego).
pub const TALL_BODY_M: f64 = 3.0;
pub const TALL_BODY_ASPECT: f64 = 1.1;
pub const TALL_BODY_RANGE_M: f64 = 35.0;
pub const N_TALL_BODY: u32 = 3;
/// A box this close to the left or right side of the 1344 px road frame is cut there.
const SIDE_EDGE_PX: f64 = 2.0;
const BODY_MIN_SCORE: f64 = 0.58;
const BODY_PEAK_SCORE: f64 = 0.70;
/// Two independent, confident classifier answers protect a confirmed passenger shape
/// from detector-only reclassification (for example, an SUV carrying a roof box).
const SURE_CAR: f64 = 0.95;
const BODY_STREAK_GAP_S: f64 = 1.5;
// Match the capture-time radar association tolerance without carrying weak conflicts forward
// into the next normal detector frame.
const BODY_CAPTURE_SLACK_S: f64 = 0.15;
const BODY_RANGE_M: f64 = 40.0;
/// A road camera box is not tied to a track at whose distance it would be taller than this (Korean road law's
/// tallest vehicle is 4.0 m): such a track is a farther car seen through the box. The other tracks of the box's
/// car (`SAME_CAR_*`, a truck's cab) take its answer and height as before.
pub const MAX_TALL_M: f64 = 4.5;
/// The `N_FLIP` answers of a flip come within this time of the first one. A confirmed car is rechecked every
/// `RECHECK_S` (5 s): four rechecks span 15 s, and 20 s leaves room for one recheck without an answer.
pub const FLIP_WINDOW_S: f64 = 20.0;
/// Two radar tracks are one vehicle when they are this close: across and in speed `LinkGates::same_id`'s values (the
/// tracker's test that a radar id is still the car it was: 6 m, 1.5 m, 2.5 m/s), along the road a car's length (the
/// same 6 m) or, for a truck or bus, 16 m (Korean road law's longest vehicle, an articulated one, is 16.7 m).
pub const SAME_CAR_LON_M: f64 = 6.0;
pub const SAME_TRUCK_LON_M: f64 = 16.0;
pub const SAME_CAR_LAT_M: f64 = 1.5;
pub const SAME_CAR_SPEED: f64 = 2.5;
/// A new vid takes the confirmed kind of a car the radar saw at most this long ago (`LinkGates::BODY.gap`: the
/// tracker keeps a radar id on its car across a gap this long).
pub const INHERIT_GAP_S: f64 = 0.8;
/// Side view answers are tied to vids when this is on (filtered to boxes >= `MIN_SIDE_BOX_H_PX`
/// and physical height >= `MIN_TRUCK_HEIGHT_M` for heavy confirmation).
pub const SIDE_KINDS: bool = true;
/// Minimum virtual side-view (512x384) box height in pixels for side-view kind voting.
pub const MIN_SIDE_BOX_H_PX: f64 = 48.0;
/// Virtual pinhole focal length for 512x384, 80 deg HFOV: 256 / tan(40 deg).
const SIDE_FOCAL: f64 = 305.088_94;

/// Road camera of the 1344x760 device (det-cost `geom.py`).
pub(crate) const FOCAL: f64 = 1141.5;
const CENTER: (f64, f64) = (672.0, 380.0);
/// Rows below this are the bonnet: a box ending there is cut (det_rules `FRONT_CROP_Y` minus 2 px).
const FRONT_BOTTOM: f64 = 618.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum KindView {
    Front,
    Side(Side),
}

/// One classifier answer, from a CcncVision `Kind`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct KindResult {
    /// The box's frame, ns on CLOCK_MONOTONIC.
    pub time_ns: u64,
    pub view: KindView,
    pub xyxy: [f64; 4],
    pub kind: u8,
    pub prob: f64,
}

/// The road camera for points in the calibrated frame (x forward, y right, z down from the camera).
pub struct FrontCam {
    m: [[f64; 3]; 3],
    inv: [[f64; 3]; 3],
    height: f64,
}

fn rot_from_euler(r: f64, p: f64, y: f64) -> [[f64; 3]; 3] {
    let (sr, cr) = r.sin_cos();
    let (sp, cp) = p.sin_cos();
    let (sy, cy) = y.sin_cos();
    // Rz @ Ry @ Rx, openpilot orientation.rot_from_euler.
    [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
}

fn mul(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
}

fn apply(m: &[[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| (0..3).map(|k| m[i][k] * v[k]).sum())
}

fn inverse(m: &[[f64; 3]; 3]) -> Option<[[f64; 3]; 3]> {
    let c = |i: usize, j: usize| {
        let (a, b) = ((i + 1) % 3, (i + 2) % 3);
        let (x, y) = ((j + 1) % 3, (j + 2) % 3);
        m[a][x] * m[b][y] - m[a][y] * m[b][x]
    };
    let det: f64 = (0..3).map(|j| m[0][j] * c(0, j)).sum();
    (det.abs() > 1e-12).then(|| std::array::from_fn(|i| std::array::from_fn(|j| c(j, i) / det)))
}

impl FrontCam {
    /// `rpy`: liveCalibration rpyCalib, `height`: its height. None for values that are not finite.
    pub fn new(rpy: [f64; 3], height: f64) -> Option<Self> {
        if !rpy.iter().chain([&height]).all(|v| v.is_finite()) {
            return None;
        }
        let k = [[FOCAL, 0., CENTER.0], [0., FOCAL, CENTER.1], [0., 0., 1.]];
        let view_from_device = [[0., 1., 0.], [0., 0., 1.], [1., 0., 0.]];
        let m = mul(
            &mul(&k, &view_from_device),
            &rot_from_euler(rpy[0], rpy[1], rpy[2]),
        );
        Some(Self {
            inv: inverse(&m)?,
            m,
            height,
        })
    }

    fn project(&self, p: [f64; 3]) -> Option<(f64, f64)> {
        let q = apply(&self.m, p);
        (q[2] > 0.1).then(|| (q[0] / q[2], q[1] / q[2]))
    }

    /// The pixel of the road under a radar point (dRel from the radar, yRel left positive).
    pub fn radar_ground(&self, d_rel: f64, y_rel: f64) -> Option<(f64, f64)> {
        self.project([d_rel + CAM2B, -y_rel, self.height])
    }

    /// Where the ray of a pixel meets the flat road: (x forward from the camera, y right).
    pub fn ground_from_pixel(&self, u: f64, v: f64) -> Option<(f64, f64)> {
        let d = apply(&self.inv, [u, v, 1.]);
        (d[2] > 1e-4).then(|| (self.height / d[2] * d[0], self.height / d[2] * d[1]))
    }
}

/// det-bench `xmatch.gate` for vehicle boxes: whether `track` can be the car of `bbox` (road frame pixels), and how
/// far the box centre is from the track's pixel (in box widths; lower is better).
pub fn front_gate(cam: &FrontCam, track: &Track, bbox: &[f64; 4]) -> Option<f64> {
    let x = track.d_rel + CAM2B;
    let (u, v) = cam.radar_ground(track.d_rel, track.y_rel)?;
    let [x1, y1, x2, y2] = *bbox;
    let (w, h) = (x2 - x1, y2 - y1);
    let margin = (0.2 * w).max(8.) + if x < 12. { 0.5 * w } else { 0. };
    if !(x1 - margin <= u && u <= x2 + margin) {
        return None;
    }
    let bottom = y2 >= FRONT_BOTTOM;
    if !(y1 + 0.3 * h <= v && (bottom || v <= y2 + (0.35 * h).max(15.))) {
        return None;
    }
    if !bottom {
        if let Some((gx, _)) = cam.ground_from_pixel(0.5 * (x1 + x2), y2) {
            if gx > 0. && !(0.5..=2.0).contains(&(gx / x)) {
                return None;
            }
        }
    }
    let width_m = w * x / FOCAL;
    if !((if x < 12. { 0.3 } else { 0.8 })..=8.).contains(&width_m) {
        return None;
    }
    Some((u - 0.5 * (x1 + x2)).abs() / w.max(1.))
}

/// Tight ground-contact depth check for stationary confirmation paths only.
/// Requires an uncut box bottom (`y2 < FRONT_BOTTOM`) and `gx / (d_rel + CAM2B) in [0.70, 1.40]`.
pub fn front_stationary_gate(cam: &FrontCam, track: &Track, bbox: &[f64; 4]) -> Option<f64> {
    let cost = front_gate(cam, track, bbox)?;
    let [x1, _, x2, y2] = *bbox;
    if y2 >= FRONT_BOTTOM {
        return None;
    }
    let (gx, _) = cam.ground_from_pixel(0.5 * (x1 + x2), y2)?;
    let x = track.d_rel + CAM2B;
    if gx <= 0. || !(0.70 - 1e-9..=1.40 + 1e-9).contains(&(gx / x)) {
        return None;
    }
    Some(cost)
}

/// Whether `bbox`'s bottom edge reaches the bonnet cut line.
pub(crate) fn is_front_bottom_cut(bbox: &[f64; 4]) -> bool {
    bbox[3] >= FRONT_BOTTOM
}

/// How tall a road camera box is at the distance of `track`, m.
pub(crate) fn front_height(track: &Track, bbox: &[f64; 4]) -> f64 {
    (bbox[3] - bbox[1]) * (track.d_rel + CAM2B) / FOCAL
}

fn subbox_inside(small: &[f64; 4], big: &[f64; 4]) -> bool {
    let iw = (small[2].min(big[2]) - small[0].max(big[0])).max(0.0);
    let ih = (small[3].min(big[3]) - small[1].max(big[1])).max(0.0);
    let small_area = ((small[2] - small[0]).max(0.0) * (small[3] - small[1]).max(0.0)).max(1.0);
    (iw * ih) / small_area >= 0.60
}

/// A side view box's car is the radar track this close to its ground position (the camera car merge gate).
const SIDE_MATCH_X: f64 = 2.0;
const SIDE_MATCH_Y: f64 = 1.0;

/// The track a side view candidate stands on: candidate x is from the front bumper, yc right positive.
pub fn side_gate(cand: &Cand, track: &Track) -> Option<f64> {
    let (dx, dy) = ((track.d_rel - cand.x).abs(), (-track.y_rel - cand.yc).abs());
    (dx <= SIDE_MATCH_X && dy <= SIDE_MATCH_Y).then_some(dx + dy)
}

/// Whether a detector box on `track` is a tall vehicle's whole body (`TALL_BODY_M`).
fn tall_body(track: &Track, xyxy: &[f64; 4]) -> bool {
    let [x1, y1, x2, y2] = *xyxy;
    let scale = (track.d_rel + CAM2B) / FOCAL;
    let (height, width) = ((y2 - y1) * scale, (x2 - x1) * scale);
    height >= TALL_BODY_M
        && height >= TALL_BODY_ASPECT * width
        && track.d_rel <= TALL_BODY_RANGE_M
        && y2 < FRONT_BOTTOM
        && x1 > SIDE_EDGE_PX
        && x2 < 2. * CENTER.0 - SIDE_EDGE_PX
}

/// A top- and side-clipped close box can span the side of a long vehicle. Its nearest
/// visible ground contact is closer than the radar reflector used by front_height.
fn clipped_front_height(cam: &FrontCam, track: &Track, bbox: &[f64; 4]) -> Option<f64> {
    let [x1, y1, x2, y2] = *bbox;
    if track.d_rel > 12.0
        || y1 > 4.0
        || y2 >= FRONT_BOTTOM
        || (x1 > 4.0 && x2 < 2.0 * CENTER.0 - 4.0)
    {
        return None;
    }
    let (x, _) = cam.ground_from_pixel(0.5 * (x1 + x2), y2)?;
    let depth_ratio = x / (track.d_rel + CAM2B);
    let height = (y2 - y1) * x / FOCAL;
    ((0.5..=1.0).contains(&depth_ratio) && (SURE_TALL_M..=MAX_TALL_M).contains(&height))
        .then_some(height)
}

/// The cluster shape of a kind: car, or truck (truck and bus).
fn shape(kind: u8) -> u8 {
    if kind == KIND_CAR {
        KIND_CAR
    } else {
        KIND_TRUCK
    }
}

fn is_truck(kind: u8) -> bool {
    matches!(kind, KIND_TRUCK | KIND_BUS)
}

/// Whether two radar tracks can be one vehicle `lon` m long.
fn same_car(a: &Track, b: &Track, lon: f64) -> bool {
    (a.d_rel - b.d_rel).abs() <= lon
        && (a.y_rel - b.y_rel).abs() <= SAME_CAR_LAT_M
        && (a.v_rel - b.v_rel).abs() <= SAME_CAR_SPEED
}

/// The least probability an answer of this shape about a box `height` m tall (NaN: not known) needs to count.
fn min_prob(shape: u8, height: f64) -> f64 {
    if shape == KIND_CAR || height >= TALL_M {
        MIN_PROB
    } else {
        MIN_PROB_TRUCK
    }
}

/// The answers of one vid.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Vote {
    shown: u8,
    confirmed_at: f64,
    /// Time of the last counted answer.
    last: f64,
    streak: (u8, u32),
    /// Time of the streak's first answer.
    streak_from: f64,
    counted: u32,
    prob: f64,
    /// Taken from another vid of the same car.
    inherited: bool,
    /// Road frames with a tall body on this vid (`tall_body`) while not confirmed, and the last one's time.
    bodies: (u32, f64),
    /// Count, latest capture time and peak confidence for consecutive strong detector bodies.
    strong_bodies: (u32, f64, f64),
    last_sure_car: f64,
    sure_car: bool,
    /// Whether a new vid may take it: a confirmed vote taken from another vid is passed on again only after one of
    /// this vid's own answers agrees (in a standing queue beside a bus, taken votes went on from car to car).
    relay: bool,
}

impl Vote {
    fn new() -> Self {
        Self {
            shown: KIND_CAR,
            confirmed_at: f64::NAN,
            last: f64::NEG_INFINITY,
            streak: (0, 0),
            streak_from: f64::NEG_INFINITY,
            counted: 0,
            prob: 0.,
            inherited: false,
            relay: true,
            bodies: (0, f64::NEG_INFINITY),
            strong_bodies: (0, f64::NEG_INFINITY, 0.0),
            last_sure_car: f64::NEG_INFINITY,
            sure_car: false,
        }
    }

    /// A road frame at `t` with a tall body of COCO `class` on this vid; whether it confirmed the truck shape.
    fn observe_body(&mut self, t: f64, class: u8) -> bool {
        if self.confirmed() || t - self.bodies.1 < GAP_S {
            return false;
        }
        let count = if t - self.bodies.1 > MAX_GAP_S {
            1
        } else {
            self.bodies.0 + 1
        };
        self.bodies = (count, t);
        if count < N_TALL_BODY {
            return false;
        }
        self.confirm_body(t, class);
        true
    }

    fn observe_strong_body(&mut self, t: f64, class: u8, confidence: f64) {
        let (mut count, last, mut peak) = self.strong_bodies;
        if t < last || (t > last && t - last < GAP_S) {
            return;
        }
        if t - last > BODY_STREAK_GAP_S {
            count = 0;
            peak = 0.0;
        }
        count += u32::from(t > last);
        peak = peak.max(confidence);
        self.strong_bodies = (count, t, peak);
        if count >= N_TALL_BODY && peak >= BODY_PEAK_SCORE
            && (!self.confirmed() || self.shown == KIND_CAR && !self.sure_car)
        {
            self.confirm_body(t, class);
        }
    }

    fn confirm_body(&mut self, t: f64, class: u8) {
        self.shown = if class == COCO_BUS { KIND_BUS } else { KIND_TRUCK };
        self.confirmed_at = t;
        self.streak = (0, 0);
        self.relay = true;
        self.inherited = false;
        self.last_sure_car = f64::NEG_INFINITY;
        self.sure_car = false;
    }

    fn confirmed(&self) -> bool {
        self.confirmed_at.is_finite()
    }

    /// The shape of the answers counted towards a confirmation, while not confirmed.
    fn pending(&self) -> Option<u8> {
        (!self.confirmed() && self.streak.1 > 0).then_some(self.streak.0)
    }

    /// Count an answer about a box `height` m tall (NaN: not known); whether it counted.
    #[cfg(test)]
    fn observe(&mut self, t: f64, kind: u8, prob: f64, height: f64) -> bool {
        self.observe_with(t, kind, prob, height, true)
    }

    fn observe_with(
        &mut self,
        t: f64,
        kind: u8,
        prob: f64,
        height: f64,
        allow_car_confirm: bool,
    ) -> bool {
        if !matches!(kind, KIND_CAR | KIND_TRUCK | KIND_BUS) || !(prob >= MIN_PROB) {
            return false;
        }
        let answer = shape(kind);
        if answer == KIND_TRUCK && height.is_finite() && height < MIN_TRUCK_HEIGHT_M {
            return false;
        }
        if answer == KIND_CAR {
            let (count, last, peak) = self.strong_bodies;
            if height > MAX_CAR_CONFIRM_HEIGHT_M
                || (count >= N_TALL_BODY && peak >= BODY_PEAK_SCORE
                    && (t - last).abs() <= BODY_STREAK_GAP_S
                    && !(self.shown == KIND_CAR && self.sure_car))
            {
                return false;
            }
        }
        if !(prob >= min_prob(answer, height)) {
            // Too unsure a truck to count, but not a car either.
            if self.streak.0 == KIND_CAR {
                self.streak = (0, 0);
            }
            return false;
        }
        if t - self.last < GAP_S {
            return false;
        }
        let confirmed = self.confirmed();
        if !confirmed && t - self.last > MAX_GAP_S {
            // An answer that is not confirmed yet expires: two of a shape count only within MAX_GAP_S.
            self.streak = (0, 0);
        }
        if confirmed && t - self.streak_from > FLIP_WINDOW_S {
            self.streak = (0, 0);
        }
        if answer == KIND_CAR && allow_car_confirm && prob >= SURE_CAR {
            self.sure_car |= (GAP_S..=MAX_GAP_S).contains(&(t - self.last_sure_car));
            self.last_sure_car = t;
        } else if answer == KIND_TRUCK {
            self.last_sure_car = f64::NEG_INFINITY;
        }
        self.last = t;
        self.counted += 1;
        if self.streak.0 == answer {
            self.streak.1 += 1;
        } else {
            self.streak = (answer, 1);
            self.streak_from = t;
        }
        let fast_truck_flip = confirmed
            && shape(self.shown) == KIND_CAR
            && answer == KIND_TRUCK
            && prob >= FAST_TRUCK_FLIP_PROB
            && height >= SURE_TALL_M;
        let need = if confirmed {
            if fast_truck_flip {
                N_FLIP_FAST_TRUCK
            } else {
                N_FLIP
            }
        } else {
            N_CONFIRM
        };
        let sure =
            !confirmed && answer == KIND_TRUCK && prob >= SURE_TRUCK && height >= SURE_TALL_M;
        let (body_count, body_time, _) = self.strong_bodies;
        // Front detector boxes arrive at their capture time before the asynchronous classifier.
        // A weak answer can count towards a streak but cannot settle a tall, contested shape.
        let weak_car_on_body = prob < SURE_CAR
            && height >= MIN_TRUCK_HEIGHT_M
            && body_count >= 2
            && (t - body_time).abs() <= BODY_CAPTURE_SLACK_S;
        let can_confirm = answer != KIND_CAR || allow_car_confirm && !weak_car_on_body;
        // Whether this answer confirms its shape: not `confirmed_at == t`, which a confirmation by the detector at
        // this answer's frame (`observe_body`) also makes true.
        let confirms = can_confirm
            && (self.streak.1 >= need || sure)
            && (!confirmed || answer != shape(self.shown));
        if confirms {
            self.confirmed_at = t;
            self.streak = (0, 0);
            if answer == KIND_TRUCK {
                self.sure_car = false;
            }
        }
        if answer == shape(self.shown) || confirms {
            // The shown kind follows the latest answer of the shown shape (truck or bus).
            self.shown = kind;
            self.prob = prob;
            self.relay |= self.confirmed();
        }
        true
    }

    fn inherited(self) -> Self {
        Self {
            streak: (0, 0),
            streak_from: f64::NEG_INFINITY,
            inherited: true,
            relay: false,
            strong_bodies: (0, f64::NEG_INFINITY, 0.0),
            last_sure_car: f64::NEG_INFINITY,
            sure_car: false,
            ..self
        }
    }

    fn kind(&self) -> Kind {
        Kind {
            class: self.shown,
            conf: self.prob as f32,
            confirmed_at: self.confirmed_at,
            frames: self.counted,
            inherited: self.inherited,
        }
    }
}

/// How long the map asks for road camera answers about one vid while it is in FF, LF or RF. `ccnc_visiond` looks at
/// the road camera only while some slot asks, so these bound its load (one frame answers every car in it).
///
/// Before the kind is confirmed: a round of `ASK_S` asking or `ASK_ANSWERS` answers, then `ASK_AGAIN_S` rest and one
/// more round, then never again for that vid. A car that is never answered (cut, small, unsure, the classifier
/// gone) ends by time alike. 12 s is twice the slowest truck confirmation of the det-kind replay (6.1 s from its
/// first slot; median 2.3 s); 8 answers are four times the two a confirmation needs.
pub const ASK_S: f64 = 12.0;
pub const ASK_ANSWERS: u32 = 8;
pub const ASK_AGAIN_S: f64 = 10.0;
pub const ASK_ROUNDS: u32 = 2;
/// Far targets beyond this distance do not burn the unconfirmed Ask budget.
pub const FAR_ASK_RANGE_M: f64 = 45.0;
/// Entering closer than this distance immediately wakes a resting unconfirmed Ask.
pub const NEAR_WAKE_RANGE_M: f64 = 35.0;
/// Once confirmed: from `RECHECK_S` after it, every `RECHECK_S` one road frame for every confirmed car ahead at once,
/// asked for at most
/// `RECHECK_ASK_S` (two standing periods). An answer of the other shape asks at the full pace until the vote flips
/// (`N_FLIP`) or one answer of the confirmed shape comes, within `FLIP_ASK_S` of asking per vid.
pub const RECHECK_S: f64 = 5.0;
pub const RECHECK_ASK_S: f64 = 4.0;
/// How long before the recheck started a road frame may be taken and still serve it. The recheck starts at a radar
/// update; the newest road frame `ccnc_visiond` takes then was exposed (timestampSof) 30-80 ms earlier.
const RECHECK_FRAME_LEAD_S: f64 = 0.15;
pub const FLIP_ASK_S: f64 = 12.0;
/// A radar update counts for this much asking at most (liveTracks is 20 Hz; a slot gap is not asking time).
const ASK_STEP_S: f64 = 0.1;

#[derive(Clone, Copy, Debug, PartialEq)]
struct Ask {
    /// Before the kind is confirmed.
    round: u32,
    asked_s: f64,
    answers: u32,
    rest_until: f64,
    /// Whether this vid has already received a one-shot wake-up upon entering `< 35 m`.
    near_woken: bool,
    /// After it: asking at the full pace for a flip, and the time that took.
    flipping: bool,
    flip_asked_s: f64,
    last_step: f64,
}

impl Ask {
    fn new() -> Self {
        Self {
            round: 1,
            asked_s: 0.,
            answers: 0,
            rest_until: f64::NEG_INFINITY,
            near_woken: false,
            flipping: false,
            flip_asked_s: 0.,
            last_step: f64::NAN,
        }
    }

    fn step(&mut self, now: f64) -> f64 {
        let step = if self.last_step.is_nan() {
            0.
        } else {
            (now - self.last_step).clamp(0., ASK_STEP_S)
        };
        self.last_step = now;
        step
    }

    /// Before the kind is confirmed.
    fn unconfirmed(&mut self, now: f64, step: f64) -> bool {
        if now < self.rest_until {
            return false;
        }
        if self.asked_s >= ASK_S || self.answers >= ASK_ANSWERS {
            self.rest_until = if self.round < ASK_ROUNDS {
                now + ASK_AGAIN_S
            } else {
                f64::INFINITY
            };
            self.round += 1;
            self.asked_s = 0.;
            self.answers = 0;
            return false;
        }
        self.asked_s += step;
        true
    }

    /// While a confirmed vid's last answer was of the other shape.
    fn flip(&mut self, step: f64) -> bool {
        if self.flipping && self.flip_asked_s < FLIP_ASK_S {
            self.flip_asked_s += step;
            return true;
        }
        self.flipping = false;
        false
    }
}

/// COCO classes of the detector's bus and truck boxes.
pub(crate) const COCO_BUS: u8 = 5;
pub(crate) const COCO_TRUCK: u8 = 7;

/// Every vid's vote and asking.
pub struct Kinds {
    votes: HashMap<u32, Vote>,
    asks: HashMap<u32, Ask>,
    /// The recheck of the confirmed cars: when the current one started and whether a road frame came since.
    recheck_from: f64,
    recheck_served: bool,
}

impl Default for Kinds {
    fn default() -> Self {
        Self {
            votes: HashMap::new(),
            asks: HashMap::new(),
            recheck_from: f64::NEG_INFINITY,
            recheck_served: false,
        }
    }
}

impl Kinds {
    /// Tie `results` to vids and count them. `tracks_near` gives the radar tracks recorded closest to a frame's time
    /// and that record's time (None when it is farther than the tolerance), `vid_at` the vid of a radar track at a
    /// record's time, `side_cands` the candidates a side frame was stepped with.
    pub fn observe(
        &mut self,
        results: &[KindResult],
        cam: Option<&FrontCam>,
        tracks_near: impl Fn(u64) -> Option<(u64, Vec<Track>)>,
        side_cands: impl Fn(u64, Side) -> Option<Vec<Cand>>,
        vid_at: impl Fn(u64, i64) -> Option<u32>,
    ) {
        self.observe_impl(
            results,
            cam,
            tracks_near,
            side_cands,
            vid_at,
            true,
            |_, _, _| true,
        );
    }

    #[cfg(test)]
    pub(crate) fn observe_front_matches(
        &mut self,
        results: &[KindResult],
        camera: &FrontCam,
        tracks_near: impl Fn(u64) -> Option<(u64, Vec<Track>)>,
    ) {
        self.observe_matches(results, camera, tracks_near, |_, _| None);
    }

    #[cfg(test)]
    pub(crate) fn observe_matches(
        &mut self,
        results: &[KindResult],
        camera: &FrontCam,
        tracks_near: impl Fn(u64) -> Option<(u64, Vec<Track>)>,
        side_cands: impl Fn(u64, Side) -> Option<Vec<Cand>>,
    ) {
        self.observe_matches_filtered(results, camera, tracks_near, side_cands, |_, _, _| true);
    }

    pub(crate) fn observe_matches_filtered(
        &mut self,
        results: &[KindResult],
        camera: &FrontCam,
        tracks_near: impl Fn(u64) -> Option<(u64, Vec<Track>)>,
        side_cands: impl Fn(u64, Side) -> Option<Vec<Cand>>,
        track_allowed: impl Fn(&KindResult, Option<&Cand>, &Track) -> bool,
    ) {
        self.observe_impl(
            results,
            Some(camera),
            tracks_near,
            side_cands,
            // Shadow tracks are recorded under their object ID at capture time.
            |_, id| u32::try_from(id).ok(),
            false,
            track_allowed,
        );
    }

    #[allow(clippy::too_many_arguments)]
    fn observe_impl(
        &mut self,
        results: &[KindResult],
        cam: Option<&FrontCam>,
        tracks_near: impl Fn(u64) -> Option<(u64, Vec<Track>)>,
        side_cands: impl Fn(u64, Side) -> Option<Vec<Cand>>,
        vid_at: impl Fn(u64, i64) -> Option<u32>,
        include_secondary_tracks: bool,
        track_allowed: impl Fn(&KindResult, Option<&Cand>, &Track) -> bool,
    ) {
        // Per frame and track the best placed box only: the box whose best track it is first, then the closest one.
        let mut best: HashMap<(u64, i64), ((bool, f64), u64, &KindResult, f64, bool)> =
            HashMap::new();
        for result in results {
            let Some((stamp, tracks)) = tracks_near(result.time_ns) else {
                continue;
            };
            let placed: Vec<(f64, &Track)> = match result.view {
                KindView::Front => cam.map_or_else(Vec::new, |cam| {
                    tracks
                        .iter()
                        .filter(|t| track_allowed(result, None, t))
                        .filter_map(|t| Some((front_gate(cam, t, &result.xyxy)?, t)))
                        .collect()
                }),
                KindView::Side(side) if SIDE_KINDS => {
                    if result.xyxy[3] - result.xyxy[1] < MIN_SIDE_BOX_H_PX {
                        Vec::new()
                    } else {
                        side_cands(result.time_ns, side).map_or_else(Vec::new, |cands| {
                            let Some(cand) = cands.iter().find(|c| {
                                c.bbox
                                    .iter()
                                    .zip(&result.xyxy)
                                    .all(|(a, b)| (a - b).abs() < 0.5)
                            }) else {
                                return Vec::new();
                            };
                            tracks
                                .iter()
                                .filter(|t| track_allowed(result, Some(cand), t))
                                .filter_map(|t| Some((side_gate(cand, t)?, t)))
                                .min_by(|a, b| a.0.total_cmp(&b.0))
                                .into_iter()
                                .collect()
                        })
                    }
                }
                KindView::Side(_) => Vec::new(),
            };
            // A road camera box is not the car of a track it would be too tall at (a farther car seen through it).
            let height = |t: &Track| match result.view {
                KindView::Front => {
                    let height = front_height(t, &result.xyxy);
                    if height > MAX_TALL_M && is_truck(result.kind) && result.prob >= SURE_TRUCK {
                        cam.and_then(|camera| clipped_front_height(camera, t, &result.xyxy))
                            .unwrap_or(height)
                    } else {
                        height
                    }
                },
                KindView::Side(_) => {
                    let range = (t.d_rel + CAM2B).hypot(t.y_rel);
                    (result.xyxy[3] - result.xyxy[1]) * range / SIDE_FOCAL
                }
            };
            let Some(&(_, lead)) = placed
                .iter()
                .filter(|(_, t)| !(height(t) > MAX_TALL_M))
                .min_by(|a, b| a.0.total_cmp(&b.0))
            else {
                continue;
            };
            // The box's height is the car's at its nearest end, the track it is tied to.
            let height = height(lead);
            // Suppress small lower-bumper CAR sub-boxes enclosed inside a tall (>= 2.05 m) box
            // for the same frame and track.
            if result.view == KindView::Front
                && shape(result.kind) == KIND_CAR
                && height < MIN_TRUCK_HEIGHT_M
            {
                let suppressed_by_tall = cam.is_some_and(|cam| {
                    results.iter().any(|other| {
                        other.time_ns == result.time_ns
                            && other.view == KindView::Front
                            && other.xyxy != result.xyxy
                            && {
                                let oh = front_height(lead, &other.xyxy);
                                (MIN_TRUCK_HEIGHT_M..=MAX_TALL_M).contains(&oh)
                                    && oh >= 1.35 * height
                                    && front_gate(cam, lead, &other.xyxy).is_some()
                                    && subbox_inside(&result.xyxy, &other.xyxy)
                            }
                    })
                });
                if suppressed_by_tall {
                    continue;
                }
            }
            let h_px = result.xyxy[3] - result.xyxy[1];
            let allow_car_confirm = !(result.view == KindView::Front
                && (h_px < FAR_CAR_MIN_BOX_H_PX || lead.d_rel > FAR_CAR_MAX_RANGE_M));
            // The box's car: its best track and the other tracks in the gate that can be the same vehicle.
            let truck = is_truck(result.kind)
                || vid_at(stamp, lead.id)
                    .and_then(|vid| self.votes.get(&vid))
                    .is_some_and(|v| v.confirmed() && is_truck(v.shown));
            let lon = if truck {
                SAME_TRUCK_LON_M
            } else {
                SAME_CAR_LON_M
            };
            for &(q, track) in placed.iter().filter(|(_, t)| {
                if include_secondary_tracks {
                    same_car(t, lead, lon)
                } else {
                    t.id == lead.id
                }
            }) {
                let rank = (track.id != lead.id, q);
                let entry = best.entry((result.time_ns, track.id)).or_insert((
                    rank,
                    stamp,
                    result,
                    height,
                    allow_car_confirm,
                ));
                if rank < entry.0 {
                    *entry = (rank, stamp, result, height, allow_car_confirm);
                }
            }
        }
        // Two tracks of one frame can have one vid (an id the tracker just moved): one answer per frame and vid.
        let mut per_vid: HashMap<(u64, u32), ((bool, f64), &KindResult, f64, bool)> =
            HashMap::new();
        for ((t, id), (rank, stamp, result, height, allow_car_confirm)) in best {
            let Some(vid) = vid_at(stamp, id) else {
                continue;
            };
            let entry =
                per_vid
                    .entry((t, vid))
                    .or_insert((rank, result, height, allow_car_confirm));
            if rank < entry.0 {
                *entry = (rank, result, height, allow_car_confirm);
            }
        }
        let mut placed: Vec<_> = per_vid
            .into_iter()
            .map(|((t, vid), (_, r, h, allow))| (t, vid, r, h, allow))
            .collect();
        placed.sort_by_key(|(t, vid, _, _, _)| (*t, *vid));
        for (t, vid, result, height, allow_car_confirm) in placed {
            self.count_with(
                vid,
                t as f64 * 1e-9,
                result.kind,
                result.prob,
                height,
                allow_car_confirm,
            );
        }
    }

    #[cfg(test)]
    fn count(&mut self, vid: u32, t: f64, kind: u8, prob: f64, height: f64) {
        self.count_with(vid, t, kind, prob, height, true);
    }

    /// One answer about `vid` for a frame at `t`.
    fn count_with(
        &mut self,
        vid: u32,
        t: f64,
        kind: u8,
        prob: f64,
        height: f64,
        allow_car_confirm: bool,
    ) {
        let vote = self.votes.entry(vid).or_insert_with(Vote::new);
        let before = (vote.confirmed(), vote.confirmed_at, shape(vote.shown));
        let counted = vote.observe_with(t, kind, prob, height, allow_car_confirm);
        let ask = self.asks.entry(vid).or_insert_with(Ask::new);
        if t >= ask.rest_until && (allow_car_confirm || shape(kind) != KIND_CAR || before.0) {
            ask.answers += 1;
        }
        if before.0 && counted {
            // A confirmed car: the other shape asks for more until it flips or the confirmed shape comes back.
            ask.flipping = shape(kind) != before.2
                && vote.confirmed_at == before.1
                && ask.flip_asked_s < FLIP_ASK_S;
        }
    }

    pub(crate) fn confirmed_kind(&self, vid: u32) -> Option<u8> {
        self.votes
            .get(&vid)
            .filter(|vote| vote.confirmed())
            .map(|vote| vote.shown)
    }

    pub(crate) fn inherit_confirmed(&mut self, from: u32, to: u32) {
        if self.confirmed_kind(to).is_none() {
            if let Some(vote) = self.votes.get(&from).filter(|v| v.confirmed() && v.relay) {
                self.votes.insert(to, vote.inherited());
            }
        }
    }

    pub(crate) fn discard_unverified_inheritance(&mut self, vid: u32) {
        if self
            .votes
            .get(&vid)
            .is_some_and(|v| v.inherited && !v.relay)
        {
            self.votes.remove(&vid);
        }
    }

    pub(crate) fn retain(&mut self, mut tracked: impl FnMut(u32) -> bool) {
        self.votes.retain(|vid, _| tracked(*vid));
        self.asks.retain(|vid, _| tracked(*vid));
    }

    /// A truck or bus box of the detector (COCO `class`, any score) on `vid`'s track `track` in a road frame at `t`.
    fn observe_body(&mut self, vid: u32, t: f64, class: u8, track: &Track, xyxy: &[f64; 4]) {
        if tall_body(track, xyxy) {
            self.votes.entry(vid).or_insert_with(Vote::new).observe_body(t, class);
        }
    }

    /// Repeated confident, uncut truck/bus detections may correct a passenger classifier vote.
    /// Keep the lower-score path for the tall bodies of poorly lit vehicles.
    pub(crate) fn observe_detector_body(&mut self, vid: u32, t: f64, track: &Track, b: &FrontBox) {
        let detection = b.detection;
        let [x1, y1, x2, y2] = detection.xyxy;
        let height = front_height(track, &detection.xyxy);
        let min_aspect = if height >= 2.8 { 0.75 } else { 0.85 };
        if !b.cut
            && detection.confidence >= BODY_MIN_SCORE
            && (MIN_TRUCK_HEIGHT_M..=MAX_TALL_M).contains(&height)
            && y2 - y1 >= min_aspect * (x2 - x1)
            && track.d_rel <= BODY_RANGE_M
            && y1 > SIDE_EDGE_PX
            && y2 < FRONT_BOTTOM
            && x1 > SIDE_EDGE_PX
            && x2 < 2.0 * CENTER.0 - SIDE_EDGE_PX
        {
            self.votes.entry(vid).or_insert_with(Vote::new)
                .observe_strong_body(t, detection.class_id, detection.confidence);
        }
        self.observe_body(vid, t, detection.class_id, track, &detection.xyxy);
    }

    /// A road camera frame (its frame time) reached the map: it serves the recheck under way.
    pub fn front_frame(&mut self, time_ns: u64) {
        if time_ns as f64 * 1e-9 >= self.recheck_from - RECHECK_FRAME_LEAD_S {
            self.recheck_served = true;
        }
    }

    /// Whether to ask `ccnc_visiond` for road camera answers about `vid`, a radar car in FF, LF or RF now. Called
    /// once per radar update for each such slot; the time between calls is the asking time.
    pub fn wanted(&mut self, vid: u32, now: f64) -> bool {
        self.wanted_at_range(vid, now, 40.0)
    }

    /// Distance-aware `wanted`: far targets (`> 45 m`) do not burn the Ask budget, and entering
    /// `< 35 m` immediately wakes a resting unconfirmed Ask once.
    pub fn wanted_at_range(&mut self, vid: u32, now: f64, range_m: f64) -> bool {
        let confirmed_at = self
            .votes
            .get(&vid)
            .map_or(f64::NAN, |vote| vote.confirmed_at);
        let ask = self.asks.entry(vid).or_insert_with(Ask::new);
        let step = ask.step(now);
        if !confirmed_at.is_finite() {
            if range_m.is_finite()
                && range_m < NEAR_WAKE_RANGE_M
                && !ask.near_woken
                && now < ask.rest_until
            {
                ask.near_woken = true;
                ask.rest_until = f64::NEG_INFINITY;
                ask.asked_s = 0.;
                ask.answers = 0;
                if ask.round > ASK_ROUNDS {
                    ask.round = ASK_ROUNDS;
                }
            }
            if range_m.is_finite() && range_m > FAR_ASK_RANGE_M {
                return now >= ask.rest_until;
            }
            return ask.unconfirmed(now, step);
        }
        if ask.flip(step) {
            return true;
        }
        if now < confirmed_at + RECHECK_S {
            return false;
        }
        if now >= self.recheck_from + RECHECK_S {
            self.recheck_from = now;
            self.recheck_served = false;
        }
        !self.recheck_served && now < self.recheck_from + RECHECK_ASK_S
    }

    /// Put the votes on the vehicles; a vid that is gone takes its vote and asking with it. `now` is the radar update
    /// the tracker just made (its new vids were born then), `heading` the ego heading in the world frame.
    pub fn apply(&mut self, now: f64, heading: f64, cars: &mut [Vehicle]) {
        self.inherit(now, heading, cars);
        self.votes
            .retain(|vid, _| cars.iter().any(|car| car.vid == *vid));
        self.asks
            .retain(|vid, _| cars.iter().any(|car| car.vid == *vid));
        for car in cars {
            car.kind = self.votes.get(&car.vid).map(Vote::kind);
        }
    }

    pub fn is_empty(&self) -> bool {
        self.votes.is_empty()
    }

    /// Hand off votes to a new vid in the same lane, where an earlier car would be after moving at its speed.
    /// Prefer confirmed votes unless a closer pending vote of a different shape better matches the new track.
    fn inherit(&mut self, now: f64, heading: f64, cars: &[Vehicle]) {
        if self.votes.is_empty() {
            return;
        }
        let (sin, cos) = heading.sin_cos();
        for car in cars.iter().filter(|car| car.born == now) {
            if self.votes.contains_key(&car.vid) {
                continue;
            }
            // Confirmed votes first, then the pending answers of votes not confirmed yet.
            let mut found = [None::<(f64, bool, Vote)>; 2];
            let mut shapes = [[false; 2]; 2];
            // Not from another vid born now: no chain of inheritances within one update.
            let lane = |car: &Vehicle| {
                if car.u_slot.is_finite() {
                    car.u_slot
                } else {
                    car.u
                }
            };
            for old in cars.iter().filter(|old| {
                old.born != now && (0. ..=INHERIT_GAP_S).contains(&(now - old.seen_radar))
            }) {
                let (new_lane, old_lane) = (lane(car), lane(old));
                let lanes_known = new_lane.is_finite() && old_lane.is_finite();
                if lanes_known && (new_lane - old_lane).abs() > 0.5 {
                    continue;
                }
                let Some(vote) = self.votes.get(&old.vid) else {
                    continue;
                };
                let (rank, truck) = match vote.pending() {
                    None if vote.confirmed() && vote.relay => (0, is_truck(vote.shown)),
                    None => continue,
                    Some(pending) => (1, is_truck(pending)),
                };
                let dt = now - old.seen_radar;
                let (dx, dy) = (
                    f64::from(car.wx) - (f64::from(old.wx) + f64::from(old.vx) * dt),
                    f64::from(car.wy) - (f64::from(old.wy) + f64::from(old.vy) * dt),
                );
                let (lon, lat) = (cos * dx + sin * dy, -sin * dx + cos * dy);
                let dv = cos * f64::from(car.vx - old.vx) + sin * f64::from(car.vy - old.vy);
                // A live radar track can be another point on the same car, but it is not a lost track whose
                // reflection may have jumped from the rear of a truck to its cab.
                let length = if truck && dt > 0. {
                    SAME_TRUCK_LON_M
                } else {
                    SAME_CAR_LON_M
                };
                let width = if lanes_known && dt > 0. {
                    SAME_CAR_LAT_M
                } else {
                    1.0
                };
                if !(lon.abs() <= length && lat.abs() <= width && dv.abs() <= SAME_CAR_SPEED) {
                    continue;
                }
                let distance = lon.hypot(lat);
                shapes[rank][usize::from(truck)] = true;
                if found[rank].is_none_or(|(d, _, _)| distance < d) {
                    found[rank] = Some((distance, truck, *vote));
                }
            }
            let pending = found[1].filter(|_| !(shapes[1][0] && shapes[1][1]));
            let confirmed = found[0].filter(|&(distance, truck, _)| {
                !(shapes[0][0] && shapes[0][1])
                    && !pending
                        .is_some_and(|(d, pending_truck, _)| d < distance && pending_truck != truck)
            });
            if let Some((_, _, vote)) = confirmed {
                self.votes.insert(car.vid, vote.inherited());
            } else if found[0].is_none() || !(shapes[0][0] && shapes[0][1]) {
                if let Some((_, _, vote)) = pending {
                    // A pending kind stays unconfirmed and is shown only on a sure link.
                    self.votes.insert(car.vid, vote);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn two_answers_apart_confirm_and_four_flip() {
        let mut vote = Vote::new();
        vote.observe(0.0, KIND_TRUCK, 0.9, f64::NAN);
        assert!(!vote.confirmed_at.is_finite());
        vote.observe(0.3, KIND_TRUCK, 0.9, f64::NAN);
        assert!(
            !vote.confirmed_at.is_finite(),
            "closer than GAP_S: not counted"
        );
        vote.observe(1.0, KIND_TRUCK, 0.59, f64::NAN);
        assert!(
            !vote.confirmed_at.is_finite(),
            "below MIN_PROB: not counted"
        );
        vote.observe(1.0, KIND_TRUCK, 0.79, f64::NAN);
        assert!(
            !vote.confirmed_at.is_finite(),
            "a truck needs MIN_PROB_TRUCK"
        );
        vote.observe(1.0, KIND_TRUCK, 0.8, f64::NAN);
        assert_eq!((vote.shown, vote.confirmed_at), (KIND_TRUCK, 1.0));
        for (i, t) in [2.0, 3.0, 4.0].into_iter().enumerate() {
            vote.observe(t, KIND_CAR, 0.9, f64::NAN);
            assert_eq!(vote.shown, KIND_TRUCK, "{i}");
        }
        vote.observe(5.0, KIND_CAR, 0.9, f64::NAN);
        assert_eq!((vote.shown, vote.confirmed_at), (KIND_CAR, 5.0));
        let mut big = Vote::new();
        big.observe(0.0, KIND_TRUCK, 0.9, f64::NAN);
        big.observe(1.0, KIND_BUS, 0.8, f64::NAN);
        assert_eq!(
            (big.shown, big.confirmed_at),
            (KIND_BUS, 1.0),
            "truck then bus: the truck shape, the last kind shown"
        );
        big.observe(2.0, KIND_TRUCK, 0.85, f64::NAN);
        assert_eq!((big.shown, big.confirmed_at), (KIND_TRUCK, 1.0));
        let mut mixed = Vote::new();
        for (t, k) in [
            (0.0, KIND_TRUCK),
            (1.0, KIND_CAR),
            (2.0, KIND_TRUCK),
            (3.0, KIND_CAR),
        ] {
            mixed.observe(t, k, 0.9, f64::NAN);
        }
        assert!(!mixed.confirmed_at.is_finite(), "never two in a row");
        let mut late = Vote::new();
        late.observe(0.0, KIND_CAR, 0.9, f64::NAN);
        late.observe(10.5, KIND_CAR, 0.9, f64::NAN);
        assert!(
            !late.confirmed_at.is_finite(),
            "farther than MAX_GAP_S: the first answer expired"
        );
        late.observe(20.4, KIND_CAR, 0.9, f64::NAN);
        assert_eq!(late.confirmed_at, 20.4, "two within MAX_GAP_S");
        late.observe(60.0, KIND_TRUCK, 0.9, f64::NAN);
        late.observe(65.0, KIND_TRUCK, 0.9, f64::NAN);
        late.observe(70.0, KIND_TRUCK, 0.9, f64::NAN);
        assert_eq!(late.shown, KIND_CAR);
        late.observe(75.0, KIND_TRUCK, 0.9, f64::NAN);
        assert_eq!(
            (late.shown, late.confirmed_at),
            (KIND_TRUCK, 75.0),
            "four rechecks 5 s apart flip it"
        );
    }

    #[test]
    fn a_flip_needs_its_four_answers_within_the_window() {
        let mut vote = Vote::new();
        vote.observe(0.0, KIND_CAR, 0.9, f64::NAN);
        vote.observe(1.0, KIND_CAR, 0.9, f64::NAN);
        assert!(vote.confirmed());
        // 7 s apart: the fourth comes 21 s after the first.
        for t in [30.0, 37.0, 44.0, 51.0] {
            vote.observe(t, KIND_TRUCK, 0.9, f64::NAN);
        }
        assert_eq!(
            (vote.shown, vote.confirmed_at),
            (KIND_CAR, 1.0),
            "farther than FLIP_WINDOW_S"
        );
        // The run started again at 51 s: three more within 20 s of it flip it.
        for t in [56.0, 61.0, 66.0] {
            vote.observe(t, KIND_TRUCK, 0.9, f64::NAN);
        }
        assert_eq!((vote.shown, vote.confirmed_at), (KIND_TRUCK, 66.0));
        // First to fourth answer exactly FLIP_WINDOW_S apart still flips.
        let mut edge = Vote::new();
        edge.observe(0.0, KIND_TRUCK, 0.9, f64::NAN);
        edge.observe(1.0, KIND_TRUCK, 0.9, f64::NAN);
        for t in [10.0, 15.0, 20.0, 30.0] {
            edge.observe(t, KIND_CAR, 0.9, f64::NAN);
        }
        assert_eq!(edge.shown, KIND_CAR);
    }

    #[test]
    fn an_unsure_truck_answer_ends_a_run_of_car_answers() {
        let mut vote = Vote::new();
        vote.observe(0.0, KIND_CAR, 0.9, f64::NAN);
        assert!(!vote.observe(0.5, KIND_TRUCK, 0.7, f64::NAN), "not counted");
        vote.observe(1.0, KIND_CAR, 0.9, f64::NAN);
        assert!(
            !vote.confirmed(),
            "the run of car answers started again at 1 s"
        );
        assert_eq!(vote.counted, 2);
        vote.observe(2.0, KIND_CAR, 0.9, f64::NAN);
        assert!(vote.confirmed());
        // A confirmed truck: an unsure truck answer among the car answers keeps it a truck.
        let mut truck = Vote::new();
        truck.observe(0.0, KIND_TRUCK, 0.9, f64::NAN);
        truck.observe(1.0, KIND_TRUCK, 0.9, f64::NAN);
        for t in [2.0, 3.0, 4.0] {
            truck.observe(t, KIND_CAR, 0.9, f64::NAN);
        }
        truck.observe(4.5, KIND_BUS, 0.65, f64::NAN);
        truck.observe(5.0, KIND_CAR, 0.9, f64::NAN);
        assert_eq!(
            truck.shown, KIND_TRUCK,
            "three car answers, then the run ended"
        );
        // Below MIN_PROB an answer says nothing.
        let mut car = Vote::new();
        car.observe(0.0, KIND_CAR, 0.9, f64::NAN);
        car.observe(0.5, KIND_TRUCK, 0.55, f64::NAN);
        car.observe(1.0, KIND_CAR, 0.9, f64::NAN);
        assert!(car.confirmed());
    }

    #[test]
    fn low_height_van_cannot_confirm_as_truck() {
        let mut van = Vote::new();
        assert!(!van.observe(0.0, KIND_BUS, 0.98, 1.72));
        assert!(!van.observe(2.0, KIND_BUS, 0.99, 1.64));
        assert!(
            !van.confirmed(),
            "1.72 m passenger van below MIN_TRUCK_HEIGHT_M must not confirm as TRUCK"
        );
        assert!(van.observe(4.0, KIND_CAR, 0.85, 1.72));
        assert!(van.observe(5.0, KIND_CAR, 0.85, 1.72));
        assert_eq!(van.shown, KIND_CAR);
        assert!(van.confirmed());
    }

    #[test]
    fn a_tall_box_counts_a_truck_answer_from_min_prob_and_a_sure_one_confirms_alone() {
        // The 47d 10 bus: 0.976 at 3.0 m, then 0.759 3 s later.
        let mut bus = Vote::new();
        bus.observe(10.39, KIND_BUS, 0.976, 3.0);
        assert_eq!(
            (bus.shown, bus.confirmed_at),
            (KIND_BUS, 10.39),
            "one sure answer about a tall box"
        );
        let mut tall = Vote::new();
        assert!(
            !tall.observe(0.0, KIND_BUS, 0.7, 2.2),
            "a box under TALL_M needs MIN_PROB_TRUCK"
        );
        assert!(tall.observe(0.0, KIND_BUS, 0.7, 2.4));
        assert!(!tall.confirmed(), "0.7 is not sure");
        assert!(tall.observe(3.0, KIND_TRUCK, 0.62, 3.0));
        assert_eq!((tall.shown, tall.confirmed_at), (KIND_TRUCK, 3.0));
        // Not sure enough, not tall enough, height not known, or a car answer: one answer does not confirm.
        for (kind, prob, height) in [
            (KIND_BUS, 0.94, 3.0),
            (KIND_BUS, 0.99, 2.4),
            (KIND_TRUCK, 0.99, f64::NAN),
            (KIND_CAR, 0.99, 2.0),
        ] {
            let mut vote = Vote::new();
            assert!(vote.observe(0.0, kind, prob, height));
            assert!(!vote.confirmed(), "{kind} {prob} {height}");
        }
        // Boxes taller than MAX_CAR_CONFIRM_HEIGHT_M (2.55 m) cannot be counted or confirmed as CAR.
        assert!(!Vote::new().observe(0.0, KIND_CAR, 0.99, 3.0));
        assert!(
            !Vote::new().observe(0.0, KIND_TRUCK, 0.7, f64::NAN),
            "height not known: MIN_PROB_TRUCK"
        );
        // A confirmed car flips only after N_FLIP answers, sure or not.
        let mut car = Vote::new();
        car.observe(0.0, KIND_CAR, 0.9, 1.5);
        car.observe(1.0, KIND_CAR, 0.9, 1.5);
        car.observe(2.0, KIND_BUS, 0.99, 3.0);
        assert_eq!((car.shown, car.confirmed_at), (KIND_CAR, 1.0));
    }

    #[test]
    fn a_box_is_not_tied_to_a_track_it_would_be_too_tall_at() {
        let cam = FrontCam::new([0.0, 0.0, 0.0], 1.22).unwrap();
        let track = |id, d_rel, y_rel| Track {
            id,
            d_rel,
            y_rel,
            v_rel: 0.,
        };
        // A 3.0 m tall bus box at 35 m, its ground row 2 px below the bus's; a car at 66 m sits right in its middle.
        let (near, far) = (track(46, 35.0, -0.3), track(32, 66.0, 0.0));
        let (u, v) = cam.radar_ground(35.0, 0.0).unwrap();
        let (w, h) = (2.5 * FOCAL / 36.52, 3.0 * FOCAL / 36.52);
        let bbox = [u - w / 2., v - h, u + w / 2., v + 2.];
        assert!(
            front_gate(&cam, &far, &bbox)
                .is_some_and(|q| q < front_gate(&cam, &near, &bbox).unwrap()),
            "the far car places better"
        );
        assert!(front_height(&far, &bbox) > MAX_TALL_M && front_height(&near, &bbox) < MAX_TALL_M);
        let tracks = vec![near, far];
        let vid_of = |_, id: i64| Some(id as u32 * 100);
        let mut kinds = Kinds::default();
        let results = [KindResult {
            time_ns: 2_000_000_000,
            view: KindView::Front,
            xyxy: bbox,
            kind: KIND_BUS,
            prob: 0.759,
        }];
        kinds.observe(
            &results,
            Some(&cam),
            |t| Some((t, tracks.clone())),
            |_, _| None,
            vid_of,
        );
        assert!(
            !kinds.votes.contains_key(&3200),
            "5.6 m tall at 66 m: not that car"
        );
        assert_eq!(
            kinds.votes[&4600].counted, 1,
            "3.0 m tall at 35 m: counted from MIN_PROB"
        );
    }

    #[test]
    fn a_new_vid_where_an_unconfirmed_truck_was_keeps_its_answers() {
        let one_answer = || {
            let mut run = Run::new();
            let bbox = box_at(&run.cam, 20., 0., 2.5, 3.5);
            for i in 0..=40 {
                let now = 1.0 + f64::from(i) * 0.05;
                run.update(now, &[track(10, 20., 0.)]);
                if i == 0 {
                    run.answer(now, bbox, KIND_BUS, 0.865);
                }
            }
            assert_eq!(run.shown(run.vid(3.0, 10)), (KIND_CAR, false));
            (run, bbox)
        };
        // The radar id ends; 0.6 s later a new id at the same place: its first answer is the second of the bus.
        let (mut run, bbox) = one_answer();
        run.update(3.6, &[track(20, 20., 0.)]);
        let new = run.vid(3.6, 20);
        assert_eq!(
            run.shown(new),
            (KIND_CAR, false),
            "nothing confirmed to show yet"
        );
        run.update(3.65, &[track(20, 20., 0.)]);
        run.answer(3.65, bbox, KIND_BUS, 0.948);
        run.update(3.7, &[track(20, 20., 0.)]);
        assert_eq!(run.shown(new), (KIND_BUS, true));
        // Too long a gap or another place: the new vid starts from no answer.
        for (t, y_rel) in [(3.9, 0.), (3.6, 2.0)] {
            let (mut run, _) = one_answer();
            run.update(t, &[track(20, 20., y_rel)]);
            run.update(t + 0.05, &[track(20, 20., y_rel)]);
            let bbox = box_at(&run.cam, 20., y_rel, 2.5, 3.5);
            run.answer(t + 0.05, bbox, KIND_BUS, 0.948);
            run.update(t + 0.1, &[track(20, 20., y_rel)]);
            assert!(
                !run.shown(run.vid(t + 0.05, 20)).1,
                "gap {t} across {y_rel}"
            );
        }
    }

    /// A box `w` x `h` m standing on the road at the radar point (d_rel, y_rel).
    fn box_at(cam: &FrontCam, d_rel: f64, y_rel: f64, w: f64, h: f64) -> [f64; 4] {
        let (u, v) = cam.radar_ground(d_rel, y_rel).unwrap();
        let x = d_rel + CAM2B;
        let (w, h) = (w * FOCAL / x, h * FOCAL / x);
        [u - w / 2., v - h, u + w / 2., v + 2.]
    }

    /// A 20 Hz radar run through the map's tracker with kind answers at the given frames: (time, points) updates,
    /// answers as (time, box, kind, prob).
    struct Run {
        tracker: crate::vehicles::Tracker,
        world: crate::world::World,
        kinds: Kinds,
        history: Vec<(u64, Vec<Track>)>,
        cam: FrontCam,
    }

    impl Run {
        fn new() -> Self {
            Self {
                tracker: crate::vehicles::Tracker::default(),
                world: crate::world::World::default(),
                kinds: Kinds::default(),
                history: Vec::new(),
                cam: FrontCam::new([0.0, 0.0, 0.0], 1.22).unwrap(),
            }
        }

        fn update(&mut self, now: f64, tracks: &[Track]) {
            let points: Vec<_> = tracks
                .iter()
                .map(|t| (t.id as u32, t.d_rel, t.y_rel, t.v_rel))
                .collect();
            self.tracker.update(now, &points, &self.world);
            self.history
                .push(((now * 1e9).round() as u64, tracks.to_vec()));
            self.kinds.apply(now, 0., self.tracker.vehicles_mut());
        }

        fn answer(&mut self, now: f64, xyxy: [f64; 4], kind: u8, prob: f64) {
            let result = KindResult {
                time_ns: (now * 1e9).round() as u64,
                view: KindView::Front,
                xyxy,
                kind,
                prob,
            };
            let (history, tracker) = (&self.history, &self.tracker);
            let near = |t: u64| {
                let (stamp, tracks) = history.iter().min_by_key(|(s, _)| s.abs_diff(t))?;
                (stamp.abs_diff(t) <= 150_000_000).then(|| (*stamp, tracks.clone()))
            };
            let vid_at =
                |stamp: u64, id: i64| tracker.vid_at(stamp as f64 * 1e-9, u32::try_from(id).ok()?);
            self.kinds
                .observe(&[result], Some(&self.cam), near, |_, _| None, vid_at);
        }

        fn vid(&self, now: f64, id: u32) -> u32 {
            self.tracker.vid_at(now, id).unwrap()
        }

        /// What a slot holding `vid` shows: (kind, confirmed), as `Assigner` reads it.
        fn shown(&self, vid: u32) -> (u8, bool) {
            let car = self
                .tracker
                .vehicles()
                .iter()
                .find(|car| car.vid == vid)
                .unwrap();
            let kind = car
                .kind
                .filter(|k| car.link == crate::vehicles::Link::Sure || k.inherited);
            (
                kind.map_or(0, |k| k.class),
                kind.is_some_and(|k| k.confirmed_at.is_finite()),
            )
        }
    }

    fn track(id: i64, d_rel: f64, y_rel: f64) -> Track {
        Track {
            id,
            d_rel,
            y_rel,
            v_rel: 0.,
        }
    }

    #[test]
    fn a_truck_seen_as_two_tracks_keeps_its_shape_on_both_vids() {
        let mut run = Run::new();
        // The truck's rear at 20 m and its cab 8 m farther, one box.
        let tracks = [track(10, 20., 0.), track(11, 28., 0.)];
        let bbox = box_at(&run.cam, 20., 0., 2.5, 3.5);
        assert!(
            tracks
                .iter()
                .all(|t| front_gate(&run.cam, t, &bbox).is_some()),
            "both tracks are in the box's gate"
        );
        for i in 0..=40 {
            let now = 1.0 + f64::from(i) * 0.05;
            run.update(now, &tracks);
            if i % 20 == 0 {
                run.answer(now, bbox, KIND_TRUCK, 0.9);
            }
        }
        let (rear, cab) = (run.vid(3.0, 10), run.vid(3.0, 11));
        assert_ne!(rear, cab);
        // FF moving between the two vids every 0.25 s keeps the truck shape.
        for i in 0..8 {
            let now = 3.0 + f64::from(i + 1) * 0.25;
            run.update(now, &tracks);
            let ff = if i % 2 == 0 { cab } else { rear };
            assert_eq!(run.shown(ff), (KIND_TRUCK, true), "FF vid {ff} at {now}");
        }
    }

    #[test]
    fn a_truck_answer_does_not_reach_the_car_in_the_next_lane() {
        let mut run = Run::new();
        // A truck 10 m ahead: up close the gate is wide enough to take the car next to it too.
        let tracks = [track(10, 10., 0.), track(12, 10., 2.9)];
        let bbox = box_at(&run.cam, 10., 0., 2.5, 3.5);
        assert!(
            tracks
                .iter()
                .all(|t| front_gate(&run.cam, t, &bbox).is_some()),
            "both tracks are in the box's gate"
        );
        for i in 0..=40 {
            let now = 1.0 + f64::from(i) * 0.05;
            run.update(now, &tracks);
            if i % 20 == 0 {
                run.answer(now, bbox, KIND_TRUCK, 0.9);
            }
        }
        let (truck, car) = (run.vid(3.0, 10), run.vid(3.0, 12));
        assert_eq!(run.shown(truck), (KIND_TRUCK, true));
        assert!(
            !run.kinds.votes.contains_key(&car),
            "the car next to it got no answer"
        );
        // The same for a car the box's car is 1.6 m beside (just over SAME_CAR_LAT_M) at 20 m.
        let mut run = Run::new();
        let tracks = [track(10, 20., 0.), track(12, 20., 1.6)];
        let bbox = box_at(&run.cam, 20., 0., 2.5, 3.5);
        assert!(front_gate(&run.cam, &tracks[1], &bbox).is_some());
        for i in 0..=40 {
            let now = 1.0 + f64::from(i) * 0.05;
            run.update(now, &tracks);
            if i % 20 == 0 {
                run.answer(now, bbox, KIND_TRUCK, 0.9);
            }
        }
        assert!(!run.kinds.votes.contains_key(&run.vid(3.0, 12)));
    }

    /// A truck confirmed on radar id 10 at (20, 0) from 1 s to 3 s.
    fn confirmed_truck(y_rel: f64) -> (Run, u32) {
        let mut run = Run::new();
        let bbox = box_at(&run.cam, 20., y_rel, 2.5, 3.5);
        for i in 0..=40 {
            let now = 1.0 + f64::from(i) * 0.05;
            run.update(now, &[track(10, 20., y_rel)]);
            if i % 20 == 0 {
                run.answer(now, bbox, KIND_TRUCK, 0.9);
            }
        }
        let vid = run.vid(3.0, 10);
        assert_eq!(run.shown(vid), (KIND_TRUCK, true));
        (run, vid)
    }

    #[test]
    fn a_new_vid_where_a_confirmed_truck_was_shows_the_truck_at_once() {
        // The truck's radar id ends; 0.6 s later (past the tracker's handoff gap) a new id at the same place.
        let (mut run, old) = confirmed_truck(0.);
        run.update(3.6, &[track(20, 20., 0.)]);
        let new = run.vid(3.6, 20);
        assert_ne!(new, old);
        assert_eq!(run.shown(new), (KIND_TRUCK, true));
        // The same radar id jumps 7 m to the cab: the tracker starts a new vid for it.
        let (mut run, old) = confirmed_truck(0.);
        run.update(3.05, &[track(10, 27., 0.)]);
        let new = run.vid(3.05, 10);
        assert_ne!(new, old);
        assert_eq!(run.shown(new), (KIND_TRUCK, true));
        // Too long a gap, or another place: nothing to take.
        let (mut run, _) = confirmed_truck(0.);
        run.update(3.9, &[track(20, 20., 0.)]);
        assert_eq!(
            run.shown(run.vid(3.9, 20)),
            (0, false),
            "the truck was seen 0.9 s ago"
        );
        let (mut run, _) = confirmed_truck(0.);
        run.update(3.6, &[track(20, 20., 2.0)]);
        assert_eq!(run.shown(run.vid(3.6, 20)), (0, false), "2 m across");
        // The vote taken is the new vid's own: its own answers flip it.
        let (mut run, _) = confirmed_truck(0.);
        let bbox = box_at(&run.cam, 20., 0., 1.8, 1.5);
        for i in 0..=100 {
            let now = 3.6 + f64::from(i) * 0.05;
            run.update(now, &[track(20, 20., 0.)]);
            if i % 20 == 0 {
                run.answer(now, bbox, KIND_CAR, 0.9);
            }
        }
        assert_eq!(
            run.shown(run.vid(8.6, 20)),
            (KIND_CAR, true),
            "four car answers"
        );
    }

    #[test]
    fn a_taken_vote_is_passed_on_again_only_after_an_own_answer_agrees() {
        // The truck's id ends, a new id takes its vote; that id ends too and a third starts there.
        let (mut run, _) = confirmed_truck(0.);
        run.update(3.6, &[track(20, 20., 0.)]);
        assert_eq!(run.shown(run.vid(3.6, 20)), (KIND_TRUCK, true));
        run.update(4.2, &[track(30, 20., 0.)]);
        assert_eq!(
            run.shown(run.vid(4.2, 30)),
            (0, false),
            "not taken from a vid that took it"
        );
        // One own truck answer on the second vid lets it pass the vote on.
        let (mut run, _) = confirmed_truck(0.);
        let bbox = box_at(&run.cam, 20., 0., 2.5, 3.5);
        for t in [3.6, 3.85] {
            run.update(t, &[track(20, 20., 0.)]);
        }
        run.answer(3.85, bbox, KIND_TRUCK, 0.9);
        run.update(3.9, &[track(20, 20., 0.)]);
        run.update(4.5, &[track(30, 20., 0.)]);
        assert_eq!(run.shown(run.vid(4.5, 30)), (KIND_TRUCK, true));
    }

    #[test]
    fn an_unsure_link_shows_the_kind_it_took_but_not_one_of_two_shapes() {
        // Two confirmed trucks; a new id between them is an Ambiguous link.
        let mut run = Run::new();
        let tracks = [track(10, 20., -0.4), track(11, 20., 0.6)];
        for i in 0..=40 {
            let now = 1.0 + f64::from(i) * 0.05;
            run.update(now, &tracks);
            if i % 20 == 0 {
                for t in &tracks {
                    run.answer(
                        now,
                        box_at(&run.cam, 20., t.y_rel, 1.0, 3.5),
                        KIND_TRUCK,
                        0.9,
                    );
                }
            }
        }
        assert!(tracks
            .iter()
            .all(|t| run.shown(run.vid(3.0, t.id as u32)) == (KIND_TRUCK, true)));
        run.update(3.3, &[track(20, 20., 0.)]);
        let vid = run.vid(3.3, 20);
        let car = run
            .tracker
            .vehicles()
            .iter()
            .find(|car| car.vid == vid)
            .unwrap();
        assert_eq!(car.link, crate::vehicles::Link::Ambiguous);
        assert_eq!(run.shown(vid), (KIND_TRUCK, true));
        // A truck and a car there: which one it is is not known.
        let mut run = Run::new();
        for i in 0..=40 {
            let now = 1.0 + f64::from(i) * 0.05;
            run.update(now, &tracks);
            if i % 20 == 0 {
                run.answer(now, box_at(&run.cam, 20., -0.4, 1.0, 3.5), KIND_TRUCK, 0.9);
                run.answer(now, box_at(&run.cam, 20., 0.6, 1.0, 1.5), KIND_CAR, 0.9);
            }
        }
        run.update(3.3, &[track(20, 20., 0.)]);
        assert_eq!(run.shown(run.vid(3.3, 20)), (0, false));
    }

    /// Ask about `vid` at 20 Hz from `from` for `secs`; how long it was wanted.
    fn ask_for(kinds: &mut Kinds, vid: u32, from: f64, secs: f64) -> f64 {
        let steps = (secs / 0.05).round() as usize;
        (0..steps)
            .filter(|i| kinds.wanted(vid, from + *i as f64 * 0.05))
            .count() as f64
            * 0.05
    }

    fn answer(kinds: &mut Kinds, vid: u32, t: f64, kind: u8, prob: f64) {
        kinds.count(vid, t, kind, prob, f64::NAN);
    }

    #[test]
    fn an_unconfirmed_car_is_asked_about_two_rounds_at_most() {
        let mut kinds = Kinds::default();
        // Never answered: 12 s, ASK_AGAIN_S (10 s) rest, 12 s more, then never again.
        let first = ask_for(&mut kinds, 3, 0.0, 15.0);
        assert!((first - ASK_S).abs() < 0.11, "{first}");
        assert_eq!(ask_for(&mut kinds, 3, 15.0, 6.5), 0.0, "resting");
        let second = ask_for(&mut kinds, 3, 22.2, 15.0);
        assert!((second - ASK_S).abs() < 0.11, "{second}");
        assert_eq!(ask_for(&mut kinds, 3, 40.0, 300.0), 0.0, "two rounds only");
        // Answered but never sure: the eighth answer ends the round.
        let mut unsure = Kinds::default();
        for i in 0..ASK_ANSWERS {
            assert!(unsure.wanted(4, f64::from(i)));
            answer(&mut unsure, 4, f64::from(i), KIND_TRUCK, 0.7);
        }
        assert!(!unsure.wanted(4, 8.0));
        assert!(!unsure.votes[&4].confirmed());
        // Out of the slots ahead is not asking time.
        let mut gap = Kinds::default();
        assert!(gap.wanted(5, 0.0));
        assert!(gap.wanted(5, 30.0));
        assert!(gap.asks[&5].asked_s <= ASK_STEP_S);
    }

    #[test]
    fn a_road_frame_exposed_just_before_the_recheck_serves_it() {
        let mut kinds = Kinds::default();
        answer(&mut kinds, 1, 0.0, KIND_CAR, 0.9);
        answer(&mut kinds, 1, 1.0, KIND_CAR, 0.9);
        assert!(kinds.wanted(1, 6.0));
        kinds.front_frame(5_700_000_000);
        assert!(
            kinds.wanted(1, 6.5),
            "a frame from before the last radar update does not"
        );
        kinds.front_frame(5_940_000_000);
        assert!(
            !kinds.wanted(1, 7.0),
            "the newest frame at the recheck's radar update, 60 ms older, does"
        );
    }

    #[test]
    fn confirmed_cars_are_rechecked_together_and_asked_more_on_a_disagreement() {
        let mut kinds = Kinds::default();
        for vid in [1, 2] {
            answer(&mut kinds, vid, 0.0, KIND_CAR, 0.9);
            answer(&mut kinds, vid, 1.0, KIND_CAR, 0.9);
            assert!(kinds.votes[&vid].confirmed());
        }
        assert!(
            !kinds.wanted(1, 1.0) && !kinds.wanted(2, 5.9),
            "the first recheck RECHECK_S after the confirmation"
        );
        assert!(
            kinds.wanted(1, 6.0) && kinds.wanted(2, 6.0),
            "it opens for both"
        );
        kinds.front_frame(6_200_000_000);
        assert!(
            !kinds.wanted(1, 6.5) && !kinds.wanted(2, 6.5),
            "one road frame serves every car"
        );
        assert!(!kinds.wanted(1, 10.9));
        assert!(
            kinds.wanted(1, 11.0) && kinds.wanted(2, 11.0),
            "the next one RECHECK_S later"
        );
        assert!(
            !kinds.wanted(1, 15.1),
            "unserved, it ends after RECHECK_ASK_S"
        );
        // Frames per minute while nothing disagrees: one per recheck.
        let mut frames = 0;
        for i in 0..1200 {
            let now = 16.0 + f64::from(i) * 0.05;
            if kinds.wanted(1, now) {
                frames += 1;
                kinds.front_frame((now * 1e9) as u64);
            }
        }
        assert_eq!(frames, 12);
        // A truck answer for car 1 asks at the full pace until a car answer comes back.
        answer(&mut kinds, 1, 76.0, KIND_TRUCK, 0.9);
        assert!(kinds.asks[&1].flipping);
        assert!(kinds.wanted(2, 76.5), "the next recheck");
        kinds.front_frame(76_500_000_000);
        assert!(
            kinds.wanted(1, 76.6) && !kinds.wanted(2, 76.6),
            "car 1 alone at the full pace"
        );
        answer(&mut kinds, 1, 77.0, KIND_CAR, 0.9);
        assert!(!kinds.wanted(1, 77.5), "the confirmed shape came back");
        assert_eq!(kinds.votes[&1].shown, KIND_CAR);
        // Four truck answers flip it, and asking stops with the flip.
        for t in [85.0, 86.0, 87.0, 88.0] {
            answer(&mut kinds, 1, t, KIND_TRUCK, 0.9);
            kinds.wanted(1, t + 0.5);
        }
        assert_eq!(kinds.votes[&1].shown, KIND_TRUCK);
        assert!(!kinds.asks[&1].flipping);
        // An answer that never settles it is asked about for FLIP_ASK_S at most.
        answer(&mut kinds, 2, 95.0, KIND_TRUCK, 0.9);
        let asked = ask_for(&mut kinds, 2, 95.0, 40.0);
        assert!(asked < FLIP_ASK_S + 8.0 * RECHECK_ASK_S, "{asked}");
        assert!(kinds.asks[&2].flip_asked_s >= FLIP_ASK_S && !kinds.asks[&2].flipping);
    }

    #[test]
    fn an_answer_goes_to_the_car_its_track_was_at_the_frame_time() {
        use crate::vehicles::{LinkGates, Tracker};
        use crate::world::World;
        let world = World::default();
        let mut tracker = Tracker::new(LinkGates::BODY);
        // Radar id 10 is one car at 1.00 s and another one at 1.05 s (det_rules same id lateral jump).
        tracker.update(1., &[(10, 20., 0., 0.), (11, 20., 1.6, 0.)], &world);
        tracker.update(1.05, &[(10, 20., 1.6, 0.)], &world);
        let (old, new) = (
            tracker.vid_at(1., 10).unwrap(),
            tracker.vid_at(1.05, 10).unwrap(),
        );
        assert_ne!(old, new);
        let cam = FrontCam::new([0.0, 0.0, 0.0], 1.22).unwrap();
        let (u, v) = cam.radar_ground(20.0, 0.0).unwrap();
        let (w, h) = (1.8 * FOCAL / 21.52, 2.6 * FOCAL / 21.52);
        let bbox = [u - w / 2., v - h, u + w / 2., v + 2.];
        let history = [
            (
                1_000_000_000u64,
                vec![Track {
                    id: 10,
                    d_rel: 20.,
                    y_rel: 0.,
                    v_rel: 0.,
                }],
            ),
            (
                1_050_000_000,
                vec![Track {
                    id: 10,
                    d_rel: 20.,
                    y_rel: 1.6,
                    v_rel: 0.,
                }],
            ),
        ];
        let near = |t: u64| {
            let (stamp, tracks) = history.iter().min_by_key(|(s, _)| s.abs_diff(t))?;
            (stamp.abs_diff(t) <= 150_000_000).then(|| (*stamp, tracks.clone()))
        };
        let vid_at =
            |stamp: u64, id: i64| tracker.vid_at(stamp as f64 * 1e-9, u32::try_from(id).ok()?);
        let mut kinds = Kinds::default();
        // The answer for the 1.00 s frame arrives after the handoff.
        let result = KindResult {
            time_ns: 1_000_000_000,
            view: KindView::Front,
            xyxy: bbox,
            kind: KIND_TRUCK,
            prob: 0.9,
        };
        kinds.observe(&[result], Some(&cam), near, |_, _| None, vid_at);
        assert!(kinds.votes.contains_key(&old) && !kinds.votes.contains_key(&new));
        // A frame farther than the tolerance from every record is dropped.
        let far = KindResult {
            time_ns: 1_300_000_000,
            ..result
        };
        kinds.observe(&[far], Some(&cam), near, |_, _| None, vid_at);
        assert_eq!((kinds.votes.len(), kinds.votes[&old].counted), (1, 1));
    }

    #[test]
    fn a_radar_point_projects_back_onto_its_ground_pixel() {
        let cam = FrontCam::new([0.0, 0.02, -0.01], 1.22).unwrap();
        let (u, v) = cam.radar_ground(18.0, 1.5).unwrap();
        let (x, y) = cam.ground_from_pixel(u, v).unwrap();
        assert!(
            (x - (18.0 + CAM2B)).abs() < 1e-6 && (y + 1.5).abs() < 1e-6,
            "{x} {y}"
        );
        assert!(FrontCam::new([f64::NAN, 0., 0.], 1.2).is_none());
    }

    #[test]
    fn a_front_box_takes_the_track_under_it() {
        let cam = FrontCam::new([0.0, 0.0, 0.0], 1.22).unwrap();
        let track = |id, d_rel, y_rel| Track {
            id,
            d_rel,
            y_rel,
            v_rel: 0.,
        };
        let ahead = track(7, 20.0, 0.0);
        let (u, v) = cam.radar_ground(20.0, 0.0).unwrap();
        // A 1.8 m wide, 2.6 m high truck at 21.5 m from the camera.
        let w = 1.8 * FOCAL / 21.52;
        let h = 2.6 * FOCAL / 21.52;
        let bbox = [u - w / 2., v - h, u + w / 2., v + 2.];
        assert!(front_gate(&cam, &ahead, &bbox).is_some_and(|q| q < 0.01));
        assert_eq!(
            front_gate(&cam, &track(8, 20.0, 3.5), &bbox),
            None,
            "the next lane"
        );
        assert_eq!(
            front_gate(&cam, &track(9, 45.0, 0.0), &bbox),
            None,
            "farther than the box's ground point"
        );
        let results = [KindResult {
            time_ns: 2_000_000_000,
            view: KindView::Front,
            xyxy: bbox,
            kind: KIND_TRUCK,
            prob: 0.9,
        }];
        let mut kinds = Kinds::default();
        let tracks = vec![ahead, track(8, 20.0, 3.5)];
        let vid_of = |_, id: i64| (id == 7).then_some(70);
        kinds.observe(
            &results,
            Some(&cam),
            |t| Some((t, tracks.clone())),
            |_, _| None,
            vid_of,
        );
        let later = [KindResult {
            time_ns: 3_000_000_000,
            ..results[0]
        }];
        kinds.observe(
            &later,
            Some(&cam),
            |t| Some((t, tracks.clone())),
            |_, _| None,
            vid_of,
        );
        assert_eq!(kinds.votes[&70].shown, KIND_TRUCK);
        assert!(kinds.votes[&70].confirmed_at.is_finite());
        let side = [KindResult {
            view: KindView::Side(Side::Left),
            ..later[0]
        }];
        let before = kinds.votes.clone();
        kinds.observe(
            &side,
            Some(&cam),
            |t| Some((t, tracks.clone())),
            |_, _| Some(vec![Cand::at(det_rules::View::SideL, 20.0, 0.0)]),
            vid_of,
        );
        assert_eq!(kinds.votes, before, "side answers are not used");
    }

    #[test]
    fn nan_probability_and_nan_coordinates_are_rejected() {
        let mut vote = Vote::new();
        assert!(vote.observe(0.0, KIND_CAR, 0.9, f64::NAN));
        assert_eq!(vote.streak, (KIND_CAR, 1));
        assert!(
            !vote.observe(1.0, KIND_TRUCK, f64::NAN, f64::NAN),
            "NaN prob must not count"
        );
        assert_eq!(
            vote.streak,
            (KIND_CAR, 1),
            "NaN prob must not break an active car streak"
        );
        assert!(
            !vote.observe(1.0, KIND_CAR, f64::NAN, f64::NAN),
            "NaN prob must not confirm"
        );
        assert!(!vote.confirmed());

        use crate::vehicles::{Flags, History, Link};
        let make_car = |vid, born, seen_radar, wx, wy| Vehicle {
            vid,
            wx,
            wy,
            vx: 10.,
            vy: 0.,
            off: 0.,
            u: 0.5,
            u_slot: 0.5,
            ids: History::default(),
            hist: History::default(),
            link: Link::Sure,
            kind: None,
            seen_radar,
            seen_vision: f64::NEG_INFINITY,
            born,
            flags: Flags::default(),
            radar_id: Some(vid),
            oncoming: false,
            oncoming_since: f64::NAN,
            onward_since: f64::NAN,
        };
        let mut kinds = Kinds::default();
        kinds.count(1, 0.0, KIND_TRUCK, 0.9, f64::NAN);
        kinds.count(1, 1.0, KIND_TRUCK, 0.9, f64::NAN);
        assert!(kinds.votes[&1].confirmed());

        let mut cars = vec![
            make_car(1, 0.0, 1.5, 20., 0.),
            make_car(2, 2.0, 2.0, f32::NAN, 0.),
            make_car(3, 2.0, 2.0, 25., f32::NAN),
        ];
        kinds.apply(2.0, 0.0, &mut cars);
        assert!(
            !kinds.votes.contains_key(&2),
            "NaN wx must not inherit confirmed kind"
        );
        assert!(
            !kinds.votes.contains_key(&3),
            "NaN wy must not inherit confirmed kind"
        );

        let mut cars_nan_heading = vec![
            make_car(1, 0.0, 1.5, 20., 0.),
            make_car(4, 2.0, 2.0, 25., 0.),
        ];
        kinds.apply(2.0, f64::NAN, &mut cars_nan_heading);
        assert!(
            !kinds.votes.contains_key(&4),
            "NaN heading must not inherit confirmed kind"
        );
    }
    #[test]
    fn a_live_bus_does_not_give_its_vote_to_a_new_suv_in_the_next_lane() {
        use crate::vehicles::{Flags, History, Link};
        let make_car = |vid, born, seen_radar, wx, wy| Vehicle {
            vid,
            wx,
            wy,
            vx: 10.,
            vy: 0.,
            off: 0.,
            u: 0.5,
            u_slot: 0.5,
            ids: History::default(),
            hist: History::default(),
            link: Link::Sure,
            kind: None,
            seen_radar,
            seen_vision: f64::NEG_INFINITY,
            born,
            flags: Flags::default(),
            radar_id: Some(vid),
            oncoming: false,
            oncoming_since: f64::NAN,
            onward_since: f64::NAN,
        };
        let mut kinds = Kinds::default();
        kinds.count(1, 0.0, KIND_BUS, 0.99, 3.0);
        kinds.count(2, 1.0, KIND_CAR, 0.95, 1.7);
        let bus = make_car(1, 0.0, 1.5, 13.2, 0.95);
        let suv = |vid, born, seen| Vehicle {
            u_slot: -0.45,
            u: -0.45,
            ..make_car(vid, born, seen, 4.2, 2.45)
        };
        let mut cars = [bus, suv(2, 1.0, 1.45), suv(3, 1.5, 1.5)];
        kinds.apply(1.5, 0.0, &mut cars);
        assert_eq!(cars[0].kind.unwrap().class, KIND_BUS);
        assert_eq!(kinds.votes[&3].pending(), Some(KIND_CAR));
        assert!(!kinds.votes[&3].confirmed());
    }

    #[test]
    fn far_small_box_defers_car_confirm_and_fast_flips_tall_truck() {
        // Distant/small front box must not confirm CAR early.
        let mut vote = Vote::new();
        vote.observe_with(0.0, KIND_CAR, 0.75, 1.66, false);
        vote.observe_with(1.0, KIND_CAR, 0.76, 1.66, false);
        assert!(
            !vote.confirmed(),
            "far/small box must not lock CAR confirmation"
        );
        // Tall truck answers at 0.6 s MNN cadence (>= GAP_S=0.45) confirm immediately.
        vote.observe_with(1.6, KIND_TRUCK, 0.85, 3.3, false);
        vote.observe_with(2.2, KIND_TRUCK, 0.72, 3.3, false);
        assert_eq!((vote.shown, vote.confirmed()), (KIND_TRUCK, true));

        // Confirmed CAR flips to TRUCK in 2 votes when prob >= 0.90 and height >= 2.5 m.
        let mut confirmed_car = Vote::new();
        confirmed_car.observe_with(0.0, KIND_CAR, 0.85, 1.6, true);
        confirmed_car.observe_with(0.6, KIND_CAR, 0.85, 1.6, true);
        assert!(confirmed_car.confirmed() && confirmed_car.shown == KIND_CAR);
        confirmed_car.observe_with(5.0, KIND_TRUCK, 0.95, 3.3, true);
        assert_eq!(confirmed_car.shown, KIND_CAR);
        confirmed_car.observe_with(5.6, KIND_TRUCK, 0.96, 3.4, true);
        assert_eq!(
            (confirmed_car.shown, confirmed_car.confirmed_at),
            (KIND_TRUCK, 5.6)
        );

        // Yellow Staria (< MIN_TRUCK_HEIGHT_M = 2.05 m) must never flip to TRUCK.
        let mut staria = Vote::new();
        staria.observe_with(0.0, KIND_CAR, 0.85, 1.85, true);
        staria.observe_with(0.6, KIND_CAR, 0.85, 1.85, true);
        for t in [5.0, 5.6, 6.2, 6.8] {
            assert!(!staria.observe_with(t, KIND_BUS, 0.99, 1.92, true));
        }
        assert_eq!(staria.shown, KIND_CAR);
    }

    #[test]
    fn truck_max_car_confirm_height_far_budget_and_near_wake() {
        // 1. Confirmed TRUCK (>= 2.55 m tall) must never revert to CAR (488--42 58s regression).
        let mut truck = Vote::new();
        truck.observe_with(0.0, KIND_TRUCK, 0.96, 2.9, true);
        assert!(truck.confirmed() && truck.shown == KIND_TRUCK);
        for t in [5.0, 5.6, 6.2, 6.8, 7.4] {
            assert!(!truck.observe_with(t, KIND_CAR, 0.95, 2.9, true));
        }
        assert_eq!(truck.shown, KIND_TRUCK);

        // 2. Far target (> 45 m) does not burn Ask budget; entering < 35 m wakes resting Ask immediately.
        let mut kinds = Kinds::default();
        for i in 0..400 {
            // 20 s at 55 m -> still wanted, budget not burned!
            assert!(kinds.wanted_at_range(10, i as f64 * 0.05, 55.0));
        }
        // Now exhaust round 1 at 40 m (between 35 and 45 m) so it enters rest.
        for i in 400..660 {
            let _ = kinds.wanted_at_range(10, i as f64 * 0.05, 40.0);
        }
        assert!(
            !kinds.wanted_at_range(10, 33.1, 40.0),
            "should be resting at 40 m"
        );
        // Entering < 35 m wakes immediately!
        assert!(
            kinds.wanted_at_range(10, 33.2, 30.0),
            "entering < 35 m must wake resting Ask"
        );

        // 3. Bumper CAR sub-box enclosed in tall (>= 2.05 m) box is suppressed.
        let cam = FrontCam::new([0.0, 0.0, 0.0], 1.22).unwrap();
        let tr = Track {
            id: 77,
            d_rel: 18.0,
            y_rel: 0.0,
            v_rel: 0.0,
        };
        let (u, v) = cam.radar_ground(tr.d_rel, tr.y_rel).unwrap();
        let tall_h = 3.0 * FOCAL / (tr.d_rel + CAM2B);
        let bumper_h = 1.2 * FOCAL / (tr.d_rel + CAM2B);
        let tall_box = [u - 60., v - tall_h, u + 60., v];
        let bumper_box = [u - 50., v - bumper_h, u + 50., v];
        let mut k2 = Kinds::default();
        for frame_idx in 0..3u64 {
            let t_ns = (frame_idx + 1) * 1_000_000_000;
            let res = [
                KindResult {
                    time_ns: t_ns,
                    view: KindView::Front,
                    xyxy: bumper_box,
                    kind: KIND_CAR,
                    prob: 0.95,
                },
                KindResult {
                    time_ns: t_ns,
                    view: KindView::Front,
                    xyxy: tall_box,
                    kind: KIND_TRUCK,
                    prob: 0.92,
                },
            ];
            k2.observe_matches(&res, &cam, |t| Some((t, vec![tr])), |_, _| None);
        }
        assert_eq!(k2.confirmed_kind(77), Some(KIND_TRUCK));
    }

    /// A night box truck: the detector finds its body only as an unsure truck, the classifier answers car about the
    /// bumper box under it (498 segment 1, 0:16).
    #[test]
    fn three_tall_bodies_confirm_a_truck_the_classifier_calls_a_car() {
        let cam = FrontCam::new([0.0, 0.0, 0.0], 1.22).unwrap();
        let track = |d_rel| Track {
            id: 143,
            d_rel,
            y_rel: 0.0,
            v_rel: 0.0,
        };
        let body = |d_rel| box_at(&cam, d_rel, 0.0, 2.6, 3.4);
        let bumper = |d_rel| box_at(&cam, d_rel, 0.0, 1.8, 1.0);
        let answer = |kinds: &mut Kinds, t: f64, d_rel: f64| {
            let result = KindResult {
                time_ns: (t * 1e9) as u64,
                view: KindView::Front,
                xyxy: bumper(d_rel),
                kind: KIND_CAR,
                prob: 0.95,
            };
            kinds.observe_matches(&[result], &cam, |t| Some((t, vec![track(d_rel)])), |_, _| None);
        };
        let mut kinds = Kinds::default();
        kinds.observe_body(143, 1.0, 5, &track(26.0), &body(26.0));
        answer(&mut kinds, 1.6, 24.0);
        kinds.observe_body(143, 1.6, 5, &track(23.0), &body(23.0));
        assert_eq!(kinds.confirmed_kind(143), None, "two tall bodies and a car answer");
        kinds.observe_body(143, 3.6, 7, &track(13.0), &body(13.0));
        assert_eq!(kinds.confirmed_kind(143), Some(KIND_TRUCK));
        // The classifier's car answer about the same frame comes after it: it does not turn the truck into a car.
        answer(&mut kinds, 3.6, 13.0);
        answer(&mut kinds, 4.4, 10.0);
        assert_eq!(kinds.confirmed_kind(143), Some(KIND_TRUCK));
    }

    #[test]
    fn only_a_whole_tall_body_near_and_inside_the_frame_counts() {
        let cam = FrontCam::new([0.0, 0.0, 0.0], 1.22).unwrap();
        let track = |d_rel| Track {
            id: 7,
            d_rel,
            y_rel: 0.0,
            v_rel: 0.0,
        };
        let confirms = |d_rel: f64, xyxy: [f64; 4]| {
            let mut kinds = Kinds::default();
            for t in [1.0, 2.0, 3.0] {
                kinds.observe_body(7, t, 7, &track(d_rel), &xyxy);
            }
            kinds.confirmed_kind(7)
        };
        assert_eq!(confirms(20.0, box_at(&cam, 20.0, 0.0, 2.6, 3.4)), Some(KIND_TRUCK));
        assert_eq!(confirms(20.0, box_at(&cam, 20.0, 0.0, 2.6, 2.8)), None, "lower than TALL_BODY_M");
        assert_eq!(confirms(20.0, box_at(&cam, 20.0, 0.0, 3.3, 3.4)), None, "a wide box: two cars side by side");
        assert_eq!(confirms(40.0, box_at(&cam, 40.0, 0.0, 2.6, 3.4)), None, "beyond TALL_BODY_RANGE_M");
        let mut side = box_at(&cam, 20.0, 0.0, 2.6, 3.4);
        side[2] = 1344.0;
        assert_eq!(confirms(20.0, side), None, "cut at the frame's side");
        let mut bonnet = box_at(&cam, 20.0, 0.0, 2.6, 3.4);
        bonnet[3] = FRONT_BOTTOM;
        assert_eq!(confirms(20.0, bonnet), None, "cut at the bonnet");
        // Two bodies, then one more 10 s later: they are not one run.
        let mut kinds = Kinds::default();
        let body = box_at(&cam, 20.0, 0.0, 2.6, 3.4);
        for t in [1.0, 2.0, 12.5] {
            kinds.observe_body(7, t, 7, &track(20.0), &body);
        }
        assert_eq!(kinds.confirmed_kind(7), None);
        // A confirmed car is left to the classifier's flip rule.
        let mut car = Kinds::default();
        car.count(7, 0.0, KIND_CAR, 0.95, 1.5);
        car.count(7, 1.0, KIND_CAR, 0.95, 1.5);
        for t in [2.0, 3.0, 4.0] {
            car.observe_body(7, t, 7, &track(20.0), &body);
        }
        assert_eq!(car.confirmed_kind(7), Some(KIND_CAR));
    }

    #[test]
    fn repeated_detector_bodies_correct_car_votes_and_preserve_short_vans() {
        let cam = FrontCam::new([0.0; 3], 1.22).unwrap();
        let track = |d_rel| Track { id: 7, d_rel, y_rel: 0., v_rel: 0. };
        for (height, aspect, distance, scores, want) in [
            (2.93, 1.05, 18.0, [0.78, 0.84, 0.87], KIND_TRUCK),
            (3.3, 0.83, 15.0, [0.60, 0.72, 0.80], KIND_TRUCK),
            (2.65, 1.14, 24.0, [0.74, 0.80, 0.76], KIND_TRUCK),
            (2.18, 0.92, 36.0, [0.60, 0.596, 0.73], KIND_TRUCK),
            (1.99, 0.92, 30.0, [0.85, 0.90, 0.92], KIND_CAR),
            (2.18, 0.92, 30.0, [0.60, 0.60, 0.60], KIND_CAR),
        ] {
            let mut kinds = Kinds::default();
            kinds.count(7, 0.0, KIND_CAR, 0.74, 1.9);
            kinds.count(7, 0.5, KIND_CAR, 0.86, 1.9);
            for (i, confidence) in scores.into_iter().enumerate() {
                let t = 1.0 + 0.6 * i as f64;
                let bbox = box_at(&cam, distance, 0., height / aspect, height);
                kinds.observe_detector_body(7, t, &track(distance), &FrontBox {
                    detection: crate::vision::Box { xyxy: bbox, confidence, class_id: COCO_TRUCK },
                    cut: false,
                });
            }
            assert_eq!(kinds.confirmed_kind(7), Some(want), "height {height}, aspect {aspect}, scores {scores:?}");
        }
    }

    #[test]
    fn a_weak_car_answer_on_a_repeated_truck_body_does_not_confirm() {
        let mut vote = Vote::new();
        vote.observe(0.6, KIND_CAR, 0.737, 2.18);
        vote.observe_strong_body(1.2, COCO_TRUCK, 0.60);
        vote.observe_strong_body(1.8, COCO_TRUCK, 0.596);
        let mut outside_window = vote;
        assert!(outside_window.observe(2.0, KIND_CAR, 0.859, 2.18));
        assert!(outside_window.confirmed());
        assert!(vote.observe(1.86, KIND_CAR, 0.859, 2.18));
        assert!(!vote.confirmed());

        vote.observe_strong_body(2.4, COCO_TRUCK, 0.729);
        assert!(vote.confirmed());
        assert_eq!(vote.shown, KIND_TRUCK);
    }

    #[test]
    fn passenger_protection_requires_two_distinct_capture_times() {
        let mut vote = Vote::new();
        assert!(vote.observe(1.0, KIND_CAR, 0.99, 2.12));
        assert!(!vote.observe(1.0, KIND_CAR, 0.99, 2.12));
        assert!(!vote.observe(1.2, KIND_CAR, 0.99, 2.12));
        assert!(!vote.observe(0.9, KIND_CAR, 0.99, 2.12));
        assert!(!vote.sure_car);
        assert!(vote.observe(1.6, KIND_CAR, 0.99, 2.12));
        assert!(vote.sure_car);
    }

    #[test]
    fn a_roof_box_cannot_override_a_confident_passenger_classification() {
        let cam = FrontCam::new([0.0; 3], 1.22).unwrap();
        let track = Track { id: 7, d_rel: 29., y_rel: 0., v_rel: 0. };
        let xyxy = box_at(&cam, track.d_rel, 0.0, 1.9, 2.12);
        let mut kinds = Kinds::default();
        kinds.count(7, 0.0, KIND_CAR, 0.99, 2.12);
        kinds.count(7, 0.6, KIND_CAR, 0.98, 2.12);
        for t in [1.2, 1.8, 2.4, 3.0, 3.6] {
            let detection = crate::vision::Box { xyxy, confidence: 0.75, class_id: COCO_BUS };
            kinds.observe_detector_body(7, t, &track, &FrontBox { detection, cut: false });
            assert_eq!(kinds.confirmed_kind(7), Some(KIND_CAR));
        }
    }

    #[test]
    fn a_clipped_close_bus_uses_the_visible_ground_contact_for_its_height() {
        let cam = FrontCam::new([0., -0.008, 0.], 1.22).unwrap();
        let track = Track { id: 7, d_rel: 8.25, y_rel: -3.15, v_rel: 3.7 };
        let bbox = [813.8, 2.2, 1341.2, 601.1];
        assert!(front_height(&track, &bbox) > MAX_TALL_M);
        let answer = KindResult {
            time_ns: 1_000_000_000, view: KindView::Front, xyxy: bbox, kind: KIND_BUS, prob: 0.96,
        };
        let mut kinds = Kinds::default();
        kinds.observe_matches(&[answer], &cam, |t| Some((t, vec![track])), |_, _| None);
        assert_eq!(kinds.confirmed_kind(7), Some(KIND_BUS));

        let mut kinds = Kinds::default();
        let farther = Track { d_rel: 15.0, ..track };
        kinds.observe_matches(&[answer], &cam, |t| Some((t, vec![farther])), |_, _| None);
        assert_eq!(kinds.confirmed_kind(7), None);
    }
}
