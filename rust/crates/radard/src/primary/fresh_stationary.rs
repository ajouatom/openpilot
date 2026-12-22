//! joongyu01 tunnel FCW gate (carrot-wip-dev `primary.py`
//! `_fresh_stationary_blocked`, `_vision_jumped`, `_moving_lead_shield_d_rel`;
//! commits 9727f3bc5, 0e262a282).
//!
//! 11-08 tunnel FCW (02_logs/measurements.md s52, s53): the vision lead jumped
//! (24 -> 23 m but 7.3 -> 3.8 m/s, then 37.5 -> 18.9 m) onto stationary
//! reflectors 12-24 m short of the lead we kept measuring, and `match_moving`
//! adopted them as fresh identities at once. Right after such a jump a fresh
//! stationary-class track that sits between us and a central moving front
//! track is left to `match_stationary` for a few frames; a track continuous
//! with last frame's lead is not fresh.

use super::constants::{
    STATIONARY_CLOSER_THAN_MOVING_MIN_DREL_GAIN_M, STATIONARY_MAX_ABS_VLEAD_MPS,
    STATIONARY_RADAR_ONLY_FRONT_MIN_TRACK_STATE, VISION_CORROBORATED_MIN_OBSERVED_S,
};
use crate::{
    model::VisionLead,
    path::Path,
    point::{Identity, Point},
};
use indexmap::IndexMap;

pub const VISION_LEAD_MAX_POSITION_JUMP_M: f64 = 2.5;
pub const VISION_LEAD_MAX_SPEED_JUMP_MPS: f64 = 3.0;
pub const VISION_LEAD_MAX_GAP_S: f64 = 0.15;
/// The recorded phantoms lasted 1, 1, 3 and 1 frames.
pub const FRESH_STATIONARY_VISION_CONTINUITY_FRAMES: usize = 3;
/// Reflectors read 0.0-0.2 m/s; a car creeping at 3 m/s is not gated.
pub const FRESH_STATIONARY_GATE_MAX_ABS_VLEAD_MPS: f64 = 1.5;
pub const MOVING_LEAD_SHIELD_MAX_DPATH_M: f64 = 1.0;
/// The lead was 12-24 m beyond the reflectors; a car far ahead is no shield.
pub const MOVING_LEAD_SHIELD_MAX_GAP_M: f64 = 40.0;

/// One per matcher. Like the Python fields, it is not cleared by `Matcher::reset`.
#[derive(Default)]
pub struct FreshStationaryGate {
    /// Time of the current matcher frame (`_match_time_s`).
    time: Option<f64>,
    vision_previous: Option<(f64, VisionLead)>,
    vision_continuous_frames: usize,
    /// The last point `match_moving` returned, with its frame time.
    moving_selected: Option<(f64, Point)>,
    /// Fresh stationary-class tracks 3..40 m short of this are left to
    /// `match_stationary` this frame (`None` is Python's -inf).
    shield_d_rel: Option<f64>,
}

impl FreshStationaryGate {
    /// Start of a matcher frame: count the frames the vision lead has moved
    /// plausibly. The first measured primary point gives the ego speed.
    pub fn begin(&mut self, vision: Option<VisionLead>, time: Option<f64>, points: &[Point]) {
        self.time = time;
        let v_ego = points
            .iter()
            .find(|point| point.measured)
            .map(|point| point.v_lead - point.v_rel);
        self.vision_continuous_frames = match vision {
            Some(vision) if !self.vision_jumped(vision, time, v_ego) => {
                if self.vision_previous.is_some() {
                    self.vision_continuous_frames.saturating_add(1)
                } else {
                    // a lead seen for the first time (jam tail, car pulling in
                    // from the side) is not a jump
                    FRESH_STATIONARY_VISION_CONTINUITY_FRAMES
                }
            }
            _ => 0,
        };
        self.vision_previous = time.zip(vision);
    }

    /// The vision lead moved implausibly since the previous frame (a new
    /// object or a model glitch); an appearance from nothing is not a jump.
    fn vision_jumped(&self, vision: VisionLead, time: Option<f64>, v_ego: Option<f64>) -> bool {
        let (Some(now), Some((last_time, last))) = (time, self.vision_previous) else {
            return false;
        };
        let dt = now - last_time;
        if !(0. < dt && dt <= VISION_LEAD_MAX_GAP_S) {
            return true;
        }
        let position_ok = v_ego.is_none_or(|v_ego| {
            (vision.d_rel - (last.d_rel + (last.velocity - v_ego) * dt)).abs()
                <= VISION_LEAD_MAX_POSITION_JUMP_M
        });
        !position_ok || (vision.velocity - last.velocity).abs() > VISION_LEAD_MAX_SPEED_JUMP_MPS
    }

    /// After `match_stationary`, before `match_moving`: the shield exists only
    /// within the continuity frames after a jump.
    pub fn update_shield(
        &mut self,
        points: &[Point],
        path: &Path,
        observed_since: &IndexMap<Identity, f64>,
    ) {
        self.shield_d_rel = match self.time {
            Some(now)
                if self.vision_continuous_frames < FRESH_STATIONARY_VISION_CONTINUITY_FRAMES =>
            {
                moving_lead_shield(points, path, now, observed_since)
            }
            _ => None,
        };
    }

    /// A stationary track 3..40 m short of the shield that is not the lead
    /// matched last frame under a new id.
    pub fn blocked(&self, point: &Point) -> bool {
        self.shield_d_rel.is_some_and(|shield| {
            point.v_lead.abs() <= FRESH_STATIONARY_GATE_MAX_ABS_VLEAD_MPS
                && point.d_rel + STATIONARY_CLOSER_THAN_MOVING_MIN_DREL_GAIN_M < shield
                && shield <= point.d_rel + MOVING_LEAD_SHIELD_MAX_GAP_M
                && !self.continues_last_selection(point)
        })
    }

    /// The radar re-numbered the lead matched last frame (a braking lead
    /// crossing 4 m/s): same car, not fresh.
    fn continues_last_selection(&self, point: &Point) -> bool {
        let (Some(now), Some((last_time, last))) = (self.time, self.moving_selected.as_ref())
        else {
            return false;
        };
        let dt = now - last_time;
        0. < dt
            && dt <= VISION_LEAD_MAX_GAP_S
            && (point.d_rel - (last.d_rel + last.v_rel * dt)).abs()
                <= VISION_LEAD_MAX_POSITION_JUMP_M
            && (point.y_rel - last.y_rel).abs() <= MOVING_LEAD_SHIELD_MAX_DPATH_M
            && (point.v_lead - last.v_lead).abs() <= VISION_LEAD_MAX_SPEED_JUMP_MPS
    }

    /// `match_moving` returned `point` this frame.
    pub fn record_selection(&mut self, point: &Point) {
        if let Some(now) = self.time {
            self.moving_selected = Some((now, point.clone()));
        }
    }
}

/// Nearest frontRadar track that is measured, moving, central, confirmed and
/// observed for `VISION_CORROBORATED_MIN_OBSERVED_S`.
fn moving_lead_shield(
    points: &[Point],
    path: &Path,
    now: f64,
    observed_since: &IndexMap<Identity, f64>,
) -> Option<f64> {
    let mut shield: Option<f64> = None;
    for point in points {
        if point.source != "frontRadar"
            || !point.measured
            || point.radar_track_state < STATIONARY_RADAR_ONLY_FRONT_MIN_TRACK_STATE
            || !(0.5 < point.d_rel && point.d_rel < 180.)
            || point.v_lead <= STATIONARY_MAX_ABS_VLEAD_MPS
            || now
                - observed_since
                    .get(&point.identity())
                    .copied()
                    .unwrap_or(now)
                < VISION_CORROBORATED_MIN_OBSERVED_S
            || path.project(point.d_rel, point.y_rel).d_path.abs() > MOVING_LEAD_SHIELD_MAX_DPATH_M
        {
            continue;
        }
        shield = Some(shield.map_or(point.d_rel, |shield| shield.min(point.d_rel)));
    }
    shield
}

/// The scenarios of carrot-wip-dev `selfdrive/carrot/tests/test_radar_moving_lead_shield.py`
/// (full controller, EnableRadarTracks 3, 20 Hz), then the gate's own branches.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        controller::{Controller, Input, Options},
        model::{Model, ModelLead, Position},
        point::TrackId,
    };

    const DT: f64 = 0.05;
    const V_EGO: f64 = 20.8; // 75 km/h

    type Frame = (Vec<Point>, Model);

    /// The Python test's `Point`: measured, trackState 3.
    fn track(track_id: i128, d_rel: f64, y_rel: f64, v_rel: f64, source: &str) -> Point {
        Point {
            track_id: TrackId(track_id),
            source: source.into(),
            d_rel,
            y_rel,
            v_rel,
            measured: true,
            radar_track_state: 3,
            ..Point::default()
        }
    }

    fn moving(track_id: i128, d_rel: f64, v_lead: f64, y_rel: f64) -> Point {
        track(track_id, d_rel, y_rel, v_lead - V_EGO, "frontRadar")
    }

    fn stopped(track_id: i128, d_rel: f64, y_rel: f64) -> Point {
        track(track_id, d_rel, y_rel, -V_EGO, "frontRadar")
    }

    fn no_lead() -> Model {
        Model {
            position: Position {
                x: (0..100).map(|i| f64::from(i * 2)).collect(),
                y: vec![0.; 100],
            },
            velocity: vec![V_EGO],
            lane_change_state: "off".into(),
            ..Model::default()
        }
    }

    fn model(lead_d: f64, lead_v: f64, probability: f64, lead_y: f64) -> Model {
        Model {
            leads: vec![ModelLead {
                probability,
                x: Some(vec![lead_d + 1.52]),
                y: Some(vec![-lead_y]),
                v: Some(vec![lead_v]),
                a: Some(vec![0.]),
                x_std: Some(vec![2.]),
                y_std: Some(vec![0.5]),
                v_std: Some(vec![1.5]),
            }],
            ..no_lead()
        }
    }

    fn vision_speed(model: &Model) -> Option<f64> {
        model.leads.first()?.v.as_ref()?.first().copied()
    }

    /// leadOne (radarTrackId, dRel) per frame, `None` when empty.
    fn run(frames: &[Frame], v_ego: Option<&[f64]>) -> Vec<Option<(i32, f64)>> {
        let mut controller: Controller = Controller::new(Options {
            enable_radar_tracks: 3,
            ..Options::default()
        });
        frames
            .iter()
            .enumerate()
            .map(|(i, (points, model))| {
                let input = Input {
                    time_s: i as f64 * DT,
                    v_ego: v_ego.map_or(V_EGO, |v_ego| v_ego[i]),
                    points: points.clone(),
                    model: model.clone(),
                    yaw_rate_rad_s: 0.,
                    steering_angle_deg: 0.,
                    radar_to_model_time_s: 0.,
                };
                let lead = controller.update(&input).unwrap().lead_one;
                lead.filter(|lead| lead.status)
                    .map(|lead| (lead.radar_track_id, lead.d_rel))
            })
            .collect()
    }

    fn first(leads: &[Option<(i32, f64)>], track_id: i32, start: usize) -> Option<usize> {
        (start..leads.len()).find(|&i| leads[i].is_some_and(|lead| lead.0 == track_id))
    }

    #[test]
    fn tunnel_reflector_next_to_jumped_vision_never_becomes_lead() {
        // 0.5 s: lead track 38 at 40 m with its SCC object, reflector track 42
        // stationary at 29 m beside the path
        let scene = |reflector: f64| {
            vec![
                moving(38, 40., 22.3, 0.),
                track(0, 40., 0., 22.3 - V_EGO, "scc"),
                stopped(42, reflector, -0.1),
            ]
        };
        let mut frames: Vec<Frame> = (0..10)
            .map(|i| (scene(29. - f64::from(i)), model(40., 22.3, 0.95, 0.)))
            .collect();
        // the vision lead jumps onto the reflector for 3 frames (recorded
        // 22:20:51.06-51.15), then returns
        for i in 0..3 {
            let d = 19. - f64::from(i);
            frames.push((scene(d + 3.5), model(d, 3.8, 0.995, 0.)));
        }
        frames.push((scene(15.), model(40., 22.3, 0.95, 0.)));
        let leads = run(&frames, None);
        assert!(
            leads[5..]
                .iter()
                .all(|lead| lead.is_some_and(|(id, d)| (id == 38 || id == 0) && d > 35.)),
            "{:?}",
            &leads[5..]
        );
    }

    /// The lead brakes -8 m/s^2 from t=2.0, ego -6 m/s^2 from t=2.3 (stops
    /// ~25 m behind); vision probability drops to 0.2 every 7th frame;
    /// optionally the radar re-numbers the lead 40 -> 41 when it drops below
    /// 4 m/s and a car rolls on at 75 m.
    fn brake_scene(reid: bool, car_beyond: bool) -> (Vec<Frame>, Vec<f64>) {
        let (mut frames, mut v_ego) = (Vec::new(), Vec::new());
        let (mut d, mut v, mut ve) = (35., V_EGO, V_EGO);
        for i in 0..140 {
            if i >= 40 {
                v = f64::max(0., v - 8. * DT);
            }
            if i >= 46 {
                ve = f64::max(0., ve - 6. * DT);
            }
            d += (v - ve) * DT;
            let probability = if i > 40 && i % 7 == 3 { 0.2 } else { 0.95 };
            let id = if reid && v <= 4. { 41 } else { 40 };
            let mut points = vec![track(id, d, 0., v - ve, "frontRadar")];
            if car_beyond {
                let far = 75. + 10. * f64::from(i) * DT;
                points.push(track(70, far, 0., V_EGO - ve, "frontRadar"));
            }
            frames.push((points, model(d, v, probability, 0.)));
            v_ego.push(ve);
        }
        (frames, v_ego)
    }

    #[test]
    fn lead_braking_to_a_stop_is_kept_through_vision_flicker() {
        let (frames, v_ego) = brake_scene(false, false);
        let leads = run(&frames, Some(v_ego.as_slice()));
        assert!(
            leads[10..]
                .iter()
                .all(|lead| lead.is_some_and(|lead| lead.0 == 40)),
            "{leads:?}"
        );
    }

    #[test]
    fn lead_braking_re_numbered_by_the_radar_with_a_car_beyond_is_followed_at_once() {
        let (frames, v_ego) = brake_scene(true, true);
        let leads = run(&frames, Some(v_ego.as_slice()));
        let switch = frames
            .iter()
            .position(|(points, _)| points[0].track_id == TrackId(41))
            .unwrap();
        assert_eq!(
            leads[switch].map(|lead| lead.0),
            Some(41),
            "{:?}",
            &leads[switch - 2..switch + 4]
        );
        assert!(
            leads[10..]
                .iter()
                .all(|lead| lead.is_some_and(|lead| lead.0 == 40 || lead.0 == 41)),
            "{leads:?}"
        );
    }

    #[test]
    fn stopped_car_revealed_by_cutting_out_lead_is_adopted_at_once() {
        // alone, and with traffic rolling on far beyond the stopped car
        for beyond in [None, Some(110.)] {
            let mut frames = Vec::new();
            let mut d_b = 60.;
            for i in 0..80 {
                let t = f64::from(i) * DT;
                let y_a = if t < 2. {
                    0.
                } else {
                    f64::min(3.5, 3.5 * (t - 2.))
                };
                let vision = if y_a < 1.5 {
                    model(30., V_EGO, 0.95, y_a)
                } else {
                    model(d_b, 0., 0.9, 0.)
                };
                let mut points = vec![moving(10, 30., V_EGO, y_a), stopped(20, d_b, 0.)];
                points.extend(beyond.map(|d_m| moving(30, d_m, V_EGO, 0.)));
                frames.push((points, vision));
                d_b -= V_EGO * DT;
            }
            let leads = run(&frames, None);
            let switch = frames
                .iter()
                .position(|(_, model)| vision_speed(model) == Some(0.))
                .unwrap();
            // same frame the vision moves to it
            assert_eq!(
                leads[switch].map(|lead| lead.0),
                Some(20),
                "{beyond:?} {:?}",
                &leads[switch - 1..switch + 3]
            );
        }
    }

    #[test]
    fn jam_tail_from_no_lead_is_adopted_at_once_even_with_a_car_rolling_on_beyond() {
        let mut frames = Vec::new();
        let (mut d, mut d_k) = (90., 105.);
        for i in 0..60 {
            // the car in front of the queue tail, still rolling away
            let mut points = vec![moving(95, d_k, 6., 0.)];
            if i >= 20 {
                points.push(stopped(30, d, 0.));
                let probability = f64::min(0.9, 0.3 + 1.2 * f64::from(i - 20) * DT);
                frames.push((points, model(d, 0., probability, 0.)));
                d -= V_EGO * DT;
            } else {
                frames.push((points, no_lead()));
            }
            d_k += (6. - V_EGO) * DT;
        }
        let leads = run(&frames, None);
        assert!(
            first(&leads, 30, 0).is_some_and(|i| i <= 23),
            "{:?}",
            &leads[18..30]
        );
    }

    #[test]
    fn moving_cut_in_is_untouched() {
        let mut frames = Vec::new();
        let mut d_f = 25.;
        for i in 0..80 {
            let t = f64::from(i) * DT;
            let y_f = if t < 2. {
                3.5
            } else {
                f64::max(0., 3.5 - 3.5 * (t - 2.))
            };
            let vision = if y_f > 1.5 {
                model(45., V_EGO, 0.95, 0.)
            } else {
                model(d_f, 15., 0.9, y_f)
            };
            frames.push((
                vec![moving(50, 45., V_EGO, 0.), moving(60, d_f, 15., y_f)],
                vision,
            ));
            if t >= 2. {
                d_f += (15. - V_EGO) * DT;
            }
        }
        let leads = run(&frames, None);
        let switch = frames
            .iter()
            .position(|(_, model)| vision_speed(model) == Some(15.))
            .unwrap();
        assert_eq!(
            leads[switch].map(|lead| lead.0),
            Some(60),
            "{:?}",
            &leads[switch - 1..switch + 3]
        );
    }

    /// The lead at 45 m is measured; a car at 25 m moving `v_f` enters the
    /// lane from y=3.5 over 1 s at t=2.0 and the vision jumps onto it.
    fn side_entry_scene(v_f: f64) -> (Vec<Frame>, usize) {
        let mut frames = Vec::new();
        let mut d_f = 25. + (V_EGO - v_f) * 2.;
        for i in 0..120 {
            let t = f64::from(i) * DT;
            let y_f = if t < 2. {
                3.5
            } else {
                f64::max(0., 3.5 - 3.5 * (t - 2.))
            };
            let vision = if y_f > 1.5 {
                model(45., V_EGO, 0.95, 0.)
            } else {
                model(d_f, v_f, 0.9, y_f)
            };
            frames.push((
                vec![moving(50, 45., V_EGO, 0.), moving(60, d_f, v_f, y_f)],
                vision,
            ));
            d_f += (v_f - V_EGO) * DT;
        }
        let switch = frames
            .iter()
            .position(|(_, model)| vision_speed(model) == Some(v_f))
            .unwrap();
        (frames, switch)
    }

    #[test]
    fn slow_car_entering_in_front_of_the_lead_is_adopted_at_once() {
        // creeping, not stationary: only truly stopped tracks are gated
        let (frames, switch) = side_entry_scene(3.);
        let leads = run(&frames, None);
        assert_eq!(
            leads[switch].map(|lead| lead.0),
            Some(60),
            "{:?}",
            &leads[switch - 1..switch + 3]
        );
    }

    #[test]
    fn stopped_car_sliding_in_front_of_the_lead_waits_only_the_continuity_frames() {
        // the accepted cost: the vision jump onto a stopped object with the
        // lead measured 20 m beyond looks like the tunnel reflector for
        // FRESH_STATIONARY_VISION_CONTINUITY_FRAMES frames; leadOne stays the
        // lead meanwhile
        let (frames, switch) = side_entry_scene(0.);
        let leads = run(&frames, None);
        let frames_held = FRESH_STATIONARY_VISION_CONTINUITY_FRAMES;
        assert_eq!(
            first(&leads, 60, switch),
            Some(switch + frames_held),
            "{:?}",
            &leads[switch - 1..switch + 6]
        );
        assert!(leads[switch..switch + frames_held]
            .iter()
            .all(|lead| lead.is_some_and(|lead| lead.0 == 50)));
    }

    /// A front track as `match_moving` sees it (ego speed `V_EGO`).
    fn aligned(track_id: i128, d_rel: f64, y_rel: f64, v_lead: f64) -> Point {
        Point {
            v_lead,
            ..track(track_id, d_rel, y_rel, v_lead - V_EGO, "frontRadar")
        }
    }

    fn vision(d_rel: f64, velocity: f64) -> Option<VisionLead> {
        Some(VisionLead {
            probability: 0.9,
            d_rel,
            velocity,
            ..VisionLead::default()
        })
    }

    #[test]
    fn a_vision_jump_restarts_the_frame_count_and_a_first_sight_does_not() {
        let mut gate = FreshStationaryGate::default();
        let ego = [aligned(1, 40., 0., V_EGO)];
        let frames = |gate: &FreshStationaryGate| gate.vision_continuous_frames;
        gate.begin(vision(30., V_EGO), Some(0.), &ego);
        assert_eq!(frames(&gate), FRESH_STATIONARY_VISION_CONTINUITY_FRAMES);
        gate.begin(vision(30., V_EGO), Some(DT), &ego);
        assert_eq!(frames(&gate), FRESH_STATIONARY_VISION_CONTINUITY_FRAMES + 1);
        // 2.6 m from where the lead should be
        gate.begin(vision(27.4, V_EGO), Some(2. * DT), &ego);
        assert_eq!(frames(&gate), 0);
        gate.begin(vision(27.4, V_EGO), Some(3. * DT), &ego);
        assert_eq!(frames(&gate), 1);
        // 3.1 m/s speed jump
        gate.begin(vision(27.4, V_EGO - 3.1), Some(4. * DT), &ego);
        assert_eq!(frames(&gate), 0);
        gate.begin(vision(27.4, V_EGO - 3.1), Some(5. * DT), &ego);
        assert_eq!(frames(&gate), 1);
        // more than 0.15 s since the last vision lead
        gate.begin(vision(27.4, V_EGO - 3.1), Some(5. * DT + 0.16), &ego);
        assert_eq!(frames(&gate), 0);
        // without a measured point only the speed is compared
        gate.begin(vision(10., V_EGO - 3.1), Some(5. * DT + 0.2), &[]);
        assert_eq!(frames(&gate), 1);
        // no vision lead: zero, and the next one is a first sight
        gate.begin(None, Some(1.), &ego);
        assert_eq!(frames(&gate), 0);
        gate.begin(vision(10., 0.), Some(1. + DT), &ego);
        assert_eq!(frames(&gate), FRESH_STATIONARY_VISION_CONTINUITY_FRAMES);
    }

    #[test]
    fn the_shield_is_the_nearest_confirmed_central_moving_front_track() {
        let path = Path::new(&[[0., 0.], [200., 0.]]).unwrap();
        let points = [
            aligned(1, 50., 0.5, 20.),
            aligned(2, 45., 1.2, 20.), // off the path
            Point {
                radar_track_state: 1, // unconfirmed
                ..aligned(3, 44., 0., 20.)
            },
            aligned(4, 43., 0., 4.),  // not moving
            aligned(5, 42., 0., 20.), // observed for less than 0.25 s
            Point {
                measured: false,
                ..aligned(6, 41., 0., 20.)
            },
            Point {
                source: "corner235".into(),
                ..aligned(7, 40., 0., 20.)
            },
            aligned(8, 60., 0., 20.),
        ];
        let observed: IndexMap<_, _> = points
            .iter()
            .map(|point| {
                (
                    point.identity(),
                    if point.track_id.0 == 5 { 0.8 } else { 0. },
                )
            })
            .collect();
        let mut gate = FreshStationaryGate {
            time: Some(1.),
            ..FreshStationaryGate::default()
        };
        gate.update_shield(&points, &path, &observed);
        assert_eq!(gate.shield_d_rel, Some(50.));
        // not within the continuity frames after a jump
        gate.vision_continuous_frames = FRESH_STATIONARY_VISION_CONTINUITY_FRAMES;
        gate.update_shield(&points, &path, &observed);
        assert_eq!(gate.shield_d_rel, None);
    }

    #[test]
    fn only_a_stopped_track_3_to_40_m_short_of_the_shield_is_blocked() {
        let gate = FreshStationaryGate {
            shield_d_rel: Some(50.),
            ..FreshStationaryGate::default()
        };
        let candidate = |d_rel, v_lead| aligned(9, d_rel, 0., v_lead);
        assert!(gate.blocked(&candidate(46.9, 0.)));
        assert!(gate.blocked(&candidate(10., -1.5)));
        assert!(!gate.blocked(&candidate(47., 0.))); // less than 3 m short
        assert!(!gate.blocked(&candidate(9.9, 0.))); // more than 40 m short
        assert!(!gate.blocked(&candidate(30., 1.6))); // creeping
        assert!(!FreshStationaryGate::default().blocked(&candidate(30., 0.)));
    }

    #[test]
    fn the_lead_re_numbered_since_last_frame_is_not_fresh() {
        let mut gate = FreshStationaryGate {
            shield_d_rel: Some(50.),
            time: Some(0.),
            ..FreshStationaryGate::default()
        };
        let lead = Point {
            v_rel: -1.,
            ..aligned(40, 20., 0., 1.)
        };
        gate.record_selection(&lead);
        gate.time = Some(DT);
        let renumbered = Point {
            track_id: TrackId(41),
            d_rel: 20. - DT,
            ..lead.clone()
        };
        assert!(!gate.blocked(&renumbered));
        // 2.55 m from where the lead should be: a fresh track
        assert!(gate.blocked(&Point {
            d_rel: 17.4,
            ..renumbered.clone()
        }));
        // more than 0.15 s since the selection
        gate.time = Some(0.2);
        assert!(gate.blocked(&renumbered));
    }
}
