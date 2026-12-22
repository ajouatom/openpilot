//! `RadarCutInLoadShed` from joongyu01/carrot-wip-dev (setting, default off):
//! what radard leaves out of the cut-in work while it is falling behind.
//!
//! IONIQ 9 route 000004cd--da4e1b0f78 seg26-27 (rain, 8 km/h multi-lane jam):
//! below ~18 km/h guardrail and rain reflections pass the |v_rel| <= 5 m/s
//! motion filter, ~27 points per frame went through the cut-in detector (2-8
//! in the other logs) and radard fell to 16-17 Hz, below selfdrived's 16 Hz
//! radarState check -> commIssue disengage.
use crate::{
    association::Matches,
    path::Path,
    point::{Point, TrackId},
    trajectory_cutin::constants::{
        CUTIN_MAX_DREL_M, MAX_DREL_M, MIN_MOVING_VLEAD_MPS, MOTION_SCOPE_HALF_WIDTH_M,
    },
    Lead,
};
use std::collections::VecDeque;

/// The 45 m rule only below 50 km/h.
const SHED_FAR_MAX_V_EGO: f64 = 50. / 3.6;
/// Publish times kept: 20 intervals, about 1 s.
const WINDOW: usize = 21;
const INTERVALS: f64 = 20.;

/// The points the cut-in detector still gets while shedding. A point is left
/// out only when the detector could not use it for a cut-in or a
/// pre-deceleration risk in this frame anyway (`v_lead` at or below
/// `MIN_MOVING_VLEAD_MPS`, the detector's own common gate), or, below 50 km/h,
/// when it is beyond the detector's `CUTIN_MAX_DREL_M`. The 45 m rule without
/// the speed gate lost the only real cut-in in the replayed logs (99 km/h,
/// first confirmed at 42 m). Above ~18 km/h standing points are already
/// outside the motion filter, so at speed the shed changes nothing. The
/// primary lead is always kept, also when a corner track stands for it.
pub fn shed_cutin_points(
    points: &[Point],
    lead_one: Option<&Lead>,
    v_ego: f64,
    matches: &Matches,
) -> Vec<Point> {
    let primary = lead_one.map_or(-1, |lead| lead.radar_track_id);
    let primary_id = TrackId(i128::from(primary));
    let max_d_rel = if v_ego < SHED_FAR_MAX_V_EGO {
        CUTIN_MAX_DREL_M
    } else {
        f64::INFINITY
    };
    points
        .iter()
        .filter(|point| {
            // corner mode: a corner track matched to the front primary
            // stands for it in the motion points
            let stands_for_primary = primary >= 0
                && (point.track_id == primary_id
                    || matches
                        .get(&point.identity())
                        .is_some_and(|front| front.track_id == primary_id));
            stands_for_primary || (point.v_lead > MIN_MOVING_VLEAD_MPS && point.d_rel <= max_d_rel)
        })
        .cloned()
        .collect()
}

/// The detector's own scope gate (`Detector::update`): every point inside it
/// gets an estimate there.
pub fn in_cutin_scope(point: &Point, path: &Path) -> bool {
    (point.measured || (point.source == "frontRadar" && point.d_rel > 0.8))
        && (-5. ..=MAX_DREL_M).contains(&point.d_rel)
        && path.project(point.d_rel, point.y_rel).d_path.abs() <= MOTION_SCOPE_HALF_WIDTH_M
}

/// On while radard's publish rate over the last 20 intervals (about 1 s) is
/// below `ON_HZ`, off after `OFF_HOLD_S` at `OFF_HZ` or more. selfdrived raises
/// commIssueAvgFreq when both the 10 s and the 1 s average of radarState fall
/// below 16 Hz (20 x 0.8). Healthy logs never went below 19.0 Hz over 1 s (39
/// segments, 7 cars); the IONIQ 9 rainy jam ran a 16.6 Hz median. `OFF_HZ` 18.9
/// tolerates one late frame per window (20 / 1.05 s = 19.05 Hz), so a single
/// radard jitter does not restart the hold.
#[derive(Debug)]
pub struct CutInLoadShed {
    enabled: bool,
    pub active: bool,
    pub hz: f64,
    times: VecDeque<f64>,
    ok_since: Option<f64>,
}

impl CutInLoadShed {
    pub const ON_HZ: f64 = 18.0;
    pub const OFF_HZ: f64 = 18.9;
    pub const OFF_HOLD_S: f64 = 3.0;

    pub fn new(enabled: bool) -> Self {
        Self {
            enabled,
            active: false,
            hz: 0.,
            times: VecDeque::with_capacity(WINDOW),
            ok_since: None,
        }
    }

    /// Once per published radarState; `now` is monotonic seconds.
    pub fn update(&mut self, now: f64) -> bool {
        if self.times.len() == WINDOW {
            self.times.pop_front();
        }
        self.times.push_back(now);
        let first = self.times[0];
        if !self.enabled || self.times.len() < WINDOW || now <= first {
            return self.active;
        }
        let hz = INTERVALS / (now - first);
        self.hz = hz;
        if !self.active {
            if hz < Self::ON_HZ {
                self.active = true;
                self.ok_since = None;
            }
        } else if hz < Self::OFF_HZ {
            self.ok_since = None;
        } else if let Some(since) = self.ok_since {
            if now - since >= Self::OFF_HOLD_S {
                self.active = false;
            }
        } else {
            self.ok_since = Some(now);
        }
        self.active
    }
}

/// The scenarios of `selfdrive/carrot/tests/test_radar_cutin_load_shed.py`.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        controller::{Controller, Input, Options},
        model::{Model, Position},
        point::Identity,
    };

    fn feed(shed: &mut CutInLoadShed, hz: f64, seconds: f64, start: f64) -> f64 {
        let mut t = start;
        for _ in 0..(hz * seconds) as usize {
            t += 1. / hz;
            shed.update(t);
        }
        t
    }

    #[test]
    fn off_at_normal_rate_and_when_disabled() {
        let mut shed = CutInLoadShed::new(true);
        feed(&mut shed, 20., 5., 0.);
        assert!(!shed.active); // healthy logs: 19.0 Hz at worst
        let mut off = CutInLoadShed::new(false);
        feed(&mut off, 10., 5., 0.);
        assert!(!off.active); // the setting is off: never
    }

    #[test]
    fn on_below_18_hz_and_off_after_3_s_back_at_rate() {
        let mut shed = CutInLoadShed::new(true);
        let t = feed(&mut shed, 16.5, 2., 0.); // the rainy jam ran a 16.6 Hz median
        assert!(shed.active);
        let t = feed(&mut shed, 20., 2.5, t);
        assert!(shed.active); // 18.9 Hz or more for less than 3 s
        let t = feed(&mut shed, 18.5, 1., t); // a slow stretch restarts the hold
        let t = feed(&mut shed, 20., 2.5, t);
        assert!(shed.active);
        feed(&mut shed, 20., 2., t);
        assert!(!shed.active);
    }

    #[test]
    fn one_late_frame_does_not_restart_the_hold() {
        let mut shed = CutInLoadShed::new(true);
        let t = feed(&mut shed, 16.5, 2., 0.);
        // the window is clean after ~1.05 s: the 3 s hold starts there
        let t = feed(&mut shed, 20., 2., t);
        // one 100 ms interval: 20 / 1.05 s = 19.05 Hz >= 18.9, the hold keeps running
        shed.update(t + 0.1);
        // ~3.5 s into the hold; restarting it at the late frame would still be on here
        feed(&mut shed, 20., 2.5, t + 0.1);
        assert!(!shed.active);
    }

    fn point(track_id: i128, d_rel: f64, v_lead: f64, source: &str) -> Point {
        Point {
            track_id: TrackId(track_id),
            source: source.into(),
            d_rel,
            v_lead,
            ..Point::default()
        }
    }

    fn lead(radar_track_id: i32) -> Lead {
        Lead {
            radar_track_id,
            ..Lead::default()
        }
    }

    fn ids(points: &[Point]) -> Vec<i128> {
        points.iter().map(|point| point.track_id.0).collect()
    }

    #[test]
    fn shed_drops_only_points_the_detector_cannot_use_and_keeps_the_lead() {
        let slow = 30. / 3.6;
        let points = [
            point(1, 20., 0.2, "frontRadar"),
            point(2, 30., 3., "frontRadar"),
            point(3, 60., 3., "frontRadar"),
            point(4, 10., -0.5, "frontRadar"),
            point(5, 70., 0., "frontRadar"),
            point(6, 15., 0.8, "frontRadar"),
        ];
        let none = Matches::new();
        // 1/4 at or below the detector's moving gate and 3 beyond 45 m are
        // out; the 0.8 m/s creeping car 6 stays; lead 5 stays
        assert_eq!(MIN_MOVING_VLEAD_MPS, 0.5);
        let kept = shed_cutin_points(&points, Some(&lead(5)), slow, &none);
        assert_eq!(ids(&kept), [2, 5, 6]);
        assert_eq!(ids(&shed_cutin_points(&points, None, slow, &none)), [2, 6]);
    }

    #[test]
    fn corner_track_standing_for_the_front_lead_is_kept() {
        // corner mode: the matched front lead 7 is represented by corner
        // track 1003 in the motion points
        let points = [
            point(1003, 8., 0.2, "corner235"),
            point(1012, 20., 3., "corner235"),
        ];
        let mut matches = Matches::new();
        matches.insert(
            Identity("corner235".into(), TrackId(1003)),
            point(7, 8., 0.2, "frontRadar"),
        );
        let kept = shed_cutin_points(&points, Some(&lead(7)), 8. / 3.6, &matches);
        assert_eq!(ids(&kept), [1003, 1012]);
    }

    #[test]
    fn far_points_stay_at_50_kph_and_above() {
        // replay: the 45 m rule lost the only real cut-in in the logs (99
        // km/h, first confirmed at 42 m)
        let points = [
            point(1, 20., 0.2, "frontRadar"),
            point(3, 60., 25., "frontRadar"),
        ];
        let none = Matches::new();
        assert_eq!(
            ids(&shed_cutin_points(&points, None, 50. / 3.6, &none)),
            [3]
        );
        assert!(shed_cutin_points(&points, None, 49. / 3.6, &none).is_empty());
    }

    /// The controller wiring: shed points do not reach the detector, and the
    /// display leads (lane-change obstacle inputs) stay as they were.
    #[test]
    fn shedding_spares_the_detector_and_keeps_the_display_leads() {
        let v_ego = 8. / 3.6;
        let front = |track_id: i128, d_rel: f64, y_rel: f64, v_lead: f64| Point {
            track_id: TrackId(track_id),
            source: "frontRadar".into(),
            d_rel,
            y_rel,
            v_rel: v_lead - v_ego,
            measured: true,
            ..Point::default()
        };
        let mut input = Input {
            time_s: 100.,
            v_ego,
            // 1 moves in the next lane; behind it 2 stands (a reflection,
            // shown only with an estimate); 3 moves beyond 45 m
            points: vec![
                front(1, 20., 3.5, 3.),
                front(2, 30., 3.5, 0.),
                front(3, 60., -3.5, 3.),
            ],
            model: Model {
                position: Position {
                    x: (0..=10).map(|i| 10. * f64::from(i)).collect(),
                    y: vec![0.; 11],
                },
                ..Model::default()
            },
            yaw_rate_rad_s: 0.,
            steering_angle_deg: 0.,
            radar_to_model_time_s: 0.,
        };
        let mut plain: Controller = Controller::new(Options::default());
        let mut shedding: Controller = Controller::new(Options::default());
        shedding.cutin_load_shed = true;
        let shown =
            |leads: &[Lead]| -> Vec<i32> { leads.iter().map(|lead| lead.radar_track_id).collect() };
        for _ in 0..5 {
            input.time_s += 0.05;
            let full = plain.update(&input).unwrap();
            let shed = shedding.update(&input).unwrap();
            assert_eq!(shown(&full.leads_left), [1, 2]);
            assert_eq!(shown(&shed.leads_left), [1, 2]);
            assert_eq!(shown(&full.leads_right), shown(&shed.leads_right));
            assert_eq!(shown(&full.leads_center), shown(&shed.leads_center));
        }
        let estimated = |controller: &Controller| -> Vec<i128> {
            let estimates = &controller.trajectory_cutin.last_estimates;
            estimates.iter().map(|e| e.point.track_id.0).collect()
        };
        assert_eq!(estimated(&plain), [1, 2, 3]);
        assert_eq!(estimated(&shedding), [1]);
    }
}
