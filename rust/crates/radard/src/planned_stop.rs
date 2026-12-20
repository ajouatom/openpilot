//! Stopped front-radar track at the place where the driving model itself plans
//! to stop.
//!
//! The stationary matcher waits for a model lead probability of 0.4. On a
//! curved approach that came at 61 m for a queue the radar had held since 96 m
//! (00000d1d seg 13, 64 km/h), although the model's path already ended in a
//! stop at the queue. A lead from here needs both observations to agree, so it
//! only brakes where the model is stopping anyway, and it is dropped as soon as
//! the model plans to drive on. It never replaces an ordinary radar match.
use crate::{
    model::Model,
    path::Path,
    point::Point,
    primary::{source::position_continuous, VisionMatch},
};

/// Acquisition. 45 km/h: slower approaches already stop with the normal match.
const MIN_EGO_MPS: f64 = 12.5;
const MIN_DREL_M: f64 = 30.;
const MAX_DREL_M: f64 = 150.;
const MIN_TRACK_STATE: i32 = 2;
const CONFIRMATION_S: f64 = 0.4;
const MAX_FRAME_GAP_S: f64 = 0.2;
/// Radar tracks this much beyond a published lead are behind it.
const LEAD_MARGIN_M: f64 = 5.;

struct Limits {
    v_lead: f64,
    d_path: f64,
    plan_speed: f64,
    /// How far the planned stop may lie before and beyond the track.
    plan_short: f64,
    plan_beyond: f64,
    /// Time the model may stop agreeing.
    grace_s: f64,
}
const FRESH: Limits = Limits {
    v_lead: 2.5,
    d_path: 2.,
    plan_speed: 2.8,
    plan_short: 12.,
    plan_beyond: 12.,
    grace_s: MAX_FRAME_GAP_S,
};
// Once the car brakes the plan ends well short of the track.
const HELD: Limits = Limits {
    v_lead: 4.,
    d_path: 3.,
    plan_speed: 5.,
    plan_short: f64::INFINITY,
    plan_beyond: 20.,
    grace_s: 0.3,
};

impl Limits {
    fn track(&self, point: &Point, d_path: f64) -> bool {
        point.v_lead.abs() <= self.v_lead && d_path.abs() <= self.d_path
    }
    fn plan(&self, [end, speed]: [f64; 2], d_rel: f64) -> bool {
        speed <= self.plan_speed
            && (d_rel - self.plan_short..=d_rel + self.plan_beyond).contains(&end)
    }
}

struct Track {
    point: Point,
    d_path: f64,
    time_s: f64,
    since_s: f64,
    agreed_s: f64,
    confirmed: bool,
}

#[derive(Default)]
pub struct PlannedStopTracker {
    track: Option<Track>,
}

pub struct Frame<'a> {
    pub time_s: f64,
    pub v_ego: f64,
    pub model: &'a Model,
    pub points: &'a [Point],
    pub path: &'a Path,
    /// Distance of the lead found without this tracker.
    pub lead_d_rel: Option<f64>,
}

fn plan_end(model: &Model) -> Option<[f64; 2]> {
    let end = [*model.position.x.last()?, *model.velocity.last()?];
    end.iter().all(|value| value.is_finite()).then_some(end)
}

impl PlannedStopTracker {
    pub fn reset(&mut self) {
        self.track = None;
    }

    pub fn update(&mut self, frame: &Frame<'_>) -> Option<VisionMatch> {
        let now = frame.time_s;
        let Some(plan) = plan_end(frame.model).filter(|_| now.is_finite()) else {
            self.reset();
            return None;
        };
        let points = || {
            frame
                .points
                .iter()
                .filter(|point| {
                    point.source == "frontRadar"
                        && point.measured
                        && point.radar_track_state >= MIN_TRACK_STATE
                        && frame
                            .lead_d_rel
                            .is_none_or(|lead| point.d_rel <= lead + LEAD_MARGIN_M)
                })
                .map(|point| (point, frame.path.project(point.d_rel, point.y_rel).d_path))
        };
        if let Some(mut track) = self
            .track
            .take()
            .filter(|track| (0. ..=MAX_FRAME_GAP_S).contains(&(now - track.time_s)))
        {
            let limits = if track.confirmed { &HELD } else { &FRESH };
            let dt = now - track.time_s;
            let predicted = track.point.d_rel + track.point.v_rel * dt;
            let seen = points()
                .filter(|(point, d_path)| {
                    position_continuous(&track.point, track.time_s, point, now)
                        && limits.track(point, *d_path)
                })
                .min_by(|(a, _), (b, _)| {
                    let other_id = |point: &Point| point.track_id != track.point.track_id;
                    other_id(a).cmp(&other_id(b)).then(
                        (a.d_rel - predicted)
                            .abs()
                            .total_cmp(&(b.d_rel - predicted).abs()),
                    )
                })
                .map(|(point, d_path)| (point.clone(), d_path));
            let measured = seen.is_some();
            if let Some((point, d_path)) = seen {
                if limits.plan(plan, point.d_rel) {
                    track.agreed_s = now;
                }
                track.point = point;
                track.d_path = d_path;
                track.time_s = now;
            }
            if now - track.agreed_s <= limits.grace_s {
                track.confirmed |= measured
                    && track.agreed_s == now
                    && now - track.since_s >= CONFIRMATION_S
                    && frame.v_ego >= MIN_EGO_MPS;
                let output = track.confirmed.then(|| VisionMatch {
                    point: if measured {
                        track.point.clone()
                    } else {
                        Point {
                            d_rel: predicted,
                            y_rel: track.point.y_rel + track.point.yv_rel * dt,
                            measured: false,
                            ..track.point.clone()
                        }
                    },
                    probability: frame
                        .model
                        .primary_vision()
                        .map_or(0., |vision| vision.probability),
                    score: 1.,
                    d_path: track.d_path,
                });
                self.track = Some(track);
                return output;
            }
        }
        if frame.v_ego >= MIN_EGO_MPS {
            self.track = points()
                .filter(|(point, d_path)| {
                    (MIN_DREL_M..=MAX_DREL_M).contains(&point.d_rel)
                        && FRESH.track(point, *d_path)
                        && FRESH.plan(plan, point.d_rel)
                })
                .min_by(|(a, _), (b, _)| a.d_rel.total_cmp(&b.d_rel))
                .map(|(point, d_path)| Track {
                    point: point.clone(),
                    d_path,
                    time_s: now,
                    since_s: now,
                    agreed_s: now,
                    confirmed: false,
                });
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        model::{ModelLead, Position},
        point::TrackId,
    };

    const EGO: f64 = 17.8;

    /// A left curve like the junction in 00000d1d seg 13.
    fn model(end: f64, speed: f64) -> Model {
        let x: Vec<f64> = (0..33).map(|i| end * f64::from(i) / 32.).collect();
        Model {
            position: Position {
                y: x.iter().map(|x| -x * x / 780.).collect(),
                x,
            },
            velocity: vec![EGO, speed],
            leads: vec![ModelLead {
                probability: 0.11,
                x: Some(vec![100.]),
                y: Some(vec![-11.]),
                v: Some(vec![3.]),
                ..ModelLead::default()
            }],
            ..Model::default()
        }
    }
    fn queue(d_rel: f64) -> Point {
        Point {
            source: "frontRadar".into(),
            track_id: TrackId(38),
            measured: true,
            radar_track_state: 2,
            d_rel,
            y_rel: d_rel * d_rel / 780.,
            v_rel: -EGO,
            ..Point::default()
        }
    }
    /// Distances reported while approaching the queue from 100 m for `frames`.
    fn approach(
        tracker: &mut PlannedStopTracker,
        frames: std::ops::Range<u32>,
        plan: impl Fn(f64) -> Model,
        lead_d_rel: Option<f64>,
    ) -> Vec<Option<f64>> {
        frames
            .map(|i| {
                let time_s = f64::from(i) * 0.05;
                let d_rel = 100. - EGO * time_s;
                let model = plan(d_rel);
                let path = Path::new(&model.path()).unwrap();
                tracker
                    .update(&Frame {
                        time_s,
                        v_ego: EGO,
                        model: &model,
                        points: &[queue(d_rel)],
                        path: &path,
                        lead_d_rel,
                    })
                    .map(|found| found.point.d_rel)
            })
            .collect()
    }

    #[test]
    fn a_queue_at_the_planned_stop_is_a_lead_before_the_model_names_one() {
        let mut tracker = PlannedStopTracker::default();
        let found = approach(&mut tracker, 0..20, |d| model(d + 3., 1.5), None);
        assert!(found[..8].iter().all(Option::is_none));
        assert!(found[9..].iter().all(Option::is_some));
        assert!(found[9].unwrap() > 90.);
    }

    #[test]
    fn a_plan_that_drives_on_or_stops_elsewhere_gives_no_lead() {
        for (offset, speed) in [(3., 8.), (30., 0.), (-30., 0.)] {
            let mut tracker = PlannedStopTracker::default();
            let found = approach(&mut tracker, 0..40, |d| model(d + offset, speed), None);
            assert!(found.iter().all(Option::is_none));
        }
    }

    #[test]
    fn a_confirmed_stop_ends_when_the_model_drives_on() {
        let mut tracker = PlannedStopTracker::default();
        let found = approach(&mut tracker, 0..12, |d| model(d, 1.), None);
        assert!(found[11].is_some());
        let found = approach(&mut tracker, 12..24, |_| model(150., EGO), None);
        assert!(found[4].is_some());
        assert!(found[7..].iter().all(Option::is_none));
    }

    #[test]
    fn a_track_behind_the_current_lead_is_ignored() {
        let mut tracker = PlannedStopTracker::default();
        let found = approach(&mut tracker, 0..40, |d| model(d, 1.), Some(25.));
        assert!(found.iter().all(Option::is_none));
    }
}
