//! One car in a neighbouring lane, driven through the detector at 20 Hz.
use super::*;
use crate::{model::Position, point::TrackId};

pub(super) struct Entrant {
    pub v_ego: f64,
    pub d_rel: f64,
    pub y_rel: f64,
    pub v_rel: f64,
    /// Toward the path is negative for a car on the left.
    pub yv_rel: f64,
    /// Lateral speed of the positions, when it is not the measured `yv_rel`.
    pub drift: Option<f64>,
    pub yaw_rate: f64,
    /// Lateral position of the front radar return paired with this car.
    pub front_y: Option<f64>,
    pub steering_angle_deg: f64,
    pub primary: Option<f64>,
    /// Frame spacing; camera timestamps run slightly short of 50 ms.
    pub period_s: f64,
}
impl Entrant {
    /// The merge of route 6b 875.2 s: 65 km/h, 17 m ahead, 2.6 m/s closing.
    pub fn merge() -> Self {
        Self {
            v_ego: 18.,
            d_rel: 18.5,
            y_rel: 3.2,
            v_rel: -2.6,
            yv_rel: -0.9,
            drift: None,
            yaw_rate: 0.,
            front_y: None,
            steering_angle_deg: 0.,
            primary: None,
            period_s: 0.05,
        }
    }
    /// Route 6b 1031.7 s: my left turn moves the path toward the car on the
    /// right, whose own yaw-compensated inward speed is `inward`.
    pub fn beside_my_turn(yaw_rate: f64, inward: f64) -> Self {
        Self {
            v_ego: 7.4,
            d_rel: 7.,
            y_rel: -2.9,
            v_rel: -0.6,
            yv_rel: inward - yaw_rate * 7.,
            drift: Some(0.35),
            yaw_rate,
            front_y: Some(-2.1),
            ..Self::merge()
        }
    }
    pub fn point(&self, time_s: f64) -> Point {
        Point {
            track_id: TrackId(4875),
            source: "corner235".into(),
            d_rel: self.d_rel + self.v_rel * time_s,
            y_rel: self.y_rel + self.drift.unwrap_or(self.yv_rel) * time_s,
            v_rel: self.v_rel,
            yv_rel: self.yv_rel,
            v_lead: self.v_ego + self.v_rel,
            measured: true,
            ..Point::default()
        }
    }
    /// The estimate of every frame of `seconds`.
    pub fn run(&self, seconds: f64) -> Vec<(f64, Estimate)> {
        let mut detector = Detector::new(3);
        let path = Path::new(&[[0., 0.], [100., 0.]]).unwrap();
        let model = Model {
            position: Position {
                x: vec![0., 100.],
                y: vec![0., 0.],
            },
            ..Model::default()
        };
        let primary = self.primary.map(|d_rel| Lead {
            status: true,
            d_rel,
            ..Lead::default()
        });
        let mut result = Vec::new();
        for frame in 0..(seconds * 20.) as u32 {
            let time_s = f64::from(frame) * self.period_s;
            let points = [self.point(time_s)];
            let matches: Matches = self
                .front_y
                .map(|y_rel| {
                    let front = Point {
                        track_id: TrackId(49),
                        source: "frontRadar".into(),
                        y_rel,
                        ..points[0].clone()
                    };
                    (points[0].identity(), front)
                })
                .into_iter()
                .collect();
            let estimates = detector
                .update(Frame {
                    time_s,
                    v_ego: self.v_ego,
                    points: &points,
                    path: &path,
                    model: &model,
                    yaw_rate: self.yaw_rate,
                    steering_angle_deg: self.steering_angle_deg,
                    vision_required_front: true,
                    primary: primary.as_ref(),
                    matches: Some(&matches),
                })
                .unwrap();
            result.push((time_s, estimates[0].clone()));
        }
        result
    }
}
fn first(run: &[(f64, Estimate)], test: impl Fn(&Estimate) -> bool) -> Option<f64> {
    run.iter().find(|(_, e)| test(e)).map(|(time, _)| *time)
}

#[test]
fn merge_seven_seconds_away_controls_as_soon_as_it_is_confirmed() {
    let run = Entrant::merge().run(1.2);
    let control = run.iter().find(|(_, e)| e.control_eligible).unwrap();
    assert_eq!(Some(control.0), first(&run, |e| e.confirmed_cutin));
    // Neither of the other ways past the relevance gate applies yet.
    assert!(control.1.point.d_rel > 15. && control.1.inward_progress < 0.60);
    assert!(control.1.point.d_rel / 2.6 > 5.);
}

#[test]
fn far_slow_closing_entrant_still_waits_for_its_progress() {
    let slow = Entrant {
        d_rel: 30.,
        v_rel: -2.,
        ..Entrant::merge()
    };
    let run = slow.run(1.2);
    let control = run.iter().find(|(_, e)| e.control_eligible).unwrap();
    assert!(Some(control.0) > first(&run, |e| e.confirmed_cutin));
    assert!(control.1.inward_progress >= 0.60);
}

/// Route 6b 875.2 s with the raw values at the trigger: 17.5 m, 1.7 m/s closing.
fn early() -> Entrant {
    Entrant {
        d_rel: 17.5,
        y_rel: 2.5,
        v_rel: -1.7,
        yv_rel: -0.4,
        ..Entrant::merge()
    }
}

#[test]
fn early_entry_takes_two_more_frames_despite_short_camera_periods() {
    for period_s in [0.05, 0.04965] {
        let run = Entrant {
            period_s,
            ..early()
        }
        .run(0.5);
        assert!(!run[1].1.early_entry && run[2].1.early_entry);
        // Nothing else moved: no confirmed cut-in, so no alert and no lead.
        assert!(!run[2].1.confirmed_cutin && !run[2].1.predecel_risk);
    }
}

#[test]
fn every_early_entry_condition_is_needed() {
    let fires = |entrant: Entrant| first(&entrant.run(0.5), |e| e.early_entry).is_some();
    assert!(fires(early()));
    let mirrored = Entrant {
        y_rel: -2.5,
        yv_rel: 0.4,
        ..early()
    };
    assert!(fires(mirrored));
    let refused = [
        (
            "slow closing",
            Entrant {
                v_rel: -1.4,
                ..early()
            },
        ),
        (
            "not moving over",
            Entrant {
                yv_rel: -0.2,
                ..early()
            },
        ),
        (
            "moving away",
            Entrant {
                y_rel: 2.,
                yv_rel: 0.4,
                ..early()
            },
        ),
        (
            "next lane",
            Entrant {
                y_rel: 2.9,
                yv_rel: -0.3,
                ..early()
            },
        ),
        (
            "too far",
            Entrant {
                d_rel: 21.5,
                ..early()
            },
        ),
        (
            "alongside",
            Entrant {
                d_rel: 2.,
                ..early()
            },
        ),
        (
            "parked",
            Entrant {
                v_ego: 3.5,
                ..early()
            },
        ),
        (
            "my own turn",
            Entrant {
                steering_angle_deg: -46.,
                ..early()
            },
        ),
        (
            "the lead itself",
            Entrant {
                primary: Some(18.),
                ..early()
            },
        ),
    ];
    for (name, entrant) in refused {
        assert!(!fires(entrant), "{name}");
    }
    assert!(fires(Entrant {
        primary: Some(22.),
        ..early()
    }));
}

#[test]
fn early_entry_ends_shortly_after_its_condition() {
    // Moves out past 2.6 m at 0.25 s.
    let run = Entrant {
        drift: Some(0.4),
        ..early()
    }
    .run(1.);
    let last = run.iter().rev().find(|(_, e)| e.early_entry).unwrap().0;
    assert!((0.45..=0.55).contains(&last), "{last}");
}

#[test]
fn a_car_beside_my_turn_is_confirmed_but_does_not_control() {
    // The same positions without my yaw do control.
    let straight = Entrant::beside_my_turn(0., 0.1).run(1.);
    assert!(first(&straight, |e| e.control_eligible).is_some());
    let turning = Entrant::beside_my_turn(0.08, 0.1).run(1.);
    assert!(first(&turning, |e| e.confirmed_cutin).is_some());
    assert_eq!(first(&turning, |e| e.control_eligible), None);
}

#[test]
fn a_car_really_moving_over_during_my_turn_controls_at_once() {
    let entering = Entrant::beside_my_turn(0.08, 0.5).run(1.);
    let control = first(&entering, |e| e.control_eligible);
    assert!(control.is_some());
    assert_eq!(control, first(&entering, |e| e.confirmed_cutin));
}
