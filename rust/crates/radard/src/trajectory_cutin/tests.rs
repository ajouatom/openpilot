//! One car in a neighbouring lane, driven through the detector at 20 Hz.
use super::*;
use crate::model::Position;

pub(super) struct Entrant {
    pub v_ego: f64,
    pub d_rel: f64,
    pub y_rel: f64,
    pub v_rel: f64,
    /// Toward the path is negative for a car on the left.
    pub yv_rel: f64,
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
        }
    }
    pub fn point(&self, time_s: f64) -> Point {
        Point {
            track_id: TrackId(4875),
            source: "corner235".into(),
            d_rel: self.d_rel + self.v_rel * time_s,
            y_rel: self.y_rel + self.yv_rel * time_s,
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
        let mut result = Vec::new();
        for frame in 0..(seconds * 20.) as u32 {
            let time_s = f64::from(frame) * 0.05;
            let points = [self.point(time_s)];
            let estimates = detector
                .update(Frame {
                    time_s,
                    v_ego: self.v_ego,
                    points: &points,
                    path: &path,
                    model: &model,
                    yaw_rate: 0.,
                    vision_required_front: true,
                    primary: None,
                    matches: None,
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
