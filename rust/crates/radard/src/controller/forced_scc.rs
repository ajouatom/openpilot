use super::{constants::*, scc, Controller};
use crate::{
    model::{Model, VisionLead},
    path::Path,
    point::Point,
    predictor::CutOutPredictor,
    primary::{constants::VISION_RADAR_MAX_DISTANCE_ERROR_M, VisionMatch},
};
/// The adopted SCC object and the front track of the same body coincide
/// (80-segment replay: |dRel| difference p99 0.95 m, max 1.55 m; |vLead| p99
/// 0.24 m/s).
const SAME_BODY_MAX_DREL_M: f64 = 2.0;
const SAME_BODY_MAX_VLEAD_DELTA_MPS: f64 = 1.0;
/// Same boundary as the beside-path refusal below.
const BESIDE_PATH_M: f64 = 2.5;
/// Mode 3 (joongyu01/carrot-wip-dev `_forced_scc_front_body`): the measured
/// front track that is the adopted SCC body, so leadOne keeps one identity
/// through frames where only the vision association failed. The nearest in
/// distance, then in speed; never one whose lateral is beside the path.
pub(super) fn front_body(
    scc: &VisionMatch,
    points: &[Point],
    path: &Path,
    vision: Option<VisionLead>,
) -> Option<VisionMatch> {
    let (_, _, point, d_path) = points
        .iter()
        .filter_map(|point| {
            let d_rel_error = (point.d_rel - scc.point.d_rel).abs();
            let v_lead_error = (point.v_lead - scc.point.v_lead).abs();
            if point.source != "frontRadar"
                || !point.measured
                || d_rel_error > SAME_BODY_MAX_DREL_M
                || v_lead_error > SAME_BODY_MAX_VLEAD_DELTA_MPS
            {
                return None;
            }
            let d_path = path.project(point.d_rel, point.y_rel).d_path;
            (d_path.abs() < BESIDE_PATH_M).then_some((d_rel_error, v_lead_error, point, d_path))
        })
        .min_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)))?;
    // The camera's probability only when its lead can be this body.
    let probability = vision
        .filter(|vision| (vision.d_rel - point.d_rel).abs() <= VISION_RADAR_MAX_DISTANCE_ERROR_M)
        .map_or(0., |vision| vision.probability);
    Some(VisionMatch {
        point: point.clone(),
        probability,
        score: scc.score,
        d_path,
    })
}
fn evidence(
    scc: &Point,
    points: &[Point],
    path: &Path,
    vision: Option<VisionLead>,
    model: &Model,
) -> (bool, bool) {
    if matches!(
        model.lane_change_state.as_str(),
        "preLaneChange" | "laneChangeStarting" | "laneChangeFinishing"
    ) && scc.v_lead < 5.
    {
        return (false, true);
    }
    if vision.is_some_and(|v| {
        v.probability >= 0.5
            && (v.d_rel - scc.d_rel).abs()
                <= SCC_PHYSICAL_MATCH_MIN_DREL_M.max(scc.d_rel * SCC_PHYSICAL_MATCH_DREL_FRACTION)
            && v.y_rel.abs() <= 2.
    }) {
        return (false, true);
    }
    let supports: Vec<_> = [
        scc::physical_support(
            scc,
            points.iter().filter(|p| p.source == "frontRadar"),
            path,
            false,
        ),
        scc::physical_support(scc, points.iter().filter(|p| p.corner()), path, false),
    ]
    .into_iter()
    .flatten()
    .collect();
    if supports.is_empty() {
        return (false, false);
    }
    let offsets: Vec<_> = supports
        .iter()
        .map(|p| path.project(p.d_rel, p.y_rel).d_path.abs())
        .collect();
    if offsets.iter().copied().fold(f64::INFINITY, f64::min) < 2.
        || supports.iter().any(|p| p.y_rel.abs() < 2.)
    {
        return (false, true);
    }
    let agree = supports.len() < 2
        || (supports[0].y_rel - supports[1].y_rel).abs() <= SCC_CORNER_MATCH_MAX_YREL_DELTA_M;
    let beside = offsets.iter().copied().fold(f64::NEG_INFINITY, f64::max) >= 2.5
        && (agree || offsets.iter().all(|v| *v >= 2.5));
    (beside, false)
}
impl<P: CutOutPredictor> Controller<P> {
    pub(super) fn reject_forced_scc(
        &mut self,
        scc: &Point,
        points: &[Point],
        path: &Path,
        vision: Option<VisionLead>,
        model: &Model,
        time: f64,
    ) -> bool {
        let continuous = self._forced_scc_previous.as_ref().is_some_and(|(t, p)| {
            let dt = time - t;
            (0.0..=1.).contains(&dt)
                && scc.identity() == p.identity()
                && (scc.d_rel - (p.d_rel + p.v_rel * dt)).abs() <= 2.
                && (scc.v_rel - p.v_rel).abs() <= 3.
        });
        if !continuous {
            self.forced_scc_rejected_s = None;
        }
        self._forced_scc_previous = Some((time, scc.clone()));
        let (beside, in_lane) = evidence(scc, points, path, vision, model);
        if in_lane {
            self.forced_scc_rejected_s = None;
            return false;
        }
        if beside {
            self.forced_scc_rejected_s = Some(time);
            return true;
        }
        self.forced_scc_rejected_s
            .is_some_and(|t| (0.0..=1.).contains(&(time - t)))
    }
}

/// The front-body scenarios of
/// `selfdrive/carrot/tests/test_radar_forced_scc_gate.py`.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        controller::{Input, Options},
        model::{ModelLead, Position},
        point::TrackId,
        Lead,
    };

    fn point(track_id: i128, d_rel: f64, y_rel: f64, v_rel: f64, source: &str) -> Point {
        Point {
            track_id: TrackId(track_id),
            source: source.into(),
            d_rel,
            y_rel,
            v_rel,
            measured: true,
            ..Point::default()
        }
    }

    /// The SCC object, its front track 38 and its corner track 6762.
    fn body(d_rel: f64, front_y: Option<f64>, corner_y: Option<f64>, v_rel: f64) -> Vec<Point> {
        let mut points = vec![point(0, d_rel, 0., v_rel, "scc")];
        if let Some(y) = front_y {
            points.push(point(38, d_rel - 0.3, y, v_rel, "frontRadar"));
        }
        if let Some(y) = corner_y {
            points.push(point(6762, d_rel + 0.1, y, v_rel, "corner235"));
        }
        points
    }

    fn model(lead_d: f64, lead_y: f64, lead_v: f64, probability: f64) -> Model {
        Model {
            position: Position {
                x: vec![0., 100.],
                y: vec![0., 0.],
            },
            lane_change_state: "off".into(),
            leads: vec![ModelLead {
                probability,
                x: Some(vec![lead_d + 1.52]),
                y: Some(vec![-lead_y]),
                v: Some(vec![lead_v]),
                x_std: Some(vec![2.0]),
                y_std: Some(vec![0.6]),
                v_std: Some(vec![1.5]),
                ..ModelLead::default()
            }],
            ..Model::default()
        }
    }

    fn mode3() -> Controller {
        Controller::new(Options {
            enable_radar_tracks: 3,
            ..Options::default()
        })
    }

    fn lead_one(
        controller: &mut Controller,
        time_s: f64,
        v_ego: f64,
        points: Vec<Point>,
        model: Model,
    ) -> Lead {
        let input = Input {
            time_s,
            v_ego,
            points,
            model,
            yaw_rate_rad_s: 0.,
            steering_angle_deg: 0.,
            radar_to_model_time_s: 0.,
        };
        controller.update(&input).unwrap().lead_one.unwrap()
    }

    fn is_forced_scc(lead: &Lead) -> bool {
        lead.radar && lead.radar_track_id == 0
    }

    #[test]
    fn close_in_lane_car_with_wide_radar_lateral_is_published_as_its_front_track() {
        let points = body(7.5, Some(1.6), Some(1.9), -2.0);
        let lead = lead_one(&mut mode3(), 1.0, 10.5, points, model(24.0, 0.5, 9.0, 0.98));
        // vision 16.8 m away is not this body's camera evidence
        assert!(lead.radar && lead.radar_track_id == 38);
        assert!((lead.d_rel - 7.2).abs() < 1e-6);
        assert_eq!(lead.model_prob, 0.0);
    }

    #[test]
    fn scc_fallback_keeps_the_front_identity_of_the_same_body() {
        let mut controller = mode3();
        let points = body(60.0, Some(0.3), None, -2.0);
        let matched = lead_one(
            &mut controller,
            1.0,
            20.0,
            points,
            model(59.7, 0.0, 18.0, 0.95),
        );
        assert_eq!(matched.radar_track_id, 38);
        // Vision reads 10 m short: the front match is vetoed as farther than vision and SCC is adopted.
        let points = body(59.9, Some(0.3), None, -2.0);
        let lead = lead_one(
            &mut controller,
            1.05,
            20.0,
            points,
            model(49.9, 0.0, 18.0, 0.95),
        );
        assert!(lead.radar && lead.radar_track_id == 38);
        assert!((lead.d_rel - 59.6).abs() < 1e-6 && (lead.y_rel - 0.3).abs() < 1e-6);
        assert!((lead.model_prob - 0.95).abs() < 1e-6);
        // SCC drops out and vision jumps nearer: switch at once, as after an anonymous SCC frame.
        let points = vec![point(38, 59.5, 0.3, -2.0, "frontRadar")];
        let dropout = lead_one(
            &mut controller,
            1.1,
            20.0,
            points,
            model(30.0, 0.0, 18.0, 0.95),
        );
        assert!(!dropout.radar && dropout.radar_track_id == -1);
    }

    #[test]
    fn front_track_outside_the_scc_body_gate_leaves_scc_anonymous() {
        for front in [
            point(38, 57.9, 0.3, -2.0, "frontRadar"),
            point(38, 59.7, 0.3, -3.1, "frontRadar"),
        ] {
            let points = vec![point(0, 60.0, 0.0, -2.0, "scc"), front];
            let lead = lead_one(&mut mode3(), 1.0, 20.0, points, model(50.0, 0.0, 18.0, 0.1));
            assert!(is_forced_scc(&lead));
        }
    }

    #[test]
    fn front_body_is_the_nearest_front_track_inside_the_path() {
        let path = Path::new(&[[0., 0.], [100., 0.]]).unwrap();
        let aligned = |track_id, d_rel, y_rel, v_lead, source: &str| Point {
            v_lead,
            ..point(track_id, d_rel, y_rel, 0., source)
        };
        let scc = VisionMatch {
            point: aligned(0, 40., 0., 10., "scc"),
            probability: 0.,
            score: 1.,
            d_path: 0.,
        };
        let vision = |d_rel| {
            Some(VisionLead {
                probability: 0.9,
                d_rel,
                ..VisionLead::default()
            })
        };
        let points = [
            aligned(1, 41.5, 0.2, 10., "frontRadar"),
            aligned(2, 40.4, -0.5, 10.6, "frontRadar"),
            aligned(3, 40.4, 0.5, 10.2, "frontRadar"), // same distance, nearer speed
            aligned(4, 40.1, 2.6, 10., "frontRadar"),  // beside the path
            aligned(5, 40.1, 0., 10., "corner235"),    // not a front track
        ];
        let found = front_body(&scc, &points, &path, vision(30.)).unwrap();
        assert_eq!(found.point.track_id, TrackId(3));
        assert_eq!((found.probability, found.score), (0.9, 1.));
        assert!((found.d_path.abs() - 0.5).abs() < 1e-6);
        // a camera lead more than 15 m from the track is not its evidence
        let far = front_body(&scc, &points, &path, vision(20.)).unwrap();
        assert_eq!(far.probability, 0.);
        assert_eq!(
            front_body(&scc, &points, &path, None).unwrap().probability,
            0.
        );
        // an unmeasured track, or one outside the gates, is no body
        let mut unmeasured = aligned(6, 40., 0., 10., "frontRadar");
        unmeasured.measured = false;
        let outside = [
            unmeasured,
            aligned(7, 42.1, 0., 10., "frontRadar"),
            aligned(8, 40., 0., 11.1, "frontRadar"),
        ];
        assert!(front_body(&scc, &outside, &path, None).is_none());
    }
}
