use crate::{model::Model, Error};
use openpilot_runtime_core::filters::FirstOrderFilter;

mod math;
mod update;

pub struct LanePathInput<'a> {
    pub speed: f64,
    /// The bend the car is in, m/s².
    pub lateral_accel: f64,
    pub steering_pressed: bool,
    pub times: &'a [f64],
    pub curve_speed: f64,
    pub lane_mode: bool,
    pub change_multiplier: f64,
    pub side_widths: [f64; 2],
}

#[derive(Debug)]
pub struct LanePlanner {
    times: [f64; 33],
    x: [f64; 33],
    left_y: [f64; 33],
    right_y: [f64; 33],
    probabilities: [f64; 2],
    deviations: [f64; 2],
    pub lane_change_probabilities: [f64; 2],
    width_filter: FirstOrderFilter,
    width_last: f64,
    side_filters: [FirstOrderFilter; 2],
    offset_filter: FirstOrderFilter,
    probability_count: u64,
    pub lane_width: f64,
    pub d_probability: f64,
    pub side_widths: [f64; 2],
    pub offset_total: f64,
}

impl Default for LanePlanner {
    fn default() -> Self {
        Self {
            times: [0.; 33],
            x: [0.; 33],
            left_y: [0.; 33],
            right_y: [0.; 33],
            probabilities: [0.; 2],
            deviations: [0.; 2],
            lane_change_probabilities: [0.; 2],
            width_filter: FirstOrderFilter::new(3.2, 3., 0.05, true),
            width_last: 3.2,
            side_filters: std::array::from_fn(|_| FirstOrderFilter::new(1., 1., 0.05, true)),
            offset_filter: FirstOrderFilter::new(0., 2., 0.05, true),
            probability_count: 0,
            lane_width: 3.2,
            d_probability: 0.,
            side_widths: [0.; 2],
            offset_total: 0.,
        }
    }
}

impl LanePlanner {
    pub(crate) fn clear_observation(&mut self) {
        // Keep learned width and offset filters across a brief interruption.
        self.probabilities = [0.; 2];
        self.deviations = [0.; 2];
        self.probability_count = 0;
        self.d_probability = 0.;
        self.lane_change_probabilities = [0.; 2];
    }

    pub fn parse_model(&mut self, model: &Model) -> Result<(), Error> {
        if self.read_lines(model).is_none() {
            self.clear_observation();
        }
        self.lane_change_probabilities = match model.meta.desire_state.get(3..5) {
            Some(pair) if pair.iter().all(|p| (0. ..=1.).contains(p)) => [pair[0], pair[1]],
            _ => [0.; 2],
        };
        Ok(())
    }

    fn read_lines(&mut self, model: &Model) -> Option<()> {
        let [outer, left, right, _, ..] = model.lane_lines.as_slice() else {
            return None;
        };
        if outer.t.len() != 33 {
            return None;
        }
        // The edge confidence fields are required on edge-bearing frames.
        // No edge coordinates enter the lane center calculation.
        let edge = model.road_edges.first()?;
        if edge.t.len() == 33 && (model.road_edges.len() < 2 || model.road_edge_stds.len() < 2) {
            return None;
        }
        let left_t = math::samples(&left.t)?;
        let right_t = math::samples(&right.t)?;
        let times: [f64; 33] = std::array::from_fn(|i| (left_t[i] + right_t[i]) / 2.);
        let x = math::samples(&left.x)?;
        let left_y = math::samples(&left.y)?;
        let right_y = math::samples(&right.y)?;
        let probabilities = model.lane_line_probs.get(1..3)?;
        let deviations = model.lane_line_stds.get(1..3)?;
        if !times[0].is_finite()
            || !times.iter().filter(|t| t.is_finite()).is_sorted()
            || !x.iter().all(|v| v.is_finite())
            || !x.is_sorted()
            || !left_y.iter().chain(&right_y).all(|v| v.is_finite())
            || !probabilities.iter().all(|p| (0. ..=1.).contains(p))
            || !deviations.iter().all(|s| s.is_finite() && *s >= 0.)
        {
            return None;
        }
        self.times = times;
        self.x = x;
        self.left_y = left_y;
        self.right_y = right_y;
        self.probabilities = [probabilities[0], probabilities[1]];
        self.deviations = [deviations[0], deviations[1]];
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{model::Trajectory, parameters::Parameters};

    struct Settings;

    impl Parameters for Settings {
        fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
            assert_eq!(key, "AdjustLaneOffset");
            Ok(0)
        }

        fn float(&mut self, key: &'static str) -> Result<f64, Error> {
            assert_eq!(key, "LatMpcInputOffset");
            Ok(0.)
        }
    }

    fn model() -> Model {
        let t: Vec<_> = (0..33).map(f64::from).collect();
        let lane = Trajectory {
            t: t.clone(),
            x: t,
            y: vec![0.; 33],
            ..Trajectory::default()
        };
        let mut model = Model {
            lane_lines: vec![lane.clone(); 4],
            road_edges: vec![lane; 2],
            lane_line_probs: vec![0., 1., 1., 0.],
            lane_line_stds: vec![0.; 4],
            road_edge_stds: vec![0.; 2],
            ..Model::default()
        };
        model.lane_lines[1].y.fill(-1.5);
        model.lane_lines[2].y.fill(2.);
        model
    }

    fn tick(planner: &mut LanePlanner, data: &Model) -> Result<(bool, f64), Error> {
        tick_in_bend(planner, data, 0., false)
    }

    fn tick_in_bend(
        planner: &mut LanePlanner,
        data: &Model,
        lateral_accel: f64,
        steering_pressed: bool,
    ) -> Result<(bool, f64), Error> {
        planner.parse_model(data)?;
        let mut path = [[0.; 3]; 33];
        let active = planner.apply(
            LanePathInput {
                speed: 12.,
                lateral_accel,
                steering_pressed,
                times: &[0.5],
                curve_speed: 0.,
                lane_mode: true,
                change_multiplier: 1.,
                side_widths: [1., 1.],
            },
            &mut Settings,
            &mut path,
        )?;
        Ok((active, path[0][1]))
    }

    #[test]
    fn lost_lane_geometry_breaks_the_twenty_frame_streak() -> Result<(), Error> {
        let mut planner = LanePlanner::default();
        let data = model();
        let mut missing = data.clone();
        missing.lane_lines.clear();
        let mut short = data.clone();
        short.lane_lines[1].y.pop();
        let mut bad = data.clone();
        bad.lane_line_probs[2] = f64::NAN;
        let mut unordered = data.clone();
        unordered.lane_lines[1].x[4] = -1.;
        for invalid in [&missing, &short, &bad, &unordered] {
            for _ in 0..20 {
                assert_eq!(tick(&mut planner, &data)?, (false, 0.));
            }
            assert_eq!(tick(&mut planner, &data)?, (true, 0.25));
            assert_eq!(tick(&mut planner, invalid)?, (false, 0.));
            assert_eq!(planner.d_probability, 0.);
        }
        Ok(())
    }

    #[test]
    fn lane_center_ignores_unavailable_times_and_keeps_alignment() -> Result<(), Error> {
        let mut planner = LanePlanner::default();
        let mut data = model();
        data.lane_lines[1].t[1] = f64::NAN;
        data.lane_lines[1].y[1] = 1.;
        data.lane_lines[2].y[1] = 4.5;
        data.lane_lines[1].y[2] = -0.5;
        data.lane_lines[2].y[2] = 3.;
        planner.probability_count = 20;
        let (active, y) = tick(&mut planner, &data)?;
        assert!(active);
        assert!((y - 0.5).abs() < 1e-12);
        Ok(())
    }

    #[test]
    fn the_path_ends_beside_the_end_of_the_plan() -> Result<(), Error> {
        // A 100 m bend. The plan covers 100 m in its 10 s, and modelV2 puts those
        // 10 s on every lane point beyond, up to 192 m, where the lane is 184 m aside.
        let grid = |end: f64| Vec::from_iter((0..33).map(|i| end * (f64::from(i) / 32.).powi(2)));
        let times = grid(10.);
        let mut data = model();
        for (lane, side) in data.lane_lines.iter_mut().zip([0., -1.75, 1.75, 0.]) {
            lane.x = grid(192.);
            lane.t = lane.x.iter().map(|x| (x / 10.).min(10.)).collect();
            lane.y = lane.x.iter().map(|x| x * x / 200. + side).collect();
        }
        let mut planner = LanePlanner::default();
        planner.probability_count = 20;
        planner.parse_model(&data)?;
        let mut path = [[0.; 3]; 33];
        let input = LanePathInput {
            speed: 10.,
            lateral_accel: 0.,
            steering_pressed: false,
            times: &times,
            curve_speed: 0.,
            lane_mode: true,
            change_multiplier: 1.,
            side_widths: [1., 1.],
        };
        assert!(planner.apply(input, &mut Settings, &mut path)?);
        let lane = |x: f64| x * x / 200.;
        assert!((path[31][1] - lane(times[31] * 10.)).abs() < 0.2);
        assert!((lane(100.)..lane(109.)).contains(&path[32][1]));
        Ok(())
    }

    #[test]
    fn a_bend_pulls_harder_to_the_middle_within_a_limit() -> Result<(), Error> {
        let mut planner = LanePlanner::default();
        planner.probability_count = 20;
        let mut data = model(); // the middle is 0.25 m aside
        for (lateral_accel, y) in [
            (0.5, 0.25),
            (1., 0.375),
            (1.5, 0.5),
            (3., 0.5),
            (f64::NAN, 0.25),
        ] {
            assert_eq!(
                tick_in_bend(&mut planner, &data, lateral_accel, false)?.1,
                y
            );
        }
        for lane in &mut data.lane_lines {
            lane.y.iter_mut().for_each(|y| *y += 0.25);
        }
        assert_eq!(tick_in_bend(&mut planner, &data, 3., false)?.1, 0.8);
        Ok(())
    }

    #[test]
    fn a_bend_does_not_pull_harder_against_the_hand() -> Result<(), Error> {
        let mut planner = LanePlanner::default();
        planner.probability_count = 20;
        let data = model(); // the middle is 0.25 m aside
        for (steering_pressed, y) in [(false, 0.5), (true, 0.25), (false, 0.5)] {
            let (active, aside) = tick_in_bend(&mut planner, &data, 3., steering_pressed)?;
            assert!(active);
            assert_eq!(aside, y);
        }
        Ok(())
    }

    #[test]
    fn one_visible_boundary_keeps_the_weighted_center_and_scalar_input() -> Result<(), Error> {
        let mut planner = LanePlanner::default();
        let mut data = model();
        data.lane_lines[1].y = vec![-1.5];
        data.lane_line_probs[2] = 0.;
        planner.probability_count = 20;
        let (active, y) = tick(&mut planner, &data)?;
        assert!(active);
        let expected = (-1.5 + planner.lane_width / 2.) / 1.0001;
        assert_eq!(y, expected);
        Ok(())
    }
}
