use crate::{
    controller::{Command, Controls},
    inputs::{Inputs, Pose},
};

/// A rate limit is still closing the gap, so the car will get there. An angle
/// that stands still short of the request (175 deg, lateral acceleration) will
/// not: that must warn, and no longer counts as limited. 0.05 deg per cycle is
/// 5 deg/s; 8.8 h of IONIQ 5 PE logs (12-16 to 12-22) warn alike from 2 to 10.
fn angle_limited(request: f64, sent: f64, last_sent: f64) -> bool {
    let gap = request - sent;
    gap.abs() > 3. && (sent - last_sent) * gap.signum() >= 0.05
}

impl Controls {
    pub fn update_pose(&mut self, input: &Inputs) {
        if let Some(calibration) = input.calibration {
            self.calibration = calibration;
        }
        if let Some(pose) = &input.pose {
            let rotation = openpilot_calibrationd::orientation::rotation(self.calibration);
            self.pose = Some(Pose {
                orientation: openpilot_calibrationd::orientation::compose(
                    pose.orientation,
                    self.calibration,
                ),
                angular: std::array::from_fn(|i| {
                    rotation[0][i] * pose.angular[0]
                        + rotation[1][i] * pose.angular[1]
                        + rotation[2][i] * pose.angular[2]
                }),
            });
        }
    }
    /// `safety_limited` holds the steering-saturated warning back while a limit
    /// explains the gap between the request and the angle card sent.
    pub fn feedback(&mut self, input: &Inputs, command: &Command) {
        if input.selfdrive.active {
            self.safety_limited = if self.config.meb() {
                (f64::from(command.curvature) - input.output_curvature).abs()
                    * input.car.speed.powi(2)
                    > 0.1
            } else if self.config.angle {
                angle_limited(
                    f64::from(command.angle),
                    input.output_angle,
                    self.last_output_angle,
                )
            } else {
                (f64::from(command.torque) - input.output_torque).abs() > 1e-2
            };
        }
        self.last_output_angle = input.output_angle;
    }
}

#[cfg(test)]
mod tests {
    use super::angle_limited;
    use crate::{inputs::CarState, lateral::Lateral};

    /// 50 cycles at 200 deg requested, the sent angle starting at 100 deg:
    /// does the steering-saturated warning come up?
    fn warned(step: f64, end: f64) -> bool {
        let mut lateral = Lateral {
            saturation: 0.,
            limit: 0.4,
            pid: None,
            torque: None,
            defaults: None,
            custom: 0,
            frame: 0,
            neural: None,
        };
        let car = CarState {
            speed: 10.,
            ..CarState::default()
        };
        let (mut last, mut warned) = (100., false);
        for i in 0..50 {
            let sent = (100. + step * f64::from(i)).min(end);
            let limited = angle_limited(200., sent, last);
            warned = lateral.saturation(true, &car, limited, false, 5.);
            last = sent;
        }
        warned
    }

    #[test]
    fn only_a_gap_that_is_still_closing_holds_the_warning_back() {
        // 100 deg/s toward the request: the rate limit of an ordinary turn.
        assert!(!warned(1., 175.));
        // Stopped short of the request, or moving away from it.
        assert!(warned(0., 175.));
        assert!(warned(-0.2, 175.));
        // Within 3 deg of the request nothing was limited before either.
        assert!(warned(100., 198.));
        for side in [-1., 1.] {
            assert!(angle_limited(side * 60., side * 50., side * 49.9));
            assert!(!angle_limited(side * 60., side * 50., side * 50.));
        }
    }
}
