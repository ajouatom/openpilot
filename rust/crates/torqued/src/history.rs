use crate::{
    interpolation::{engagement_times, interpolator},
    Error,
};
use openpilot_calibrationd::orientation::rotation;
use std::collections::VecDeque;

#[derive(Clone, Debug)]
pub enum Input {
    Control {
        time: f64,
        active: bool,
    },
    Output {
        time: f64,
        torque: f64,
    },
    State {
        time: f64,
        speed: f64,
        pressed: bool,
    },
    Calibration(Vec<f64>),
    Delay(f64),
    Pose {
        time: f64,
        roll: f64,
        angular: [f64; 3],
        valid: bool,
    },
}
const HISTORY: usize = 100;

#[derive(Default)]
struct Samples(VecDeque<[f64; 3]>);
impl Samples {
    fn push(&mut self, row: [f64; 3]) {
        if !row.iter().all(|v| v.is_finite()) {
            self.0.clear();
            return;
        }
        if self.0.len() == HISTORY {
            self.0.pop_front();
        }
        self.0.push_back(row);
    }
}
pub struct History {
    control: Samples,
    output: Samples,
    state: Samples,
    pub lag: f64,
    device_from_calib: [[f64; 3]; 3],
}
impl Default for History {
    fn default() -> Self {
        Self {
            control: Samples::default(),
            output: Samples::default(),
            state: Samples::default(),
            lag: 0.,
            device_from_calib: rotation([0.; 3]),
        }
    }
}
impl History {
    pub fn clear_samples(&mut self) {
        self.control.0.clear();
        self.output.0.clear();
        self.state.0.clear();
    }
    pub fn handle(&mut self, input: Input) -> Result<Option<[f64; 2]>, Error> {
        match input {
            Input::Control { time, active } => {
                self.control.push([time + self.lag, f64::from(active), 0.])
            }
            Input::Output { time, torque } => self.output.push([time + self.lag, -torque, 0.]),
            Input::State {
                time,
                speed,
                pressed,
            } => self
                .state
                .push([time + self.lag, speed, f64::from(pressed)]),
            Input::Delay(lag) => {
                if lag.is_finite() && lag >= 0. && engagement_times(0., lag).len() <= HISTORY {
                    self.lag = lag;
                } else {
                    self.clear_samples();
                }
            }
            Input::Calibration(rpy) => {
                self.device_from_calib = rotation(
                    rpy.try_into()
                        .map_err(|_| Error::Contract("calibration RPY must have three entries"))?,
                );
            }
            Input::Pose {
                time,
                roll,
                angular,
                valid,
            } => {
                let ready = self.output.0.len() == HISTORY && valid;
                if ready && time.is_finite() && roll.is_finite() {
                    let mut times = engagement_times(time, self.lag);
                    if times.len() == 0 || times.len() > HISTORY {
                        return Ok(None);
                    }
                    // Each search retains its own NumPy-style index hint.
                    // Read the rolling buffers in place and stop at the first veto.
                    let mut active = interpolator(&self.control.0, 1);
                    let mut pressed = interpolator(&self.state.0, 2);
                    if !times.all(|t| {
                        let engaged = active(t);
                        engaged.is_finite() && engaged != 0. && pressed(t) == 0.
                    }) {
                        return Ok(None);
                    }
                    let speed = interpolator(&self.state.0, 1)(time);
                    let steer = interpolator(&self.output.0, 1)(time);
                    let yaw = self.device_from_calib[0][2] * angular[0]
                        + self.device_from_calib[1][2] * angular[1]
                        + self.device_from_calib[2][2] * angular[2];
                    let acceleration = speed * yaw - roll.sin() * 9.81;
                    if speed.is_finite()
                        && speed > 15.
                        && steer.is_finite()
                        && steer.abs() > 0.02
                        && acceleration.is_finite()
                    {
                        return Ok(Some([steer, acceleration]));
                    }
                }
            }
        }
        Ok(None)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pose() -> Input {
        Input::Pose {
            time: 5.,
            roll: 0.,
            angular: [0., 0., 0.025],
            valid: true,
        }
    }

    fn outputs(history: &mut History) -> Result<(), Error> {
        for i in 1..=100 {
            history.handle(Input::Output {
                time: f64::from(i) * 0.05,
                torque: 0.25,
            })?;
        }
        Ok(())
    }

    #[test]
    fn missing_or_overridden_controls_cannot_supply_a_torque_sample() -> Result<(), Error> {
        let mut history = History::default();
        outputs(&mut history)?;
        assert!(history.handle(pose())?.is_none());
        history.handle(Input::Control {
            time: 3.,
            active: true,
        })?;
        assert!(history.handle(pose())?.is_none());
        history.handle(Input::State {
            time: 3.,
            speed: 20.,
            pressed: false,
        })?;
        assert_eq!(history.handle(pose())?, Some([-0.25, 0.5]));
        history.handle(Input::State {
            time: 4.,
            speed: 20.,
            pressed: true,
        })?;
        assert!(history.handle(pose())?.is_none());
        Ok(())
    }

    #[test]
    fn unusable_delay_clears_history_without_building_an_unbounded_grid() -> Result<(), Error> {
        let mut history = History::default();
        history.handle(Input::Delay(0.25))?;
        for delay in [f64::NAN, -2., f64::INFINITY, f64::MAX] {
            outputs(&mut history)?;
            assert_eq!(history.output.0.len(), HISTORY);
            history.handle(Input::Delay(delay))?;
            assert!(history.output.0.is_empty());
            assert_eq!(history.lag, 0.25);
        }
        Ok(())
    }
}
