use crate::{
    math::{clip, interp, minimum, sign},
    Error,
};
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Gain {
    pub x: Vec<f64>,
    pub y: Vec<f64>,
}
impl Gain {
    pub fn constant(value: f64) -> Self {
        Self {
            x: vec![0.],
            y: vec![value],
        }
    }
    fn at(&self, speed: f64) -> Result<f64, Error> {
        interp(speed, &self.x, &self.y)
    }
}
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Gains {
    pub p: Gain,
    pub i: Gain,
    pub d: Gain,
    pub f: f64,
}
impl Gains {
    pub fn constants(p: f64, i: f64, f: f64) -> Self {
        Self {
            p: Gain::constant(p),
            i: Gain::constant(i),
            d: Gain::constant(0.),
            f,
        }
    }
}
#[derive(Clone, Copy, Debug, Deserialize)]
pub struct Step {
    pub error: f64,
    pub error_rate: f64,
    pub speed: f64,
    pub driver_override: bool,
    pub feedforward: f64,
    pub freeze: bool,
}
impl Step {
    pub fn new(error: f64, speed: f64, feedforward: f64) -> Self {
        Self {
            error,
            error_rate: 0.,
            speed,
            feedforward,
            driver_override: false,
            freeze: false,
        }
    }
}
#[derive(Debug)]
pub struct Multiplicative {
    pub previous_override: bool,
    pub factor: f64,
    pub min_command: f64,
    pub reduction_time: f64,
}
#[derive(Debug)]
pub struct Pid {
    pub gains: Gains,
    pub low: f64,
    pub high: f64,
    pub rate: f64,
    pub p: f64,
    pub i: f64,
    pub d: f64,
    pub f: f64,
    pub control: f64,
    pub multiplicative: Option<Multiplicative>,
}
impl Pid {
    pub fn new(gains: Gains, limits: [f64; 2]) -> Self {
        Self {
            gains,
            low: limits[0],
            high: limits[1],
            rate: 100.,
            p: 0.,
            i: 0.,
            d: 0.,
            f: 0.,
            control: 0.,
            multiplicative: None,
        }
    }
    pub fn reset(&mut self) {
        self.p = 0.;
        self.i = 0.;
        self.d = 0.;
        self.f = 0.;
        self.control = 0.;
    }
    pub fn update(&mut self, input: Step) -> Result<f64, Error> {
        self.p = input.error * self.gains.p.at(input.speed)?;
        self.f = input.feedforward * self.gains.f;
        self.d = input.error_rate * self.gains.d.at(input.speed)?;
        if input.driver_override {
            match &mut self.multiplicative {
                Some(unwind) => {
                    if !unwind.previous_override {
                        unwind.factor = if unwind.reduction_time <= 0. {
                            1.
                        } else if self.i.abs() <= unwind.min_command {
                            0.
                        } else {
                            let steps = (unwind.reduction_time * self.rate).trunc().max(1.);
                            minimum((unwind.min_command / self.i.abs()).powf(1. / steps), 1.)
                        };
                    }
                    self.i *= unwind.factor;
                    if self.i.abs() < unwind.min_command {
                        self.i = 0.;
                    }
                }
                None => self.i -= (0.3 / self.rate) * sign(self.i),
            }
        } else if !input.freeze {
            self.i += input.error * self.gains.i.at(input.speed)? * (1. / self.rate);
            let control = clip(self.p + self.d + self.f, self.low, self.high);
            self.i = clip(self.i, self.low - control, self.high - control);
        }
        let output = clip(self.p + self.i + self.d + self.f, self.low, self.high);
        if !output.is_finite() {
            // Keep this frame visible to the actuator sanitizer. An invalid
            // accumulator would otherwise poison every subsequent command.
            self.reset();
            if let Some(unwind) = &mut self.multiplicative {
                unwind.previous_override = false;
                unwind.factor = 1.;
            }
            return Ok(output);
        }
        self.control = output;
        if let Some(unwind) = &mut self.multiplicative {
            unwind.previous_override = input.driver_override;
        }
        Ok(self.control)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn controller() -> Pid {
        Pid::new(Gains::constants(0.5, 0.25, 1.), [-1., 1.])
    }

    #[test]
    fn a_bad_frame_is_reported_once_without_poisoning_the_next_step() -> Result<(), Error> {
        let good = Step::new(0.2, 12., 0.1);
        let expected = controller().update(good)?;
        let cases = [
            Step {
                error: f64::NAN,
                ..good
            },
            Step {
                feedforward: f64::NAN,
                ..good
            },
            Step {
                error_rate: f64::NAN,
                ..good
            },
        ];
        for bad in cases {
            let mut pid = controller();
            assert_eq!(pid.update(good)?, expected);
            assert!(pid.i > 0.);
            assert!(pid.update(bad)?.is_nan());
            assert_eq!((pid.i, pid.control), (0., 0.));
            assert_eq!(pid.update(good)?, expected);
        }
        Ok(())
    }

    #[test]
    fn a_bad_override_cannot_leave_the_unwind_latched() -> Result<(), Error> {
        let mut pid = controller();
        pid.multiplicative = Some(Multiplicative {
            previous_override: false,
            factor: 1.,
            min_command: 1e-10,
            reduction_time: 1.,
        });
        let good = Step::new(-0.25, 12., 0.);
        pid.update(good)?;
        let bad = Step {
            driver_override: true,
            feedforward: f64::NAN,
            ..good
        };
        assert!(pid.update(bad)?.is_nan());
        let unwind = pid.multiplicative.as_ref().unwrap();
        assert!(!unwind.previous_override);
        assert_eq!(unwind.factor, 1.);
        assert_eq!(pid.update(good)?, controller().update(good)?);
        Ok(())
    }
}
