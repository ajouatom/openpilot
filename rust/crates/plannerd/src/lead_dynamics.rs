use openpilot_control_policy::math::{maximum, minimum};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AccelerationSample {
    pub acceleration: f64,
    pub jerk: f64,
    pub time: f64,
    pub measured: bool,
}

#[derive(Clone, Debug)]
pub struct LeadAccelTau {
    tau: f64,
    ordinary_tau: f64,
    previous_strength: f64,
    sample_time: Option<f64>,
}

#[derive(Clone, Copy, Debug, Serialize)]
pub struct LeadAccelTauSnapshot {
    pub tau: f64,
    #[serde(rename = "_ordinary_tau")]
    pub ordinary_tau: f64,
    #[serde(rename = "_previous_strength")]
    pub previous_strength: f64,
    #[serde(rename = "_sample_time_s")]
    pub sample_time: Option<f64>,
}

impl LeadAccelTau {
    pub fn snapshot(&self) -> LeadAccelTauSnapshot {
        LeadAccelTauSnapshot {
            tau: self.tau,
            ordinary_tau: self.ordinary_tau,
            previous_strength: self.previous_strength,
            sample_time: self.sample_time,
        }
    }

    pub fn new(initial: f64) -> Self {
        let tau = if initial.is_finite() && (0. ..=1.5).contains(&initial) {
            initial
        } else {
            1.5
        };
        Self {
            tau,
            ordinary_tau: tau,
            previous_strength: 0.,
            sample_time: None,
        }
    }

    pub fn clear_evidence(&mut self) {
        self.previous_strength = 0.;
        self.sample_time = None;
    }

    pub fn update(&mut self, sample: AccelerationSample) -> f64 {
        let AccelerationSample {
            acceleration,
            jerk,
            time,
            measured,
        } = sample;
        if ![acceleration, jerk, time]
            .iter()
            .all(|value| value.is_finite())
        {
            self.clear_evidence();
            self.tau = 1.5;
            self.ordinary_tau = self.tau;
            return self.tau;
        }
        if let Some(previous) = self.sample_time {
            // A single live measurement can be selected for both lead roles.
            // Never decay tau twice or confirm braking across a clock reversal.
            if time <= previous {
                if time < previous {
                    self.clear_evidence();
                } else if !measured {
                    self.previous_strength = 0.;
                }
                return self.tau;
            }
        }
        let strength = if measured {
            maximum(0., minimum(1., (-acceleration - 0.5) / (1.5 - 0.5)))
                * maximum(0., minimum(1., (-jerk - 1.5) / (3. - 1.5)))
        } else {
            0.
        };
        let confirmed = if self.sample_time.is_some_and(|last| time - last <= 0.15) {
            minimum(strength, self.previous_strength)
        } else {
            0.
        };
        self.previous_strength = strength;
        self.sample_time = Some(time);
        if acceleration.abs() < 0.5 && jerk.abs() < 0.5 {
            self.tau = 1.5;
            self.ordinary_tau = self.tau;
        } else {
            let ordinary_alpha = 0.05 / (0.45 + 0.05);
            self.ordinary_tau *= 1. - ordinary_alpha;
            let fast_alpha = 0.05 / (0.05 + 0.05);
            let alpha = ordinary_alpha + confirmed * (fast_alpha - ordinary_alpha);
            self.tau *= 1. - alpha;
            if acceleration >= 0. {
                self.tau = self.ordinary_tau;
            }
        }
        self.tau
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn duplicate_or_reordered_evidence_cannot_repeat_a_braking_update() {
        let mut tau = LeadAccelTau::new(1.5);
        let braking = |time| AccelerationSample {
            time,
            acceleration: -2.,
            jerk: -4.,
            measured: true,
        };
        let initial = tau.update(braking(1.));
        assert_eq!(tau.update(braking(1.)), initial);
        assert_eq!(tau.update(braking(0.99)), initial);
        assert_eq!(tau.snapshot().sample_time, None);
        let next = tau.update(braking(1.05));
        assert_eq!(next, tau.snapshot().ordinary_tau);
        let confirmed = tau.update(braking(1.10));
        assert!(confirmed < tau.snapshot().ordinary_tau);
    }
}
