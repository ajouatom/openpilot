use crate::{
    blocks::BlockAverage,
    estimate::{Delay, Estimate},
    motion::Motion,
    points::Points,
    settings::Settings,
    smoothing, Error,
};
use num_traits::ToPrimitive;
#[derive(Debug, serde::Serialize)]
pub struct Evaluation {
    pub estimate: Estimate,
    pub valid: bool,
    pub accepted: bool,
}
pub struct Estimator {
    pub settings: Settings,
    pub initial_lag: f64,
    pub motion: Motion,
    pub points: Points,
    pub blocks: BlockAverage,
    pub last_estimate_t: f64,
    needed: usize,
    delay: Delay,
}
impl Estimator {
    pub fn new(settings: Settings, actuator_delay: f64) -> Result<Self, Error> {
        if settings.dt <= 0. || !settings.dt.is_finite() {
            return Err(Error::Contract("positive finite dt required"));
        }
        let count = (settings.window_sec / settings.dt)
            .to_usize()
            .ok_or(Error::Contract("moving window size"))?;
        let needed = (settings.okay_window_sec / settings.dt)
            .to_usize()
            .ok_or(Error::Contract("valid window size"))?;
        let initial_lag = actuator_delay + 0.2;
        let blocks =
            BlockAverage::new(settings.block_count, settings.block_size, (initial_lag, 0))?;
        let delay = Delay::new(count, settings.dt, (0.15, 1.))?;
        Ok(Self {
            settings,
            initial_lag,
            motion: Motion::default(),
            points: Points::new(count),
            blocks,
            last_estimate_t: 0.,
            needed,
            delay,
        })
    }
    pub fn reset(&mut self, lag: f64, valid_blocks: i32) -> Result<(), Error> {
        self.points = Points::new(self.points.rows.len());
        self.last_estimate_t = 0.;
        self.blocks = BlockAverage::new(
            self.settings.block_count,
            self.settings.block_size,
            (lag, valid_blocks),
        )?;
        Ok(())
    }
    pub fn update_points(&mut self) {
        self.points.update(self.motion.point(&self.settings));
    }
    fn valid_window(&self) -> bool {
        let rows = &self.points.rows;
        if self.points.okay() < self.needed {
            return false;
        }
        if self.last_estimate_t != 0.
            && rows.front().is_some_and(|p| p.time <= self.last_estimate_t)
            && !rows
                .iter()
                .rev()
                .take_while(|p| p.time > self.last_estimate_t)
                .any(|p| p.okay)
        {
            return false;
        }
        let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
        for point in rows {
            // Smoothing multiplies by the mask before convolution. NaN * 0
            // still contaminates its neighbours on either side of the comparison.
            if !point.actual.is_finite() || !point.desired.is_finite() {
                return false;
            }
            low = low.min(point.actual);
            high = high.max(point.actual);
        }
        high - low >= 0.5
    }

    /// Include rejected windows for callers inspecting the correlation itself.
    pub fn update_estimate(&mut self) -> Result<Option<Evaluation>, Error> {
        self.evaluate(true)
    }

    pub(crate) fn evaluate(&mut self, include_invalid: bool) -> Result<Option<Evaluation>, Error> {
        let rows = &self.points.rows;
        if rows.len() < self.needed {
            return Ok(None);
        }
        let valid = self.valid_window();
        if !valid && !include_invalid {
            return Ok(None);
        }
        let mut desired = Vec::with_capacity(rows.len());
        let mut actual = Vec::with_capacity(rows.len());
        let mut mask = Vec::with_capacity(rows.len());
        for point in rows {
            desired.push(point.desired);
            actual.push(point.actual);
            mask.push(point.okay);
        }
        let desired = smoothing::masked(&desired, &mask, (5, 1.))?;
        let actual = smoothing::masked(&actual, &mask, (5, 1.))?;
        let estimate = self.delay.estimate(&desired, &actual, &mask)?;
        let accepted = valid
            && estimate.delay.is_finite()
            && estimate.correlation.is_finite()
            && estimate.correlation >= self.settings.min_ncc
            && estimate.confidence.is_finite()
            && estimate.confidence >= self.settings.min_confidence;
        if accepted {
            self.blocks.update(estimate.delay)?;
            self.last_estimate_t = self.motion.t;
        }
        Ok(Some(Evaluation {
            estimate,
            valid,
            accepted,
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::{Error, Estimator, Settings};
    use crate::points::Point;

    fn estimator() -> Result<Estimator, Error> {
        Estimator::new(
            Settings {
                window_sec: 3.,
                okay_window_sec: 1.,
                ..Settings::default()
            },
            0.2,
        )
    }

    #[test]
    fn skip_rejected_windows_in_the_daemon_but_retain_diagnostics() -> Result<(), Error> {
        let mut e = estimator()?;
        assert!(e.evaluate(false)?.is_none());
        let result = e.update_estimate()?.expect("diagnostic window");
        assert!(!result.valid && !result.accepted);
        for i in 1..=60 {
            e.points.update(Point {
                time: f64::from(i) * e.settings.dt,
                actual: 0.1,
                desired: 0.1,
                okay: true,
            });
        }
        assert!(e.evaluate(false)?.is_none());
        assert_eq!(e.blocks.idx, 0);
        assert_eq!(e.last_estimate_t, 0.);
        Ok(())
    }

    #[test]
    fn a_masked_nonfinite_target_cannot_reach_the_daemon_fft() -> Result<(), Error> {
        let mut e = estimator()?;
        for i in 1..=60 {
            let actual = f64::from(i % 2);
            e.points.update(Point {
                time: f64::from(i) * e.settings.dt,
                actual,
                desired: if i == 30 { f64::NAN } else { actual },
                okay: i != 30,
            });
        }
        assert!(e.evaluate(false)?.is_none());
        assert_eq!(e.blocks.idx, 0);
        Ok(())
    }

    #[test]
    fn a_new_valid_sample_is_needed_after_an_accepted_window() -> Result<(), Error> {
        let mut e = estimator()?;
        let wave = |i: i32| f64::from((i * i * 11 + i * 31).rem_euclid(97)) / 97.;
        for i in 1..=60 {
            e.points.update(Point {
                time: f64::from(i) * e.settings.dt,
                actual: wave(i - 5),
                desired: wave(i),
                okay: true,
            });
        }
        assert!(e.evaluate(false)?.is_some_and(|result| result.valid));
        e.last_estimate_t = 3.;
        assert!(e.evaluate(false)?.is_none());
        e.points.update(Point {
            time: 3.05,
            ..Point::default()
        });
        assert!(e.evaluate(false)?.is_none());
        e.points.update(Point {
            time: 3.1,
            actual: wave(57),
            desired: wave(62),
            okay: true,
        });
        assert!(e.evaluate(false)?.is_some_and(|result| result.valid));
        e.reset(0.35, 3)?;
        assert_eq!(e.last_estimate_t, 0.);
        assert!(e.evaluate(false)?.is_none());
        Ok(())
    }
}
