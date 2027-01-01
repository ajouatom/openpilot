use crate::{
    correlation::{next_good_size, Correlator},
    Error,
};
use num_traits::ToPrimitive;
#[derive(Clone, Debug, serde::Serialize)]
pub struct Estimate {
    pub delay: f64,
    pub correlation: f64,
    pub confidence: f64,
    pub peak: usize,
    pub run: Option<usize>,
    pub width: usize,
    pub starts: Vec<usize>,
    pub ends: Vec<usize>,
}
pub struct Delay {
    count: usize,
    dt: f64,
    minimum: f64,
    low: usize,
    high: usize,
    second: usize,
    correlation: Correlator,
}
impl Delay {
    pub fn new(count: usize, dt: f64, bounds: (f64, f64)) -> Result<Self, Error> {
        let low = (bounds.0 / dt)
            .round_ties_even()
            .to_usize()
            .ok_or(Error::Contract("minimum lag samples"))?;
        let high = (bounds.1 / dt)
            .round_ties_even()
            .to_usize()
            .ok_or(Error::Contract("maximum lag samples"))?;
        let second = (1. / dt)
            .round_ties_even()
            .to_usize()
            .ok_or(Error::Contract("one-second samples"))?;
        let n = next_good_size(
            count
                .checked_add(high.max(second))
                .ok_or(Error::Contract("padded FFT size"))?,
        )?;
        Ok(Self {
            count,
            dt,
            minimum: bounds.0,
            low,
            high,
            second,
            correlation: Correlator::new(n)?,
        })
    }
    pub fn estimate(
        &mut self,
        expected: &[f64],
        actual: &[f64],
        mask: &[bool],
    ) -> Result<Estimate, Error> {
        if expected.len() != self.count || self.count == 0 {
            return Err(Error::Contract("delay input length"));
        }
        let ncc = self.correlation.masked(expected, actual, mask)?;
        let origin = self.count - 1;
        let roi = ncc
            .get(origin + self.low..(origin + self.high).min(ncc.len()))
            .filter(|value| !value.is_empty())
            .ok_or(Error::Contract("empty lag ROI"))?;
        let threshold_roi = ncc
            .get(origin..(origin + self.second).min(ncc.len()))
            .filter(|value| !value.is_empty())
            .ok_or(Error::Contract("empty threshold ROI"))?;
        let start = origin.saturating_sub(5);
        let confidence_roi = ncc
            .get(start..(origin + self.second + 5).min(ncc.len()))
            .ok_or(Error::Contract("confidence ROI"))?;
        let peak = roi.iter().enumerate().fold(
            0,
            |best, (index, value)| if *value > roi[best] { index } else { best },
        );
        let delay = parabolic(roi, peak)? * self.dt + self.minimum;
        let maximum = threshold_roi
            .iter()
            .copied()
            .fold(f64::NEG_INFINITY, f64::max);
        let minimum = threshold_roi.iter().copied().fold(f64::INFINITY, f64::min);
        let threshold = (maximum - minimum) * 0.9 + minimum;
        let mut starts = Vec::new();
        let mut ends = Vec::new();
        let mut previous = false;
        for (index, value) in confidence_roi.iter().enumerate() {
            let good = *value >= threshold;
            if good && !previous {
                starts.push(index);
            }
            if !good && previous {
                ends.push(index - 1);
            }
            previous = good;
        }
        if previous {
            ends.push(confidence_roi.len() - 1);
        }
        if starts.is_empty() {
            return Err(Error::Contract("no confidence candidate run"));
        }
        // The width of the peak that was taken. lagd.py looks for it without the minimum lag of
        // the search and can take the width of the peak before it.
        let at = origin - start + self.low + peak;
        let run = starts.partition_point(|start| *start <= at);
        // Before the first run or behind the end of one: the peak itself is no candidate.
        let run = run.checked_sub(1).filter(|run| at <= ends[*run]);
        let width = run.map_or(confidence_roi.len(), |run| ends[run] - starts[run] + 1);
        let confidence = (1. - width.to_f64().ok_or(Error::Contract("candidate width"))? * self.dt)
            .clamp(0., 1.);
        Ok(Estimate {
            delay,
            correlation: roi[peak],
            confidence,
            peak,
            run,
            width,
            starts,
            ends,
        })
    }
}
pub fn parabolic(values: &[f64], peak: usize) -> Result<f64, Error> {
    let center = *values.get(peak).ok_or(Error::Contract("peak index"))?;
    let index = peak.to_f64().ok_or(Error::Contract("peak conversion"))?;
    if peak == 0 || peak == values.len() - 1 {
        return Ok(index);
    }
    Ok(index
        + 0.5 * (values[peak + 1] - values[peak - 1])
            / (2. * center - values[peak + 1] - values[peak - 1]))
}

#[cfg(test)]
mod tests {
    use super::{Delay, Error, Estimate};

    /// A ripple of `period` samples on a slow swing, the actual one `late` samples behind.
    fn estimate(swing: f64, period: f64, late: f64) -> Result<Estimate, Error> {
        let wave = |i: f64| {
            let turn = std::f64::consts::TAU;
            swing * (turn * i / 600.).sin() + 0.07 * (turn * i / period).sin()
        };
        let expected: Vec<_> = (0..1200).map(|i| wave(f64::from(i))).collect();
        let actual: Vec<_> = (0..1200).map(|i| wave(f64::from(i) - late)).collect();
        Delay::new(1200, 0.05, (0.15, 1.))?.estimate(&expected, &actual, &[true; 1200])
    }

    #[test]
    fn a_window_of_a_few_samples_has_no_confidence() -> Result<(), Error> {
        let e = Delay::new(5, 0.05, (0.15, 1.))?.estimate(&[0.; 5], &[0.; 5], &[true; 5])?;
        assert_eq!((e.run, e.width, e.confidence), (Some(0), 25, 0.));
        Ok(())
    }

    #[test]
    fn the_width_is_that_of_the_peak_that_was_taken() -> Result<(), Error> {
        // 0.7 s late: 12 to 16 samples, and the end of the peak one period before, at -5.
        let e = estimate(0.1, 20., 14.)?;
        assert_eq!((&e.starts[..], &e.ends[..]), (&[0, 17][..], &[0, 21][..]));
        assert_eq!((e.peak + 3, e.run, e.width), (14, Some(1), 5));
        assert!((e.confidence - 0.75).abs() < 1e-9);
        // 0.05 s late, below the search: what it finds a period later is no candidate itself.
        let e = estimate(0.5, 12., 1.)?;
        assert!(e.peak + 3 == 13 && e.correlation > 0.95);
        assert_eq!((e.run, e.confidence), (None, 0.));
        Ok(())
    }
}
