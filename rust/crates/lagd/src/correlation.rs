use crate::Error;
use num_traits::ToPrimitive;
use openpilot_pocketfft::{Complex, Transform};
pub fn next_good_size(n: usize) -> Result<usize, Error> {
    if n <= 6 {
        return Ok(n);
    }
    let mut best = n
        .checked_mul(2)
        .ok_or(Error::Contract("FFT size overflow"))?;
    let mut a = 1;
    while a < best {
        let mut b = a;
        while b < best {
            let mut c = b;
            while c < best {
                let mut d = c;
                while d < best {
                    let mut e = d;
                    while e < best {
                        if e >= n {
                            best = e;
                        }
                        e = e
                            .checked_mul(11)
                            .ok_or(Error::Contract("FFT size overflow"))?;
                    }
                    d = d
                        .checked_mul(7)
                        .ok_or(Error::Contract("FFT size overflow"))?;
                }
                c = c
                    .checked_mul(5)
                    .ok_or(Error::Contract("FFT size overflow"))?;
            }
            b = b
                .checked_mul(3)
                .ok_or(Error::Contract("FFT size overflow"))?;
        }
        a = a
            .checked_mul(2)
            .ok_or(Error::Contract("FFT size overflow"))?;
    }
    Ok(best)
}
pub struct Correlator {
    n: usize,
    scale: f64,
    kernel: Transform,
    inverse: Vec<Complex>,
}
impl Correlator {
    pub fn new(n: usize) -> Result<Self, Error> {
        if n == 0 {
            return Err(Error::Contract("FFT size zero"));
        }
        Ok(Self {
            n,
            scale: 1. / n.to_f64().ok_or(Error::Contract("FFT size conversion"))?,
            kernel: Transform::new(n)?,
            inverse: vec![Complex::default(); n],
        })
    }
    fn fft(&mut self, values: impl Iterator<Item = f64>) -> Result<Vec<Complex>, Error> {
        let mut buffer = vec![Complex::default(); self.n];
        for (slot, value) in buffer.iter_mut().zip(values) {
            slot.re = value;
        }
        self.kernel.execute(&mut buffer, 1., true)?;
        Ok(buffer)
    }
    fn convolve(&mut self, left: &[Complex], right: &[Complex]) -> Result<Vec<f64>, Error> {
        for ((slot, a), b) in self.inverse.iter_mut().zip(left).zip(right) {
            *slot = Complex {
                re: a.re.mul_add(b.re, -(a.im * b.im)),
                im: a.re.mul_add(b.im, a.im * b.re),
            };
        }
        self.kernel.execute(&mut self.inverse, self.scale, false)?;
        Ok(self.inverse.iter().map(|value| value.re).collect())
    }
    pub fn masked(
        &mut self,
        expected: &[f64],
        actual: &[f64],
        mask: &[bool],
    ) -> Result<Vec<f64>, Error> {
        if expected.len() != actual.len() || expected.len() != mask.len() || mask.len() > self.n {
            return Err(Error::Contract("correlation shape"));
        }
        let masked = |(&value, &valid): (&f64, &bool)| if valid { value } else { 0. };
        let actual = actual.iter().zip(mask).map(masked);
        let expected = expected.iter().zip(mask).rev().map(masked);
        let actual_fft = self.fft(actual.clone())?;
        let expected_fft = self.fft(expected.clone())?;
        let mask_fft = self.fft(mask.iter().map(|value| f64::from(*value)))?;
        let reversed_mask_fft = self.fft(mask.iter().rev().map(|value| f64::from(*value)))?;
        let mut overlap = self.convolve(&reversed_mask_fft, &mask_fft)?;
        for value in &mut overlap {
            *value = value.round_ties_even().max(f64::EPSILON);
        }
        let ma = self.convolve(&reversed_mask_fft, &actual_fft)?;
        let me = self.convolve(&mask_fft, &expected_fft)?;
        let mut numerator = self.convolve(&expected_fft, &actual_fft)?;
        let actual_squared_fft = self.fft(actual.map(|value| value * value))?;
        let expected_squared_fft = self.fft(expected.map(|value| value * value))?;
        let mut denominator = self.convolve(&reversed_mask_fft, &actual_squared_fft)?;
        let de = self.convolve(&mask_fft, &expected_squared_fft)?;
        let mut largest = 0.0_f64;
        for index in 0..self.n {
            numerator[index] -= ma[index] * me[index] / overlap[index];
            let a = (denominator[index] - ma[index].powi(2) / overlap[index]).max(0.);
            let e = (de[index] - me[index].powi(2) / overlap[index]).max(0.);
            denominator[index] = (a * e).sqrt();
            largest = largest.max(denominator[index].abs());
        }
        let tolerance = 1e3 * f64::EPSILON * largest;
        for (num, den) in numerator.iter_mut().zip(denominator) {
            *num = if den > tolerance {
                (*num / den).clamp(-1., 1.)
            } else {
                0.
            };
        }
        Ok(numerator)
    }
}

#[cfg(test)]
mod tests {
    use super::{Correlator, Error};

    #[test]
    fn repeated_transforms_ignore_masked_values_and_previous_windows() -> Result<(), Error> {
        let mut corr = Correlator::new(16)?;
        let a = [1., 4., f64::NAN, -2., 3., 0.];
        let b = [2., 8., f64::INFINITY, -4., 6., 0.];
        let mask = [true, true, false, true, true, true];
        let origin = a.len() - 1;
        let first = corr.masked(&a, &b, &mask)?;
        assert!((first[origin] - 1.).abs() < 1e-12);
        assert!(first.iter().all(|v| v.is_finite()));
        let empty = corr.masked(&a, &b, &[false; 6])?;
        assert!(empty.iter().all(|&v| v == 0.));
        let inverted = corr.masked(&a, &b.map(|v| -v), &mask)?;
        assert!((inverted[origin] + 1.).abs() < 1e-12);
        assert_eq!(corr.masked(&a, &b, &mask)?, first);
        Ok(())
    }

    #[test]
    fn correlation_rejects_mismatched_or_truncated_inputs() -> Result<(), Error> {
        let mut corr = Correlator::new(4)?;
        assert!(corr.masked(&[1.; 3], &[1.; 4], &[true; 3]).is_err());
        assert!(corr.masked(&[1.; 5], &[1.; 5], &[true; 5]).is_err());
        Ok(())
    }
}
