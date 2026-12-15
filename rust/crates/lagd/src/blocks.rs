use crate::{sum::pairwise, Error};
use num_traits::ToPrimitive;
#[derive(Debug, serde::Serialize)]
pub struct BlockAverage {
    pub values: Vec<f64>,
    pub block_idx: usize,
    pub idx: usize,
    pub valid_blocks: i32,
    size: usize,
}
#[derive(Debug, serde::Serialize)]
pub struct Statistics {
    pub valid_mean: f64,
    pub valid_std: f64,
    pub current_mean: f64,
    pub current_std: f64,
}
fn statistics(values: &[f64]) -> Result<(f64, f64), Error> {
    if values.is_empty() {
        return Ok((f64::NAN, f64::NAN));
    }
    let size = values
        .len()
        .to_f64()
        .ok_or(Error::Contract("block count conversion"))?;
    let mean = pairwise(values) / size;
    let squares: Vec<_> = values.iter().map(|value| (value - mean).powi(2)).collect();
    Ok((mean, (pairwise(&squares) / size).sqrt()))
}
impl BlockAverage {
    pub fn new(count: usize, size: usize, seed: (f64, i32)) -> Result<Self, Error> {
        let count_int = i32::try_from(count).map_err(|_| Error::Contract("block count"))?;
        if count_int <= 0 || size == 0 {
            return Err(Error::Contract("positive block dimensions required"));
        }
        let block_idx = usize::try_from(seed.1.rem_euclid(count_int))
            .map_err(|_| Error::Contract("block index"))?;
        Ok(Self {
            values: vec![seed.0; count],
            block_idx,
            idx: 0,
            valid_blocks: seed.1,
            size,
        })
    }
    pub fn update(&mut self, value: f64) -> Result<(), Error> {
        let index = self
            .idx
            .to_f64()
            .ok_or(Error::Contract("block position conversion"))?;
        self.values[self.block_idx] = (index * self.values[self.block_idx] + value) / (index + 1.);
        self.idx = (self.idx + 1) % self.size;
        if self.idx == 0 {
            self.block_idx = (self.block_idx + 1) % self.values.len();
            self.valid_blocks = self
                .valid_blocks
                .saturating_add(1)
                .min(i32::try_from(self.values.len()).map_err(|_| Error::Contract("block count"))?);
        }
        Ok(())
    }
    pub fn statistics(&self) -> Result<Statistics, Error> {
        let mut valid = Vec::new();
        for index in 0..self.valid_blocks {
            let index = usize::try_from(index).map_err(|_| Error::Contract("valid block index"))?;
            if index != self.block_idx {
                valid.push(
                    *self
                        .values
                        .get(index)
                        .ok_or(Error::Contract("valid blocks exceed block count"))?,
                );
            }
        }
        let (valid_mean, valid_std) = statistics(&valid)?;
        let (current_mean, current_std) = if self.idx > 0 {
            valid.push(self.values[self.block_idx]);
            statistics(&valid)?
        } else {
            (valid_mean, valid_std)
        };
        Ok(Statistics {
            valid_mean,
            valid_std,
            current_mean,
            current_std,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::{BlockAverage, Error};

    #[test]
    fn current_statistics_include_only_a_started_partial_block() -> Result<(), Error> {
        let mut blocks = BlockAverage::new(3, 2, (0.25, 1))?;
        let initial = blocks.statistics()?;
        assert_eq!(initial.valid_mean, initial.current_mean);
        assert_eq!(initial.valid_std, initial.current_std);
        blocks.update(0.75)?;
        let partial = blocks.statistics()?;
        assert_eq!(partial.valid_mean, 0.25);
        assert_eq!(partial.current_mean, 0.5);
        blocks.update(0.75)?;
        let full = blocks.statistics()?;
        assert_eq!(full.current_mean, 0.5);
        assert_eq!(full.current_std, 0.25);
        assert_eq!(full.valid_mean, full.current_mean);
        assert_eq!(full.valid_std, full.current_std);
        Ok(())
    }
}
