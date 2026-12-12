use crate::{random::RandomState, Error};
use std::collections::VecDeque;
const EDGES: [f64; 9] = [-0.5, -0.3, -0.2, -0.1, 0., 0.1, 0.2, 0.3, 0.5];
const MINIMUM: [usize; 8] = [100, 300, 500, 500, 500, 500, 300, 100];

const CAPACITY: usize = 1500;
pub(crate) const MAX_POINTS: usize = MINIMUM.len() * CAPACITY;

#[derive(Clone)]
pub struct Buckets {
    points: [VecDeque<[f64; 3]>; 8],
    decimated: bool,
}
impl Buckets {
    pub fn new(decimated: bool) -> Self {
        Self {
            points: std::array::from_fn(|_| VecDeque::new()),
            decimated,
        }
    }
    pub fn add(&mut self, x: f64, y: f64) {
        for (index, edges) in EDGES.windows(2).enumerate() {
            if x >= edges[0] && x < edges[1] {
                let bucket = &mut self.points[index];
                if bucket.len() == CAPACITY {
                    bucket.pop_front();
                }
                bucket.push_back([x, 1., y]);
                break;
            }
        }
    }
    pub fn counts(&self) -> [usize; 8] {
        std::array::from_fn(|i| self.points[i].len())
    }
    pub fn len(&self) -> usize {
        self.points.iter().map(VecDeque::len).sum()
    }
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
    pub fn calculable(&self) -> bool {
        self.points.iter().all(|bucket| !bucket.is_empty())
    }
    fn minimum(&self, i: usize) -> usize {
        MINIMUM[i] / if self.decimated { 10 } else { 1 }
    }
    fn total_minimum(&self) -> usize {
        if self.decimated {
            600
        } else {
            4000
        }
    }
    pub fn valid(&self) -> bool {
        self.points
            .iter()
            .enumerate()
            .all(|(i, bucket)| bucket.len() >= self.minimum(i))
            && self.len() >= self.total_minimum()
    }
    pub fn percent(&self) -> i8 {
        // All values are bounded nonnegative bucket counts, and the result is in 0..=100.
        let total = (self.len() as f64 / self.total_minimum() as f64 * 100.).min(100.);
        let individual = self
            .points
            .iter()
            .enumerate()
            .map(|(i, b)| b.len() as f64 / self.minimum(i) as f64 * 100.)
            .fold(100., f64::min);
        ((total + individual) / 2.) as i8
    }
    pub fn points(&self) -> Vec<[f64; 3]> {
        let mut points = Vec::with_capacity(self.len());
        for bucket in &self.points {
            points.extend(bucket.iter().copied());
        }
        points
    }

    pub fn sample(&self, random: &mut RandomState) -> Result<Vec<[f64; 3]>, Error> {
        // Keep the exact shuffle and logical order of points(), including
        // wrapped buckets, without materializing up to 12,000 rows per fit.
        let mut total = 0;
        let ends = self.counts().map(|count| {
            total += count;
            total
        });
        let count = if self.decimated { 600 } else { 2000 };
        let indices = random.sample_indices(total, count)?;
        Ok(indices
            .into_iter()
            .map(|i| {
                let bucket = ends.partition_point(|&end| end <= i);
                let offset = ends[bucket] - self.points[bucket].len();
                self.points[bucket][i - offset]
            })
            .collect())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sampling_keeps_flat_order_and_rng_with_wrapped_and_empty_buckets() -> Result<(), Error> {
        for decimated in [false, true] {
            let mut buckets = Buckets::new(decimated);
            let mut actual = RandomState::seeded(43);
            let mut expected = RandomState::seeded(43);
            let count = if decimated { 600 } else { 2000 };
            for n in [0, 5, 1521] {
                for i in 0..n {
                    for x in [-0.25, 0.05, 0.4] {
                        buckets.add(x, f64::from(i));
                    }
                }
                let rows = buckets.points();
                let indices = expected.sample_indices(rows.len(), count)?;
                let reference: Vec<_> = indices.into_iter().map(|i| rows[i]).collect();
                assert_eq!(buckets.sample(&mut actual)?, reference);
            }
            let next = expected.sample_indices(32, 8)?;
            assert_eq!(actual.sample_indices(32, 8)?, next);
        }
        Ok(())
    }
}
