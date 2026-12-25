use crate::{bridge::ffi, model, types::diagonal, Error};

pub struct PoseKalman {
    inner: cxx::UniquePtr<ffi::Filter>,
}
impl PoseKalman {
    pub fn new() -> Result<Self, Error> {
        Ok(Self {
            inner: ffi::new_filter(
                &model::INITIAL_X,
                &diagonal::<18, 324>(model::INITIAL_P),
                &diagonal::<18, 324>(model::PROCESS_NOISE),
            )?,
        })
    }
    pub fn snapshot(&self) -> Result<ffi::Snapshot, Error> {
        Ok(self
            .inner
            .as_ref()
            .ok_or(Error::Contract("null filter"))?
            .snapshot())
    }
    pub fn filter_time(&self) -> Result<f64, Error> {
        Ok(self
            .inner
            .as_ref()
            .ok_or(Error::Contract("null filter"))?
            .filter_time())
    }
    pub fn gyro_bias_z(&self) -> Result<f64, Error> {
        Ok(self
            .inner
            .as_ref()
            .ok_or(Error::Contract("null filter"))?
            .gyro_bias_z())
    }
    pub fn reset(&mut self, time: Option<f64>, x: &[f64], covariance: &[f64]) -> Result<(), Error> {
        Ok(self
            .inner
            .pin_mut()
            .reset(x, covariance, time.unwrap_or(f64::NAN))?)
    }
    pub fn reset_default(&mut self, time: Option<f64>) -> Result<(), Error> {
        self.reset(
            time,
            &model::INITIAL_X,
            &diagonal::<18, 324>(model::INITIAL_P),
        )
    }
    pub fn observe(
        &mut self,
        time: f64,
        kind: i32,
        values: [f64; 3],
        noise: Option<[f64; 3]>,
    ) -> Result<ffi::Estimate, Error> {
        let noise = match noise {
            Some(noise) => noise,
            None => match kind {
                4 => model::NOISE_4,
                10 => model::NOISE_10,
                13 => model::NOISE_13,
                14 => model::NOISE_14,
                _ => return Err(Error::Contract("observation kind")),
            },
        };
        Ok(self
            .inner
            .pin_mut()
            .observe(time, kind, &values, &diagonal::<3, 9>(noise))?)
    }
    /// `observe` of 14 (rotation) then 13 (translation) at one time, with a single rewind.
    pub fn observe_camera(
        &mut self,
        time: f64,
        rotation: [f64; 3],
        rotation_noise: [f64; 3],
        translation: [f64; 3],
        translation_noise: [f64; 3],
    ) -> Result<ffi::CameraEstimate, Error> {
        Ok(self.inner.pin_mut().observe_camera(
            time,
            &rotation,
            &diagonal::<3, 9>(rotation_noise),
            &translation,
            &diagonal::<3, 9>(translation_noise),
        )?)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bits(e: &ffi::Estimate) -> Vec<u64> {
        let values = e.x.iter().chain(&e.covariance).chain(&e.residual);
        values.map(|v| v.to_bits()).collect()
    }

    /// Two filters on the same input: `split` takes the camera as two `observe` calls, `joined` as one.
    struct Pair {
        split: PoseKalman,
        joined: PoseKalman,
        queue: Vec<f64>, // the times EKFSym keeps for its rewind
        seed: u64,
    }
    impl Pair {
        fn random(&mut self) -> f64 {
            self.seed ^= self.seed << 13;
            self.seed ^= self.seed >> 7;
            self.seed ^= self.seed << 17;
            (self.seed >> 11) as f64 / (1u64 << 53) as f64
        }
        fn vector(&mut self, scale: f64) -> [f64; 3] {
            std::array::from_fn(|_| (self.random() - 0.5) * scale)
        }
        fn noise(&mut self) -> [f64; 3] {
            std::array::from_fn(|_| 1e-4 + self.random())
        }
        /// Whether EKFSym takes an observation at `time`; keeps `queue` in step with it.
        fn push(&mut self, time: f64, count: usize) -> bool {
            if let (Some(&front), Some(&back)) = (self.queue.first(), self.queue.last()) {
                if time < back && (time < front || time < back - 0.8) {
                    return false;
                }
            }
            let at = self.queue.partition_point(|&t| t <= time);
            self.queue.splice(at..at, std::iter::repeat_n(time, count));
            self.queue.drain(..self.queue.len().saturating_sub(512));
            true
        }
        fn same_state(&self) {
            let [a, b] = [&self.split, &self.joined].map(|kf| {
                let s = kf.snapshot().unwrap();
                let values = s.x.iter().chain(&s.covariance).chain([&s.time]);
                values.map(|v| v.to_bits()).collect::<Vec<_>>()
            });
            assert!(a == b, "filter state differs");
        }
        fn sensor(&mut self, time: f64) {
            let kind = if self.random() < 0.5 { 4 } else { 10 };
            let values = self.vector(if kind == 4 { 0.4 } else { 4. });
            let a = self.split.observe(time, kind, values, None).unwrap();
            let b = self.joined.observe(time, kind, values, None).unwrap();
            assert_eq!(a.observed, self.push(time, 1));
            assert!(a.observed == b.observed && bits(&a) == bits(&b));
            self.same_state();
        }
        fn camera(&mut self, time: f64, rotation: [f64; 3]) -> bool {
            let (r_noise, move_, t_noise) = (self.noise(), self.vector(20.), self.noise());
            let r = self.split.observe(time, 14, rotation, Some(r_noise));
            let t = self.split.observe(time, 13, move_, Some(t_noise));
            let (r, t) = (r.unwrap(), t.unwrap());
            let both = self
                .joined
                .observe_camera(time, rotation, r_noise, move_, t_noise)
                .unwrap();
            assert!(r.observed == both.rotation.observed && bits(&r) == bits(&both.rotation));
            assert!(t.observed == both.translation.observed && bits(&t) == bits(&both.translation));
            assert_eq!([r.observed, t.observed], [self.push(time, 2); 2]);
            self.same_state();
            r.observed
        }
    }

    #[test]
    fn camera_in_one_rewind_matches_two_observations_bit_for_bit() {
        // 1 ms fills the 512 entries inside 0.8 s, 4 ms meets the 0.8 s limit first
        for (seed, step, limit) in [(0x9e37_79b9, 1e-3, 1), (0x7f4a_7c15, 4e-3, 3)] {
            let mut pair = Pair {
                split: PoseKalman::new().unwrap(),
                joined: PoseKalman::new().unwrap(),
                queue: Vec::new(),
                seed,
            };
            let mut now = 100.;
            pair.camera(now, [0.; 3]); // first observation of a filter without a time
            let mut taken = [0; 7];
            for i in 0..600 {
                now += step * (0.5 + pair.random());
                pair.sensor(now);
                if i < 520 || i % 3 != 0 {
                    continue;
                }
                let (front, back) = (pair.queue[0], pair.queue[pair.queue.len() - 1]);
                let index = (pair.random() * pair.queue.len() as f64) as usize;
                let pick = i / 3 % 7;
                let time = match pick {
                    0 => pair.queue[index],
                    1 => front,
                    2 => front.next_down(),
                    3 => back - 0.8,
                    4 => (back - 0.8).next_down(),
                    5 => back,
                    _ => now - 0.15 * pair.random(),
                };
                let rotation = pair.vector(0.4);
                taken[pick] += usize::from(pair.camera(time, rotation));
            }
            assert_eq!(pair.queue.len(), 512);
            assert!(taken[limit] > 0 && taken[5] > 0 && taken[6] > 0);
            assert!(taken[2] == 0 && taken[4] == 0);

            // older and older sensor times rewind through the entries the two filters kept
            for time in pair.queue.clone().into_iter().rev().step_by(60) {
                pair.sensor(time);
            }

            pair.camera(now - 0.1, [f64::NAN, 0., 0.]);
            pair.split.reset_default(Some(now)).unwrap();
            pair.joined.reset_default(Some(now)).unwrap();
            pair.queue = vec![now]; // stands in for the filter time: a reset filter takes nothing older
            assert!(!pair.camera(now - 0.1, [0.; 3]));
            assert!(pair.camera(now, [0.; 3]));
        }
    }
}
