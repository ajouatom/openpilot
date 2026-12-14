use serde::Serialize;

#[derive(Default)]
pub struct DropTracker {
    last_frame: u32,
    warmup_count: u8,
    filtered: f64,
}

#[derive(Clone, Copy, Debug, Serialize)]
pub struct FrameDrop {
    pub dropped: u32,
    pub prepare_only: bool,
    pub ratio: f64,
}

impl DropTracker {
    pub fn observe(&mut self, frame_id: u32) -> FrameDrop {
        let dropped = frame_id.saturating_sub(self.last_frame).saturating_sub(1);
        let alpha = 0.05 / (10.0 + 0.05);
        self.filtered = (1.0 - alpha) * self.filtered + alpha * f64::from(dropped.min(10));
        if self.warmup_count < 10 {
            self.filtered = 0.0;
            self.warmup_count += 1;
        }
        self.last_frame = frame_id;
        FrameDrop {
            dropped,
            prepare_only: dropped > 0,
            ratio: self.filtered / (1.0 + self.filtered),
        }
    }

    pub fn reset_warmup(&mut self) {
        self.warmup_count = 0;
    }
}

#[derive(Debug, thiserror::Error)]
#[error("invalid driving-model feature count")]
pub struct FeatureCount;

pub struct PolicyInputs {
    previous_desire: [f32; 8],
    packed: Vec<f32>,
    /// v_ego for recurrent models that take it after the first twelve values
    /// (the wrapped 2024 supercombo's lateral_control_params).
    speed: f32,
}

impl PolicyInputs {
    pub fn new(feature_count: usize) -> Result<Self, FeatureCount> {
        if feature_count == 0 || feature_count > 1024 * 1024 {
            return Err(FeatureCount);
        }
        Ok(Self {
            previous_desire: [0.0; 8],
            packed: vec![0.0; 12 + feature_count],
            speed: 0.0,
        })
    }

    pub fn update(&mut self, desire: i32, is_rhd: bool, lateral_time: f64, longitudinal_time: f64) {
        let mut current = [0.0_f32; 8];
        if let Ok(index @ 1..=7) = usize::try_from(desire) {
            current[index] = 1.0;
        }
        for (index, &value) in current.iter().enumerate() {
            self.packed[index] = if value - self.previous_desire[index] > 0.99 {
                value
            } else {
                0.0
            };
        }
        self.previous_desire = current;
        self.packed[8..10].copy_from_slice(if is_rhd { &[0.0, 1.0] } else { &[1.0, 0.0] });
        self.packed[10] = lateral_time as f32;
        self.packed[11] = longitudinal_time as f32;
    }

    pub fn set_features(&mut self, values: &[f32]) -> Result<(), FeatureCount> {
        if values.len() != self.packed.len() - 12 {
            return Err(FeatureCount);
        }
        self.packed[12..].copy_from_slice(values);
        Ok(())
    }

    pub fn packed(&self) -> &[f32] {
        &self.packed
    }

    pub fn set_speed(&mut self, v_ego: f64) {
        self.speed = v_ego as f32;
    }

    /// Packed inputs of a recurrent model: desire, traffic convention, action
    /// times, then v_ego (read only by a bundle whose packed input has 13).
    pub fn recurrent(&self) -> [f32; 13] {
        let mut values = [0.0; 13];
        values[..12].copy_from_slice(&self.packed[..12]);
        values[12] = self.speed;
        values
    }
}

#[cfg(test)]
mod tests {
    use super::PolicyInputs;

    #[test]
    fn recurrent_inputs_append_v_ego_after_the_first_twelve() {
        let mut inputs = PolicyInputs::new(512).unwrap();
        inputs.update(3, true, 0.3, 0.4);
        inputs.set_features(&[9.0; 512]).unwrap();
        inputs.set_speed(12.5);
        let packed = inputs.recurrent();
        assert_eq!(packed[3], 1.0);
        assert_eq!(packed[8..10], [0.0, 1.0]);
        assert_eq!(packed[10..12], [0.3, 0.4]);
        assert_eq!(packed[12], 12.5);
        assert_eq!(inputs.packed()[12], 9.0);
    }
}
