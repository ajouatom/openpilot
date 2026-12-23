use std::time::Duration;

/// 지금까지 그린 화면의 수와 걸린 시간.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Stats {
    pub frames: u64,
    /// 카메라가 찍었는데 그리지 못하고 지나간 장면의 수
    pub dropped: u64,
    total: Duration,
    longest: Duration,
}

impl Stats {
    pub fn add(&mut self, spent: Duration) {
        self.frames += 1;
        self.total += spent;
        self.longest = self.longest.max(spent);
    }

    pub fn average_ms(&self) -> f32 {
        self.total.as_secs_f32() * 1000.0 / self.frames.max(1) as f32
    }

    pub fn longest_ms(&self) -> f32 {
        self.longest.as_secs_f32() * 1000.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn averages_over_the_frames_drawn() {
        let mut stats = Stats::default();
        assert_eq!(stats.average_ms(), 0.0);
        stats.add(Duration::from_millis(4));
        stats.add(Duration::from_millis(8));
        assert!((stats.average_ms() - 6.0).abs() < 1e-3 && (stats.longest_ms() - 8.0).abs() < 1e-3);
    }
}
