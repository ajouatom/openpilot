//! The frame limiter. raylib's own one reads the clock without a rest for the last 5 % of
//! every wait, so its limit stays off and the process sleeps here for all of it.
use std::{
    thread::sleep,
    time::{Duration, Instant},
};

pub(crate) struct Pace {
    /// Zero: no limit.
    period: Duration,
    due: Instant,
    frame: Duration,
}

impl Default for Pace {
    fn default() -> Self {
        Self {
            period: Duration::ZERO,
            due: Instant::now(),
            frame: Duration::ZERO,
        }
    }
}

impl Pace {
    pub(crate) fn set_fps(&mut self, fps: i32) {
        self.period = u32::try_from(fps)
            .ok()
            .and_then(|fps| Duration::from_secs(1).checked_div(fps))
            .unwrap_or_default();
    }
    /// After the buffers are swapped: until this frame's time is over.
    pub(crate) fn wait(&mut self) {
        let now = Instant::now();
        // From the time the last one was due, not from its wake, so late wakes do not add up.
        // A late frame starts anew, as in raylib.
        let due = (self.due + self.period).max(now);
        sleep(due - now);
        self.frame = due - self.due;
        self.due = due;
    }
    /// The last frame with its wait, like raylib's GetFrameTime with its own limit.
    pub(crate) fn frame_time(&self) -> f32 {
        self.frame.as_secs_f32()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn frames_keep_the_grid_and_a_late_one_starts_anew() {
        const MS: Duration = Duration::from_millis(1);
        let mut pace = Pace::default();
        pace.set_fps(100);
        let mut on_time = 0;
        for i in 0..20 {
            sleep(MS * (i % 4));
            pace.wait();
            assert!(Instant::now() >= pace.due);
            assert!(pace.frame >= 10 * MS);
            on_time += u32::from(pace.frame == 10 * MS);
        }
        // Not all: the PC may stop the test for a while.
        assert!(on_time >= 10, "{on_time}");
        sleep(25 * MS);
        let late = Instant::now();
        pace.wait();
        assert!(pace.due >= late && pace.frame_time() >= 0.025);
        pace.wait();
        assert!(pace.due - late >= 10 * MS);
        pace.set_fps(0);
        assert_eq!(pace.period, Duration::ZERO);
    }
}
