//! In-process inference pause while the three-CANCEL session marker is set.
//! Port of joongyu01/carrot-wip-dev `modeld/dm_session_pause.py` (2c1a2dace).
//!
//! The manager keeps the DM model process alive for the whole drive (its
//! start condition ignores the session marker), so resuming needs no
//! relaunch and no first-inference warm-up. Pausing inference leaves the GPU
//! idle like a stopped process.
use std::time::{Duration, Instant};

/// The marker is written without waiting; half a second of resume latency
/// is enough.
const POLL: Duration = Duration::from_millis(500);

#[derive(Default)]
pub struct SessionPause {
    paused: bool,
    next_poll: Option<Instant>,
}

impl SessionPause {
    /// Whether to skip inference and driverStateV2 on this frame. `flag`
    /// reads a boolean setting.
    pub fn update(&mut self, now: Instant, mut flag: impl FnMut(&str) -> bool) -> bool {
        if self.next_poll.is_none_or(|at| now >= at) {
            self.next_poll = Some(now + POLL);
            // Driver View keeps the face preview even while monitoring is
            // session-disabled.
            self.paused = flag("DriverMonitoringSessionDisabled") && !flag("IsDriverViewEnabled");
        }
        self.paused
    }
}

#[cfg(test)]
mod tests {
    //! The scenarios of `modeld/tests/test_dm_session_pause.py`.
    use super::*;

    #[test]
    fn the_marker_pauses_and_clearing_it_resumes_on_the_next_poll() {
        let start = Instant::now();
        let mut pause = SessionPause::default();
        assert!(pause.update(start, |key| key == "DriverMonitoringSessionDisabled"));
        // cleared, but not polled again yet
        assert!(pause.update(start + Duration::from_millis(490), |_| false));
        assert!(!pause.update(start + Duration::from_millis(500), |_| false));
    }

    #[test]
    fn driver_view_keeps_inference_while_session_disabled() {
        let mut pause = SessionPause::default();
        assert!(!pause.update(Instant::now(), |_| true));
    }

    #[test]
    fn settings_are_polled_at_most_twice_a_second() {
        let start = Instant::now();
        let mut pause = SessionPause::default();
        let mut reads = 0;
        for frame in 0..20 {
            // one second of 20 Hz frames
            let now = start + Duration::from_millis(frame * 50);
            assert!(!pause.update(now, |_| {
                reads += 1;
                false
            }));
        }
        assert!(reads <= 4, "two polls, up to two reads each: {reads}");
    }
}
