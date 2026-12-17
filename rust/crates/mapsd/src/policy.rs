//! Retry timing shared by model rendering and the independent tile sources.
use crate::Error;

const DELAYS: [f64; 5] = [2., 4., 8., 16., crate::tiles::OFFLINE_BACKOFF];
const REBUILD_AFTER_FAILURES: u32 = 5;

#[derive(Default)]
pub struct MapRetry {
    failures: u32,
    at: f64,
}

impl MapRetry {
    pub fn ready(&self, now: f64) -> bool {
        now >= self.at
    }

    // A blocking network timeout is not CPU work. Don't let the ordinary
    // rendering cost budget postpone the next scheduled attempt.
    pub fn limit_deadline(&self, finished: f64, normal: f64) -> f64 {
        if self.ready(finished) {
            normal
        } else {
            normal.min(self.at)
        }
    }

    /// Record a failure and return the delay and whether to rebuild.
    pub fn fail(&mut self, error: &Error, now: f64) -> (f64, bool) {
        self.failures = self.failures.saturating_add(1);
        let index = ((self.failures - 1) as usize).min(DELAYS.len() - 1);
        let delay = DELAYS[index];
        self.at = now + delay;
        // Keep decoded tiles and the connection on transient network or I/O errors.
        let transient = matches!(error, Error::Io(_) | Error::Remote(_));
        (delay, !transient || self.failures >= REBUILD_AFTER_FAILURES)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn transient_failures_back_off_then_rebuild_until_recovered() {
        let mut retry = MapRetry::default();
        let offline = Error::Remote("offline".into());
        let mut now = 10.;
        assert!(retry.ready(now));
        for (delay, rebuild) in [
            (2., false),
            (4., false),
            (8., false),
            (16., false),
            (30., true),
            (30., true),
        ] {
            assert_eq!(retry.fail(&offline, now), (delay, rebuild));
            assert!(!retry.ready(now + delay - 0.01));
            now += delay;
            assert!(retry.ready(now));
        }

        retry = MapRetry::default();
        assert!(retry.ready(now));
        assert_eq!(retry.fail(&offline, now), (2., false));
    }

    #[test]
    fn malformed_tiles_rebuild_immediately_but_io_errors_can_recover() {
        let mut retry = MapRetry::default();
        assert_eq!(
            retry.fail(&Error::Format("invalid MVT geometry"), 10.),
            (2., true)
        );
        let io = Error::Io(std::io::Error::other("disk unavailable"));
        assert_eq!(retry.fail(&io, 12.), (4., false));
    }
}
