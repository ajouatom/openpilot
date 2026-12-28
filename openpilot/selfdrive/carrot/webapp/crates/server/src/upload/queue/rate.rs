use std::{
    collections::VecDeque,
    time::{Duration, Instant},
};

const WINDOW: Duration = Duration::from_secs(3);
const INTERVAL: Duration = Duration::from_millis(100);

#[derive(Default)]
pub(super) struct Transfer {
    samples: VecDeque<(Instant, u64)>,
}

impl Transfer {
    // The transport reports zero before each file. The queue adds the previous
    // files' bytes, so the counter and its first baseline span exactly one attempt.
    pub(super) fn record(&mut self, now: Instant, bytes: u64) {
        // A failed attempt takes its bytes back.
        if bytes < self.bytes() {
            self.samples.clear();
        }
        // Coalesce rapid callbacks while keeping the latest count exact.
        let len = self.samples.len();
        if len >= 2
            && now.duration_since(self.samples[len - 1].0) < INTERVAL
            && self.samples[len - 1]
                .0
                .duration_since(self.samples[len - 2].0)
                < INTERVAL
        {
            self.samples.pop_back();
        }
        // Retain one baseline at or before the left edge of the window.
        while self.samples.len() > 1 && now.duration_since(self.samples[1].0) >= WINDOW {
            self.samples.pop_front();
        }
        self.samples.push_back((now, bytes));
    }

    pub(super) fn bytes(&self) -> u64 {
        self.samples.back().map_or(0, |&(_, bytes)| bytes)
    }

    pub(super) fn bytes_per_second(&self, now: Instant) -> Option<u64> {
        let bytes = self.bytes();
        if bytes == 0 {
            return None;
        }
        // Advance the window even when the socket stalls. Polling never changes
        // the samples shared by multiple viewers.
        let &(at, base) = self
            .samples
            .iter()
            .rev()
            .find(|(at, _)| now.duration_since(*at) >= WINDOW)
            .or_else(|| self.samples.front())?;
        let elapsed = now.duration_since(at).min(WINDOW);
        (elapsed >= INTERVAL)
            .then(|| ((bytes - base) as f64 / elapsed.as_secs_f64()).round() as u64)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rate_tracks_recent_bytes_across_files_and_expires_without_callbacks() {
        let start = Instant::now();
        let at = |s| start + Duration::from_secs(s);
        let mut transfer = Transfer::default();
        transfer.record(start, 0);
        assert_eq!(transfer.bytes_per_second(at(1)), None);
        transfer.record(at(1), 500);
        assert_eq!(transfer.bytes_per_second(at(1)), Some(500));
        transfer.record(at(2), 500); // next file
        transfer.record(at(4), 800);
        assert_eq!(transfer.bytes_per_second(at(4)), Some(100));
        assert_eq!(transfer.bytes_per_second(at(7)), Some(0));
        assert_eq!(transfer.bytes(), 800);
        transfer.record(at(9), 860);
        assert_eq!(transfer.bytes_per_second(at(9)), Some(20));
    }

    #[test]
    fn a_failed_attempt_returns_to_the_confirmed_bytes_without_a_rate() {
        let start = Instant::now();
        let at = |ms| start + Duration::from_millis(ms);
        let mut transfer = Transfer::default();
        transfer.record(start, 0);
        transfer.record(at(500), 900);
        transfer.record(at(600), 300);
        assert_eq!(transfer.bytes(), 300);
        assert_eq!(transfer.bytes_per_second(at(600)), None);
        assert_eq!(transfer.bytes_per_second(at(900)), Some(0));
    }

    #[test]
    fn rapid_callbacks_keep_bounded_history_and_exact_byte_count() {
        let start = Instant::now();
        let at = |ms| start + Duration::from_millis(ms);
        let mut transfer = Transfer::default();
        for ms in 0..=10_000 {
            transfer.record(at(ms), ms);
        }
        assert!(transfer.samples.len() <= 32);
        assert_eq!(transfer.bytes(), 10_000);
        assert_eq!(transfer.bytes_per_second(at(10_000)), Some(1000));
    }
}
