//! One encoder serves everybody, so its data rate follows the worst link that is
//! still being watched: down at once, up again only after a calm time.
use std::time::Duration;
use tokio::time::Instant;

const TIERS: [u32; 3] = [600_000, 1_500_000, 3_000_000];
/// A short dip passes by itself.
const DOWN: Duration = Duration::from_secs(1);
/// Pictures of the old rate are still on their way after a change.
const SETTLE: Duration = Duration::from_secs(2);
const FIRST_CALM: Duration = Duration::from_secs(10);
/// A link that cannot carry more is asked less and less often.
const LAST_CALM: Duration = Duration::from_secs(160);

/// How long a browser takes to answer a message.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub(super) enum Link {
    #[default]
    Fine,
    /// Enough for now, but not for more.
    Busy,
    Behind,
}

impl Link {
    pub fn of(answer: Duration) -> Self {
        match answer.as_millis() {
            0..250 => Self::Fine,
            250..500 => Self::Busy,
            _ => Self::Behind,
        }
    }
}

pub(super) struct Rate {
    tier: usize,
    changed: Option<Instant>,
    /// The last change was a step up that has not proved itself yet.
    trial: bool,
    behind: Option<Instant>,
    calm: Option<Instant>,
    patience: Duration,
}

impl Default for Rate {
    fn default() -> Self {
        Self {
            tier: 1,
            changed: None,
            trial: false,
            behind: None,
            calm: None,
            patience: FIRST_CALM,
        }
    }
}

impl Rate {
    pub fn bits(&self) -> u32 {
        TIERS[self.tier]
    }

    /// `worst` is missing while nobody answers, which says nothing about the rate.
    pub fn step(&mut self, now: Instant, worst: Option<Link>) {
        let passed = |since: Instant| now.duration_since(since);
        if worst == Some(Link::Behind) {
            self.calm = None;
            let behind = *self.behind.get_or_insert(now);
            let settled = self.changed.is_none_or(|at| passed(at) >= SETTLE);
            if passed(behind) >= DOWN && settled && self.tier > 0 {
                if self.trial {
                    self.patience = (self.patience * 2).min(LAST_CALM);
                }
                self.change(self.tier - 1, false, now);
            }
            return;
        }
        self.behind = None;
        if worst != Some(Link::Fine) {
            self.calm = None;
            return;
        }
        let calm = passed(*self.calm.get_or_insert(now));
        if self.trial && calm >= LAST_CALM {
            (self.trial, self.patience) = (false, FIRST_CALM);
        }
        if calm >= self.patience && self.tier + 1 < TIERS.len() {
            self.change(self.tier + 1, true, now);
        }
    }

    fn change(&mut self, tier: usize, trial: bool, now: Instant) {
        self.tier = tier;
        self.trial = trial;
        self.changed = Some(now);
        self.behind = None;
        self.calm = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TICK: Duration = Duration::from_millis(500);

    struct Clock {
        rate: Rate,
        now: Instant,
    }

    impl Clock {
        /// Seconds until the rate changes, at most `limit`.
        fn until_change(&mut self, link: Option<Link>, limit: u64) -> Option<f32> {
            let (before, started) = (self.rate.bits(), self.now);
            while self.now - started < Duration::from_secs(limit) {
                self.now += TICK;
                self.rate.step(self.now, link);
                if self.rate.bits() != before {
                    return Some((self.now - started).as_secs_f32());
                }
            }
            None
        }
    }

    fn clock() -> Clock {
        Clock {
            rate: Rate::default(),
            now: Instant::now(),
        }
    }

    #[test]
    fn a_weak_link_lowers_the_rate_soon_and_only_calm_raises_it() {
        let mut clock = clock();
        assert_eq!(clock.rate.bits(), 1_500_000);
        assert!(clock.until_change(Some(Link::Behind), 5).unwrap() <= 1.5);
        assert_eq!(clock.rate.bits(), 600_000);
        assert_eq!(clock.until_change(Some(Link::Behind), 60), None);
        assert_eq!(clock.until_change(Some(Link::Busy), 60), None);
        assert_eq!(clock.until_change(None, 60), None);
        assert_eq!(clock.until_change(Some(Link::Fine), 60), Some(10.5));
        assert_eq!(clock.until_change(Some(Link::Fine), 60), Some(10.5));
        assert_eq!(clock.rate.bits(), 3_000_000);
        assert_eq!(clock.until_change(Some(Link::Fine), 600), None);
    }

    #[test]
    fn a_short_dip_and_a_pause_change_nothing() {
        let mut clock = clock();
        for link in [Some(Link::Busy), Some(Link::Fine), None] {
            for _ in 0..20 {
                assert_eq!(clock.until_change(Some(Link::Behind), 1), None);
                assert_eq!(clock.until_change(link, 1), None);
            }
        }
    }

    #[test]
    fn a_step_that_failed_is_tried_less_often_until_one_lasts() {
        let mut clock = clock();
        let mut waits = Vec::new();
        for _ in 0..6 {
            waits.push(clock.until_change(Some(Link::Fine), 600).unwrap() as u32);
            clock.until_change(Some(Link::Behind), 10).unwrap();
        }
        assert_eq!(waits, [10, 20, 40, 80, 160, 160]);
        clock.until_change(Some(Link::Fine), 600).unwrap();
        assert_eq!(clock.until_change(Some(Link::Fine), 200), None);
        clock.until_change(Some(Link::Behind), 10).unwrap();
        assert_eq!(clock.until_change(Some(Link::Fine), 60), Some(10.5));
    }
}
