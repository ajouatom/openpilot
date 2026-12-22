//! Bounded eGPU retry policy while native publications remain healthy.
use serde::{Deserialize, Serialize};
pub const DELAYS: [f64; 3] = [10., 30., 60.];
pub const HEALTH_SECONDS: f64 = 3.;
pub const MAX_PUBLICATION_GAP: f64 = 0.1;
pub const MAX_INTERNAL_WORK: f64 = 0.05;
pub const TASK_SECONDS: f64 = openpilot_usbgpu::client::MAX_LOAD.as_secs() as f64 + 40.;
pub const READY_SECONDS: f64 = 30.;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum State {
    Idle,
    Waiting,
    Recovering,
    Ready,
    Stopped,
}
#[derive(Clone, Copy, Debug, Default, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Budget {
    pub attempts: usize,
    pub stopped: bool,
    /// Loads another ignition should not simply repeat. A late internal frame
    /// may be chance and counts one; an unusable model counts all of them.
    #[serde(default)]
    pub bad_loads: usize,
}
impl Budget {
    pub const SPENT: Self = Self {
        attempts: DELAYS.len(),
        stopped: true,
        bad_loads: DELAYS.len(),
    };
    /// Damaged persisted state must never create another retry budget.
    pub fn parse(bytes: &[u8]) -> Self {
        serde_json::from_slice::<Self>(bytes)
            .ok()
            .filter(|v| v.attempts <= DELAYS.len())
            .unwrap_or(Self::SPENT)
    }
}
pub struct Policy {
    pub state: State,
    pub reason: &'static str,
    pub budget: Budget,
    pub next_attempt: f64,
    first_start: bool,
    healthy_since: Option<f64>,
    last_publication: Option<f64>,
}
impl Policy {
    pub fn new(budget: Budget) -> Self {
        Self {
            state: State::Idle,
            reason: "",
            budget,
            next_attempt: 0.,
            first_start: false,
            healthy_since: None,
            last_publication: None,
        }
    }
    /// carrot loads the eGPU at every modeld start (egpu_recovery.py is armed
    /// after it): an exhausted budget only ends the recoveries of this boot.
    /// Here the load runs while driving, so a bad one is not repeated forever.
    pub fn startup(&mut self) {
        if self.budget.bad_loads >= DELAYS.len() {
            self.stop("attempts_exhausted");
        } else {
            self.first_start = true;
            self.state = State::Waiting;
        }
    }
    /// The next attempt is the drive's first eGPU start, not a recovery retry.
    pub fn starting(&self) -> bool {
        self.first_start
    }
    pub fn stop(&mut self, reason: &'static str) {
        if self.state == State::Stopped {
            return;
        }
        self.state = State::Stopped;
        self.reason = reason;
        self.budget.stopped = true;
    }
    pub fn failed(&mut self, now: f64, retryable: bool, rejected: bool, generic: bool) {
        self.healthy_since = None;
        self.last_publication = None;
        if self.budget.stopped || self.budget.attempts >= DELAYS.len() || !retryable {
            self.stop(if !retryable {
                "not_retryable"
            } else {
                "attempts_exhausted"
            });
        } else if rejected || !generic {
            self.stop("not_retryable");
        } else {
            self.state = State::Waiting;
            self.reason = "";
            self.next_attempt = now + DELAYS[self.budget.attempts];
        }
    }
    pub fn healthy(&self, now: f64) -> bool {
        self.last_publication
            .is_some_and(|last| (0. ..=MAX_PUBLICATION_GAP).contains(&(now - last)))
    }
    /// Caller cancels any in-flight preparation when this returns true.
    pub fn observe(
        &mut self,
        now: f64,
        published: bool,
        work: f64,
        dropped: bool,
        task: bool,
    ) -> bool {
        let good = published
            && (0. ..=MAX_INTERNAL_WORK).contains(&work)
            && !dropped
            && self
                .last_publication
                .is_none_or(|last| (0. ..=MAX_PUBLICATION_GAP).contains(&(now - last)));
        self.last_publication = published.then_some(now);
        if !good {
            self.healthy_since = None;
            if task {
                if self.state != State::Stopped {
                    self.budget.bad_loads += 1;
                }
                self.stop("internal_delayed");
                return true;
            }
        } else if self.healthy_since.is_none() {
            self.healthy_since = Some(now);
        }
        false
    }
    pub fn healthy_for_preparation(&self, now: f64) -> bool {
        self.healthy(now)
            && self
                .healthy_since
                .is_some_and(|start| now - start >= HEALTH_SECONDS)
    }
    /// Persist the resulting budget before spawning the candidate worker.
    pub fn begin(&mut self, now: f64, present: bool, task: bool) -> bool {
        if self.state != State::Waiting
            || task
            || !present
            || !self.healthy(now)
            || !self
                .healthy_since
                .is_some_and(|start| now - start >= HEALTH_SECONDS)
            || now < self.next_attempt
        {
            return false;
        }
        if !std::mem::take(&mut self.first_start) {
            self.budget.attempts += 1;
        }
        self.state = State::Recovering;
        true
    }
    pub fn completed(&mut self, now: f64, retryable: bool, unusable: bool) {
        if unusable {
            self.budget.bad_loads = DELAYS.len();
        }
        if self.state == State::Stopped {
            return;
        }
        let exhausted = self.budget.stopped || self.budget.attempts >= DELAYS.len();
        if exhausted || !retryable {
            self.stop(if exhausted {
                "attempts_exhausted"
            } else {
                "probe_failed"
            });
        } else {
            self.state = State::Waiting;
            self.next_attempt = now + DELAYS[self.budget.attempts];
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Internal output on time for 3 s, then the start of a load.
    fn begin(policy: &mut Policy, now: &mut f64) -> bool {
        for _ in 0..70 {
            *now += 0.05;
            policy.observe(*now, true, 0.02, false, false);
        }
        policy.begin(*now, true, false)
    }

    #[test]
    fn a_late_frame_stops_the_egpu_until_the_next_ignition_not_the_next_boot() {
        let mut now = 100.;
        let mut policy = Policy::new(Budget::default());
        policy.startup();
        assert!(begin(&mut policy, &mut now));
        assert!(policy.observe(now + 0.5, true, 0.02, false, true));
        assert_eq!(policy.state, State::Stopped);
        assert!(policy.budget.stopped);
        assert!(!begin(&mut policy, &mut now), "not again in this drive");

        // The next ignition starts modeld again with the saved budget.
        let mut policy = Policy::new(policy.budget);
        policy.startup();
        assert!(begin(&mut policy, &mut now));
        // A failure then is final: the recoveries of this boot are spent.
        let mut failed_load = Policy::new(policy.budget);
        failed_load.startup();
        assert!(begin(&mut failed_load, &mut now));
        failed_load.completed(now, true, false);
        assert_eq!(failed_load.state, State::Stopped);
        policy.failed(now, true, false, true);
        assert_eq!(policy.state, State::Stopped);
    }

    #[test]
    fn a_load_that_only_fails_again_is_not_repeated_every_ignition() {
        let ignition = |budget: Budget| {
            // Through the saved file, as between two modeld processes.
            let mut policy = Policy::new(Budget::parse(&serde_json::to_vec(&budget).unwrap()));
            policy.startup();
            policy
        };
        let mut now = 100.;
        let mut unusable = ignition(Budget::default());
        assert!(begin(&mut unusable, &mut now));
        unusable.completed(now, false, true);
        assert_eq!(ignition(unusable.budget).state, State::Stopped);

        // Late frames: three loads per boot, however often the car starts.
        let mut budget = Budget::default();
        let mut loads = 0;
        for _ in 0..10 {
            let mut policy = ignition(budget);
            if begin(&mut policy, &mut now) {
                loads += 1;
                policy.observe(now + 0.5, true, 0.02, false, true);
                policy.observe(now + 1., true, 0.02, false, true);
            }
            budget = policy.budget;
        }
        assert_eq!(loads, 3);

        // The older file has no count; a damaged one allows no load.
        assert_eq!(
            Budget::parse(br#"{"attempts":3,"stopped":true}"#).bad_loads,
            0
        );
        assert_eq!(ignition(Budget::SPENT).state, State::Stopped);
        assert_eq!(Budget::parse(b"{").bad_loads, 3);
    }
}
