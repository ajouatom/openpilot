use crate::{aux, client::Message, Deadline};
use std::time::Duration;

const MIN_SLACK: Duration = Duration::from_millis(5);
const LOST_ACK_NS: u64 = 2_000_000_000;

#[derive(Default)]
pub(super) struct Schedule {
    pub(super) deferred: Option<Message>,
    pub(super) last_send_us: Option<u64>,
    pub(super) primary_send: Option<(usize, Duration)>,
    in_flight: Option<(u64, u64)>,
    suspended: bool,
    // Delay new work briefly after contention. Always let outstanding
    // replies drain so a skipped slot cannot turn into an ACK timeout.
    retry_after: u64,
    last_bulk: Option<(u64, usize, Duration)>,
}

impl Schedule {
    pub(super) fn permits(deadline: Option<Deadline>) -> Option<Deadline> {
        deadline.filter(|until| until.remaining().is_ok_and(|slack| slack >= MIN_SLACK))
    }

    pub(super) fn admit(&mut self, until: Option<Deadline>, now: u64) -> bool {
        let Some(until) = until else {
            return false;
        };
        if until.0 <= now {
            self.retry_after = now.saturating_add(100_000_000);
            return false;
        }
        now >= self.retry_after
    }

    pub(super) fn sent(&mut self, now: u64, until: Deadline, size: usize, duration: Duration) {
        self.last_send_us = Some(duration.as_micros() as u64);
        if size > 16 * 1024 {
            self.last_bulk = Some((now, size, duration));
        }
        if now >= until.0 {
            self.retry_after = now.saturating_add(500_000_000);
        }
    }

    pub(super) fn write_fits(&self, deadline: Deadline, bytes: usize) -> bool {
        let now = crate::now_ns();
        let mut needed = self
            .primary_send
            .map_or(MIN_SLACK, |(sample_bytes, sample_time)| {
                // Reserve time for a framed USB write using this link's latest
                // primary send, including its framing cost, as a conservative estimate.
                let estimate = sample_time.mul_f64(bytes as f64 / sample_bytes.max(1) as f64);
                MIN_SLACK.max(estimate + Duration::from_millis(2))
            });
        // A short cache hit on the primary write is not evidence that a
        // large CCNC payload will fit at the tail of this camera period.
        let floor = if bytes > 16 * 1024 {
            // Budget for observed backpressure as well as primary throughput.
            // Expire the sample so one slow transfer cannot starve the link.
            if let Some((at, size, cost)) = self.last_bulk {
                if now.saturating_sub(at) < 1_000_000_000 {
                    let transfer = cost.mul_f64(bytes as f64 / size as f64);
                    needed = needed.max(transfer + Duration::from_millis(3));
                }
            }
            Duration::from_millis(12)
        } else {
            MIN_SLACK
        };
        deadline
            .remaining()
            .is_ok_and(|slack| slack >= needed.max(floor))
    }

    pub(super) fn in_flight(&self) -> Option<u64> {
        self.in_flight.map(|(id, _)| id)
    }

    pub(super) fn issued(&mut self, kind: u16, payload: &[u8], now: u64) {
        if let Some(id) = id(kind, aux::MSG_REQ, payload) {
            self.in_flight = Some((id, now));
        }
    }

    /// One missing reply cannot grow a remote queue. Local callers fall back
    /// immediately until this reply arrives or the USB session is replaced.
    pub(super) fn suspend(&mut self, now: u64) -> bool {
        // Large matching replies have already arrived on the wire. Dispatch
        // may be deferred across several late camera frames.
        if self.deferred.is_some()
            || self.suspended
            || self
                .in_flight
                .is_none_or(|(_, sent)| now.saturating_sub(sent) < LOST_ACK_NS)
        {
            return false;
        }
        self.suspended = true;
        true
    }

    pub(super) fn received(&mut self, message: &Message) -> bool {
        if !self.matches(message) {
            return false;
        }
        self.in_flight = None;
        std::mem::take(&mut self.suspended)
    }

    pub(super) fn matches(&self, message: &Message) -> bool {
        id(message.header.kind, aux::MSG_RESP, &message.payload)
            .is_some_and(|reply| Some(reply) == self.in_flight())
    }
}

pub(super) fn id(kind: u16, expected: u16, payload: &[u8]) -> Option<u64> {
    if kind != expected {
        return None;
    }
    aux::decode(payload).ok()?.0["id"].as_u64()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::Header;
    use serde_json::json;

    #[test]
    fn missing_ccnc_ack_suspends_once_and_only_the_matching_late_reply_rearms() {
        let mut schedule = Schedule::default();
        let payload = |value| aux::encode(&json!({"id":value}), &[]).unwrap();
        let reply = |value| {
            let payload = payload(value);
            Message {
                header: Header {
                    kind: aux::MSG_RESP,
                    sequence: 1,
                    flags: 0,
                    length: payload.len() as u32,
                    reserved: 0,
                },
                payload,
            }
        };
        schedule.issued(aux::MSG_REQ, &payload(8), 10);
        assert!(!schedule.suspend(LOST_ACK_NS));
        schedule.deferred = Some(reply(8));
        assert!(!schedule.suspend(LOST_ACK_NS + 10));
        schedule.deferred.take();
        assert!(schedule.suspend(LOST_ACK_NS + 10));
        assert!(!schedule.suspend(LOST_ACK_NS + 11));
        assert!(!schedule.received(&reply(7)));
        assert_eq!(schedule.in_flight(), Some(8));
        assert!(schedule.received(&reply(8)));
        assert_eq!(schedule.in_flight(), None);
    }

    #[test]
    fn primary_has_priority_after_a_missed_frame_or_slow_bsd_transfer() {
        let mut plan = Schedule::default();
        let now = crate::now_ns();
        assert!(!plan.admit(Some(Deadline(now)), now));
        assert!(!plan.admit(Some(Deadline(now + 110_000_000)), now + 99_999_999));
        assert!(plan.admit(Some(Deadline(now + 120_000_000)), now + 100_000_000));
        plan.sent(now, Deadline(now - 1), 196_746, Duration::from_millis(9));
        assert!(!plan.admit(Some(Deadline(now + 520_000_000)), now + 499_999_999));
        assert!(plan.admit(Some(Deadline(now + 520_000_000)), now + 500_000_000));
        assert!(!plan.write_fits(Deadline::after(Duration::from_millis(15)).unwrap(), 371_900));
        assert!(plan.write_fits(Deadline::after(Duration::from_millis(40)).unwrap(), 371_900));
    }

    #[test]
    fn a_large_ccnc_tensor_is_not_started_in_a_small_usb_slot() {
        let tail = Deadline::after(Duration::from_millis(9)).unwrap();
        assert!(!Schedule::default().write_fits(tail, 128 * 1024));
        let plan = Schedule {
            primary_send: Some((512 * 1024, Duration::from_millis(25))),
            ..Schedule::default()
        };
        let deadline = Deadline::after(Duration::from_millis(25)).unwrap();
        assert!(plan.write_fits(deadline, 128 * 1024));
        assert!(!plan.write_fits(deadline, 1024 * 1024));
    }
}
