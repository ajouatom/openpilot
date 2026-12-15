//! Command selection and packet authentication of carrot's
//! `bluetooth/b1_monitor.py` (`Intent`, `command`).
use hmac::{Hmac, Mac};
use openpilot_blink::{policy::Command, source::Record, Side};
use sha2::Sha256;
use std::collections::VecDeque;

pub const STATES: [&str; 6] = [
    "missing",
    "ready",
    "sending",
    "waiting",
    "driver_override",
    "error",
];

/// `command(key, nonce, stamp, seq, op, ttl)`: 12-byte body + 8-byte HMAC.
pub fn command(key: &[u8], nonce: u32, stamp: u32, seq: u16, op: u8, ttl: f64) -> Vec<u8> {
    let lease = (ttl * 200.).clamp(1., 70.) as u8;
    let mut body = Vec::with_capacity(20);
    body.extend_from_slice(&nonce.to_le_bytes());
    body.extend_from_slice(&stamp.to_le_bytes());
    body.extend_from_slice(&seq.to_le_bytes());
    body.push(op);
    body.push(lease);
    let Ok(mut mac) = Hmac::<Sha256>::new_from_slice(key) else {
        return body;
    };
    mac.update(&body);
    let digest = mac.finalize().into_bytes();
    body.extend_from_slice(&digest[..8]);
    body
}

/// The board's last report: (nonce, stamp, ack, state, monotonic time the
/// read completed).
pub type BoardReport = (u32, u32, u16, &'static str, f64);

/// The board's 15-byte report (`<IIHBBBH`).
#[derive(Clone, Copy, Debug)]
pub struct Report {
    pub nonce: u32,
    pub stamp: u32,
    pub ack: u16,
    pub state: u8,
    pub lamps: u8,
    pub version: u8,
    pub last_seq: u16,
}

impl Report {
    pub fn parse(raw: &[u8]) -> Option<Self> {
        if raw.len() != 15 {
            return None;
        }
        let u32_at = |i: usize| u32::from_le_bytes([raw[i], raw[i + 1], raw[i + 2], raw[i + 3]]);
        let u16_at = |i: usize| u16::from_le_bytes([raw[i], raw[i + 1]]);
        Some(Self {
            nonce: u32_at(0),
            stamp: u32_at(4),
            ack: u16_at(8),
            state: raw[10],
            lamps: raw[11],
            version: raw[12],
            last_seq: u16_at(13),
        })
    }
}

#[derive(Clone, Debug)]
struct Queued {
    event: Command,
    held: bool,
    until: f64,
}

pub struct Intent {
    started: f64,
    seen: VecDeque<String>,
    /// `(seq, id, sent at)`.
    pub inflight: Option<(u16, String, f64)>,
    queued: Option<Queued>,
    pub seq: u16,
}

impl Intent {
    pub fn new(now: f64) -> Self {
        Self {
            started: now,
            seen: VecDeque::with_capacity(256),
            inflight: None,
            queued: None,
            seq: 0,
        }
    }

    pub fn queued(&self) -> bool {
        self.queued.is_some()
    }

    pub fn clear(&mut self) {
        self.inflight = None;
        self.queued = None;
    }

    /// `hold_op`: 4 left / 5 right renews the acknowledged hold of a fresh
    /// source, else 0.
    pub fn hold_op(&self, source: Option<&Record>, ack: u16, now: f64) -> u8 {
        let fresh = source.filter(|s| s.ok && (0. ..0.20).contains(&(now - s.stamp)) && s.b1_hold);
        match (fresh.and_then(|s| s.hold.as_ref()), &self.inflight) {
            (Some(h), Some(i))
                if ack == i.0 && h.id == i.1 && (0. ..300.).contains(&(now - h.time)) =>
            {
                if h.direction == Side::Left {
                    4
                } else {
                    5
                }
            }
            _ => 0,
        }
    }

    /// `renew_hold` once the worker runs and the output is ours and allowed:
    /// `(op, board stamp, ttl)` to write before the next, possibly slow,
    /// metadata read.
    pub fn renewal(
        &self,
        report: BoardReport,
        session: Option<u32>,
        proven_at: f64,
        source: Option<&Record>,
        now: f64,
    ) -> Option<(u8, u32, f64)> {
        let (nonce, stamp, ack, state, sampled) = report;
        if session != Some(nonce)
            || !matches!(state, "ready" | "sending" | "waiting")
            || !(0. ..0.20).contains(&(now - sampled))
            || !(0. ..1.).contains(&(now - proven_at))
        {
            return None;
        }
        let op = self.hold_op(source, ack, now);
        let source = source.filter(|_| op != 0)?;
        // The sample time is the completed read, so this stays a conservative
        // lower bound on the board clock; the source's 350 ms expiry is kept.
        let stamp = stamp.wrapping_add(((now - sampled) * 1000.) as u32);
        Some((op, stamp, source.stamp + 0.35 - now))
    }

    /// `(op, request id, ttl)`: 1 left tap, 2 right tap, 3 cancel, 4/5 hold.
    pub fn choose(
        &mut self,
        source: Option<&Record>,
        state: &str,
        ack: u16,
        now: f64,
    ) -> (u8, Option<String>, f64) {
        let Some(source) = source.filter(|s| {
            s.ok && (0. ..0.20).contains(&(now - s.stamp))
                && !matches!(state, "error" | "driver_override" | "missing")
        }) else {
            self.clear();
            return (3, None, 0.35);
        };
        let guard = source.stamp + 0.35 - now;
        let hold = source.hold.as_ref();
        let mut candidates: Vec<(Command, bool)> =
            source.events.iter().map(|e| (e.clone(), false)).collect();
        if let Some(h) = hold {
            candidates.push((
                Command {
                    id: h.id.clone(),
                    time: h.time,
                    direction: h.direction,
                    device: h.device.clone(),
                },
                true,
            ));
        }
        for (event, held) in candidates {
            if self.seen.contains(&event.id)
                || !(self.started <= event.time && event.time <= now)
                || now - event.time >= 0.4
            {
                continue;
            }
            if self.seen.len() == 256 {
                self.seen.pop_front();
            }
            self.seen.push_back(event.id.clone());
            if state == "ready"
                || (self.inflight.is_some() && matches!(state, "sending" | "waiting"))
            {
                let lifetime = if self.inflight.is_some() && state != "ready" {
                    3.2
                } else {
                    0.4
                };
                let until = event.time + lifetime;
                self.queued = Some(Queued { event, held, until });
            }
        }
        if let Some(q) = self.queued.clone() {
            let device_gone = q
                .event
                .device
                .as_ref()
                .is_some_and(|d| !source.devices.contains(d));
            if now >= q.until || (q.held && hold.is_none_or(|h| h.id != q.event.id)) || device_gone
            {
                self.queued = None;
            } else if state == "ready" && self.inflight.as_ref().is_none_or(|i| ack == i.0) {
                self.queued = None;
                let op = if q.event.direction == Side::Left {
                    1
                } else {
                    2
                };
                return (op, Some(q.event.id), guard.min(q.until - now));
            }
        }
        (self.hold_op(Some(source), ack, now), None, guard)
    }
}

/// After the metadata read `op` is written, unless the renewal before the
/// read (`renewed`, 0 for none) already wrote that same hold.
pub fn write_after_read(renewed: u8, op: u8) -> bool {
    renewed == 0 || op != renewed
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn command_packs_lease_and_truncated_hmac() {
        let packet = command(&[7; 32], 1, 2, 3, 1, 0.35);
        assert_eq!(packet.len(), 20);
        assert_eq!(&packet[..12], &[1, 0, 0, 0, 2, 0, 0, 0, 3, 0, 1, 70]);
        assert_eq!(command(&[7; 32], 1, 2, 3, 1, 0.001)[11], 1);
    }

    /// test_owned_hold_renews_before_slow_metadata_read: the decision taken
    /// before the metadata read (the exchange itself needs a board).
    #[test]
    fn an_acknowledged_hold_is_renewed_before_the_metadata_read() {
        use openpilot_blink::policy::Hold;
        let mut intent = Intent::new(0.);
        intent.inflight = Some((7, "held".into(), 9.8));
        let hold = Hold {
            id: "held".into(),
            direction: Side::Right,
            source: String::new(),
            time: 9.8,
            device: None,
        };
        let source = |stamp: f64, hold: Option<Hold>| Record {
            stamp,
            ok: true,
            hold,
            b1_hold: true,
            ..Record::default()
        };
        let fresh = source(10., Some(hold.clone()));
        let report = (71, 9875, 7, "waiting", 9.875);
        let (op, stamp, ttl) = intent
            .renewal(report, Some(71), 9.9, Some(&fresh), 10.)
            .unwrap();
        assert_eq!((op, stamp), (5, 10000));
        // even the extrapolated board stamp must not extend the source lease
        assert!(f64::from(stamp) / 1000. + ttl <= fresh.stamp + 0.35 + 1e-9);
        assert_eq!(intent.choose(Some(&fresh), "waiting", 7, 10.).0, 5);
        let stale = source(9.7, Some(hold));
        let released = source(10., None);
        for (report, source, session, proven_at) in [
            (report, &stale, Some(71), 9.9),
            (
                (71, 9875, 7, "driver_override", 9.875),
                &fresh,
                Some(71),
                9.9,
            ),
            ((71, 9700, 7, "waiting", 9.7), &fresh, Some(71), 9.9), // old report
            ((71, 9875, 8, "waiting", 9.875), &fresh, Some(71), 9.9), // wrong ack
            (report, &released, Some(71), 9.9),
            (report, &fresh, Some(72), 9.9), // another board session
            (report, &fresh, Some(71), 8.9), // board key not proven for 1 s
        ] {
            let renewal = intent.renewal(report, session, proven_at, Some(source), 10.);
            assert_eq!(renewal, None, "{report:?} {session:?} {proven_at}");
        }
    }

    /// The same test after the read: the renewed hold is not written again,
    /// but a release (0) or an override (3) the read brought is, and the
    /// override drops the request.
    #[test]
    fn after_a_renewal_the_read_writes_only_a_change() {
        use openpilot_blink::policy::Hold;
        let mut intent = Intent::new(0.);
        intent.inflight = Some((7, "held".into(), 9.8));
        let hold = Hold {
            id: "held".into(),
            direction: Side::Right,
            source: String::new(),
            time: 9.8,
            device: None,
        };
        let source = |hold: Option<Hold>| Record {
            stamp: 10.22,
            ok: true,
            hold,
            b1_hold: true,
            ..Record::default()
        };
        let (held, released) = (source(Some(hold)), source(None));
        let op = intent.choose(Some(&held), "waiting", 7, 10.22).0;
        assert!(op == 5 && !write_after_read(5, op));
        let op = intent.choose(Some(&released), "waiting", 7, 10.22).0;
        assert!(op == 0 && write_after_read(5, op));
        let op = intent.choose(Some(&held), "driver_override", 0, 10.22).0;
        assert!(op == 3 && write_after_read(5, op) && intent.inflight.is_none());
        assert!(write_after_read(0, 0)); // no renewal: the read's op is always written
    }

    #[test]
    fn a_fresh_tap_is_sent_once_when_ready() {
        let mut intent = Intent::new(0.);
        let record = Record {
            stamp: 10.,
            ok: true,
            events: vec![Command {
                id: "a".into(),
                time: 10.,
                direction: Side::Right,
                device: None,
            }],
            ..Record::default()
        };
        let (op, id, ttl) = intent.choose(Some(&record), "ready", 0, 10.05);
        assert_eq!((op, id.as_deref()), (2, Some("a")));
        assert!(ttl > 0.);
        assert_eq!(intent.choose(Some(&record), "ready", 0, 10.06).0, 0);
        assert_eq!(intent.choose(None, "ready", 0, 10.07).0, 3);
    }
}
