//! carrot's `modeld/jetlink/startup.py` ConnectionStartup: a Jetson attached
//! after a confirmed offroad absence may take up to 120 s to boot. Until its
//! first session works, an unanswered HELLO is shown as "응답 대기 중"
//! (connecting, `waiting-host`) instead of a red retry.

/// What an ended session's error was: an unanswered first handshake (no reply
/// or no reader before the deadline) is ordinary startup.
pub fn unanswered(detail: &str) -> bool {
    detail == crate::Error::Deadline.to_string()
}

/// `initial_connection_wait`: engine/model errors, unsafe cleanup and
/// failures after a working session remain errors.
pub fn initial_connection_wait(
    unanswered: bool,
    elapsed: f64,
    ready_once: bool,
    preparing: bool,
) -> bool {
    unanswered && !ready_once && !preparing && (0. ..120.).contains(&elapsed)
}

#[derive(Default)]
pub struct ConnectionStartup {
    started: Option<f64>,
    pub ready_once: bool,
}
impl ConnectionStartup {
    /// jetlinkd survives ignition cycles. A previous drive's working session
    /// must not turn the next cold boot's unanswered HELLO into a red fault;
    /// a dropout onroad (or an unknown road state) never rearms this.
    pub fn absent(&mut self, offroad: bool, onroad: bool) {
        if offroad && !onroad {
            self.started = None;
            self.ready_once = false;
        }
    }
    pub fn begin(&mut self, now: f64) {
        self.started.get_or_insert(now);
    }
    /// `preparing`: the HELLO itself was answered.
    pub fn waiting(&self, unanswered: bool, now: f64, preparing: bool) -> bool {
        self.started.is_some_and(|started| {
            initial_connection_wait(unanswered, now - started, self.ready_once, preparing)
        })
    }
}

#[cfg(test)]
mod tests {
    //! tools/jetlink/test_connection_startup.py.
    use super::*;

    #[test]
    fn only_bounded_first_handshake_timeout_is_waiting() {
        for (elapsed, ready, preparing, expected) in [
            (0., false, false, true),
            (119.9, false, false, true),
            (120., false, false, false),
            (-1., false, false, false),
            (1., true, false, false),
            (1., false, true, false),
        ] {
            assert_eq!(
                initial_connection_wait(true, elapsed, ready, preparing),
                expected
            );
        }
        // Real failures (USB, protocol, engine) are not initial waits.
        assert!(!initial_connection_wait(false, 1., false, false));
        assert!(unanswered("Jetlink deadline exceeded"));
        assert!(!unanswered("Jetlink session closed"));
        assert!(!unanswered("Jetlink contract: peer error"));
    }

    #[test]
    fn next_cold_start_after_offroad_absence_gets_new_grace() {
        let mut cycle = ConnectionStartup::default();
        cycle.begin(10.);
        cycle.ready_once = true;
        cycle.absent(true, false);
        cycle.begin(60000.);
        assert!(cycle.waiting(true, 60003., false));
        assert!(!cycle.waiting(true, 60120., false));
        cycle.ready_once = true;
        assert!(!cycle.waiting(true, 60010., false));
    }

    #[test]
    fn dropout_never_rearms_grace_without_confirmed_offroad() {
        for (offroad, onroad) in [(false, true), (false, false), (true, true)] {
            let mut cycle = ConnectionStartup::default();
            cycle.begin(10.);
            cycle.ready_once = true;
            cycle.absent(offroad, onroad);
            cycle.begin(20.);
            assert!(!cycle.waiting(true, 21., false));
            assert_eq!(cycle.started, Some(10.));
        }
    }

    #[test]
    fn initial_onroad_detaches_cannot_extend_the_timeout_forever() {
        let mut cycle = ConnectionStartup::default();
        cycle.begin(10.);
        for now in [30., 90., 130.] {
            cycle.absent(false, true);
            cycle.begin(now);
        }
        assert!(!cycle.waiting(true, 130., false));
    }

    #[test]
    fn new_cycle_still_reports_real_preparation_and_usb_errors() {
        let mut cycle = ConnectionStartup::default();
        assert!(!cycle.waiting(true, 1., false));
        cycle.absent(true, false);
        cycle.begin(1.);
        assert!(!cycle.waiting(true, 2., true));
        assert!(!cycle.waiting(false, 2., false));
    }
}
