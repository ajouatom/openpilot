use super::*;
use SupportGuestCommand::{Auth, Request as Ask};
use SupportGuestEvent::{Error, Pending, Ready, Result as Answer};
use SupportOwnerCommand::{Decide, Start};

const READING: SupportReading = SupportReading {
    alive: Some(true),
    clients: Some(2),
    cols: Some(80),
    rows: Some(24),
};

fn start(mode: SupportMode, now: Instant) -> Session {
    let cmd = Start {
        ttl_seconds: 900,
        command_timeout_seconds: 30,
        permission_mode: mode,
        note: "진단".into(),
    };
    Session::start(cmd, now).expect("valid session rejected")
}

fn join(session: &mut Session, peer: Peer, now: Instant) -> bool {
    let auth = Auth {
        pin: session.pin.clone(),
    };
    let update = session.guest(peer, auth, &READING, now);
    assert!(update.changed);
    match update.guests.as_slice() {
        [
            (
                id,
                Ready {
                    control_granted, ..
                },
            ),
        ] if *id == peer => *control_granted,
        _ => panic!("guest did not join"),
    }
}

fn request(session: &mut Session, peer: Peer, now: Instant) -> String {
    let ask = Ask {
        action: SupportAction::Status,
    };
    let update = session.guest(peer, ask, &READING, now);
    assert!(update.changed);
    match update.guests.as_slice() {
        [(id, Pending { request_id, .. })] if *id == peer => request_id.clone(),
        _ => panic!("request did not enter approval queue"),
    }
}

fn decision(session: &Session, id: &str, approve: bool) -> SupportOwnerCommand {
    Decide {
        session_id: session.id().into(),
        request_id: id.into(),
        approve,
    }
}

fn assert_denied(update: Update, peer: Peer, expected: SupportError) {
    assert!(!update.changed);
    assert!(matches!(
        update.guests.as_slice(),
        [(id, Error { code })] if *id == peer && *code == expected
    ));
}

#[test]
fn start_validates_presets_and_reveals_pin_only_on_request() {
    let now = Instant::now();
    for (ttl_seconds, command_timeout_seconds, len) in [(901, 30, 0), (900, 0, 0), (900, 30, 161)] {
        let cmd = Start {
            ttl_seconds,
            command_timeout_seconds,
            permission_mode: SupportMode::ApproveEach,
            note: "차".repeat(len),
        };
        assert!(matches!(
            Session::start(cmd, now),
            Err(SupportError::Invalid)
        ));
    }
    let session = start(SupportMode::ApproveEach, now);
    assert_eq!(session.id().len(), 32);
    assert!(
        session
            .id()
            .bytes()
            .all(|c| c.is_ascii_hexdigit() && !c.is_ascii_uppercase())
    );
    let SupportOwnerEvent::Active { pin: Some(pin), .. } = session.snapshot("url", true, now)
    else {
        panic!("missing PIN");
    };
    assert!(pin.len() == 6 && pin.bytes().all(|c| c.is_ascii_digit()));
    assert!(matches!(
        session.snapshot("url", false, now + Duration::from_millis(10)),
        SupportOwnerEvent::Active {
            pin: None,
            expires_in: 900,
            guest_count: 0,
            ..
        }
    ));
}

#[test]
fn pin_lockout_survives_retries_reconnect_and_other_successful_joins() {
    let now = Instant::now();
    let mut session = start(SupportMode::ApproveEach, now);
    let bad = || Auth { pin: "bad".into() };
    let denied = session.guest(
        1,
        Ask {
            action: SupportAction::Status,
        },
        &READING,
        now,
    );
    assert_denied(denied, 1, SupportError::Forbidden);
    for peer in [1, 1, 2, 3] {
        let update = session.guest(peer, bad(), &READING, now);
        assert_denied(update, peer, SupportError::Forbidden);
    }
    assert!(join(&mut session, 1, now));
    let duplicate = session.guest(1, bad(), &READING, now);
    assert_denied(duplicate, 1, SupportError::Conflict);
    assert!(!session.leave(3, now).changed);
    let correct = Auth {
        pin: session.pin.clone(),
    };
    for cmd in [bad(), correct] {
        let update = session.guest(4, cmd, &READING, now);
        assert_denied(update, 4, SupportError::Unavailable);
    }
    request(&mut session, 1, now);
}

#[test]
fn approvals_are_independent_single_use_and_read_at_decision_time() {
    let now = Instant::now();
    let mut session = start(SupportMode::ApproveEach, now);
    assert!(join(&mut session, 1, now));
    assert!(join(&mut session, 2, now));
    let first = request(&mut session, 1, now);
    let second = request(&mut session, 2, now);
    let duplicate = session.guest(
        1,
        Ask {
            action: SupportAction::Size,
        },
        &READING,
        now,
    );
    assert_denied(duplicate, 1, SupportError::Busy);
    let reject = decision(&session, &second, false);
    let rejected = session.decide(reject, &READING, now).unwrap();
    assert!(matches!(
        rejected.guests[..],
        [(
            2,
            Answer {
                outcome: SupportOutcome::Rejected,
                terminal: None,
                ..
            }
        )]
    ));
    let latest = SupportReading {
        clients: Some(4),
        ..READING
    };
    let wrong_session = Decide {
        session_id: String::new(),
        request_id: first.clone(),
        approve: true,
    };
    assert!(matches!(
        session.decide(wrong_session, &latest, now),
        Err(SupportError::Conflict)
    ));
    let approved = session
        .decide(decision(&session, &first, true), &latest, now)
        .unwrap();
    assert!(approved.changed);
    assert!(matches!(
        approved.guests[..],
        [(
            1,
            Answer {
                outcome: SupportOutcome::Approved,
                terminal: Some(SupportReading {
                    alive: Some(true),
                    clients: Some(4),
                    cols: None,
                    rows: None
                }),
                ..
            }
        )]
    ));
    assert!(matches!(
        session.decide(decision(&session, &first, true), &latest, now),
        Err(SupportError::Conflict)
    ));
}

#[test]
fn delayed_tick_cannot_extend_approval_or_session_deadline() {
    let now = Instant::now();
    let mut session = start(SupportMode::ApproveEach, now);
    join(&mut session, 1, now);
    let id = request(&mut session, 1, now);
    let timeout = now + Duration::from_secs(30);
    assert_eq!(session.next_deadline(), timeout);
    assert!(
        !session
            .expire_pending(timeout - Duration::from_nanos(1))
            .changed
    );
    assert!(matches!(
        session.decide(decision(&session, &id, true), &READING, timeout),
        Err(SupportError::Conflict)
    ));
    let update = session.expire_pending(timeout);
    assert!(matches!(
        update.guests[..],
        [(
            1,
            Answer {
                outcome: SupportOutcome::Expired,
                terminal: None,
                ..
            }
        )]
    ));
    assert!(!session.expire_pending(timeout).changed);
    let end = now + Duration::from_secs(900);
    assert_eq!(session.next_deadline(), end);
    let last = end - Duration::from_millis(10);
    let id = request(&mut session, 1, last);
    let SupportOwnerEvent::Active { pending, .. } = session.snapshot("url", false, last) else {
        panic!();
    };
    assert!(matches!(
        pending[..],
        [SupportPending { expires_in: 1, .. }]
    ));
    assert!(matches!(
        session.decide(decision(&session, &id, true), &READING, end),
        Err(SupportError::Conflict)
    ));
    assert!(matches!(
        session.snapshot("url", true, end),
        SupportOwnerEvent::Idle {}
    ));
    let auth = Auth {
        pin: session.pin.clone(),
    };
    let expired = session.guest(2, auth, &READING, end);
    assert!(matches!(
        expired.guests[..],
        [(
            2,
            SupportGuestEvent::Closed {
                reason: SupportClose::Expired
            }
        )]
    ));
}

#[test]
fn disconnect_and_session_replacement_revoke_old_decisions() {
    let now = Instant::now();
    let mut session = start(SupportMode::ApproveEach, now);
    join(&mut session, 1, now);
    let id = request(&mut session, 1, now);
    assert!(session.leave(1, now).changed);
    join(&mut session, 1, now);
    assert!(matches!(
        session.decide(decision(&session, &id, true), &READING, now),
        Err(SupportError::Conflict)
    ));
    let pending = request(&mut session, 1, now);
    let stale = decision(&session, &pending, true);
    drop(session);
    let mut replacement = start(SupportMode::ApproveEach, now);
    assert!(matches!(
        replacement.decide(stale, &READING, now),
        Err(SupportError::Conflict)
    ));
}

#[test]
fn automatic_diagnostics_pass_to_next_authenticated_guest() {
    let now = Instant::now();
    let mut session = start(SupportMode::AllowAll, now);
    assert!(join(&mut session, 5, now));
    assert!(!join(&mut session, 3, now));
    assert!(!join(&mut session, 1, now));
    let ask = || Ask {
        action: SupportAction::Size,
    };
    let denied = session.guest(3, ask(), &READING, now);
    assert_denied(denied, 3, SupportError::Busy);
    let transfer = session.leave(5, now);
    assert!(matches!(
        transfer.guests[..],
        [(
            3,
            Ready {
                control_granted: true,
                ..
            }
        )]
    ));
    let result = session.guest(3, ask(), &READING, now);
    assert!(matches!(
        result.guests[..],
        [(
            3,
            Answer {
                action: SupportAction::Size,
                outcome: SupportOutcome::Approved,
                terminal: Some(SupportReading {
                    alive: None,
                    clients: None,
                    cols: Some(80),
                    rows: Some(24)
                }),
                ..
            }
        )]
    ));
    assert!(session.leave(1, now).guests.is_empty());
}
