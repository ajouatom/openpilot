use super::*;
use SupportGuestCommand::{Auth, Request as Ask};
use SupportGuestEvent::{Error, Pending, Ready};
use SupportOwnerCommand::{Decide, Start};

fn settings(mode: SupportMode) -> SupportOwnerCommand {
    Start {
        ttl_seconds: 900,
        command_timeout_seconds: 30,
        permission_mode: mode,
        note: "진단".into(),
    }
}

fn start(mode: SupportMode, now: Instant) -> Session {
    let plan = Plan::new(settings(mode)).expect("valid session rejected");
    Session::start(plan, "url".into(), SupportNotice::Off, now).unwrap()
}

fn ask(command: &str) -> SupportGuestCommand {
    Ask {
        request: SupportRequest::Run {
            command: command.into(),
        },
    }
}

fn join(session: &mut Session, peer: Peer, now: Instant) -> bool {
    let auth = Auth {
        pin: session.pin.clone(),
    };
    let update = session.guest(peer, auth, now);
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
    let update = session.guest(peer, ask("uptime"), now);
    assert!(update.changed && update.run.is_none());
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
    assert!(!update.changed && update.run.is_none());
    assert!(matches!(
        update.guests.as_slice(),
        [(id, Error { code })] if *id == peer && *code == expected
    ));
}

fn assert_answer(update: &Update, peer: Peer, expected: SupportOutcome) {
    assert!(matches!(
        update.guests.as_slice(),
        [(id, SupportGuestEvent::Result { outcome, .. })] if *id == peer && *outcome == expected
    ));
}

#[test]
fn a_plan_takes_only_the_offered_choices() {
    for (ttl_seconds, command_timeout_seconds, note) in [
        (901, 30, String::new()),
        (900, 0, String::new()),
        (900, 30, "차".repeat(501)),
        (900, 30, "two\nlines".into()),
    ] {
        let cmd = Start {
            ttl_seconds,
            command_timeout_seconds,
            permission_mode: SupportMode::ApproveEach,
            note,
        };
        assert!(matches!(Plan::new(cmd), Err(SupportError::Invalid)));
    }
    let now = Instant::now();
    let session = start(SupportMode::ApproveEach, now);
    assert_eq!(session.id().len(), 32);
    assert!(
        session
            .id()
            .bytes()
            .all(|c| c.is_ascii_hexdigit() && !c.is_ascii_uppercase())
    );
    let SupportOwnerEvent::Active {
        pin,
        expires_in: 900,
        guest_count: 0,
        ..
    } = session.snapshot(now + Duration::from_millis(10))
    else {
        panic!("missing session");
    };
    assert!(pin.len() == 6 && pin.bytes().all(|c| c.is_ascii_digit()));
}

#[test]
fn pin_lockout_survives_retries_reconnect_and_other_successful_joins() {
    let now = Instant::now();
    let mut session = start(SupportMode::ApproveEach, now);
    let bad = || Auth { pin: "bad".into() };
    let denied = session.guest(1, ask("ls"), now);
    assert_denied(denied, 1, SupportError::Forbidden);
    for (peer, left) in [(1, 4), (1, 3), (2, 2), (3, 1)] {
        let update = session.guest(peer, bad(), now);
        assert!(!update.changed);
        assert!(matches!(
            update.guests[..],
            [(id, SupportGuestEvent::Denied { remaining })] if id == peer && remaining == left
        ));
    }
    assert!(join(&mut session, 1, now));
    let duplicate = session.guest(1, bad(), now);
    assert_denied(duplicate, 1, SupportError::Conflict);
    assert!(!session.leave(3, now).changed);
    let correct = Auth {
        pin: session.pin.clone(),
    };
    for cmd in [bad(), correct] {
        let update = session.guest(4, cmd, now);
        assert_denied(update, 4, SupportError::Unavailable);
    }
    request(&mut session, 1, now);
}

#[test]
fn approvals_are_independent_and_run_once() {
    let now = Instant::now();
    let mut session = start(SupportMode::ApproveEach, now);
    assert!(join(&mut session, 1, now));
    assert!(join(&mut session, 2, now));
    let first = request(&mut session, 1, now);
    let second = request(&mut session, 2, now);
    let third = request(&mut session, 1, now + Duration::from_millis(1));
    let SupportOwnerEvent::Active { pending, .. } = session.snapshot(now) else {
        panic!();
    };
    // Every guest may wait with several lines. The owner sees them as they came in.
    let shown: Vec<_> = pending.iter().map(|item| &item.request_id).collect();
    assert_eq!(shown, [&first, &second, &third]);
    for _ in 2..WAITING_LIMIT {
        request(&mut session, 1, now);
    }
    assert_denied(session.guest(1, ask("ls"), now), 1, SupportError::Busy);
    let reject = decision(&session, &second, false);
    let rejected = session.decide(reject, now).unwrap();
    assert!(rejected.run.is_none());
    assert_answer(&rejected, 2, SupportOutcome::Rejected);
    let wrong_session = Decide {
        session_id: String::new(),
        request_id: first.clone(),
        approve: true,
    };
    assert!(matches!(
        session.decide(wrong_session, now),
        Err(SupportError::Conflict)
    ));
    let approve = decision(&session, &first, true);
    let approved = session.decide(approve.clone(), now).unwrap();
    assert!(approved.changed && approved.guests.is_empty());
    let run = approved.run.unwrap();
    assert_eq!(run.input, b"uptime\r");
    let done = Update {
        guests: vec![run.finish(true)],
        ..Update::default()
    };
    assert_answer(&done, 1, SupportOutcome::Approved);
    assert!(matches!(
        session.decide(approve, now),
        Err(SupportError::Conflict)
    ));
}

#[test]
fn an_owner_approves_exactly_what_is_shown() {
    let now = Instant::now();
    let mut session = start(SupportMode::AllowAll, now);
    join(&mut session, 1, now);
    for command in [
        "",
        "  ",
        "ls\rreboot",
        "ls\u{1b}[8m",
        "ls\u{202e}x",
        "ls\u{200b}",
        &"a".repeat(COMMAND_LIMIT + 1),
    ] {
        assert_denied(
            session.guest(1, ask(command), now),
            1,
            SupportError::Invalid,
        );
    }
    let run = |session: &mut Session, cmd| session.guest(1, cmd, now).run.unwrap().input;
    assert_eq!(
        run(&mut session, ask("echo 안녕")),
        "echo 안녕\r".as_bytes()
    );
    // The previous web's shortcuts run the shell's own command.
    for (line, typed) in [
        (":: help", "carrot help\r"),
        ("::", "carrot help\r"),
        ("echo ::", "echo ::\r"),
    ] {
        assert_eq!(run(&mut session, ask(line)), typed.as_bytes());
    }
    let key = |key| Ask {
        request: SupportRequest::Key { key },
    };
    assert_eq!(run(&mut session, key(SupportKey::CtrlC)), b"\x03");
    assert_eq!(run(&mut session, key(SupportKey::Clear)), b"clear\r");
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
        session.decide(decision(&session, &id, true), timeout),
        Err(SupportError::Conflict)
    ));
    let update = session.expire_pending(timeout);
    assert_answer(&update, 1, SupportOutcome::Expired);
    assert!(!session.expire_pending(timeout).changed);
    let end = now + Duration::from_secs(900);
    assert_eq!(session.next_deadline(), end);
    let last = end - Duration::from_millis(10);
    let id = request(&mut session, 1, last);
    let SupportOwnerEvent::Active { pending, .. } = session.snapshot(last) else {
        panic!();
    };
    assert!(matches!(
        pending[..],
        [SupportPending { expires_in: 1, .. }]
    ));
    assert!(matches!(
        session.decide(decision(&session, &id, true), end),
        Err(SupportError::Conflict)
    ));
    assert!(matches!(
        session.snapshot(end),
        SupportOwnerEvent::Idle { failed: None }
    ));
    let auth = Auth {
        pin: session.pin.clone(),
    };
    let expired = session.guest(2, auth, end);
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
        session.decide(decision(&session, &id, true), now),
        Err(SupportError::Conflict)
    ));
    let pending = request(&mut session, 1, now);
    let stale = decision(&session, &pending, true);
    drop(session);
    let mut replacement = start(SupportMode::ApproveEach, now);
    assert!(matches!(
        replacement.decide(stale, now),
        Err(SupportError::Conflict)
    ));
}

#[test]
fn the_keyboard_passes_to_the_next_authenticated_guest() {
    let now = Instant::now();
    let mut session = start(SupportMode::AllowAll, now);
    assert!(join(&mut session, 5, now));
    assert!(!join(&mut session, 3, now));
    assert!(!join(&mut session, 1, now));
    assert_eq!(session.types(5, now), Ok(()));
    for peer in [3, 9] {
        assert_eq!(session.types(peer, now), Err(SupportError::Forbidden));
        assert_eq!(session.draft(peer, "ls"), None);
    }
    assert_eq!(session.draft(5, "l\u{7}s").unwrap(), "ls");
    assert_eq!(
        session.draft(5, &"가".repeat(200)).unwrap(),
        "가".repeat(160)
    );
    assert_denied(session.guest(3, ask("ls"), now), 3, SupportError::Busy);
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
    assert_eq!(session.types(3, now), Ok(()));
    assert!(session.guest(3, ask("ls"), now).run.is_some());
    assert!(session.leave(1, now).guests.is_empty());
}

#[test]
fn guests_wait_while_no_owner_is_there() {
    let now = Instant::now();
    for mode in [SupportMode::ApproveEach, SupportMode::AllowAll] {
        let mut session = start(mode, now);
        join(&mut session, 1, now);
        assert!(session.attend(true, now).guests.is_empty());
        let away = session.attend(false, now);
        assert!(matches!(
            away.guests[..],
            [(
                1,
                Ready {
                    owner_present: false,
                    ..
                }
            )]
        ));
        assert_denied(session.guest(1, ask("ls"), now), 1, SupportError::Conflict);
        assert!(session.types(1, now).is_err());
        assert_eq!(session.attend(true, now).guests.len(), 1);
        let update = session.guest(1, ask("ls"), now);
        assert!(update.run.is_some() || update.changed);
    }
}
