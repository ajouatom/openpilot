//! Report the stock display decision independently of the model map's mapsdStatus.
use super::{Target, TurnNotice};
use openpilot_logging::{log_site, producer::Logger, record::Record, Fields, Value};
use openpilot_mapsd::stock_route::MatchFailure;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Notice {
    // Local identity only. Never publish the route epoch, CAN stamp or position.
    epoch: u64,
    stamp: u64,
    city: bool,
    side: u8,
}

#[derive(Default)]
pub(super) struct TurnLog {
    pending: Option<(Notice, &'static str)>,
    last_report: f64,
}

fn reason(status: &str, failure: Option<MatchFailure>, connectable: bool) -> &'static str {
    match status {
        "hold" => "hold",
        "tiles" => "tiles",
        _ => failure.map(MatchFailure::reason).unwrap_or(if connectable {
            "match_pending"
        } else {
            "guidance_uncertain"
        }),
    }
}

impl TurnLog {
    // A notice without a reason is confirmed. Absence means it was withdrawn,
    // passed or hidden, which is not evidence of a successful match.
    fn transition(
        &mut self,
        now: f64,
        current: Option<(Notice, Option<&'static str>)>,
    ) -> Option<(Notice, &'static str, &'static str)> {
        if let Some((notice, Some(cause))) = current {
            if self.pending == Some((notice, cause)) && now - self.last_report < 30. {
                return None;
            }
            self.pending = Some((notice, cause));
            self.last_report = now;
            return Some((notice, "pending", cause));
        }
        let (old, cause) = self.pending.take()?;
        let state = if current == Some((old, None)) {
            "confirmed"
        } else {
            "cleared"
        };
        Some((old, state, cause))
    }

    pub(super) fn observe(
        &mut self,
        now: f64,
        target: Target,
        turn: Option<TurnNotice>,
        status: &str,
        failure: Option<MatchFailure>,
        logger: Option<&mut Logger>,
    ) {
        let current = target.turn().zip(turn).and_then(|(guide, shown)| {
            shown.phase.is_none().then(|| {
                let notice = Notice {
                    epoch: target.epoch(),
                    stamp: guide.candidate.stamp,
                    city: shown.city,
                    side: shown.side,
                };
                let cause = (!shown.confirmed).then(|| {
                    if shown.city
                        && shown.distance > 225.
                        && !guide.connectable
                        && !matches!(status, "hold" | "tiles")
                    {
                        "outside_window"
                    } else {
                        reason(status, failure, guide.connectable)
                    }
                });
                (notice, cause)
            })
        });
        let (Some((notice, state, cause)), Some(logger)) = (self.transition(now, current), logger)
        else {
            return;
        };
        let mut fields = Fields::default();
        let maneuver = if notice.city { "TURN" } else { "EXIT" };
        fields.insert("maneuver".into(), Value::Text(maneuver.into()));
        fields.insert("side".into(), Value::Integer(notice.side.into()));
        fields.insert("state".into(), Value::Text(state.into()));
        fields.insert("reason".into(), Value::Text(cause.into()));
        if let Ok(record) = Record::event("mapsdTurn", Vec::new(), fields) {
            let _ = logger.emit(log_site!(), record);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TURN: Notice = Notice {
        epoch: 11,
        stamp: 12,
        city: true,
        side: 2,
    };

    #[test]
    fn a_path_can_still_have_an_unconfirmed_branch() {
        let cause = Some(MatchFailure::CompetingJunction);
        assert_eq!(reason("ready", cause, true), "competing_junction");
        assert_eq!(reason("tiles", cause, true), "tiles");
        assert_eq!(reason("hold", None, true), "hold");
        assert_eq!(reason("route_match", None, false), "guidance_uncertain");
        assert_eq!(reason("ready", None, true), "match_pending");
    }

    #[test]
    fn repeats_are_bounded_but_changes_and_confirmation_are_immediate() {
        let mut log = TurnLog::default();
        let pending = Some((TURN, Some("tile_coverage")));
        let first = log.transition(1., pending);
        assert_eq!(first, Some((TURN, "pending", "tile_coverage")));
        assert_eq!(log.transition(30.9, pending), None);
        assert_eq!(log.transition(31., pending), first);
        assert_eq!(
            log.transition(31.25, Some((TURN, Some("distance_mismatch")))),
            Some((TURN, "pending", "distance_mismatch"))
        );
        assert_eq!(
            log.transition(31.5, Some((TURN, None))),
            Some((TURN, "confirmed", "distance_mismatch"))
        );
        assert_eq!(log.transition(32., None), None);
    }

    #[test]
    fn losing_guidance_or_switching_turns_never_claims_confirmation() {
        for next in [
            None,
            Some(Notice { epoch: 13, ..TURN }),
            Some(Notice { stamp: 14, ..TURN }),
        ] {
            let mut log = TurnLog::default();
            log.transition(1., Some((TURN, Some("hold"))));
            assert_eq!(
                log.transition(2., next.map(|notice| (notice, None))),
                Some((TURN, "cleared", "hold"))
            );
            assert!(log.transition(3., None).is_none());
        }
    }
}
