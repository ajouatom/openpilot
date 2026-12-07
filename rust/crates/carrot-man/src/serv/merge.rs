//! On-ramp merge (2026-12-07). TMAP has no instruction where an on-ramp
//! joins the main line, so ATC asked nothing there and the driver merged by
//! hand (Niro 0000099c, 중부내륙고속도로지선: left lamp and wheel 12 s
//! before the road limit changed from 50 to 100 - the limit is too late to
//! use). The node-link knows where the route leaves a ramp link for a
//! main-line one (`actor_tick::merge_ahead`, once a second). From MERGE_ARM_M
//! before that point to MERGE_AFTER_M past it (the acceleration lane) ATC
//! asks "merge left" or "merge right"; drivingd's desire helper changes one
//! lane once the main line's lane is beside the car, with the ATC lane
//! change's own checks (lane shape, side object, blind spot).
//! A precise lane map would replace the node-link guess here.

/// Arm the merge this far (m) before the node-link's merge point. Replayed on
/// 13 recorded on-ramp merges (tools merge_replay.py, desire_replay
/// REPLAY_MERGE): from 250 m the change began 12-15 s before the car reached
/// the main line on four of them, earlier than any driver (-8 to +8 s), across
/// the gore; from 100 m it began -5 to +2 s, as the drivers did.
pub const MERGE_ARM_M: f64 = 100.;
/// Keep asking this far (m) past it: an acceleration lane is 200-300 m.
pub const MERGE_AFTER_M: f64 = 400.;

/// The node-link's next ramp -> main-line point along the route.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MergeAhead {
    /// Metres along the route.
    pub distance: f64,
    /// The ramp joins the main line from its right: change to the left.
    pub left: bool,
}

#[derive(Clone, Debug, Default)]
pub struct Merge {
    /// Odometer (m) up to which the merge is asked.
    end: Option<f64>,
    left: bool,
}

impl Merge {
    /// `ahead` is Some only on the ticks that looked it up.
    pub fn update(&mut self, ahead: Option<MergeAhead>, odometer: f64) -> Option<&'static str> {
        if let Some(a) = ahead.filter(|a| a.distance.is_finite() && a.distance <= MERGE_ARM_M) {
            self.end = Some(odometer + a.distance.max(0.) + MERGE_AFTER_M);
            self.left = a.left;
        }
        match self.end {
            Some(end) if odometer <= end => Some(if self.left {
                "merge left"
            } else {
                "merge right"
            }),
            _ => {
                self.end = None;
                None
            }
        }
    }
}

/// The merge takes the place only of an ATC kind that asks nothing yet: a
/// near turn or fork keeps its own lane changes.
pub fn yields_to_merge(kind: &str) -> bool {
    matches!(kind, "none" | "straight") || kind.ends_with(" prepare")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_merge_is_asked_from_arming_to_past_the_acceleration_lane() {
        let mut m = Merge::default();
        let far = MergeAhead {
            distance: 600.,
            left: true,
        };
        assert_eq!(m.update(Some(far), 0.), None, "too far yet");
        let before = MergeAhead {
            distance: MERGE_ARM_M + 50.,
            left: true,
        };
        assert_eq!(m.update(Some(before), 50.), None, "not yet armed");
        assert_eq!(m.update(None, 100.), None);
        let near = MergeAhead {
            distance: 90.,
            left: true,
        };
        assert_eq!(m.update(Some(near), 360.), Some("merge left"));
        // between lookups and once on the main line (no ramp -> main point any more)
        assert_eq!(m.update(None, 600.), Some("merge left"));
        assert_eq!(
            m.update(None, 360. + 90. + MERGE_AFTER_M),
            Some("merge left")
        );
        assert_eq!(m.update(None, 360. + 90. + MERGE_AFTER_M + 1.), None);
        assert_eq!(m.update(None, 2000.), None);
    }

    #[test]
    fn a_ramp_from_the_left_merges_right() {
        let mut m = Merge::default();
        assert_eq!(
            m.update(
                Some(MergeAhead {
                    distance: 100.,
                    left: false
                }),
                0.
            ),
            Some("merge right")
        );
    }

    #[test]
    fn only_a_kind_that_asks_nothing_gives_way() {
        for kind in [
            "none",
            "straight",
            "fork left prepare",
            "turn right prepare",
            "straight prepare",
        ] {
            assert!(yields_to_merge(kind), "{kind}");
        }
        for kind in [
            "fork right",
            "atc left",
            "turn left",
            "fork left canceled",
            "uturn",
        ] {
            assert!(!yields_to_merge(kind), "{kind}");
        }
    }
}
