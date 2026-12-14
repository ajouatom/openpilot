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
//! Only a car that came along the ramp merges (`OnRamp`): beside the
//! acceleration lane the ramp and the main line are 0-5 m apart, less than
//! the position's error, so the nearest link alone cannot tell them apart.
//! A precise lane map would replace the node-link guess here.

/// Arm the merge this far (m) before the node-link's merge point. Replayed on
/// 13 recorded on-ramp merges (tools merge_replay.py, desire_replay
/// REPLAY_MERGE): from 250 m the change began 12-15 s before the car reached
/// the main line on four of them, earlier than any driver (-8 to +8 s), across
/// the gore; from 100 m it began -5 to +2 s, as the drivers did.
pub const MERGE_ARM_M: f64 = 100.;
/// Keep asking this far (m) past it: an acceleration lane is 200-300 m.
pub const MERGE_AFTER_M: f64 = 400.;

/// What the node-link shows where the car is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Place {
    /// The nearest link is an expressway's main line.
    MainLine,
    /// The nearest link is a ramp. With the main line in reach as well, the
    /// car may be on either.
    Ramp { beside_main_line: bool },
    /// Any other road.
    Road,
}

/// Lookups (one a second) on a ramp with no main line in reach before the car
/// counts as having come along it.
pub const RAMP_LOOKUPS: u8 = 3;

/// Whether the car came here along a ramp. The nearest link alone took a car
/// in lane 2 of 대구포항고속도로 for one on the on-ramp joining from the right
/// (Niro 000009e3 segment 3, 5 s: ramp 3.1 m, main line 3.7 m) and changed it
/// to lane 1 twice. Replayed on 38 h of recorded drives, 118 merges were armed
/// that way, 91 of them by cars already on the main line; with this, the 27
/// that came along a ramp are left, the 13 known on-ramp merges among them.
#[derive(Clone, Copy, Debug, Default)]
pub struct OnRamp {
    lookups: u8,
}

impl OnRamp {
    /// `place` is None when no link is near the position: nothing is learnt.
    pub fn update(&mut self, place: Option<Place>) -> bool {
        match place {
            Some(Place::Ramp {
                beside_main_line: false,
            }) => self.lookups = self.lookups.saturating_add(1),
            Some(Place::MainLine | Place::Road) => self.lookups = 0,
            // Beside the main line: as it was before the two came together.
            Some(Place::Ramp { .. }) | None => {}
        }
        self.lookups >= RAMP_LOOKUPS
    }
}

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
    pub on_ramp: OnRamp,
    /// Odometer (m) up to which the merge is asked.
    end: Option<f64>,
    last_odometer: Option<f64>,
    left: bool,
}

impl Merge {
    /// `ahead` is Some only on the ticks that looked it up.
    pub fn update(&mut self, ahead: Option<MergeAhead>, odometer: f64) -> Option<&'static str> {
        if !odometer.is_finite()
            || odometer < 0.
            || self.last_odometer.is_some_and(|last| odometer < last)
        {
            *self = Self::default();
            return None;
        }
        self.last_odometer = Some(odometer);
        if let Some(a) = ahead.filter(|a| (0. ..=MERGE_ARM_M).contains(&a.distance)) {
            self.end = Some(odometer + a.distance + MERGE_AFTER_M);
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

    const ALONE: Option<Place> = Some(Place::Ramp {
        beside_main_line: false,
    });
    const BESIDE: Option<Place> = Some(Place::Ramp {
        beside_main_line: true,
    });

    #[test]
    fn a_car_on_the_main_line_is_not_on_the_ramp_that_joins_it() {
        // Niro 000009e3 segment 3: main line, then the ramp nearest for 3 s.
        let mut on = OnRamp::default();
        for _ in 0..30 {
            assert!(!on.update(Some(Place::MainLine)));
        }
        for _ in 0..30 {
            assert!(!on.update(BESIDE), "however long the two run together");
        }
    }

    #[test]
    fn a_car_that_came_along_the_ramp_stays_on_it_beside_the_main_line() {
        let mut on = OnRamp::default();
        for _ in 1..RAMP_LOOKUPS {
            assert!(!on.update(ALONE));
        }
        assert!(on.update(ALONE));
        for place in [BESIDE, None, BESIDE, BESIDE] {
            assert!(on.update(place));
        }
        assert!(!on.update(Some(Place::MainLine)), "merged");
        assert!(
            !on.update(BESIDE),
            "the next on-ramp passed on the main line"
        );
    }

    #[test]
    fn an_exit_ramp_left_for_another_road_is_forgotten() {
        let mut on = OnRamp::default();
        for _ in 0..10 {
            on.update(ALONE);
        }
        assert!(!on.update(Some(Place::Road)));
        assert!(!on.update(BESIDE));
    }

    #[test]
    fn a_bad_position_cannot_start_or_extend_a_merge() {
        let ahead = |distance| {
            Some(MergeAhead {
                distance,
                left: true,
            })
        };
        let mut m = Merge::default();
        assert_eq!(m.update(ahead(-50.), 120.), None);
        assert_eq!(m.update(ahead(50.), 130.), Some("merge left"));
        assert_eq!(m.update(None, 0.), None);
        assert_eq!(m.update(None, 10.), None);
        assert_eq!(m.update(ahead(50.), f64::INFINITY), None);
        assert_eq!(m.update(None, 20.), None);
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
