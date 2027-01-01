//! carrot `desire_lib/turn_sequence.py` (3e748d78d): whether the turn announced after a
//! turn has come, or the guidance only repeats the one just driven. Needs Springbock NOO
//! v8 and an external route; every other car gives no `TurnNavigation`.
use crate::types::{TurnNavigation, TurnStep};

/// The next turn that was announced while the car was in the last one.
#[derive(Clone, Copy, Debug)]
struct Pending {
    at: f64,
    /// Travel at which the last turn ends, m.
    origin: f64,
    previous: u8,
    side: u8,
    /// From the last turn to this one, m.
    leg: f64,
}

#[derive(Debug, Default)]
pub struct TurnSequence {
    route: Option<u64>,
    last: f64,
    /// Time and distance at which the guidance went on to `pending`.
    promoted: Option<(f64, f64)>,
    pending: Option<Pending>,
    straight: Option<f64>,
    /// Since when the driver touches neither the wheel nor the brake.
    released: Option<f64>,
    travel: f64,
    accepted: bool,
}

impl TurnSequence {
    fn reset(&mut self) -> Option<u8> {
        *self = Self::default();
        None
    }

    /// The side (1 left, 2 right) whose turn may be asked for although another turn has
    /// just ended.
    pub fn update(
        &mut self,
        now: f64,
        navigation: Option<&TurnNavigation>,
        [speed, wheel]: [f64; 2],
        yaw: Option<f64>,
    ) -> Option<u8> {
        let (Some(navigation), Some(yaw)) = (navigation, yaw) else {
            return self.reset();
        };
        let Some(&TurnStep { side, distance }) = navigation.steps.first() else {
            return self.reset();
        };
        if ![speed, wheel, yaw, now].iter().all(|v| v.is_finite())
            || !(0.5 < speed && speed < 15.)
            || navigation.route == 0
            || side == 0
            || !(-10. ..=130.).contains(&distance)
        {
            return self.reset();
        }
        let step = now - self.last;
        if self.route == Some(navigation.route) && 0. < step && step <= 0.2 {
            self.travel += speed * step;
        } else {
            self.reset();
            self.route = Some(navigation.route);
        }
        self.last = now;
        if navigation.driver {
            self.released = None;
        } else if self.released.is_none() {
            self.released = Some(now);
        }

        // The sender gives the length of the next leg on its own: a new junction is never
        // guessed from a jump of the distance or from the indicator.
        let signed = if side == 1 { wheel } else { -wheel };
        if self.accepted {
            let (pending, (_, start)) = (self.pending?, self.promoted?);
            if !navigation.map_valid
                || navigation.driver
                || side != pending.side
                || now - pending.at > 12.
                || distance > start + 3.
                || (self.travel - pending.origin + distance - pending.leg).abs() > 12.
                || signed > 80.
            {
                return self.reset();
            }
            return Some(side);
        }
        if distance <= 8. && signed > 80. {
            if let Some(next) = navigation
                .steps
                .get(1)
                .filter(|next| next.side != 0 && (30. ..=120.).contains(&next.distance))
            {
                self.pending = Some(Pending {
                    at: now,
                    origin: self.travel + distance,
                    previous: side,
                    side: next.side,
                    leg: next.distance,
                });
                self.promoted = None;
                self.straight = None;
                return None;
            }
        }
        let pending = self.pending?;
        let advance = self.travel - pending.origin;
        if now - pending.at > 12. || advance > pending.leg + 3. {
            return self.reset();
        }
        let off = (distance + advance - pending.leg).abs() > 12.;
        if self.promoted.is_none() {
            if distance <= 10. && side == pending.previous && now - pending.at < 3. {
                return None;
            }
            if side != pending.side || distance < 20. || off {
                return self.reset();
            }
            self.promoted = Some((now, distance));
        }
        let (since, start) = self.promoted?;
        if side != pending.side || distance > start + 4. || off {
            return self.reset();
        }
        // Only an unbroken run of frames on a current map of this route, out of the turn.
        if !navigation.map_valid || wheel.abs() > 40. || yaw.abs() > 0.12 {
            self.straight = None;
            return None;
        }
        let straight = *self.straight.get_or_insert(now);
        self.accepted = self.released.is_some_and(|t| now - t >= 0.8)
            && now - straight >= 0.3
            && now - since >= 0.6
            && advance >= 10.
            && start - distance >= 5.
            && (10. ..=45.).contains(&distance);
        self.accepted.then_some(side)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn guidance(steps: &[(u8, f64)]) -> TurnNavigation {
        TurnNavigation {
            route: 1,
            steps: steps
                .iter()
                .map(|&(side, distance)| TurnStep { side, distance })
                .collect(),
            map_valid: true,
            driver: false,
        }
    }

    // test_turn_sequence.py test_successor
    #[test]
    fn only_the_announced_next_turn_is_let_through() {
        for reason in [
            "pass",
            "same",
            "map",
            "session",
            "override",
            "yaw",
            "unwinding",
            "jump",
            "opposite",
            "stale",
            "no_progress",
        ] {
            let mut seq = TurnSequence::default();
            let mut first = guidance(&[(1, 1.), (1, 44.)]);
            first.driver = true;
            assert_eq!(seq.update(1., Some(&first), [5., 170.], Some(0.2)), None);
            let mut side = None;
            let mut nav = first;
            for i in 1..63 {
                let distance = match reason {
                    "same" => 1.,
                    "no_progress" => 44.,
                    "jump" => 80. - 0.25 * f64::from(i),
                    _ => 45. - 0.25 * f64::from(i),
                };
                nav = guidance(&[(if reason == "opposite" { 2 } else { 1 }, distance)]);
                if reason == "session" {
                    nav.route = 2;
                }
                nav.driver = reason == "override";
                let late = f64::from(u8::from(reason == "stale" && i >= 20));
                side = seq.update(
                    1. + f64::from(i) * 0.05 + late,
                    (reason != "map" || i != 31).then_some(&nav),
                    [5., if reason == "unwinding" { 55. } else { 0. }],
                    Some(if reason == "yaw" { 0.2 } else { 0. }),
                );
                if i < 44 || reason != "pass" {
                    assert_eq!(side, None, "{reason} {i}");
                }
            }
            if reason == "pass" {
                assert_eq!(side, Some(1));
                nav.driver = true;
                assert_eq!(seq.update(4.15, Some(&nav), [5., 0.], Some(0.)), None);
                nav.driver = false;
                assert_eq!(seq.update(4.2, Some(&nav), [5., 0.], Some(0.)), None);
            }
        }
    }

    // test_turn_sequence.py test_map_loss_while_tracking_pair
    #[test]
    fn the_next_turn_waits_for_a_current_map() {
        let mut seq = TurnSequence::default();
        let first = guidance(&[(1, 1.), (1, 44.)]);
        seq.update(1., Some(&first), [5., 170.], Some(0.2));
        let mut side = None;
        let mut nav = first;
        for i in 1..65 {
            nav = guidance(&[(1, 45. - 0.25 * f64::from(i))]);
            nav.map_valid = i >= 54;
            side = seq.update(1. + f64::from(i) * 0.05, Some(&nav), [5., 0.], Some(0.));
            assert!(i >= 60 || side.is_none());
        }
        assert_eq!(side, Some(1));
        nav.map_valid = false;
        assert_eq!(seq.update(4.25, Some(&nav), [5., 0.], Some(0.)), None);
        nav.map_valid = true;
        assert_eq!(seq.update(4.3, Some(&nav), [5., 0.], Some(0.)), None);
    }
}
