//! Final model lane-crossing turn-signal hold.

#[derive(Default, serde::Serialize, serde::Deserialize)]
pub struct BlinkHold {
    pub crossed: bool,
    pub released: bool,
    pub y_min: Option<f64>,
}
impl BlinkHold {
    pub fn update(&mut self, desire: u16, lines: Option<[f64; 2]>, requested: u8) -> u8 {
        let hold = if ![3, 4].contains(&desire) {
            *self = Self::default();
            0
        } else if self.released {
            0
        } else {
            if let Some(lines) = lines {
                let (target, other) = if desire == 3 {
                    (lines[0], lines[1])
                } else {
                    (lines[1], lines[0])
                };
                let minimum = self.y_min.map_or(target.abs(), |previous| {
                    if target.abs() < previous {
                        target.abs()
                    } else {
                        previous
                    }
                });
                self.y_min = Some(minimum);
                if !self.crossed && minimum < 1. && target.abs() - minimum > 1.5 {
                    self.crossed = true;
                }
                if self.crossed && other.abs() >= (0.6 - 0.5) * (target.abs() + other.abs()) {
                    self.released = true;
                }
            }
            if self.released {
                0
            } else if desire == 3 {
                3
            } else {
                4
            }
        };
        match requested {
            1 => 3,
            2 => 4,
            _ => hold,
        }
    }
}

/// One verified lever press may continue *its own* lamp while cruise is
/// cancelled. This never initiates a lane change or asks for a fresh flash.
#[derive(Default)]
pub struct ManualHold {
    previous: Option<(u32, [u8; 2])>,
    phase: ManualPhase,
}

#[derive(Default)]
enum ManualPhase {
    #[default]
    Idle,
    Pressed(u8, u32),
    Waiting(u8, u32),
    /// The last says that the lever was pressed again, for the next change.
    Changing(u8, u32, bool),
}

#[derive(Clone, Copy, Default)]
pub struct ManualInput {
    /// Monotonic time in 10 ms units, sampled at card frequency.
    pub frame: u32,
    pub counts: [u8; 2],
    pub driver: u8,
    pub lamp: u8,
    pub eligible: bool,
    pub cancel: bool,
    pub pre: bool,
    pub changing: bool,
    pub side: u8,
    pub desire: u16,
    pub requested: u8,
    pub automatic: bool,
}

impl ManualHold {
    // In 10 ms ticks: the verified stalk freshness, the one-touch wait and
    // the lane-change timeout. A stale source may not extend a request.
    const PRESS_WINDOW: u32 = 35;
    const WAIT_MAX: u32 = 400;
    const CHANGE_MAX: u32 = 1000;

    pub fn update(&mut self, i: ManualInput) -> bool {
        use ManualPhase::{Changing, Idle, Pressed, Waiting};
        // Consume edges at 100 Hz, including CANCEL between two cluster frames.
        // Never reconstruct a press after losing the source or lateral control.
        let phase = std::mem::take(&mut self.phase);
        if !i.eligible || i.cancel || i.automatic || i.lamp == 3 {
            self.previous = None;
            return false;
        }
        let Some((last, counts)) = self.previous.replace((i.frame, i.counts)) else {
            return false;
        };
        if i.frame.wrapping_sub(last) >= 20 {
            return false;
        }
        let edge = [
            i.counts[0].wrapping_sub(counts[0]),
            i.counts[1].wrapping_sub(counts[1]),
        ];
        let phase = match (phase, edge, i.driver) {
            (Idle, [1, 0], 1) | (Idle, [0, 1], 2) => Pressed(i.driver, i.frame),
            (phase, [0, 0], _) => phase,
            // To the same side again the lever confirms this change.
            (phase @ Waiting(1, _), [1, 0], 1) | (phase @ Waiting(2, _), [0, 1], 2) => phase,
            (Changing(1, at, _), [1, 0], 1) | (Changing(2, at, _), [0, 1], 2) => {
                Changing(i.driver, at, true)
            }
            // To the other side it gives this one up and asks for its own.
            (Waiting(1, _) | Changing(1, ..), [0, 1], 2)
            | (Waiting(2, _) | Changing(2, ..), [1, 0], 1) => Pressed(i.driver, i.frame),
            _ => return false,
        };
        // A tap can already be released when the model first observes it.
        // Its pre-change hold identifies the driver's request, not just a
        // lit lamp or an automatic desire that happens to point the same way.
        // A latched lever has no such hold: it asks by its position.
        let asked = i.requested == i.side || i.driver == i.side;
        let waiting = i.pre && i.lamp == i.side;
        let changing = i.changing && i.desire == u16::from(i.side) + 2 && i.lamp == i.side;
        let agrees = |side| (i.driver == 0 || i.driver == side) && i.side == side;
        self.phase = match phase {
            Pressed(side, at) if i.frame.wrapping_sub(at) <= Self::PRESS_WINDOW => {
                if waiting && asked && agrees(side) {
                    Waiting(side, at)
                } else if (i.driver == 0 || i.driver == side)
                    && (i.pre || i.changing || i.lamp == 0 || i.lamp == side)
                {
                    // The time runs from the end of a change still under way.
                    Pressed(side, if i.changing { i.frame } else { at })
                } else {
                    Idle
                }
            }
            Waiting(side, at) if agrees(side) && i.frame.wrapping_sub(at) <= Self::WAIT_MAX => {
                if changing {
                    Changing(side, i.frame, false)
                } else if waiting {
                    // The limit counts from when the lever was last there.
                    Waiting(side, if i.driver == side { i.frame } else { at })
                } else {
                    Idle
                }
            }
            Changing(side, at, again)
                if agrees(side) && changing && i.frame.wrapping_sub(at) < Self::CHANGE_MAX =>
            {
                Changing(side, at, again)
            }
            Changing(side, _, again) if agrees(side) && waiting && (again || i.driver == side) => {
                Waiting(side, i.frame)
            }
            _ => Idle,
        };
        matches!(self.phase, Changing(..))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // The lever was released by the time the 20 Hz pre-change hold arrived.
    fn started(side: u8) -> (ManualHold, ManualInput) {
        let mut hold = ManualHold::default();
        let mut i = ManualInput {
            eligible: true,
            ..ManualInput::default()
        };
        assert!(!hold.update(i));
        i.frame = 1;
        i.driver = side;
        i.counts[usize::from(side - 1)] = 1;
        assert!(!hold.update(i));
        i.frame = 11;
        i.driver = 0;
        i.lamp = side;
        i.side = side;
        i.pre = true;
        i.requested = side;
        assert!(!hold.update(i));
        i.frame = 16;
        i.pre = false;
        i.requested = 0;
        i.changing = true;
        i.desire = u16::from(side) + 2;
        assert!(hold.update(i));
        (hold, i)
    }

    #[test]
    fn one_tap_keeps_the_existing_crossing_release_and_cannot_follow_a_second_change() {
        let (mut manual, mut i) = started(1);
        let mut lamp = BlinkHold::default();
        for (lines, expected) in [([-0.4, 3.], 3), ([-3., 0.5], 0), ([-1.8, 1.8], 0)] {
            i.frame += 5;
            assert!(manual.update(i));
            assert_eq!(lamp.update(i.desire, Some(lines), 0), expected);
        }
        i.frame += 5;
        assert!(!manual.update(ManualInput {
            changing: false,
            pre: true,
            requested: 1,
            desire: 0,
            ..i
        }));
        i.frame += 5;
        assert!(!manual.update(i));
    }

    #[test]
    fn cancel_loss_override_or_automatic_input_aborts_without_rearming() {
        for interrupt in [
            |i: &mut ManualInput| i.cancel = true,
            |i: &mut ManualInput| i.eligible = false,
            |i: &mut ManualInput| i.automatic = true,
            |i: &mut ManualInput| i.driver = 1,
            |i: &mut ManualInput| i.lamp = 3,
            |i: &mut ManualInput| i.lamp = 0,
            |i: &mut ManualInput| i.side = 1,
            |i: &mut ManualInput| i.counts[1] += 1,
            |i: &mut ManualInput| (i.counts[0], i.driver) = (1, 1),
            |i: &mut ManualInput| i.frame += 20,
        ] {
            let (mut manual, mut i) = started(2);
            let mut next = i;
            next.frame += 1;
            interrupt(&mut next);
            assert!(!manual.update(next));
            i.frame = next.frame + 1;
            assert!(!manual.update(i));
        }
    }

    /// 77/218: pressed again 0.15 s after the start, the lamp went out 0.7 s
    /// before the line. 54/28: the lever stayed latched for the next lane.
    #[test]
    fn the_same_side_pressed_again_keeps_the_hold_and_holds_the_next_change() {
        for side in [1, 2] {
            for (presses, latched) in [(2, false), (1, true), (1, false)] {
                let (mut manual, mut i) = started(side);
                for driver in [side, side, 0, 0] {
                    i.frame += 5;
                    i.driver = if latched { side } else { driver };
                    i.counts[usize::from(side - 1)] = presses;
                    assert!(manual.update(i));
                }
                // The next lane: the helper holds the lamp while it waits.
                for held in [presses == 2 || latched, latched] {
                    i.frame += 5;
                    assert!(!manual.update(ManualInput {
                        changing: false,
                        pre: true,
                        requested: if latched { 0 } else { side },
                        ..i
                    }));
                    for _ in 0..2 {
                        i.frame += 5;
                        assert_eq!(manual.update(i), held, "{presses} {latched}");
                    }
                }
            }
        }
    }

    /// 3d/7: over the line the lamp is out. Pressed again there, 1 s before the
    /// change was over, the next one ran its last 1.5 s in the dark.
    #[test]
    fn a_press_after_the_line_holds_the_next_change() {
        for side in [1, 2] {
            // The next change follows at once or 0.4 s later, by itself.
            for (pause, held) in [(0, true), (8, false)] {
                let (mut manual, mut i) = started(side);
                (i.frame, i.lamp) = (i.frame + 5, 0);
                assert!(!manual.update(i));
                (i.frame, i.driver) = (i.frame + 5, side);
                i.counts[usize::from(side - 1)] += 1;
                assert!(!manual.update(i));
                (i.lamp, i.driver) = (side, 0);
                let off = ManualInput {
                    changing: false,
                    ..i
                };
                let pre = ManualInput {
                    pre: true,
                    requested: side,
                    ..off
                };
                for next in [vec![i; 20], vec![off; pause], vec![pre]].concat() {
                    i.frame += 5;
                    assert!(!manual.update(ManualInput {
                        frame: i.frame,
                        ..next
                    }));
                }
                i.frame += 5;
                assert_eq!(manual.update(i), held);
            }
        }
    }

    /// Latched to the other side: the change that ends is still seen for a
    /// moment, then the new one is held like any other.
    #[test]
    fn the_other_side_ends_the_hold_and_starts_its_own() {
        for (side, other) in [(1, 2), (2, 1)] {
            let (mut manual, mut i) = started(side);
            i.driver = other;
            i.counts[usize::from(other - 1)] += 1;
            for lamp in [side, other] {
                i.frame += 5;
                i.lamp = lamp;
                assert!(!manual.update(i));
            }
            (i.side, i.desire, i.changing, i.pre) = (other, 0, false, true);
            i.frame += 5;
            assert!(!manual.update(i));
            (i.desire, i.changing, i.pre) = (u16::from(other) + 2, true, false);
            i.frame += 5;
            assert!(manual.update(i));
        }
    }

    /// A change to the right starts `start` ticks after the first press:
    /// does its lamp stay on with the lever let go? `lever` gives the presses
    /// and the direction at a tick, `requested` is the one-touch wait's hold.
    /// The helper waits from the sixth tick on.
    fn held(start: u32, requested: u8, lever: impl Fn(u32) -> (u8, u8)) -> bool {
        let mut manual = ManualHold::default();
        let mut i = ManualInput {
            eligible: true,
            ..ManualInput::default()
        };
        manual.update(i);
        (i.lamp, i.side) = (2, 2);
        for tick in 1..start {
            i.frame = tick;
            (i.counts[1], i.driver) = lever(tick);
            i.pre = tick > 5;
            i.requested = requested;
            assert!(!manual.update(i), "before the change starts");
        }
        i.frame = start;
        (i.pre, i.requested, i.driver) = (false, 0, 0);
        (i.changing, i.desire) = (true, 4);
        manual.update(i)
    }

    #[test]
    fn a_waiting_request_holds_for_four_seconds_from_the_levers_last_moment() {
        let until = |end| move |tick| (1, if tick < end { 2 } else { 0 });
        assert!(held(400, 2, until(20)));
        assert!(!held(430, 2, until(20)), "a tap is over");
        let twice = |tick| match tick {
            300.. => (2, until(320)(tick).1),
            _ => until(20)(tick),
        };
        assert!(held(500, 2, twice), "tapped again");
        // A latched lever asks by its position (76/7), also when it is let go
        // just before the change starts (58/5).
        assert!(held(500, 0, until(500)));
        assert!(held(500, 0, until(450)));
        assert!(!held(500, 0, until(50)));
        // Let go before the wait, which is then not the lever's.
        assert!(!held(30, 0, until(4)));
        assert!(held(30, 2, until(4)));
    }

    /// The hand or the lever ends the change in the model: the held lamp goes with it, also
    /// where the lever stays latched, and the car's own lamp does not bring it back.
    #[test]
    fn a_change_given_up_takes_its_lamp_along() {
        for (side, other) in [(1, 2), (2, 1)] {
            for (latched, tap) in [(false, false), (true, false), (false, true)] {
                let (mut manual, mut i) = started(side);
                i.frame += 5;
                i.driver = if latched { side } else { 0 };
                assert!(manual.update(i));
                (i.side, i.desire, i.changing) = (0, 0, false);
                if tap {
                    i.driver = other;
                    i.counts[usize::from(other - 1)] += 1;
                }
                for tick in 0..60 {
                    i.frame += 5;
                    i.lamp = match tick {
                        _ if !tap => side,
                        0..12 => 3,
                        _ => other,
                    };
                    assert!(!manual.update(i), "{side} {latched} {tap} {tick}");
                    assert_eq!(BlinkHold::default().update(i.desire, None, i.requested), 0);
                }
            }
        }
    }

    #[test]
    fn lamp_and_desire_alone_do_not_authorize_a_hold() {
        let mut manual = ManualHold::default();
        let mut i = ManualInput {
            eligible: true,
            ..ManualInput::default()
        };
        assert!(!manual.update(i));
        i.lamp = 1;
        i.side = 1;
        i.pre = true;
        i.requested = 1;
        i.frame += 5;
        assert!(!manual.update(i));
        i.pre = false;
        i.changing = true;
        i.desire = 3;
        i.frame += 5;
        assert!(!manual.update(i));
    }
}
