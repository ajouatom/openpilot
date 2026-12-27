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
    Changing(u8, u32),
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
            (Idle, [1, 0], 1) | (Idle, [0, 1], 2) if !i.changing => Pressed(i.driver, i.frame),
            (phase, [0, 0], _) => phase,
            _ => return false,
        };
        // A tap can already be released when the model first observes it.
        // Its pre-change hold identifies the driver's request, not just a
        // lit lamp or an automatic desire that happens to point the same way.
        let waiting = i.pre && i.requested == i.side && i.lamp == i.side;
        let changing = i.changing && i.desire == u16::from(i.side) + 2 && i.lamp == i.side;
        let agrees = |side| (i.driver == 0 || i.driver == side) && i.side == side;
        self.phase = match phase {
            Pressed(side, at) if i.frame.wrapping_sub(at) <= Self::PRESS_WINDOW => {
                if waiting && agrees(side) {
                    Waiting(side, at)
                } else if !i.pre
                    && !i.changing
                    && (i.lamp == 0 || i.lamp == side)
                    && (i.driver == 0 || i.driver == side)
                {
                    Pressed(side, at)
                } else {
                    Idle
                }
            }
            Waiting(side, at) if agrees(side) && i.frame.wrapping_sub(at) <= Self::WAIT_MAX => {
                if changing {
                    Changing(side, i.frame)
                } else if waiting {
                    Waiting(side, at)
                } else {
                    Idle
                }
            }
            Changing(side, at)
                if agrees(side) && changing && i.frame.wrapping_sub(at) < Self::CHANGE_MAX =>
            {
                Changing(side, at)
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
