//! Shared live Carrot cruise status for the C3 and C4 screens and the USB
//! cluster (carrot-wip `selfdrive/carrot/cruise_display.py`).

const WAITING: [u8; 4] = [180, 180, 180, 230];
const ACTIVE: [u8; 4] = [0, 255, 0, 230];

/// `carState.parallaxAutoState` numbers from `selfdrive/car/parallax_auto.py`.
pub const OFF: u8 = 2;
const READY: u8 = 6;
const REQUESTS: [u8; 4] = [1, 3, 4, 5];

/// The status fields of an alive, valid `carState`.
#[derive(Clone, Copy, Default)]
pub struct Car {
    /// Brake hold or soft hold, which have their own label.
    pub hold: bool,
    /// `parallaxAutoState`.
    pub section: u8,
    pub carrot_cruise: bool,
}

/// Gray while Carrot waits, green while it drives, `None` without a label.
/// `applied` is `parallaxActive` of an alive, valid `carControl`.
#[must_use]
pub fn carrot_cruise_color(car: Option<Car>, applied: bool) -> Option<[u8; 4]> {
    let car = car.filter(|car| !car.hold)?;
    match car.section {
        READY => Some(WAITING),
        // An automatic section can request assistance before the controller applies it.
        section if REQUESTS.contains(&section) => Some(if applied { ACTIVE } else { WAITING }),
        0 if car.carrot_cruise => Some(ACTIVE),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_the_source_for_every_state() {
        for section in 0..=8 {
            for (hold, carrot_cruise, applied) in
                (0..8).map(|bits| (bits & 1 != 0, bits & 2 != 0, bits & 4 != 0))
            {
                let car = Car {
                    hold,
                    section,
                    carrot_cruise,
                };
                let expected = match section {
                    _ if hold => None,
                    6 => Some(WAITING),
                    1 | 3 | 4 | 5 if applied => Some(ACTIVE),
                    1 | 3 | 4 | 5 => Some(WAITING),
                    0 if carrot_cruise => Some(ACTIVE),
                    _ => None,
                };
                assert_eq!(
                    carrot_cruise_color(Some(car), applied),
                    expected,
                    "{section}"
                );
                assert_eq!(carrot_cruise_color(None, applied), None);
            }
        }
    }
}
