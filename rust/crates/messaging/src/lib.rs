pub mod frequency;
pub mod lead_entry;
#[cfg(feature = "native")]
pub mod runtime;
pub mod services;
pub mod state;

use openpilot_cereal::{car_capnp::car_state::GearShifter, log_capnp::event};

/// Whether the car is in any forward gear. Sport, manual and regen modes are
/// reported as gears of their own.
pub fn driving_gear(gear: Result<GearShifter, capnp::NotInSchema>) -> bool {
    use GearShifter as G;
    matches!(
        gear,
        Ok(G::Drive | G::Sport | G::Low | G::Brake | G::Eco | G::Manumatic)
    )
}

/// The car stands in Park and openpilot is off: a time to rest in. All other cases, an
/// unknown gear or old messages too, count as driving. Reads carState and selfdriveState.
pub fn parked(state: &state::State) -> bool {
    let read = || -> Option<bool> {
        let car = state.topic("carState").ok()?;
        let drive = state.topic("selfdriveState").ok()?;
        if ![car, drive].iter().all(|t| t.seen && t.valid && t.alive) {
            return None;
        }
        let event::CarState(Ok(car)) = car.event().ok()?.which().ok()? else {
            return None;
        };
        let event::SelfdriveState(Ok(drive)) = drive.event().ok()?.which().ok()? else {
            return None;
        };
        Some(
            car.get_gear_shifter() == Ok(GearShifter::Park)
                && car.get_standstill()
                && car.get_can_valid()
                && !car.get_can_timeout()
                && !drive.get_enabled(),
        )
    };
    read().unwrap_or(false)
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_cereal::car_capnp::car_state;

    #[test]
    fn only_a_car_that_stands_in_park_with_openpilot_off_is_parked() {
        type Change = fn(&mut car_state::Builder<'_>);
        let state = |change: Change, valid: bool, enabled: bool| {
            let mut state =
                state::State::new(&["carState", "selfdriveState"], Default::default()).unwrap();
            assert!(!parked(&state), "nothing received yet");
            let message = |valid, fill: &dyn Fn(event::Builder<'_>)| {
                let mut message = capnp::message::Builder::new_default();
                let mut root = message.init_root::<event::Builder<'_>>();
                root.set_valid(valid);
                fill(root);
                capnp::serialize::write_message_to_words(&message)
            };
            let car = message(valid, &|root| {
                let mut car = root.init_car_state();
                car.set_gear_shifter(GearShifter::Park);
                car.set_standstill(true);
                car.set_can_valid(true);
                change(&mut car);
            });
            let drive = message(true, &|root| {
                root.init_selfdrive_state().set_enabled(enabled);
            });
            state.update(10., &[car, drive]).unwrap();
            state
        };
        let same: Change = |_| {};
        let mut standing = state(same, true, false);
        assert!(parked(&standing));
        assert!(!parked(&state(same, true, true)), "engaged");
        assert!(!parked(&state(same, false, false)), "invalid carState");
        let changes: [Change; 7] = [
            |c| c.set_gear_shifter(GearShifter::Drive),
            |c| c.set_gear_shifter(GearShifter::Reverse),
            |c| c.set_gear_shifter(GearShifter::Neutral),
            |c| c.set_gear_shifter(GearShifter::Unknown),
            |c| c.set_standstill(false),
            |c| c.set_can_valid(false),
            |c| c.set_can_timeout(true),
        ];
        for (i, change) in changes.into_iter().enumerate() {
            assert!(!parked(&state(change, true, false)), "{i}");
        }
        standing.update(20., &[]).unwrap();
        assert!(!parked(&standing), "both went silent");
    }

    #[test]
    fn only_forward_gears_count_as_driving() {
        use GearShifter as G;
        for gear in [G::Drive, G::Sport, G::Low, G::Brake, G::Eco, G::Manumatic] {
            assert!(driving_gear(Ok(gear)));
        }
        for gear in [G::Park, G::Reverse, G::Neutral, G::Unknown] {
            assert!(!driving_gear(Ok(gear)));
        }
        assert!(!driving_gear(Err(capnp::NotInSchema(u16::MAX))));
    }
}
