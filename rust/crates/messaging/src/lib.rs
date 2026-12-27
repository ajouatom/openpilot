pub mod frequency;
pub mod lead_entry;
#[cfg(feature = "native")]
pub mod runtime;
pub mod services;
pub mod state;

use openpilot_cereal::car_capnp::car_state::GearShifter;

/// Whether the car is in any forward gear. Sport, manual and regen modes are
/// reported as gears of their own.
pub fn driving_gear(gear: Result<GearShifter, capnp::NotInSchema>) -> bool {
    use GearShifter as G;
    matches!(
        gear,
        Ok(G::Drive | G::Sport | G::Low | G::Brake | G::Eco | G::Manumatic)
    )
}

#[cfg(test)]
mod tests {
    use super::*;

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
