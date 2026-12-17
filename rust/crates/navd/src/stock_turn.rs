//! The OEM candidate is the authority for a local junction match.
use openpilot_cereal::car_capnp::car_state::{self, GearShifter};

pub const DISTANCE_TOLERANCE: f64 = 30.;
pub const MAX_DISTANCE: f64 = 225.;
pub const MIN_DISTANCE: f64 = 1.;
pub const MIN_SPEED: f64 = 3.;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Turn {
    pub epoch: u64,
    pub stamp: u64,
    pub side: u8,
    pub city: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct Candidate {
    pub turn: Turn,
    pub distance: f64,
}

impl Candidate {
    pub fn read(car: car_state::Reader<'_>, now_ns: u64) -> Option<Self> {
        let route = car.get_vehicle_navi_display_route();
        let turn = Turn {
            epoch: route.get_start_mono_time(),
            stamp: route.get_turn_mono_time(),
            side: route.get_turn_side(),
            city: route.get_city_turn(),
        };
        let distance = f64::from(route.get_turn_distance());
        if !car.get_can_valid()
            || car.get_can_timeout()
            || car.get_gear_shifter() != Ok(GearShifter::Drive)
            || route.get_status() != 2
            || turn.epoch == 0
            || turn.stamp <= turn.epoch
            || !now_ns
                .checked_sub(turn.stamp)
                .is_some_and(|age| age <= 45_000_000_000)
            || !matches!(turn.side, 1 | 2)
            || !(MIN_DISTANCE..=MAX_DISTANCE).contains(&distance)
        {
            return None;
        }
        if turn.city {
            // This value is already filtered by SelectedTurn for ambiguity,
            // current road class, valid position data and an upcoming point.
            if turn.side != car.get_vehicle_navi_map_turn_side() {
                return None;
            }
        } else if !car.get_vehicle_navi_curve_route_active()
            || car.get_vehicle_navi_curve_route_state() != 1
            || !car.get_vehicle_navi_curve_road_allowed()
            || !matches!(car.get_vehicle_navi_frw_info(), 1..=4)
            || car.get_vehicle_navi_junction_type() != 1
            || car.get_vehicle_navi_junction_side() != turn.side
        {
            return None;
        }
        Some(Self { turn, distance })
    }

    pub fn driver_allows(self, driver: [bool; 2], atc: [bool; 2]) -> bool {
        let index = usize::from(self.turn.side - 1);
        !driver[1 - index] && (self.turn.city || driver[index] || (atc[index] && !atc[1 - index]))
    }

    /// Correct the matched map distance with the latest decrement in the
    /// same stock candidate. Both distances are to fixed points on approach.
    pub fn remaining(self, turn: Turn, map_distance: f64, stock_distance: f64) -> Option<f64> {
        let offset = map_distance - stock_distance;
        let distance = self.distance + offset;
        (self.turn == turn
            && (MIN_DISTANCE..=MAX_DISTANCE).contains(&stock_distance)
            && map_distance >= MIN_DISTANCE
            && offset.abs() <= DISTANCE_TOLERANCE
            && distance >= MIN_DISTANCE)
            .then_some(distance)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn active_route_only_accepts_a_fresh_non_ambiguous_stock_turn() {
        let mut message = capnp::message::Builder::new_default();
        let mut car = message.init_root::<car_state::Builder>();
        car.set_can_valid(true);
        car.set_gear_shifter(GearShifter::Drive);
        let mut display = car.reborrow().init_vehicle_navi_display_route();
        display.set_status(2);
        display.set_start_mono_time(100);
        assert!(Candidate::read(car.reborrow_as_reader(), 300).is_none());

        let mut display = car.reborrow().get_vehicle_navi_display_route();
        display.set_turn_side(2);
        display.set_city_turn(true);
        display.set_turn_distance(80.);
        display.set_turn_mono_time(100);
        car.set_vehicle_navi_map_turn_side(2);
        assert!(Candidate::read(car.reborrow_as_reader(), 300).is_none());
        car.reborrow()
            .get_vehicle_navi_display_route()
            .set_turn_mono_time(101);
        let candidate = Candidate::read(car.reborrow_as_reader(), 300).unwrap();
        assert_eq!(candidate.remaining(candidate.turn, 50., 80.), Some(50.));
        assert_eq!(candidate.remaining(candidate.turn, 49.9, 80.), None);
        // A missing pair of distances must not be interpreted as zero offset.
        assert_eq!(candidate.remaining(candidate.turn, 0., 0.), None);
        assert_eq!(candidate.remaining(candidate.turn, 0., 10.), None);
        assert_eq!(candidate.remaining(candidate.turn, 10., 0.), None);
        assert_eq!(
            candidate.remaining(
                Turn {
                    side: 1,
                    ..candidate.turn
                },
                50.,
                80.
            ),
            None
        );
        assert!(Candidate::read(car.reborrow_as_reader(), 46_000_000_000).is_none());
        for status in [3, 1] {
            car.reborrow()
                .get_vehicle_navi_display_route()
                .set_status(status);
            assert!(Candidate::read(car.reborrow_as_reader(), 300).is_none());
        }
    }

    #[test]
    fn ramp_requires_a_matching_single_blinker() {
        let candidate = Candidate {
            turn: Turn {
                epoch: 1,
                stamp: 2,
                side: 2,
                city: false,
            },
            distance: 80.,
        };
        assert!(!candidate.driver_allows([false, false], [false, false]));
        assert!(!candidate.driver_allows([true, false], [false, true]));
        assert!(!candidate.driver_allows([true, true], [false, true]));
        assert!(candidate.driver_allows([false, true], [false, false]));
        assert!(candidate.driver_allows([false, false], [false, true]));
    }
}
