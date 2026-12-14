//! joongyu01/carrot-wip-dev `test_desire_helper_stalk.py`: the scenarios of
//! my branch that the ports of the tunnel / roundabout hold (e9de8248) and of
//! the Kick model ownership (b50bd33c) left out, and the road the other
//! ported tests drive on.
use crate::{
    helper::DesireHelper,
    types::{Config, Input, State},
};

/// Three lanes, the car in the middle one at 72 km/h.
pub(crate) fn three_lanes() -> Input {
    let mut input = Input::default();
    let line = |y: f64| vec![y; 33];
    input.model.lane_lines = [line(-5.25), line(-1.75), line(1.75), line(5.25)];
    input.model.lane_line_probs = [0.9; 4];
    input.model.road_edges = [line(-8.75), line(8.75)];
    input
}

pub(crate) fn step(helper: &mut DesireHelper, input: &Input) -> State {
    helper
        .update(input, Config::default, |_| None)
        .expect("valid model");
    helper.lane_change_state
}

/// A non-passive car's helper that has seen `road` for a second.
fn settled(road: &Input) -> DesireHelper {
    let mut helper = DesireHelper::new(true, None);
    for _ in 0..20 {
        step(&mut helper, road);
    }
    helper
}

/// One frame that brings a Bluetooth remote lane command.
fn remote(helper: &mut DesireHelper, road: &Input, command: &str) -> State {
    helper
        .update(road, Config::default, |allowed| {
            allowed.then(|| command.to_owned())
        })
        .expect("valid model");
    helper.lane_change_state
}

/// `test_tunnel_needs_driver_torque`, `test_roundabout_needs_driver_torque`:
/// drivingd joins carState.naviTunnel and naviRoundabout into one flag.
#[test]
fn a_lever_request_where_lane_changes_are_banned_waits_for_torque() {
    let mut road = three_lanes();
    road.car.lane_change_banned = true;
    let mut helper = settled(&road);
    road.car.left_blinker = true;
    road.car.stalk_counts = [1, 0];
    for _ in 0..5 {
        assert_eq!(step(&mut helper, &road), State::PreLaneChange);
    }
    // the driver's own torque toward the side
    road.car.steering_pressed = true;
    road.car.steering_torque = 300.0;
    assert_eq!(step(&mut helper, &road), State::Starting);
}

/// `TestKickModelOwnership.test_remote_start_owns_its_side`.
#[test]
fn a_remote_start_owns_its_side_for_the_kick_model() {
    for (command, bit) in [("laneLeft", 1), ("laneRight", 2)] {
        let road = three_lanes();
        let mut helper = settled(&road);
        helper.indicator_config.kick_model = true;
        assert_eq!(remote(&mut helper, &road, command), State::PreLaneChange);
        assert_eq!(helper.boundary_indicator.blocked, 0, "{command}");
        assert_eq!(step(&mut helper, &road), State::Starting);
        assert_eq!(helper.boundary_indicator.blocked, bit, "{command}");
    }
}

/// `TestKickModelOwnership.test_driver_lamp_start_does_not_own`.
#[test]
fn a_start_from_the_drivers_lamp_owns_nothing() {
    let mut road = three_lanes();
    let mut helper = settled(&road);
    helper.indicator_config.kick_model = true;
    road.car.left_blinker = true;
    assert_eq!(step(&mut helper, &road), State::PreLaneChange);
    assert_eq!(step(&mut helper, &road), State::Starting);
    assert_eq!(helper.boundary_indicator.blocked, 0);
}

/// `TestKickModelOwnership.test_lamp_already_on_owns_nothing`: kick_pulse
/// never kicks over a lit lamp, and owning it would only block the same-side
/// lever for nothing.
#[test]
fn a_lamp_that_is_already_on_owns_nothing() {
    for (lamp, refreshed) in [(true, false), (false, true)] {
        let mut road = three_lanes();
        road.indicator.now = 100.0;
        let mut helper = settled(&road);
        helper.indicator_config.kick_model = true;
        // an earlier change still owns a lit left lamp: not driver input
        helper.boundary_indicator.own(95.0, 1);
        let until = helper.boundary_indicator.block_until;
        road.car.left_blinker = lamp;
        assert_eq!(remote(&mut helper, &road, "laneLeft"), State::PreLaneChange);
        assert_eq!(step(&mut helper, &road), State::Starting);
        let owned_again = helper.boundary_indicator.block_until > until;
        assert_eq!(owned_again, refreshed, "lamp {lamp}");
    }
}
