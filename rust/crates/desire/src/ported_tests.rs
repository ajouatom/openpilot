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

/// `test_navigation_turn_owns_its_lamp_once_when_announced`.
#[test]
fn a_navigation_turn_owns_its_lamp_when_it_is_announced() {
    for (side, bit) in [("left", 1), ("right", 2)] {
        let mut road = three_lanes();
        road.lateral_active = false;
        road.indicator.now = 100.;
        let mut helper = settled(&road);
        helper.indicator_config.kick_model = true;
        for early in [
            "none",
            &format!("turn {side} prepare"),
            &format!("atc {side}"),
        ] {
            road.navigation.atc_type = early.to_owned();
            step(&mut helper, &road);
            assert_eq!(helper.boundary_indicator.blocked, 0, "{early}");
        }
        road.navigation.atc_type = format!("turn {side}");
        step(&mut helper, &road);
        assert_eq!(helper.boundary_indicator.blocked, bit);
        // our lamp for 60 s, past the 12 s isolation: never the driver's blinker
        (road.car.left_blinker, road.car.right_blinker) = (bit == 1, bit == 2);
        for _ in 0..1200 {
            road.indicator.now += 0.05;
            step(&mut helper, &road);
            assert_eq!(helper.boundary_indicator.blocked, bit);
            assert_eq!(helper.driver_blinker_state, 0);
        }
    }
}

/// `test_navigation_turn_leaves_a_driver_lamp_alone`, and with the key off.
#[test]
fn a_navigation_turn_leaves_the_drivers_lamp_alone() {
    for kick_model in [true, false] {
        let mut road = three_lanes();
        road.lateral_active = false;
        let mut helper = settled(&road);
        helper.indicator_config.kick_model = kick_model;
        for lamp in [kick_model, false] {
            // nor is it taken later in the same turn
            road.car.left_blinker = lamp;
            road.navigation.atc_type = "turn left".to_owned();
            step(&mut helper, &road);
            assert_eq!(helper.boundary_indicator.blocked, 0);
        }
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

pub(crate) fn kick_road() -> (DesireHelper, Input) {
    let mut road = three_lanes();
    road.indicator.valid = true;
    road.indicator.config = Some(crate::types::IndicatorConfig {
        kick: true,
        kick_model: true,
        ..Default::default()
    });
    road.car.turn_signal_driver_valid = true;
    let mut helper = DesireHelper::new(true, None).with_kick_stalk(true);
    for _ in 0..20 {
        step(&mut helper, &road);
    }
    (helper, road)
}

#[test]
fn unowned_kick_needs_a_real_press_even_with_matching_torque() {
    let (mut helper, mut road) = kick_road();
    road.car.right_blinker = true;
    // Independent lever support alone must never enable remote requests.
    road.indicator.bluetooth_lane = 2;
    road.car.steering_pressed = true;
    road.car.steering_torque = -550.;
    for _ in 0..25 {
        assert_eq!(step(&mut helper, &road), State::Off);
    }
    road.car.turn_signal_driver_valid = false;
    road.car.stalk_counts[1] += 1;
    assert_eq!(step(&mut helper, &road), State::Off);
    road.car.turn_signal_driver_valid = true;
    assert_eq!(step(&mut helper, &road), State::Off);
    // A short press and release can land in a single batch with the lamp already lit.
    road.car.stalk_counts[1] += 1;
    assert_eq!(step(&mut helper, &road), State::PreLaneChange);
    assert_eq!(step(&mut helper, &road), State::Starting);
}

#[test]
fn a_held_kick_lever_keeps_the_next_lane_torque_and_queue_rules() {
    for request in ["held", "dropout", "fresh", "queued"] {
        let (mut helper, mut road) = kick_road();
        road.car.left_blinker = true;
        road.car.turn_signal_driver_direction = 1;
        road.car.stalk_counts[0] = 1;
        road.car.blinker_lever = 2;
        road.car.steering_pressed = true;
        road.car.steering_torque = 480.;
        assert_eq!(step(&mut helper, &road), State::PreLaneChange);
        assert_eq!(step(&mut helper, &road), State::Starting);
        road.lane_change_prob = 0.;
        for _ in 0..15 {
            if step(&mut helper, &road) == State::Finishing {
                break;
            }
        }
        assert_eq!(helper.lane_change_state, State::Finishing);
        for _ in 0..10 {
            step(&mut helper, &road);
        }
        road.car.steering_pressed = false;
        road.car.steering_torque = 0.;
        if request == "queued" {
            road.car.stalk_counts[0] += 1;
        }
        for _ in 0..10 {
            step(&mut helper, &road);
        }
        assert_eq!(helper.lane_change_state, State::PreLaneChange, "{request}");
        if request == "dropout" {
            road.car.left_blinker = false;
            assert_eq!(step(&mut helper, &road), State::Off);
            road.car.left_blinker = true;
            assert_eq!(step(&mut helper, &road), State::PreLaneChange);
        }
        if request != "queued" {
            // A held lever alone is still waiting, even across a lost flash.
            assert_eq!(step(&mut helper, &road), State::PreLaneChange);
            if request == "fresh" {
                road.car.stalk_counts[0] += 1;
            } else {
                road.car.steering_pressed = true;
                road.car.steering_torque = 480.;
            }
        }
        assert_eq!(step(&mut helper, &road), State::Starting, "{request}");
    }
}

/// A left change that waits beside a car (`runs`: on its way, short of the line)
/// on a Kick car whose lever is neutral again.
fn left_change(runs: bool) -> (DesireHelper, Input) {
    let (mut helper, mut road) = kick_road();
    road.car.left_blindspot = !runs;
    road.car.left_blinker = true;
    road.car.stalk_counts[0] += 1;
    road.lane_change_prob = 0.5;
    assert_eq!(step(&mut helper, &road), State::PreLaneChange);
    let state = if runs {
        State::Starting
    } else {
        State::PreLaneChange
    };
    for _ in 0..10 {
        assert_eq!(step(&mut helper, &road), state);
    }
    (helper, road)
}

/// Report 12 of the outside review: a tap to the other side, both lamps for `both`
/// frames from `late` frames after it (carState holds ours), then the other alone.
#[test]
fn a_tap_to_the_other_side_ends_the_change_and_asks_for_nothing() {
    for (runs, late, both) in [false, true]
        .into_iter()
        .flat_map(|r| [0, 1, 3].map(|l| (r, l)))
        .flat_map(|(r, l)| (0..36).map(move |b| (r, l, b)))
    {
        let (mut helper, mut road) = left_change(runs);
        let case = format!("{runs} {late} {both}");
        road.car.stalk_counts[1] += 1;
        for frame in 0..late + both + 40 {
            road.car.right_blinker = frame >= late;
            road.car.left_blinker = frame < late + both;
            assert_eq!(step(&mut helper, &road), State::Off, "{case} {frame}");
            assert_eq!(helper.lane_change_refused, runs && frame == 0, "{case}");
            assert_eq!((helper.desire, helper.blinker_hold_direction), (0, 0));
        }
        // Pressed once more, the lever asks for its side.
        road.car.stalk_counts[1] += 1;
        assert_eq!(step(&mut helper, &road), State::PreLaneChange, "{case}");
        assert_eq!(step(&mut helper, &road), State::Starting, "{case}");
        assert_eq!(helper.lane_change_direction, 2);
    }
}

#[test]
fn a_lever_latched_to_the_other_side_starts_there_once_its_lamp_is_alone() {
    for (runs, straight) in [(false, false), (false, true), (true, false), (true, true)] {
        let (mut helper, mut road) = left_change(runs);
        road.car.stalk_counts[1] += 1;
        road.car.turn_signal_driver_direction = 2;
        road.car.right_blinker = true;
        road.car.blinker_lever = if straight { 2 } else { 1 };
        assert_eq!(step(&mut helper, &road), State::Off);
        road.car.blinker_lever = 2;
        for _ in 0..12 {
            assert_eq!(step(&mut helper, &road), State::Off, "both lamps");
        }
        road.car.left_blinker = false;
        assert_eq!(step(&mut helper, &road), State::PreLaneChange);
        assert_eq!(helper.lane_change_direction, 2);
    }
}

#[test]
fn over_the_line_a_tap_to_the_other_side_leaves_the_change_alone() {
    // With both lamps on it does not ask for the next lane either: they may be the hazards.
    for (both, next) in [(false, 2), (true, 0)] {
        let (mut helper, mut road) = left_change(true);
        for y in [0.4, 3.] {
            road.model.lane_lines[1].iter_mut().for_each(|v| *v = -y);
            step(&mut helper, &road);
        }
        road.car.stalk_counts[1] += 1;
        road.car.right_blinker = both;
        assert_eq!(step(&mut helper, &road), State::Starting);
        assert!(!helper.lane_change_refused);
        assert_eq!(helper.blinker_hold_direction, next);
    }
}

#[test]
fn a_latched_lever_let_go_that_springs_over_ends_nothing() {
    for (frames, ends) in [(1, false), (9, false), (10, true)] {
        let (mut helper, mut road) = left_change(true);
        road.car.blinker_lever = 2;
        road.car.turn_signal_driver_direction = 1;
        step(&mut helper, &road);
        road.car.blinker_lever = 0;
        road.car.turn_signal_driver_direction = 0;
        for _ in 0..frames {
            assert_eq!(step(&mut helper, &road), State::Starting);
        }
        road.car.stalk_counts[1] += 1;
        assert_eq!(step(&mut helper, &road) == State::Off, ends, "{frames}");
        // Latched there it is no spring (3a/42: over that line 3.4 s later).
        road.car.blinker_lever = 2;
        road.car.turn_signal_driver_direction = 2;
        assert_eq!(step(&mut helper, &road), State::Off, "{frames}");
    }
}

#[test]
fn a_latched_lever_let_go_that_springs_over_asks_for_nothing() {
    for (stage, frames, both) in ["waits", "runs", "over"]
        .into_iter()
        .flat_map(|s| [1, 9].map(|f| (s, f)))
        .flat_map(|(s, f)| [0, 1, 3, 10, 30].map(|b| (s, f, b)))
    {
        let (mut helper, mut road) = left_change(stage != "waits");
        road.car.blinker_lever = 2;
        road.car.turn_signal_driver_direction = 1;
        step(&mut helper, &road);
        if stage == "over" {
            for y in [0.4, 3.] {
                road.model.lane_lines[1].iter_mut().for_each(|v| *v = -y);
                step(&mut helper, &road);
            }
            road.lane_change_prob = 0.;
        }
        road.car.blinker_lever = 0;
        road.car.turn_signal_driver_direction = 0;
        for _ in 0..frames {
            step(&mut helper, &road);
        }
        road.car.stalk_counts[1] += 1;
        for frame in 0..both + 40 {
            let tap = frame < 3;
            road.car.blinker_lever = u8::from(tap);
            road.car.turn_signal_driver_direction = if tap { 2 } else { 0 };
            road.car.right_blinker = true;
            road.car.left_blinker = frame < both;
            let state = step(&mut helper, &road);
            let case = format!("{stage} {frames} {both} {frame}");
            assert_ne!(helper.lane_change_direction, 2, "{case}");
            assert!(stage != "runs" || state == State::Starting, "{case}");
        }
        if stage != "runs" {
            assert_eq!(helper.lane_change_state, State::Off);
            // Pressed once more, the lever asks for its side.
            road.car.stalk_counts[1] += 1;
            assert_eq!(step(&mut helper, &road), State::PreLaneChange);
            assert_eq!(helper.lane_change_direction, 2);
        }
    }
}

#[test]
fn over_the_line_a_lever_latched_across_at_once_asks_for_its_side() {
    let (mut helper, mut road) = left_change(true);
    road.car.blinker_lever = 2;
    road.car.turn_signal_driver_direction = 1;
    for y in [0.4, 3.] {
        road.model.lane_lines[1].iter_mut().for_each(|v| *v = -y);
        step(&mut helper, &road);
    }
    road.lane_change_prob = 0.;
    road.car.blinker_lever = 0;
    road.car.turn_signal_driver_direction = 0;
    step(&mut helper, &road);
    road.car.stalk_counts[1] += 1;
    road.car.blinker_lever = 2;
    road.car.turn_signal_driver_direction = 2;
    road.car.left_blinker = false;
    road.car.right_blinker = true;
    for _ in 0..40 {
        step(&mut helper, &road);
    }
    assert_eq!(helper.lane_change_direction, 2);
}

/// 3a/47: let go on the left, the lever was pressed twice to the right at once.
#[test]
fn only_the_first_tap_after_a_latched_lever_is_its_spring() {
    for runs in [false, true] {
        let (mut helper, mut road) = left_change(runs);
        road.car.blinker_lever = 2;
        road.car.turn_signal_driver_direction = 1;
        step(&mut helper, &road);
        road.car.blinker_lever = 0;
        road.car.turn_signal_driver_direction = 0;
        for _ in 0..2 {
            road.car.stalk_counts[1] += 1;
            for _ in 0..4 {
                step(&mut helper, &road);
            }
        }
        assert_eq!(helper.lane_change_state, State::Off);
        road.car.left_blinker = false;
        road.car.right_blinker = true;
        step(&mut helper, &road);
        // A second tap that refuses the running change asks for nothing itself.
        assert_eq!(helper.lane_change_direction, if runs { 0 } else { 2 });
        assert_eq!(helper.lane_change_double, !runs);
    }
}

#[test]
fn a_double_press_ends_with_the_change_it_belongs_to() {
    let (mut helper, mut road) = left_change(false);
    for _ in 0..2 {
        road.car.stalk_counts[0] += 1;
        step(&mut helper, &road);
    }
    assert!(helper.lane_change_double);
    road.car.stalk_counts[1] += 1;
    step(&mut helper, &road);
    assert!(!helper.lane_change_double);
}

/// A lamp in the journal, lit for the route or a voice request, is none of the
/// lever's: a tap to the other side asks for its side, also after both lamps.
#[test]
fn a_tap_against_a_journalled_lamp_asks_for_its_side() {
    for both in [0, 8] {
        let (mut helper, mut road) = kick_road();
        helper.boundary_indicator.own(road.indicator.now, 1);
        road.car.left_blinker = true;
        step(&mut helper, &road);
        road.car.stalk_counts[1] += 1;
        road.car.right_blinker = true;
        for _ in 0..both {
            assert_eq!(step(&mut helper, &road), State::Off);
        }
        road.car.left_blinker = false;
        assert_eq!(step(&mut helper, &road), State::PreLaneChange, "{both}");
        assert_eq!(helper.lane_change_direction, 2);
    }
}

/// Hazards have no lever behind them: they never end a running change and never
/// ask for one, whatever lamp of ours was on.
#[test]
fn hazards_are_no_request() {
    let (mut helper, mut road) = left_change(true);
    road.car.right_blinker = true;
    for _ in 0..20 {
        assert_eq!(step(&mut helper, &road), State::Starting);
    }
    assert!(!helper.lane_change_refused);
    for tap_first in [false, true] {
        let (mut helper, mut road) = kick_road();
        // A press that was not over a lamp of ours is forgotten.
        road.car.stalk_counts[1] += u8::from(tap_first);
        step(&mut helper, &road);
        road.car.left_blinker = true;
        road.car.right_blinker = true;
        for _ in 0..12 {
            assert_eq!(step(&mut helper, &road), State::Off);
        }
        // One pressed while they flash as well.
        road.car.stalk_counts[1] += u8::from(!tap_first);
        step(&mut helper, &road);
        road.car.left_blinker = false;
        for _ in 0..10 {
            assert_eq!(step(&mut helper, &road), State::Off, "{tap_first}");
        }
    }
}

/// CANCEL ends a waiting change with its lamp, and only the lever brings one back:
/// not the clear lane, not the lamp, not a lever that was latched all along.
#[test]
fn cancel_ends_a_waiting_change_until_the_lever_moves() {
    for (latched, already) in [(false, false), (false, true), (true, false), (true, true)] {
        let (mut helper, mut road) = left_change(false);
        road.car.cruise_cancel_state = already;
        road.car.blinker_lever = if latched { 2 } else { 0 };
        road.car.turn_signal_driver_direction = u8::from(latched);
        assert_eq!(step(&mut helper, &road), State::PreLaneChange, "no press");
        road.car.cancel_button_count += 1;
        road.car.cruise_cancel_state = true;
        for frame in 0..80 {
            road.car.left_blindspot = frame < 20;
            assert_eq!(step(&mut helper, &road), State::Off, "{latched} {frame}");
            assert_eq!((helper.desire, helper.blinker_hold_direction), (0, 0));
        }
        // The cruise is still cancelled: that alone stops no new lever.
        road.car.stalk_counts[0] += 1;
        assert_eq!(step(&mut helper, &road), State::PreLaneChange);
        assert_eq!(step(&mut helper, &road), State::Starting);
    }
}

/// A change under way goes on after CANCEL, as before, but the next lane asked for
/// during it is given up.
#[test]
fn cancel_leaves_a_running_change_and_takes_the_next_lane_back() {
    for cancel in [false, true] {
        let (mut helper, mut road) = left_change(true);
        for y in [0.4, 3.] {
            road.model.lane_lines[1].iter_mut().for_each(|v| *v = -y);
            step(&mut helper, &road);
        }
        road.car.stalk_counts[0] += 1;
        step(&mut helper, &road);
        assert_eq!(helper.blinker_hold_direction, 1);
        road.car.cancel_button_count += u8::from(cancel);
        assert_eq!(step(&mut helper, &road), State::Starting);
        assert_eq!(helper.blinker_hold_direction, u8::from(!cancel));
    }
}
