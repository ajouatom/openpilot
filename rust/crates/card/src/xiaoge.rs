mod encoding;
mod payload;
use openpilot_cereal::car_capnp::car_state;
pub use payload::parse;

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error(transparent)]
    Json(#[from] serde_json::Error),
    #[error(transparent)]
    Utf8(#[from] std::str::Utf8Error),
    #[error(transparent)]
    Utf16(#[from] std::string::FromUtf16Error),
    #[error("invalid JSON character encoding")]
    Encoding,
    #[error("JSON integer exceeds the source 4300-digit limit")]
    IntegerDigits,
    #[error("invalid xiaogeVision field {0}")]
    Field(&'static str),
}

#[derive(Debug)]
pub struct VisionResult {
    pub left_lane: i16,
    pub right_lane: i16,
    /// The recognizer's colour (1 white, 2 yellow, 3 blue), 0 when unknown.
    pub left_color: i16,
    pub right_color: i16,
    pub lane_valid: bool,
    pub lane_received: Option<u64>,
    pub left_blindspot: bool,
    pub right_blindspot: bool,
    pub blindspot_valid: bool,
    pub blindspot_received: Option<u64>,
    pub blindspot_received_by_side: [Option<u64>; 2],
}

fn fresh(received: Option<u64>, now: u64, timeout: u64) -> bool {
    received.is_some_and(|received| {
        received != 0 && now.checked_sub(received).is_some_and(|age| age <= timeout)
    })
}

/// The OEM colour wins; the recognizer's colour fills in where the car sends
/// none (e.g. HDA1 without lane messages).
pub fn merge_lane(current: i16, detected: i16, detected_color: i16) -> i16 {
    // Never combine the colour of one boundary with a contradictory
    // classification from another, or downgrade a known OEM solid to dashed.
    if detected < 0
        || (current >= 10
            && ((detected_color > 0 && current / 10 != detected_color)
                || (current % 10 == 1 && detected == 0)))
    {
        return current;
    }
    let color = if current >= 10 {
        current / 10 * 10
    } else if (1..=3).contains(&detected_color) {
        detected_color * 10
    } else {
        0
    };
    color + detected
}

pub fn apply(mut state: car_state::Builder<'_>, result: Option<&VisionResult>, now: u64) -> bool {
    let Some(result) = result else {
        return false;
    };
    let mut applied = false;
    if result.lane_valid && fresh(result.lane_received, now, 500_000_000) {
        if result.left_lane >= 0 {
            let previous = state.reborrow_as_reader().get_left_lane_line();
            state.set_left_lane_line(merge_lane(previous, result.left_lane, result.left_color));
            applied = true;
        }
        if result.right_lane >= 0 {
            let previous = state.reborrow_as_reader().get_right_lane_line();
            state.set_right_lane_line(merge_lane(previous, result.right_lane, result.right_color));
            applied = true;
        }
    }
    let [left_vision, right_vision] = blindspot_vision(Some(result), now);
    if left_vision || right_vision {
        let previous = state.reborrow_as_reader();
        let left = previous.get_left_blindspot() || left_vision;
        let right = previous.get_right_blindspot() || right_vision;
        state.set_left_blindspot(left);
        state.set_right_blindspot(right);
        applied = true;
    }
    applied
}

/// Final source aggregate gate followed by independent per-side freshness.
pub fn blindspot_vision(result: Option<&VisionResult>, now: u64) -> [bool; 2] {
    let Some(result) = result else {
        return [false; 2];
    };
    if !result.blindspot_valid || !fresh(result.blindspot_received, now, 1_500_000_000) {
        return [false; 2];
    }
    let side = |index: usize| {
        let received = result.blindspot_received_by_side[index];
        fresh(
            if received == Some(0) {
                result.blindspot_received
            } else {
                received
            },
            now,
            1_500_000_000,
        )
    };
    [
        result.left_blindspot && side(0),
        result.right_blindspot && side(1),
    ]
}

/// Record final-source OEM/ONNX attribution before applying the merged warning.
pub fn record_sources(
    mut state: car_state::Builder<'_>,
    result: Option<&VisionResult>,
    now: u64,
) -> [bool; 4] {
    let reader = state.reborrow_as_reader();
    let oem = [reader.get_left_blindspot(), reader.get_right_blindspot()];
    let vision = blindspot_vision(result, now);
    state.set_left_blindspot_oem(oem[0]);
    state.set_right_blindspot_oem(oem[1]);
    state.set_left_blindspot_onnx(vision[0]);
    state.set_right_blindspot_onnx(vision[1]);
    state.set_blindspot_split_sources_valid(true);
    [oem[0], oem[1], vision[0], vision[1]]
}

#[cfg(test)]
mod lane_tests {
    use super::merge_lane;

    #[test]
    fn oem_colour_wins_and_recognizer_colour_fills_in() {
        assert_eq!(
            merge_lane(21, 0, 1),
            21,
            "a white dash cannot replace an OEM solid yellow"
        );
        assert_eq!(merge_lane(11, 0, 1), 11);
        assert_eq!(merge_lane(10, 1, 1), 11);
        assert_eq!(merge_lane(0, 1, 2), 21, "no OEM colour: recognizer yellow");
        assert_eq!(merge_lane(0, 0, 0), 0);
        assert_eq!(merge_lane(-1, 1, 9), 1, "unknown colour codes are ignored");
        assert_eq!(
            merge_lane(11, -1, 2),
            11,
            "no detection keeps the OEM value"
        );
    }
}

#[cfg(test)]
mod bsd_tests {
    use super::*;

    #[test]
    fn do_not_extend_a_lane_if_the_publisher_stops() {
        let vision = VisionResult {
            left_lane: 1,
            right_lane: -1,
            left_color: 1,
            right_color: 0,
            lane_valid: true,
            lane_received: Some(1_000_000_000),
            left_blindspot: false,
            right_blindspot: false,
            blindspot_valid: false,
            blindspot_received: None,
            blindspot_received_by_side: [None; 2],
        };
        for (now, valid) in [
            (999_999_999, false),
            (1_500_000_000, true),
            (1_500_000_001, false),
        ] {
            let mut m = capnp::message::Builder::new_default();
            let mut state = m.init_root::<car_state::Builder>();
            assert_eq!(apply(state.reborrow(), Some(&vision), now), valid);
            assert_eq!(state.get_left_lane_line(), if valid { 11 } else { 0 });
        }
    }
    #[test]
    fn a_cleared_lost_or_expired_vision_result_never_clears_oem_bsd() {
        let now = 5_000_000_000;
        let mut vision = VisionResult {
            left_lane: -1,
            right_lane: -1,
            left_color: 0,
            right_color: 0,
            lane_valid: false,
            lane_received: None,
            left_blindspot: true,
            right_blindspot: false,
            blindspot_valid: true,
            blindspot_received: Some(now),
            blindspot_received_by_side: [Some(now), Some(now)],
        };
        for (valid, age, missing, active) in [
            (true, 0, false, true),
            (false, 0, false, false),
            (true, 1_500_000_001, false, false),
            (true, 0, true, false),
        ] {
            let mut message = capnp::message::Builder::new_default();
            let mut state = message.init_root::<car_state::Builder>();
            state.set_right_blindspot(true);
            vision.blindspot_valid = valid;
            let sample = (!missing).then_some(&vision);
            assert_eq!(
                record_sources(state.reborrow(), sample, now + age),
                [false, true, active, false]
            );
            apply(state.reborrow(), sample, now + age);
            let raw = state.reborrow_as_reader();
            assert_eq!(raw.get_left_blindspot(), active);
            assert!(raw.get_right_blindspot() && raw.get_right_blindspot_oem());
            assert!(!raw.get_right_blindspot_onnx());
        }
    }
}
