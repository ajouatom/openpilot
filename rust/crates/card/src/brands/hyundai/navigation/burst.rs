//! joongyu01 `_vehicle_navi_stub_batch` / navi_turn `accepted_navigation_batch`: every frame
//! accepted in this CAN update, each paired with its own receipt time, instead of only the last.
use crate::brands::hyundai::wire::Values;
use openpilot_can::parser::Parser;
use std::sync::Arc;

const MAX_AGE_NS: u64 = 2_000_000_000;

/// Frames of `name` accepted in the last parser update and received within 2 s of it.
/// `key` is a signal every frame carries; `size` (if set) must be the DBC frame size.
pub fn accepted(parser: &Parser, name: &str, key: &str, size: Option<usize>) -> Vec<(u64, Values)> {
    let Some(address) = parser.dbc.names.get(name) else {
        return Vec::new();
    };
    let (Some(message), Some(state)) =
        (parser.dbc.messages.get(address), parser.states.get(address))
    else {
        return Vec::new();
    };
    if size.is_some_and(|size| message.size != size) {
        return Vec::new();
    }
    let Some(index) = message.signals.iter().position(|signal| signal.name == key) else {
        return Vec::new();
    };
    let count = state.all_values.get(index).map_or(0, Vec::len);
    // Never align a truncated timestamp ring with a larger value batch.
    if count == 0
        || count > state.timestamps.len()
        || state.all_values.iter().any(|values| values.len() != count)
    {
        return Vec::new();
    }
    let now = parser.last_update;
    state
        .timestamps
        .iter()
        .skip(state.timestamps.len() - count)
        .enumerate()
        .filter(|(_, &stamp)| stamp > 0 && now >= stamp && now - stamp <= MAX_AGE_NS)
        .map(|(i, &stamp)| {
            let values = message
                .signals
                .iter()
                .zip(&state.all_values)
                .map(|(signal, all)| (Arc::from(signal.name.as_str()), all[i]))
                .collect();
            (stamp, values)
        })
        .collect()
}

/// False when this update's values of `name` cannot be paired with their receipts
/// (navi_turn treats that as a lost reset).
pub fn aligned(parser: &Parser, name: &str, key: &str) -> bool {
    let Some(address) = parser.dbc.names.get(name) else {
        return true;
    };
    let (Some(message), Some(state)) =
        (parser.dbc.messages.get(address), parser.states.get(address))
    else {
        return true;
    };
    let count = message
        .signals
        .iter()
        .position(|signal| signal.name == key)
        .and_then(|index| state.all_values.get(index))
        .map_or(0, Vec::len);
    count == 0
        || (count <= state.timestamps.len()
            && state.all_values.iter().all(|values| values.len() == count))
}

#[cfg(test)]
mod tests {
    use super::accepted;
    use crate::brands::hyundai::navigation::curve::CurveState;
    use openpilot_can::{dbc::Dbc, packer::Packer, parser::Parser, Frame, Packet};
    use std::sync::Arc;

    const NAME: &str = "NEW_MSG_4BF";

    fn parser() -> (Parser, Packer) {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let dbc = Arc::new(Dbc::load(&path).unwrap());
        let mut parser = Parser::new(Arc::clone(&dbc), 0, 0);
        parser.add(NAME, Some(f64::NAN), false, 0).unwrap();
        (parser, Packer::new(dbc))
    }

    fn frame(packer: &mut Packer, offset: f64, path: f64, branch: f64, angle: f64) -> Frame {
        let data = packer
            .pack(
                NAME,
                &[
                    ("STUB_OFFSET", offset),
                    ("STUB_PATH_INDEX", path),
                    ("STUB_BRANCH_TYPE", branch),
                    ("STUB_TURN_ANGLE", angle),
                ],
                None,
            )
            .unwrap();
        Frame {
            address: 0x4BF,
            bus: 0,
            data,
        }
    }

    fn exit(packer: &mut Packer, offset: f64) -> Frame {
        frame(packer, offset, 8., 73., 16.875)
    }

    /// Port of joongyu01 test_navi_stub.py `consume`: parser update, then the stub batch.
    fn consume(
        curve: &mut CurveState,
        parser: &mut Parser,
        packets: Vec<(u64, Vec<Frame>)>,
        now: u64,
        reset: u64,
    ) {
        let packets: Vec<Packet> = packets
            .into_iter()
            .map(|(mono_time, frames)| Packet { mono_time, frames })
            .collect();
        parser.update(&packets).unwrap();
        parser.last_update = now;
        let batch = accepted(parser, NAME, "STUB_OFFSET", Some(8));
        curve.consume_stub_batch(&batch, reset, 0.);
    }

    fn on_path_8() -> CurveState {
        CurveState {
            path_index: Some(8),
            ..CurveState::default()
        }
    }

    fn starts(curve: &CurveState) -> Vec<(f64, u8)> {
        curve.junctions.iter().map(|j| (j.start, j.side)).collect()
    }

    #[test]
    fn burst_keeps_both_exits_before_empty_padding() {
        let (mut parser, mut packer) = parser();
        let mut curve = on_path_8();
        let frames = vec![
            exit(&mut packer, 200.),
            frame(&mut packer, 800., 8., 73., -16.875),
            frame(&mut packer, 8191., 63., 255., 0.),
        ];
        consume(
            &mut curve,
            &mut parser,
            vec![(1_000_000_000, frames)],
            1_000_000_000,
            0,
        );
        assert_eq!(starts(&curve), [(200., 2), (800., 1)]);
        assert_eq!(curve.exit_points.len(), 2);
        // An empty update must not reapply cached frames.
        consume(
            &mut curve,
            &mut parser,
            vec![(1_010_000_000, vec![])],
            1_010_000_000,
            0,
        );
        assert_eq!(starts(&curve), [(200., 2), (800., 1)]);
    }

    #[test]
    fn burst_filters_each_receipt_at_route_reset() {
        let (mut parser, mut packer) = parser();
        let mut curve = on_path_8();
        let packets = vec![
            (800_000_000, vec![exit(&mut packer, 200.)]),
            (1_000_000_000, vec![exit(&mut packer, 800.)]),
        ];
        consume(&mut curve, &mut parser, packets, 1_000_000_000, 900_000_000);
        assert_eq!(starts(&curve), [(800., 2)]);
    }

    #[test]
    fn burst_rejects_wrong_path_and_mpp_turns() {
        let (mut parser, mut packer) = parser();
        let mut curve = on_path_8();
        let frames = vec![
            exit(&mut packer, 200.),
            frame(&mut packer, 800., 9., 73., 16.875),
            frame(&mut packer, 900., 8., 169., 101.25),
        ];
        consume(
            &mut curve,
            &mut parser,
            vec![(1_000_000_000, frames)],
            1_000_000_000,
            0,
        );
        assert_eq!(starts(&curve), [(200., 2)]);
    }

    #[test]
    fn burst_does_not_use_expired_or_future_receipts() {
        let (mut parser, mut packer) = parser();
        let mut curve = on_path_8();
        let packets = vec![
            (1_000_000_000, vec![exit(&mut packer, 200.)]),
            (4_000_000_000, vec![exit(&mut packer, 800.)]),
        ];
        consume(&mut curve, &mut parser, packets, 3_500_000_000, 0);
        assert!(curve.junctions.is_empty());
    }

    #[test]
    fn old_receipt_in_the_same_update_is_expired() {
        let (mut parser, mut packer) = parser();
        let mut curve = on_path_8();
        let packets = vec![
            (1_000_000_000, vec![exit(&mut packer, 200.)]),
            (4_000_000_000, vec![exit(&mut packer, 800.)]),
        ];
        consume(&mut curve, &mut parser, packets, 4_000_000_000, 0);
        assert_eq!(starts(&curve), [(800., 2)]);
    }

    #[test]
    fn timestamp_ring_overflow_does_not_misalign_values() {
        let (mut parser, mut packer) = parser();
        let mut curve = on_path_8();
        let frames = (0..501).map(|_| exit(&mut packer, 200.)).collect();
        consume(
            &mut curve,
            &mut parser,
            vec![(1_000_000_000, frames)],
            1_000_000_000,
            0,
        );
        assert!(curve.junctions.is_empty());
    }

    #[test]
    fn wrong_bus_is_not_consumed() {
        let (mut parser, mut packer) = parser();
        let mut curve = on_path_8();
        let mut other = exit(&mut packer, 200.);
        other.bus = 1;
        consume(
            &mut curve,
            &mut parser,
            vec![(1_000_000_000, vec![other])],
            1_000_000_000,
            0,
        );
        assert!(curve.junctions.is_empty());
    }
}
