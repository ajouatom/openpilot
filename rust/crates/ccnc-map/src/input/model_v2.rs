//! The lane lines of a `modelV2` `log.Event` message read from its bytes.
//!
//! As for liveTracks (`live_tracks.rs`), the positions read are constants here; `tests/test_ccnc_core_model_v2.py`
//! and card's start (`hyundaicanfd_ccnc_points.model_schema_mismatch`) compare them with the schema pycapnp loads.
//! A message this does not read exactly as pycapnp would gives None, and the map reads the Cap'n Proto objects.

use super::live_tracks::{data_bytes, Message, Struct, EVENT_DISCRIMINANT_OFFSET};

/// `Event`: the modelV2 member of the union.
pub const EVENT_MODEL_V2: u16 = 73;
pub const EVENT_MODEL_V2_POINTER: usize = 0;
/// `ModelDataV2` pointer indices.
pub const POSITION_POINTER: usize = 0; // XYZTData
const META_POINTER: usize = 8; // ModelDataV2.MetaData
const LANE_CHANGE_STATE_OFFSET: usize = 9 * 2; // LaneChangeState enum (UInt16)
const LANE_CHANGE_DIR_OFFSET: usize = 10 * 2; // LaneChangeDirection enum (UInt16)
const DESIRE_OFFSET: usize = 11 * 2; // Desire enum (UInt16)
const DESIRE_STATE_POINTER: usize = 1; // List(Float32) in MetaData
const ROAD_EDGE_STDS_POINTER: usize = 10; // List(Float32)
pub const LANE_LINES_POINTER: usize = 4; // List(XYZTData)
pub const LANE_LINE_PROBS_POINTER: usize = 5; // List(Float32)
pub const ROAD_EDGES_POINTER: usize = 6; // List(XYZTData)
/// `XYZTData` pointer indices, all List(Float32).
pub const XYZT_X_POINTER: usize = 0;
pub const XYZT_Y_POINTER: usize = 1;
pub const XYZT_Y_STD_POINTER: usize = 5;

/// Floats and list elements read from one message at most: overlapping pointers could otherwise make a small message
/// read as a huge one (messaging reads without a traversal limit; this gives None instead).
const READ_LIMIT: usize = 1 << 24;

pub struct Line {
    pub x: Vec<f32>,
    pub y: Vec<f32>,
}

pub struct Model {
    pub lane_lines: Vec<Line>,
    pub lane_line_probs: Vec<f32>,
    pub road_edges: Vec<Line>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ModelMeta {
    pub lane_change_state: u16,
    pub lane_change_dir: u16,
    pub desire: u16,
    pub desire_state: [f32; 7],
}

impl ModelMeta {
    pub fn desire_turn_prob(&self) -> [f32; 2] {
        [self.desire_state[1], self.desire_state[2]]
    }

    pub fn desire_lc_prob(&self) -> [f32; 2] {
        [self.desire_state[3], self.desire_state[4]]
    }

    pub fn is_turn_desire(&self) -> bool {
        self.desire == 1 || self.desire == 2
    }
}

/// Read `modelV2.meta` (laneChangeState, laneChangeDirection, desire, desireState).
pub fn parse_meta(bytes: &[u8]) -> Option<ModelMeta> {
    let message = Message::new(bytes)?;
    let model = model_root(&message)?;
    let meta = message.struct_pointer(&model, META_POINTER)?;
    let lane_change_state = u16::from_le_bytes(data_bytes(meta.data, LANE_CHANGE_STATE_OFFSET));
    let lane_change_dir = u16::from_le_bytes(data_bytes(meta.data, LANE_CHANGE_DIR_OFFSET));
    let desire = u16::from_le_bytes(data_bytes(meta.data, DESIRE_OFFSET));
    let mut desire_state = [0.0_f32; 7];
    if let Some(list) = message.f32_list(&meta, DESIRE_STATE_POINTER) {
        for (dst, &src) in desire_state.iter_mut().zip(list.iter()) {
            *dst = if src.is_finite() { src } else { 0.0 };
        }
    }
    Some(ModelMeta {
        lane_change_state,
        lane_change_dir,
        desire,
        desire_state,
    })
}

fn model_root<'a>(message: &Message<'a>) -> Option<Struct<'a>> {
    let event = message.read_struct(0, 0)?;
    if u16::from_le_bytes(data_bytes(event.data, EVENT_DISCRIMINANT_OFFSET * 2)) != EVENT_MODEL_V2 {
        return None;
    }
    message.struct_pointer(&event, EVENT_MODEL_V2_POINTER)
}

/// laneLines, laneLineProbs and roadEdges of a modelV2 Event message, or None where this does not read them exactly
/// as pycapnp.
pub fn parse(bytes: &[u8]) -> Option<Model> {
    let message = Message::new(bytes)?;
    let model = model_root(&message)?;
    let mut read = 0usize;
    let mut lines = |index: usize| -> Option<Vec<Line>> {
        let elements = message.struct_elements(&model, index)?;
        read += elements.len();
        let mut out = Vec::with_capacity(elements.len());
        for e in &elements {
            let line = Line {
                x: message.f32_list(e, XYZT_X_POINTER)?,
                y: message.f32_list(e, XYZT_Y_POINTER)?,
            };
            read += line.x.len() + line.y.len();
            if read > READ_LIMIT {
                return None;
            }
            out.push(line);
        }
        Some(out)
    };
    let lane_lines = lines(LANE_LINES_POINTER)?;
    let road_edges = lines(ROAD_EDGES_POINTER)?;
    let lane_line_probs = message.f32_list(&model, LANE_LINE_PROBS_POINTER)?;
    Some(Model {
        lane_lines,
        lane_line_probs,
        road_edges,
    })
}

/// position x, y and yStd of a modelV2 Event message as f64, or None where this does not read them exactly as pycapnp.
pub fn parse_path(bytes: &[u8]) -> Option<((Vec<f64>, Vec<f64>), Vec<f64>)> {
    let message = Message::new(bytes)?;
    let model = model_root(&message)?;
    let position = message.struct_pointer(&model, POSITION_POINTER)?;
    let read = |index| {
        Some(
            message
                .f32_list(&position, index)?
                .into_iter()
                .map(f64::from)
                .collect(),
        )
    };
    Some((
        (read(XYZT_X_POINTER)?, read(XYZT_Y_POINTER)?),
        read(XYZT_Y_STD_POINTER)?,
    ))
}

/// Lane changes and unusable model paths both disable a steady road reference.
pub(crate) fn road_path_state(bytes: &[u8]) -> Option<(bool, [f32; 2])> {
    let message = Message::new(bytes)?;
    let model = model_root(&message)?;
    let changing = message
        .struct_pointer(&model, META_POINTER)
        .is_none_or(|meta| {
            u16::from_le_bytes(data_bytes(meta.data, LANE_CHANGE_STATE_OFFSET)) != 0
        });
    let position = message.struct_pointer(&model, POSITION_POINTER)?;
    let xs = message.f32_list(&position, XYZT_X_POINTER)?;
    let ys = message.f32_list(&position, XYZT_Y_POINTER)?;
    if xs.len() != ys.len()
        || xs.len() < 2
        || xs.iter().chain(&ys).any(|v| !v.is_finite())
        || xs.windows(2).any(|p| p[0] >= p[1])
    {
        return None;
    }
    // #191's curvature fit starts at 5 m when its span reaches 10 m.
    if *xs.last()? >= 15. && xs[0] > 5. {
        return None;
    }
    let edges = message
        .f32_list(&model, ROAD_EDGE_STDS_POINTER)
        .unwrap_or_default();
    Some((
        changing,
        [0, 1].map(|i| edges.get(i).copied().unwrap_or(f32::INFINITY)),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_cereal::log_capnp::{event, LaneChangeState};

    #[test]
    fn only_a_usable_model_path_can_supply_a_steady_road_reference() {
        for (xs, state, expected) in [
            ([0., 40.], LaneChangeState::Off, Some(false)),
            ([0., 40.], LaneChangeState::LaneChangeStarting, Some(true)),
            ([6., 40.], LaneChangeState::Off, None),
            ([6., 12.], LaneChangeState::Off, Some(false)),
            ([3., 3.], LaneChangeState::Off, None),
            ([0., f32::NAN], LaneChangeState::Off, None),
        ] {
            let mut message = capnp::message::Builder::new_default();
            let mut model = message.init_root::<event::Builder>().init_model_v2();
            model.reborrow().init_meta().set_lane_change_state(state);
            let mut position = model.init_position();
            let mut x = position.reborrow().init_x(2);
            for (i, value) in xs.into_iter().enumerate() {
                x.set(i as u32, value);
            }
            position.init_y(2);
            let bytes = capnp::serialize::write_message_to_words(&message);
            assert_eq!(
                road_path_state(&bytes).map(|(changing, _)| changing),
                expected
            );
        }
    }
}
