//! Jetlink v2 wire contract for upstream Jetson Parallax V4.2.25 + Springbock NOO v8
//! (`third_party/jetlink/jetlink/parallax_wire.py`).
use crate::{model_spec::ModelSpec, Error};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use sha2::{Digest, Sha256};

pub const STANDARD_CAPABILITY: &str = "carrot_parallax_v4225_bsd";
pub const NOO_CAPABILITY: &str = "carrot_springbock_noo_v8_px4225_bsd";
pub const MODEL_SHA: &str = "74830595ed4276e9b897b3a38bb214f93fa58e684e1d1ccd3ee47241813e8be9";
pub const SPEC_SHA: &str = "50f643820370cb61799f1c871b71ee3753ba517cc5e00a5813b1065a84cd2900";
pub const HEAD_NAME: &str = "V4.2.25";

pub const BASE_SCALARS: usize = 12;
pub const HEADER: usize = 10;
pub const SIDE_OFFSET: usize = HEADER + 1;
pub const SIDE_FLOATS: usize = 80 * 80;
pub const SIDE_BYTES: usize = 2 * 80 * 80;
pub const MEL_OFFSET: usize = SIDE_OFFSET + SIDE_FLOATS;
pub const MEL_STEPS: usize = 16;
pub const MEL_BINS: usize = 128;
pub const MEL_FLOATS: usize = MEL_STEPS * MEL_BINS;
pub const MASK_OFFSET: usize = MEL_OFFSET + MEL_FLOATS;
pub const MASK_FLOATS: usize = MEL_STEPS;
pub const MOTION: usize = MASK_OFFSET + MASK_FLOATS;

pub const SPEED_OFFSET: usize = MOTION;
pub const ROUTE_OFFSET: usize = SPEED_OFFSET + 1;
pub const COMMAND_OFFSET: usize = ROUTE_OFFSET + 4;
pub const COMMAND_FLOATS: usize = crate::model_spec::NAVIGATION_FLOATS;
/// Float tail sent before the optional raw 256x256 uint8 map (`PIXELS.start`).
pub const COMPACT_NOO_FLOATS: usize = COMMAND_OFFSET + COMMAND_FLOATS;

pub const PREFIX: usize = 2066;
pub const ACTION_END: usize = PREFIX + 4;
pub const SCENE_SIZE: usize = 5 + 20 + 20 + 4 + 10 + 10 + 3 + 72;
pub const REPLY: usize = ACTION_END + SCENE_SIZE;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Mode {
    Standard,
    NooV8,
}

impl Mode {
    #[must_use]
    pub const fn capability(self) -> &'static str {
        match self {
            Self::Standard => STANDARD_CAPABILITY,
            Self::NooV8 => NOO_CAPABILITY,
        }
    }

    #[must_use]
    pub const fn wire_floats(self) -> usize {
        match self {
            Self::Standard => MOTION,
            Self::NooV8 => COMPACT_NOO_FLOATS,
        }
    }

    #[must_use]
    pub const fn ipc_packed_floats(self) -> usize {
        BASE_SCALARS + self.wire_floats()
    }

    #[must_use]
    pub const fn is_noo_v8(self) -> bool {
        matches!(self, Self::NooV8)
    }
}

/// One frame's vehicle motion header for Jetson Parallax.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotionSample {
    pub mode: u8,
    pub speed: f32,
    pub curvature: f32,
    pub left_blinker: bool,
    pub right_blinker: bool,
    pub left_blindspot: bool,
    pub right_blindspot: bool,
    pub frame_id: u32,
    pub eof: u64,
}

/// Decoded Jetson Parallax action from `reply[PREFIX..ACTION_END]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HostAction {
    pub actual_mode: u8,
    pub acceleration: f32,
    pub curvature: f32,
    pub should_stop: bool,
}

/// Decoded display-only Parallax scene from `reply[ACTION_END..REPLY]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HostScene {
    pub x: [f32; 5],
    pub lane_y: [f32; 20],
    pub lane_std: [f32; 20],
    pub lane_prob: [f32; 4],
    pub edge_y: [f32; 10],
    pub edge_std: [f32; 10],
    pub lead_prob: [f32; 3],
    pub lead: [f32; 72],
}

fn write_canonical(value: &Value, out: &mut String) -> Result<(), Error> {
    match value {
        Value::Null => out.push_str("null"),
        Value::Bool(v) => out.push_str(if *v { "true" } else { "false" }),
        Value::Number(n) => out.push_str(&n.to_string()),
        Value::String(s) => out.push_str(&serde_json::to_string(s)?),
        Value::Array(items) => {
            out.push('[');
            for (index, item) in items.iter().enumerate() {
                if index > 0 {
                    out.push(',');
                }
                write_canonical(item, out)?;
            }
            out.push(']');
        }
        Value::Object(map) => {
            let mut keys: Vec<&str> = map.keys().map(String::as_str).collect();
            keys.sort_unstable();
            out.push('{');
            for (index, key) in keys.into_iter().enumerate() {
                if index > 0 {
                    out.push(',');
                }
                out.push_str(&serde_json::to_string(key)?);
                out.push(':');
                write_canonical(&map[key], out)?;
            }
            out.push('}');
        }
    }
    Ok(())
}

/// Canonical JSON hash matching Python `jetlink.output_projection.canonical(spec.to_dict())`.
pub fn spec_sha256(spec: &ModelSpec) -> Result<String, Error> {
    let mut slices = serde_json::Map::new();
    for name in spec.output_slices.keys() {
        let [start, stop] = spec.range(name)?;
        slices.insert(name.clone(), serde_json::json!([start, stop]));
    }
    let dict = serde_json::json!({
        "sha256": spec.sha256,
        "nbytes": spec.nbytes,
        "frame_skip": spec.frame_skip,
        "checkpoint": spec.checkpoint,
        "input_shapes": spec.input_shapes,
        "output_shapes": spec.output_shapes,
        "output_slices": Value::Object(slices),
    });
    let mut canonical = String::new();
    write_canonical(&dict, &mut canonical)?;
    Ok(format!("{:x}", Sha256::digest(canonical.as_bytes())))
}

pub fn validate_spec(spec: &ModelSpec) -> Result<(), Error> {
    if spec.sha256 != MODEL_SHA || spec_sha256(spec)? != SPEC_SHA {
        return Err(Error::Contract(
            "Parallax requires the pinned graph and tensor contract",
        ));
    }
    Ok(())
}

/// Encodes `parallax_wire.py::{motion, add_sensors}` into `dest[..MOTION]`.
pub fn encode_motion(
    dest: &mut [f32],
    sample: &MotionSample,
    strips: Option<&[u8]>,
    audio: Option<(&[[f32; MEL_BINS]; MEL_STEPS], &[bool; MEL_STEPS])>,
) -> Result<(), Error> {
    if dest.len() < MOTION {
        return Err(Error::Contract("Parallax motion buffer too small"));
    }
    if sample.mode > 2 || !sample.speed.is_finite() || !sample.curvature.is_finite() {
        return Err(Error::Contract("invalid Parallax motion sample"));
    }
    dest[..MOTION].fill(0.0);
    let signals = u32::from(sample.left_blinker)
        + 2 * u32::from(sample.right_blinker)
        + 4 * u32::from(sample.left_blindspot)
        + 8 * u32::from(sample.right_blindspot);
    dest[0] = f32::from(sample.mode);
    dest[1] = sample.speed;
    dest[2] = sample.curvature;
    dest[3] = signals as f32;
    dest[4] = (sample.frame_id >> 16) as f32;
    dest[5] = (sample.frame_id & 0xffff) as f32;
    dest[6] = ((sample.eof >> 48) & 0xffff) as f32;
    dest[7] = ((sample.eof >> 32) & 0xffff) as f32;
    dest[8] = ((sample.eof >> 16) & 0xffff) as f32;
    dest[9] = (sample.eof & 0xffff) as f32;

    if let Some(strips) = strips {
        if strips.len() != SIDE_BYTES {
            return Err(Error::Contract("invalid Parallax side view"));
        }
        for (slot, pair) in dest[SIDE_OFFSET..SIDE_OFFSET + SIDE_FLOATS]
            .iter_mut()
            .zip(strips.chunks_exact(2))
        {
            *slot = f32::from(u16::from_le_bytes([pair[0], pair[1]]));
        }
        dest[HEADER] = 1.0;
    }

    if let Some((mel, valid)) = audio {
        for (step, (&ok, row)) in valid.iter().zip(mel.iter()).enumerate() {
            let offset = MEL_OFFSET + step * MEL_BINS;
            if ok {
                if !row.iter().all(|v| v.is_finite()) {
                    return Err(Error::Contract("non-finite Parallax audio"));
                }
                dest[offset..offset + MEL_BINS].copy_from_slice(row);
                dest[MASK_OFFSET + step] = 1.0;
            }
        }
    }
    Ok(())
}

/// Encodes `noo_v8.py::Navigation::pack` (minus raw pixels, attached on USB by jetlinkd)
/// into `dest[SPEED_OFFSET..COMPACT_NOO_FLOATS]`.
pub fn encode_noo(
    dest: &mut [f32],
    speed: Option<f32>,
    route_id: u64,
    command: &[f32; COMMAND_FLOATS],
) -> Result<(), Error> {
    if dest.len() < COMPACT_NOO_FLOATS {
        return Err(Error::Contract("Parallax NOO buffer too small"));
    }
    dest[SPEED_OFFSET..COMPACT_NOO_FLOATS].fill(0.0);
    let Some(speed) = speed else {
        return Ok(());
    };
    if !speed.is_finite() || speed < 0.0 || !command.iter().all(|v| v.is_finite()) {
        return Err(Error::Contract("invalid Parallax NOO input"));
    }
    dest[SPEED_OFFSET] = speed;
    dest[COMMAND_OFFSET..COMMAND_OFFSET + COMMAND_FLOATS].copy_from_slice(command);
    if route_id != 0 {
        dest[ROUTE_OFFSET] = ((route_id >> 48) & 0xffff) as f32;
        dest[ROUTE_OFFSET + 1] = ((route_id >> 32) & 0xffff) as f32;
        dest[ROUTE_OFFSET + 2] = ((route_id >> 16) & 0xffff) as f32;
        dest[ROUTE_OFFSET + 3] = (route_id & 0xffff) as f32;
    }
    Ok(())
}

/// Decodes the 64-bit route id from an IPC packed buffer (`12 + COMPACT_NOO_FLOATS` floats).
pub fn decode_route_id(packed: &[f32]) -> Result<u64, Error> {
    if packed.len() != Mode::NooV8.ipc_packed_floats() {
        return Err(Error::Contract("invalid NOO packed length"));
    }
    let start = BASE_SCALARS + ROUTE_OFFSET;
    let mut route = 0u64;
    for &limb in &packed[start..start + 4] {
        if !limb.is_finite() || !(0.0..=65535.0).contains(&limb) || limb.fract() != 0.0 {
            return Err(Error::Contract("invalid NOO route limb"));
        }
        route = (route << 16) | (limb as u64);
    }
    Ok(route)
}

/// Decodes Jetson Parallax action and display-only scene from a `REPLY`-float buffer.
pub fn parse_reply(reply: &[f32]) -> Result<(Option<HostAction>, Option<HostScene>), Error> {
    if reply.len() != REPLY || !reply.iter().all(|v| v.is_finite()) {
        return Err(Error::Contract("invalid Jetson Parallax reply"));
    }
    let actual_raw = reply[PREFIX];
    let accel = reply[PREFIX + 1];
    let curvature = reply[PREFIX + 2];
    let stop_raw = reply[PREFIX + 3];
    if actual_raw == 0.0 {
        return Ok((None, None));
    }
    let actual_mode = if actual_raw == 1.0 {
        1
    } else if actual_raw == 2.0 {
        2
    } else {
        return Ok((None, None));
    };
    if !(-3.5..=2.0).contains(&accel)
        || (stop_raw != 0.0 && stop_raw != 1.0)
        || (actual_mode == 1 && curvature != 0.0)
    {
        return Ok((None, None));
    }
    let action = HostAction {
        actual_mode,
        acceleration: accel,
        curvature,
        should_stop: stop_raw == 1.0,
    };
    let scene = parse_scene(&reply[ACTION_END..REPLY]);
    Ok((Some(action), scene))
}

fn parse_scene(values: &[f32]) -> Option<HostScene> {
    if values.len() != SCENE_SIZE || !values.iter().all(|v| v.is_finite()) {
        return None;
    }
    let mut at = 0;
    let mut take = |len: usize| -> &[f32] {
        let slice = &values[at..at + len];
        at += len;
        slice
    };
    let x: [f32; 5] = take(5).try_into().ok()?;
    let lane_y: [f32; 20] = take(20).try_into().ok()?;
    let lane_std: [f32; 20] = take(20).try_into().ok()?;
    let lane_prob: [f32; 4] = take(4).try_into().ok()?;
    let edge_y: [f32; 10] = take(10).try_into().ok()?;
    let edge_std: [f32; 10] = take(10).try_into().ok()?;
    let lead_prob: [f32; 3] = take(3).try_into().ok()?;
    let lead: [f32; 72] = take(72).try_into().ok()?;

    if x.windows(2).any(|pair| pair[0] >= pair[1])
        || lane_prob.iter().any(|v| !(0.0..=1.0).contains(v))
        || lead_prob.iter().any(|v| !(0.0..=1.0).contains(v))
        || lane_std.iter().any(|v| *v < 0.0)
        || edge_std.iter().any(|v| *v < 0.0)
    {
        return None;
    }
    Some(HostScene {
        x,
        lane_y,
        lane_std,
        lane_prob,
        edge_y,
        edge_std,
        lead_prob,
        lead,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn embedded_parallax_spec_matches_upstream_canonical_sha256() {
        let spec = ModelSpec::parse(include_bytes!("../data/parallax.json")).unwrap();
        assert_eq!(spec.sha256, MODEL_SHA);
        assert_eq!(spec_sha256(&spec).unwrap(), SPEC_SHA);
        validate_spec(&spec).unwrap();
    }

    #[test]
    fn motion_noo_and_reply_round_trip_match_upstream_offsets() {
        assert_eq!(MOTION, 8475);
        assert_eq!(COMPACT_NOO_FLOATS, 8527);
        assert_eq!(SCENE_SIZE, 144);
        assert_eq!(REPLY, 2214);

        let mut packed = vec![0.0f32; Mode::NooV8.ipc_packed_floats()];
        let sample = MotionSample {
            mode: 2,
            speed: 12.5,
            curvature: -0.004,
            left_blinker: true,
            right_blinker: false,
            left_blindspot: true,
            right_blindspot: true,
            frame_id: 0x0003_0405,
            eof: 0x1122_3344_5566_7788,
        };
        let mut strips = vec![0u8; SIDE_BYTES];
        strips[0] = 0x34;
        strips[1] = 0x12;
        strips[SIDE_BYTES - 2] = 0xef;
        strips[SIDE_BYTES - 1] = 0xcd;
        let mut mel = [[0.0f32; MEL_BINS]; MEL_STEPS];
        mel[0][0] = 1.5;
        mel[1][0] = 9.0; // masked out
        let mut valid = [false; MEL_STEPS];
        valid[0] = true;
        encode_motion(
            &mut packed[BASE_SCALARS..],
            &sample,
            Some(&strips),
            Some((&mel, &valid)),
        )
        .unwrap();

        let wire = &packed[BASE_SCALARS..];
        assert_eq!(wire[0], 2.0);
        assert_eq!(wire[1], 12.5);
        assert_eq!(wire[2], -0.004);
        assert_eq!(wire[3], 13.0); // 1 + 4 + 8
        assert_eq!(wire[4], 3.0);
        assert_eq!(wire[5], 0x0405 as f32);
        assert_eq!(wire[6], 0x1122 as f32);
        assert_eq!(wire[7], 0x3344 as f32);
        assert_eq!(wire[8], 0x5566 as f32);
        assert_eq!(wire[9], 0x7788 as f32);
        assert_eq!(wire[HEADER], 1.0);
        assert_eq!(wire[SIDE_OFFSET], 0x1234 as f32);
        assert_eq!(wire[SIDE_OFFSET + SIDE_FLOATS - 1], 0xcdef as f32);
        assert_eq!(wire[MEL_OFFSET], 1.5);
        assert_eq!(wire[MEL_OFFSET + MEL_BINS], 0.0);
        assert_eq!(wire[MASK_OFFSET], 1.0);
        assert_eq!(wire[MASK_OFFSET + 1], 0.0);

        let mut command = [0.0f32; COMMAND_FLOATS];
        command[10] = 1.0;
        command[46] = 0.5;
        let route_id = 0x0102_0304_0506_0708u64;
        encode_noo(&mut packed[BASE_SCALARS..], Some(12.5), route_id, &command).unwrap();
        assert_eq!(decode_route_id(&packed).unwrap(), route_id);
        assert_eq!(packed[BASE_SCALARS + SPEED_OFFSET], 12.5);
        assert_eq!(packed[BASE_SCALARS + COMMAND_OFFSET + 10], 1.0);
        assert_eq!(packed[BASE_SCALARS + COMMAND_OFFSET + 46], 0.5);

        let mut reply = vec![0.0f32; REPLY];
        reply[PREFIX] = 2.0;
        reply[PREFIX + 1] = -0.8;
        reply[PREFIX + 2] = 0.012;
        reply[PREFIX + 3] = 0.0;
        reply[ACTION_END..ACTION_END + 5].copy_from_slice(&[0.0, 6.75, 18.75, 36.75, 60.75]);
        reply[ACTION_END + 45..ACTION_END + 49].copy_from_slice(&[0.9, 0.8, 0.7, 0.6]);
        let (action, scene) = parse_reply(&reply).unwrap();
        let action = action.unwrap();
        assert_eq!(action.actual_mode, 2);
        assert_eq!(action.acceleration, -0.8);
        assert_eq!(action.curvature, 0.012);
        assert!(!action.should_stop);
        let scene = scene.unwrap();
        assert_eq!(scene.x, [0.0, 6.75, 18.75, 36.75, 60.75]);
        assert_eq!(scene.lane_prob, [0.9, 0.8, 0.7, 0.6]);
    }
}
