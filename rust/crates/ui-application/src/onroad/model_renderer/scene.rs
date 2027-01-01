//! carrot `ui/parallax_scene.py`: optional V4 geometry, only for drawing.
//! Keeps the camera model's depth samples and heights.
use super::{common::Common, math::interp};
use crate::Error;
use openpilot_cereal::log_capnp::model_data_v2::{self, parallax_scene};

const HEADS: [&[u8]; 19] = [
    b"V4.0.7", b"V4.1.0", b"V4.1.1", b"V4.1.2", b"V4.2.0", b"V4.2.1", b"V4.2.2", b"V4.2.5",
    b"V4.2.6", b"V4.2.7", b"V4.2.8", b"V4.2.9", b"V4.2.10", b"V4.2.11", b"V4.2.12", b"V4.2.13",
    b"V4.2.14", b"V4.4.6", b"V4.4.7",
];

/// The scene of a known Parallax head. Stock frames have an empty name.
pub fn of(
    model: model_data_v2::Reader<'_>,
) -> Result<Option<parallax_scene::Reader<'_>>, capnp::Error> {
    if HEADS.contains(&model.get_parallax_head()?.as_bytes()) {
        model.get_parallax_scene().map(Some)
    } else {
        Ok(None)
    }
}

/// Distance to the first vision lead (m), or 0. The scene's leads come first.
pub fn vision_distance(model: model_data_v2::Reader<'_>) -> Result<f64, Error> {
    let scene = of(model)?.map(|scene| scene.get_leads()).transpose()?;
    let (probability, xs) = match scene.filter(|leads| !leads.is_empty()) {
        Some(leads) => (leads.get(0).get_prob(), leads.get(0).get_x()?),
        None => {
            let leads = model.get_leads_v3()?;
            if leads.is_empty() {
                return Ok(0.);
            }
            (leads.get(0).get_prob(), leads.get(0).get_x()?)
        }
    };
    Ok(if probability > 0.5 && !xs.is_empty() {
        f64::from(xs.get(0)) - 1.52
    } else {
        0.
    })
}

pub fn apply(common: &mut Common, scene: parallax_scene::Reader<'_>) -> Result<(), Error> {
    let floats = |list: capnp::primitive_list::Reader<'_, f32>| list.iter().collect::<Vec<_>>();
    let x = floats(scene.get_x()?);
    let lanes = floats(scene.get_lane_lines_y()?);
    let roads = floats(scene.get_road_edges_y()?);
    let probabilities = floats(scene.get_lane_line_probs()?);
    let deviations = floats(scene.get_road_edge_stds()?);
    if (x.len(), lanes.len(), roads.len()) != (5, 20, 10)
        || (probabilities.len(), deviations.len()) != (4, 10)
        || [&x, &lanes, &roads, &probabilities, &deviations]
            .into_iter()
            .flatten()
            .any(|value| !value.is_finite())
        || x.windows(2).any(|pair| pair[0] >= pair[1])
        || common
            .lanes
            .iter()
            .chain(&common.roads)
            .any(|line| line.raw.is_empty())
    {
        return Ok(());
    }
    let wide = |values: &[f32]| values.iter().copied().map(f64::from).collect::<Vec<_>>();
    let x = wide(&x);
    let lines = common.lanes.iter_mut().chain(&mut common.roads);
    for (line, lateral) in lines.zip(lanes.chunks(5).chain(roads.chunks(5))) {
        let lateral = wide(lateral);
        for point in &mut line.raw {
            let ahead = f64::from(point.0[0]);
            if (x[0]..=x[4]).contains(&ahead) {
                point.0[1] = interp(ahead, &x, &lateral)? as f32;
            }
        }
    }
    common.probabilities = probabilities;
    common.deviations = vec![deviations[0], deviations[5]];
    Ok(())
}
