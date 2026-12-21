use super::{input::Input, points::ModelPoint, projection::Projection};
use crate::{context::Context, params::Read, Error};
use openpilot_cereal::log_capnp::{model_data_v2, x_y_z_t_data};
use openpilot_ui_framework::geometry::{Point, Rect};
use serde::Serialize;

#[derive(Default, Serialize)]
pub struct ModelPoints {
    pub raw: Vec<ModelPoint>,
    pub projected: Vec<Point>,
}
#[derive(Serialize)]
pub struct Common {
    #[serde(skip)]
    pub model_frame: i64,
    #[serde(skip)]
    params_frame: i64,
    pub longitudinal: bool,
    pub experimental: bool,
    pub path_height: f64,
    pub path: ModelPoints,
    pub lanes: [ModelPoints; 4],
    pub roads: [ModelPoints; 2],
    pub probabilities: Vec<f32>,
    pub deviations: Vec<f32>,
    pub acceleration: Vec<f32>,
    pub projection: Projection,
    pub transform_dirty: bool,
}
impl Common {
    pub fn new(context: &Context) -> Result<Self, Error> {
        let longitudinal =
            if let Some(bytes) = context.params.bytes("CarParams")?.filter(|b| !b.is_empty()) {
                crate::state::CarConfig::decode(&bytes)?.openpilot_longitudinal_control
            } else {
                false
            };
        Ok(Self {
            model_frame: -1,
            params_frame: -1,
            longitudinal,
            experimental: false,
            path_height: 1.22,
            path: ModelPoints::default(),
            lanes: std::array::from_fn(|_| ModelPoints::default()),
            roads: std::array::from_fn(|_| ModelPoints::default()),
            probabilities: vec![0.; 4],
            deviations: vec![0.; 2],
            acceleration: Vec::new(),
            projection: Projection::default(),
            transform_dirty: true,
        })
    }
    pub fn header(&mut self, input: &Input<'_>, rect: Rect) -> Result<(), Error> {
        self.projection.clip = Rect {
            x: rect.x - 500.,
            y: rect.y - 500.,
            width: rect.width + 1000.,
            height: rect.height + 1000.,
        };
        self.experimental = input.selfdrive.get_experimental_mode();
        let height = input.calibration.get_height()?;
        self.path_height = if height.is_empty() {
            1.22
        } else {
            f64::from(height.get(0))
        };
        let params_frame = input.messages.topic("carParams")?.receive_frame;
        if self.params_frame != params_frame {
            self.params_frame = params_frame;
            self.longitudinal = input.params.get_openpilot_longitudinal_control();
        }
        Ok(())
    }
    pub fn raw(&mut self, model: model_data_v2::Reader<'_>) -> Result<(), Error> {
        self.path.raw = read_points(model.get_position()?)?;
        for (index, line) in model.get_lane_lines()?.iter().enumerate() {
            self.lanes
                .get_mut(index)
                .ok_or(Error::Contract("more than four model lanes"))?
                .raw = read_points(line)?;
        }
        for (index, line) in model.get_road_edges()?.iter().enumerate() {
            self.roads
                .get_mut(index)
                .ok_or(Error::Contract("more than two model road edges"))?
                .raw = read_points(line)?;
        }
        self.probabilities = model.get_lane_line_probs()?.iter().collect();
        self.deviations = model.get_road_edge_stds()?.iter().collect();
        let px = model.get_parallax()?;
        if px.has_scene() {
            self.apply_scene(px.get_scene()?)?;
        }
        self.acceleration = model.get_acceleration()?.get_x()?.iter().collect();
        Ok(())
    }
    // Preserve the camera's depth samples and heights. Outside the five
    // anchors (or with an incomplete scene) keep the original geometry.
    fn apply_scene(&mut self, scene: model_data_v2::parallax_scene::Reader) -> Result<(), Error> {
        let x: Vec<_> = scene.get_x()?.iter().collect();
        let lines = scene.get_lane_lines_y()?;
        let edges = scene.get_road_edges_y()?;
        let y: Vec<_> = lines.iter().chain(edges.iter()).collect();
        let probs: Vec<_> = scene.get_lane_line_probs()?.iter().collect();
        let std: Vec<_> = scene.get_road_edge_stds()?.iter().collect();
        if x.len() != 5
            || lines.len() != 20
            || edges.len() != 10
            || probs.len() != 4
            || std.len() != 10
            || x.windows(2).any(|v| v[0] >= v[1])
            || !x
                .iter()
                .chain(&y)
                .chain(&probs)
                .chain(&std)
                .all(|v| v.is_finite())
            || self
                .lanes
                .iter()
                .chain(&self.roads)
                .any(|line| line.raw.is_empty())
        {
            return Ok(());
        }
        for (line, ys) in self
            .lanes
            .iter_mut()
            .chain(&mut self.roads)
            .zip(y.chunks_exact(5))
        {
            for ModelPoint([depth, lateral, _]) in &mut line.raw {
                if (x[0]..=x[4]).contains(depth) {
                    let i = x.partition_point(|a| *a < *depth).max(1);
                    let f = (*depth - x[i - 1]) / (x[i] - x[i - 1]);
                    *lateral = ys[i - 1] + f * (ys[i] - ys[i - 1]);
                }
            }
        }
        self.probabilities = probs;
        self.deviations = vec![std[0], std[5]];
        Ok(())
    }
    pub fn probability(&self, index: usize) -> Result<f32, Error> {
        self.probabilities
            .get(index)
            .copied()
            .ok_or(Error::Contract("missing lane probability"))
    }
    pub fn deviation(&self, index: usize) -> Result<f32, Error> {
        self.deviations
            .get(index)
            .copied()
            .ok_or(Error::Contract("missing road deviation"))
    }
}
pub fn read_points(line: x_y_z_t_data::Reader<'_>) -> Result<Vec<ModelPoint>, Error> {
    let (xs, ys, zs) = (line.get_x()?, line.get_y()?, line.get_z()?);
    if xs.len() != ys.len() || xs.len() != zs.len() {
        return Err(Error::Contract("model XYZ dimensions"));
    }
    Ok((0..xs.len())
        .map(|i| ModelPoint([xs.get(i), ys.get(i), zs.get(i)]))
        .collect())
}
