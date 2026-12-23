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
        if let Some(scene) = super::scene::of(model)? {
            super::scene::apply(self, scene)?;
        }
        self.acceleration = model.get_acceleration()?.get_x()?.iter().collect();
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::onroad::model_renderer::scene;
    use openpilot_cereal::log_capnp::model_data_v2::parallax_scene;

    const X: [f32; 5] = [0., 10., 20., 40., 80.];

    fn common() -> Common {
        Common {
            model_frame: -1,
            params_frame: -1,
            longitudinal: false,
            experimental: false,
            path_height: 1.22,
            path: ModelPoints::default(),
            lanes: Default::default(),
            roads: Default::default(),
            probabilities: Vec::new(),
            deviations: Vec::new(),
            acceleration: Vec::new(),
            projection: Projection::default(),
            transform_dirty: true,
        }
    }
    fn line(mut out: x_y_z_t_data::Builder<'_>, y: f32) {
        out.set_x(&[-1., 0., 5., 30., 80., 100.][..]).unwrap();
        out.set_y(&[y; 6][..]).unwrap();
        out.set_z(&[1.25; 6][..]).unwrap();
    }
    /// Lateral offsets are the point's flat index, so every line differs.
    fn draw(head: &str, change: impl FnOnce(parallax_scene::Builder<'_>)) -> (Common, f64) {
        let mut message = capnp::message::Builder::new_default();
        let mut model = message.init_root::<model_data_v2::Builder<'_>>();
        {
            let mut lanes = model.reborrow().init_lane_lines(4);
            for i in 0..4 {
                line(lanes.reborrow().get(i), -9.);
            }
            let mut roads = model.reborrow().init_road_edges(2);
            for i in 0..2 {
                line(roads.reborrow().get(i), -9.);
            }
            model.set_lane_line_probs(&[0.1; 4][..]).unwrap();
            model.set_road_edge_stds(&[0.7; 2][..]).unwrap();
            let mut lead = model.reborrow().init_leads_v3(1).get(0);
            lead.set_prob(0.9);
            lead.set_x(&[51.52][..]).unwrap();
        }
        model.set_parallax_head(head);
        let mut scene = model.reborrow().init_parallax_scene();
        let y: Vec<f32> = (0..30u8).map(f32::from).collect();
        scene.set_x(&X[..]).unwrap();
        scene.set_lane_lines_y(&y[..20]).unwrap();
        scene.set_road_edges_y(&y[20..]).unwrap();
        scene
            .set_lane_line_probs(&[0.2, 0.3, 0.4, 0.5][..])
            .unwrap();
        scene.set_road_edge_stds(&y[..10]).unwrap();
        {
            let mut lead = scene.reborrow().init_leads(1).get(0);
            lead.set_prob(0.8);
            lead.set_x(&[21.52][..]).unwrap();
        }
        change(scene);
        let mut out = common();
        out.raw(model.reborrow().into_reader()).unwrap();
        let distance = scene::vision_distance(model.into_reader()).unwrap();
        (out, distance)
    }
    fn stock(common: &Common) -> bool {
        let lines = common.lanes.iter().chain(&common.roads);
        lines.flat_map(|line| &line.raw).all(|p| p.0[1] == -9.)
            && common.probabilities == [0.1; 4]
            && common.deviations == [0.7; 2]
    }

    #[test]
    fn a_parallax_scene_moves_the_visible_points_and_keeps_depth_and_height() {
        for head in ["V4.0.7", "V4.2.6", openpilot_jetlink::parallax::HEAD] {
            let (out, distance) = draw(head, |_| {});
            let mut base = 0.;
            for line in out.lanes.iter().chain(&out.roads) {
                let ys = [-9., base, base + 0.5, base + 2.5, base + 4., -9.];
                let xs = [-1., 0., 5., 30., 80., 100.];
                for (point, (x, y)) in line.raw.iter().zip(xs.into_iter().zip(ys)) {
                    assert_eq!(point.0, [x, y, 1.25]);
                }
                base += 5.;
            }
            assert_eq!(out.probabilities, [0.2, 0.3, 0.4, 0.5]);
            assert_eq!(out.deviations, [0., 5.]);
            assert!((distance - 20.).abs() < 1e-5);
        }
    }

    #[test]
    fn stock_frames_and_unusable_scenes_keep_the_camera_model() {
        for head in ["", "V4.1.3", "V9.9.9"] {
            let (out, distance) = draw(head, |_| {});
            assert!(stock(&out), "{head}");
            assert!((distance - 50.).abs() < 1e-5);
        }
        type Change = fn(parallax_scene::Builder<'_>);
        let broken: &[Change] = &[
            |mut s| s.set_x(&X[..4]).unwrap(),
            |mut s| s.set_x(&[0., 10., 10., 40., 80.][..]).unwrap(),
            |mut s| s.set_x(&[0., 20., 10., 40., 80.][..]).unwrap(),
            |mut s| s.set_x(&[0., 10., 20., 40., f32::NAN][..]).unwrap(),
            |mut s| s.set_lane_lines_y(&[0.; 19][..]).unwrap(),
            |mut s| s.set_road_edges_y(&[0.; 11][..]).unwrap(),
            |mut s| s.set_road_edges_y(&[f32::INFINITY; 10][..]).unwrap(),
            |mut s| s.set_lane_line_probs(&[0.; 3][..]).unwrap(),
            |mut s| s.set_lane_line_probs(&[f32::NAN; 4][..]).unwrap(),
            |mut s| s.set_road_edge_stds(&[0.; 2][..]).unwrap(),
        ];
        for (n, change) in broken.iter().enumerate() {
            assert!(stock(&draw("V4.2.6", *change).0), "case {n}");
        }
    }

    #[test]
    fn the_vision_lead_falls_back_only_without_scene_leads() {
        let (_, distance) = draw("V4.2.6", |scene| {
            scene.init_leads(0);
        });
        assert!((distance - 50.).abs() < 1e-5);
        for change in [
            |scene: parallax_scene::Builder<'_>| scene.init_leads(1).get(0).set_prob(0.5),
            |scene: parallax_scene::Builder<'_>| scene.init_leads(1).get(0).set_prob(0.9),
        ] {
            assert_eq!(draw("V4.2.6", change).1, 0.);
        }
    }
}
