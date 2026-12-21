//! carrot's Springbock NOO v8 on the comma: the phone runs the networks, and
//! the turn pass's plan, the wide right turn and the steering hold are put
//! into Springbock's row here (`openpilot_parallax::noo`), before anything
//! reads it.
use crate::{model_spec::ModelSpec, Error};
use openpilot_parallax::{
    math::Weights,
    noo::{Corrections, Route},
};

/// `parallax_vision`: four unused values, the early camera cells and the
/// summary (`Context::finish` counts from the end).
pub const VISION: usize =
    4 + openpilot_parallax::context::EARLY + openpilot_parallax::context::SUMMARY;

/// The car and the route at one frame.
#[derive(Clone, Copy, Debug, Default)]
pub struct Turn {
    pub speed: f64,
    pub route: Route,
}

/// The finished row of one frame, for Parallax and the steering read-out.
#[derive(Clone, Debug)]
pub struct Row {
    pub frame: u32,
    pub values: Vec<f32>,
    /// Springbock's own curvature output before the NOO's, and how wide the
    /// right turn was made (m).
    pub stock_action: f32,
    pub wide: f32,
}

pub struct NooV8 {
    corrections: Corrections,
    addons: bool,
    width: usize,
}
impl NooV8 {
    pub fn for_spec(spec: &ModelSpec) -> Result<Option<Self>, Error> {
        if !spec.noo_v8() {
            return Ok(None);
        }
        // The rows are read by position, so they must be Springbock's.
        for (name, start) in [
            ("lane_lines", 0),
            ("lane_lines_prob", 528),
            ("road_edges", 536),
            ("plan", 917),
            ("lead", 1907),
            ("action", 2062),
            ("hidden_state", 2066),
        ] {
            if spec.range(name)?[0] != start {
                return Err(Error::Contract("NOO v8 rows are not Springbock's"));
            }
        }
        let addons = spec.output_slices.contains_key("noo_lateral");
        let ranges = if addons {
            [
                ("noo_lateral", [22040, 22206]),
                ("noo_steer", [22206, 22207]),
                ("noo_curb", [22207, 22240]),
            ]
        } else {
            [
                ("noo_plan", [22040, 22535]),
                ("noo_action", [22535, 22539]),
                ("noo_steer", [22539, 22540]),
            ]
        };
        let width = ranges[2].1[1];
        for (name, expected) in ranges {
            if spec.range(name)? != expected || spec.output_count()? != width {
                return Err(Error::Contract("NOO v8 output layout"));
            }
        }
        let weights = Weights::embedded().map_err(|_| Error::Contract("NOO v8 constants"))?;
        Ok(Some(Self {
            corrections: Corrections::load(&weights)
                .map_err(|_| Error::Contract("NOO v8 constants"))?,
            addons,
            width,
        }))
    }
    pub fn reset(&mut self) {
        self.corrections.reset();
    }
    /// Corrects the row in place; returns Springbock's own action value and
    /// the width of the wide right turn.
    pub fn apply(&mut self, values: &mut [f32], turn: &Turn) -> Result<(f32, f32), Error> {
        if values.len() != self.width {
            self.reset();
            return Err(Error::Contract("NOO v8 outputs"));
        }
        let (row, networks) = values.split_at_mut(22040);
        let stock = row[2062];
        if self.addons {
            self.corrections.apply_addons(
                row,
                &networks[..166],
                networks[166],
                &networks[167..],
                turn.speed,
                &turn.route,
            )
        } else {
            self.corrections.apply(
                row,
                &networks[..495],
                networks[495],
                networks[499],
                turn.speed,
                &turn.route,
            )
        }
        .map_err(|_| Error::Contract("NOO v8 outputs"))?;
        Ok((stock, self.corrections.wide()))
    }
}
