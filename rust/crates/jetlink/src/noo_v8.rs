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
    plan: usize,
    action: usize,
    steer: usize,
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
        let weights = Weights::embedded().map_err(|_| Error::Contract("NOO v8 constants"))?;
        Ok(Some(Self {
            corrections: Corrections::load(&weights)
                .map_err(|_| Error::Contract("NOO v8 constants"))?,
            plan: spec.range("noo_plan")?[0],
            action: spec.range("noo_action")?[0],
            steer: spec.range("noo_steer")?[0],
        }))
    }
    pub fn reset(&mut self) {
        self.corrections.reset();
    }
    /// Corrects the row in place; returns Springbock's own action value and
    /// the width of the wide right turn.
    pub fn apply(&mut self, values: &mut [f32], turn: &Turn) -> Result<(f32, f32), Error> {
        let Some((row, networks)) = values.split_at_mut_checked(self.plan) else {
            return Err(Error::Contract("NOO v8 outputs"));
        };
        let stock = row[2062];
        let plan = &networks[..openpilot_parallax::noo::PLAN_FLOATS];
        let (action, steer) = (
            networks[self.action - self.plan],
            networks[self.steer - self.plan],
        );
        self.corrections
            .apply(row, plan, action, steer, turn.speed, &turn.route)
            .map_err(|_| Error::Contract("NOO v8 outputs"))?;
        Ok((stock, self.corrections.wide()))
    }
}
