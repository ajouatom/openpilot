//! Parallax V4.2.25 (carrot-wip `openpilot/selfdrive/modeld/parallax`): a small
//! head on the camera features of Springbock that gives its own acceleration,
//! curvature and path from what it sees and remembers. And carrot's
//! "Springbock NOO v8" steps after the networks (`noo`).
pub mod audio;
pub mod cells;
pub mod context;
pub mod head;
pub mod lane;
pub mod math;
pub mod noo;
pub mod side;
pub use context::{Context, Forecast, Motion};
pub use math::Error;

pub const NAME: &str = "V4.2.25";
pub const MIN_ACCEL: f32 = -3.5;
pub const MAX_ACCEL: f32 = 2.;

/// The controls of one forecast (`ParallaxRunner._forecast`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Action {
    pub acceleration: f32,
    /// Positive to the right.
    pub curvature: f32,
    pub should_stop: bool,
}
impl Action {
    #[must_use]
    pub fn new(values: &[f32; 6], speed: f64) -> Self {
        let acceleration = values[0].clamp(MIN_ACCEL, MAX_ACCEL);
        // Walking pace steers from the curvature output, 5 m/s and up from
        // the yaw rate.
        let blend = ((5. - speed) / 2.).clamp(0., 1.);
        let from_yaw = f64::from(values[1]).to_radians() / speed.max(1.);
        let from_curvature = f64::from(values[2] / 2.).to_radians();
        Self {
            acceleration,
            curvature: (blend * from_curvature + (1. - blend) * from_yaw) as f32,
            should_stop: speed < 0.3 && acceleration < 0.1,
        }
    }
}
