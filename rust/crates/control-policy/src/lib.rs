pub mod drive;
#[cfg(feature = "numerics")]
pub mod flux;
pub mod geometry;
pub mod identity;
pub mod lateral_readiness;
pub mod lead_entry;
pub mod math;
#[cfg(feature = "numerics")]
pub mod nano;
#[cfg(feature = "numerics")]
#[allow(unsafe_code)]
pub mod numerics;
pub mod numpy_exp;
pub mod over_line;
pub mod parallax;
pub mod pid;
pub mod similarity;
pub mod stopping;
pub mod vehicle;

/// `carState.logCarrot` from when the engine mode asks for the cruise that a brake
/// ended. The planner tells by it that the car, not the driver, switched it on.
pub const ENGINE_CRUISE_RETURNS: &str = "Cruise on (virtual gears)";

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("control policy: {0}")]
    Contract(&'static str),
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Json(#[from] serde_json::Error),
    #[cfg(feature = "numerics")]
    #[error(transparent)]
    Library(#[from] libloading::Error),
}
