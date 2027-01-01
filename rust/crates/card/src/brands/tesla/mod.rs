mod controller;
mod gestures;
pub mod lane_signals;
mod parameters;
mod runtime;
pub mod speed_limit;
pub mod speed_sync;
pub mod stalk;
pub mod state;
mod steering;
pub mod traffic_control;
pub mod turn_signals;
pub use parameters::{parameters, ParamsInput};
pub use runtime::{Setup, Tesla};

pub const FSD_14: u32 = 2;
pub const MISSING_DAS_SETTINGS: u32 = 4;
pub const HAS_VEHICLE_BUS: u32 = 8;
pub const AUTO_SPEED_LIMIT: u32 = 16;
pub const AUTO_TURN_SIGNALS: u32 = 32;
pub const CAN_TRAFFIC_STOP: u32 = 64;
/// carrot 9518ffdc: Model Y HW4 Gen2 body protocol (0x1E5 VehicleStatus, 0x399 DAS_status).
pub const HW4_GEN2: u32 = 128;
/// Gen2 with the vehicle-bus lighting (0x3F5) and seatbelt (0x40A) frames wired.
pub const HW4_GEN2_VEHICLE_BUS: u32 = 256;
/// RES/SET of the ring remote change the car's own set speed (`TeslaSpeedSync`).
pub const SPEED_SYNC: u32 = 512;
/// plannerd learns how much the car's display overstates the speed (`TeslaDashSpeed`).
pub const DASH_SPEED: u32 = 1024;
/// TeslaSafetyFlags.HW4_GEN2
pub const SAFETY_HW4_GEN2: u16 = 16;
/// TeslaSafetyFlags.SPEED_SYNC
pub const SAFETY_SPEED_SYNC: u16 = 32;

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error(transparent)]
    Can(#[from] openpilot_can::Error),
    #[error(transparent)]
    Schema(#[from] capnp::Error),
    #[error(transparent)]
    Enum(#[from] capnp::NotInSchema),
    #[error(transparent)]
    Baseline(#[from] crate::vehicle_params::Error),
    #[error(transparent)]
    Params(#[from] openpilot_params::Error),
    #[error(transparent)]
    Policy(#[from] openpilot_control_policy::Error),
    #[error(transparent)]
    Utf8(#[from] std::str::Utf8Error),
    #[error("Tesla numeric conversion")]
    Numeric,
    #[error("Tesla speed-wheel template must be an idle 0x3C2 mux-1 frame")]
    WheelTemplate,
    #[error("Tesla speed-wheel tick must be -1 or +1")]
    WheelTick,
}
