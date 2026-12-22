//! BLE ELM327 OBD dongle -> cereal obdData, ported from selfdrive/carrot/obd (joongyu01/carrot-wip-dev).
//! Display and logging only: no control path reads obdData.
pub mod decode;
pub mod diag;
pub mod diag_decode;
pub mod elm327;
pub mod link;
pub mod obdd;
pub mod queue;
pub mod rest;
pub mod wire;

#[cfg(test)]
mod fake;
#[cfg(test)]
mod fixtures;
#[cfg(test)]
mod parity;
