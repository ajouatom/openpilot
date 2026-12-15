//! Voice-assistant bridge: same-origin permission stores, services and HTTP
//! routes. Port of carrot `server/{features,services}/assistant_*.py`.
pub mod http;
pub mod permissions;
pub mod services;
mod speeds;
