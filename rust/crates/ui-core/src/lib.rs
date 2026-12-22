//! UI policy without device services, shared by the comma UI and the cluster
//! renderer (also on Android for the Jetlink app's phone HUD).
//!
//! The modules moved here unchanged from `openpilot-ui-application`
//! (`signal_display`, `lead_brake`, `params::numeric`,
//! `onroad::hud::presentation`) and the pure helpers below; the original
//! paths re-export them.
pub mod calibration_math;
pub mod cruise_display;
pub mod indicator_display;
pub mod lead_brake;
pub mod numeric;
pub mod presentation;
pub mod signal_display;
pub mod typed_text;

use num_traits::ToPrimitive;

/// `ui-framework` `text_layout::float`: f64 to f32, saturating to infinity.
#[must_use]
pub fn float(value: f64) -> f32 {
    value.to_f32().unwrap_or(if value.is_sign_negative() {
        f32::NEG_INFINITY
    } else {
        f32::INFINITY
    })
}
