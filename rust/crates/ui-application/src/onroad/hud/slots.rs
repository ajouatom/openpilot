//! The speed panel's right-hand curve slot, the same on the C3 and C4 HUDs
//! (carrot hud_renderer.py `_draw_set_speed` / `_draw_carrot_speed_panel`).
use crate::paint::color;

/// Stock-navigation lavender (`VEHICLE_NAVI_LAVENDER`).
pub const LAVENDER: u32 = color(199, 125, 255, 230);

/// A number with its label above it.
pub struct Slot {
    pub value: String,
    pub label: String,
    pub color: u32,
}

/// Curve-family reasons (stock-navi curve/ramp, vision vturn) always use the
/// curve slot, so the number does not hop between the reason slot and the
/// preview slot as the deciding source changes.
pub fn curve_family(label: &str) -> bool {
    matches!(label, "curve" | "ramp" | "vturn")
}

/// The stock-navigation curve/ramp preview
/// (`carrotMan.vehicleNaviCurveCurrentSpeed`, km/h; 0 and 250 mean none).
pub fn navi_curve(speed_kph: f32, ramp: bool, scale: f64) -> Option<Slot> {
    let speed = f64::from(speed_kph);
    (0.0 < speed && speed < 250.0).then(|| Slot {
        value: format!("{:.0}", speed * scale),
        label: if ramp { "ramp" } else { "curve" }.into(),
        color: LAVENDER,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn curve_slot_rules() {
        assert!(curve_family("curve") && curve_family("ramp") && curve_family("vturn"));
        assert!(!curve_family("cam") && !curve_family("eco"));
        assert!(navi_curve(0.0, false, 1.0).is_none());
        assert!(navi_curve(250.0, true, 1.0).is_none());
        let ramp = navi_curve(62.4, true, 1.0).expect("ramp preview");
        assert_eq!((ramp.value.as_str(), ramp.label.as_str()), ("62", "ramp"));
        assert_eq!(ramp.color, LAVENDER);
        let mph = navi_curve(100.0, false, 0.621371).expect("curve preview");
        assert_eq!((mph.value.as_str(), mph.label.as_str()), ("62", "curve"));
    }
}
