use serde_json::Value;
use std::{f32::consts::TAU, fs::File, io::Read};

const DISPLAY_PATH: &str = "/dev/shm/carrot-indicator-display.json";
// The indicator publisher normally refreshes every 200 ms.
const DISPLAY_MAX_AGE: f64 = 0.45;
const DISPLAY_MAX_BYTES: usize = 1024;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Side {
    Left,
    Right,
}

#[derive(Debug, PartialEq, Eq)]
pub(crate) struct Hold<'a> {
    pub id: &'a str,
    pub side: Side,
}

pub(crate) fn read_display() -> Option<Value> {
    let mut bytes = Vec::new();
    File::open(DISPLAY_PATH)
        .ok()?
        .take(DISPLAY_MAX_BYTES as u64 + 1)
        .read_to_end(&mut bytes)
        .ok()?;
    if bytes.len() > DISPLAY_MAX_BYTES {
        return None;
    }
    serde_json::from_slice(&bytes).ok()
}

pub(crate) fn confirmed_hold(display: &Value, now: f64) -> Option<Hold<'_>> {
    let stamp = display.get("stamp")?.as_f64()?;
    if !(0. ..DISPLAY_MAX_AGE).contains(&(now - stamp))
        || display.get("version")?.as_u64()? != 1
        || display.get("state")?.as_str()? != "confirmed"
        || !matches!(display.get("origin")?.as_str()?, "turn" | "lane")
    {
        return None;
    }
    let id = display.get("atcHoldId")?.as_str()?;
    if id.is_empty() || id.len() > 100 {
        return None;
    }
    // Confirmation has already seen the matching physical lamp. Off is normal
    // between flashes, while an opposite lamp or hazards rule out the alert.
    let side = match (
        display.get("direction")?.as_str()?,
        display.get("lamp")?.as_str()?,
    ) {
        ("left", "left" | "off") => Side::Left,
        ("right", "right" | "off") => Side::Right,
        _ => return None,
    };
    Some(Hold { id, side })
}

pub(crate) fn samples() -> Vec<f32> {
    const RATE: usize = 48_000;
    const PULSE: usize = RATE * 90 / 1000;
    const GAP: usize = RATE * 70 / 1000;
    const FADE: usize = RATE * 6 / 1000;
    let pulse: Vec<_> = (0..PULSE)
        .map(|frame| {
            let ramp = frame.min(PULSE - 1 - frame).min(FADE) as f32 / FADE as f32;
            let envelope = (1. - (std::f32::consts::PI * ramp).cos()) * 0.5;
            let phase = TAU * 2_050. * frame as f32 / RATE as f32;
            envelope * (0.72 * phase.sin() + 0.14 * (phase * 2.).sin())
        })
        .collect();
    let mut samples = Vec::with_capacity(2 * PULSE + GAP);
    samples.extend_from_slice(&pulse);
    samples.resize(PULSE + GAP, 0.);
    samples.extend_from_slice(&pulse);
    samples
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn only_fresh_confirmed_atc_with_matching_or_off_lamp_is_accepted() {
        let display = json!({"version": 1, "stamp": 10., "state": "confirmed", "origin": "turn",
            "direction": "right", "lamp": "off", "atcHoldId": "turn:1"});
        assert_eq!(
            confirmed_hold(&display, 10.2),
            Some(Hold {
                id: "turn:1",
                side: Side::Right
            })
        );
        assert!(confirmed_hold(&display, 9.9).is_none());
        assert!(confirmed_hold(&display, 10.5).is_none());
        for (key, value) in [
            ("state", json!("prepare")),
            ("state", json!("request")),
            ("state", json!("ended")),
            ("origin", json!("manual")),
            ("origin", json!("tbt")),
            ("origin", json!("model_turn")),
            ("lamp", json!("left")),
            ("lamp", json!("both")),
            ("lamp", json!("unknown")),
            ("atcHoldId", Value::Null),
            ("atcHoldId", json!("")),
        ] {
            let mut rejected = display.clone();
            rejected[key] = value;
            assert!(confirmed_hold(&rejected, 10.2).is_none(), "{rejected}");
        }
        let mut lane = display;
        lane["origin"] = json!("lane");
        lane["direction"] = json!("left");
        lane["lamp"] = json!("left");
        assert_eq!(confirmed_hold(&lane, 10.2).unwrap().side, Side::Left);
        lane.as_object_mut().unwrap().remove("atcHoldId");
        assert!(confirmed_hold(&lane, 10.2).is_none());
    }

    #[test]
    fn clip_has_two_faded_pulses_with_a_silent_gap() {
        let clip = samples();
        let pulse = &clip[..4_320];
        assert_eq!(clip.len(), 12_000);
        assert_eq!(pulse[0], 0.);
        assert_eq!(pulse[4_319], 0.);
        assert_eq!(pulse, &clip[7_680..]);
        assert!(clip[4_320..7_680].iter().all(|&v| v == 0.));
        let peak = pulse.iter().map(|v| v.abs()).fold(0., f32::max);
        assert!((0.6..=0.86).contains(&peak));
    }
}
