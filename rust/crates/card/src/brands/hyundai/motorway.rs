//! carState.naviMotorway: a fresh stock HDA LinkClass 1, held for 3 s. Port of
//! joongyu01/carrot-wip-dev carstate `_update_motorway` (431b6b432).
//!
//! The road-class fallback for readers when carrotNavi cannot say (plannerd's
//! signal detection, the paddle stop, lane changes). carrot-wip has the
//! readers but never fills the field.
use super::{parser_inputs::Channel, state::State, state_fields::timestamp, Error};
use openpilot_cereal::car_capnp::car_state;

/// 11-08, 85 segments: the only LinkClass 1 run off a motorway lasted 1.4 s
/// (city -> IC ramp, limit 30).
const MOTORWAY_CONFIRM_FRAMES: u32 = 300;
/// The HDA message comes at about 5 Hz. A stale one must not keep city light
/// detection off.
const TIMEOUT_NANOS: u64 = 1_000_000_000;

#[derive(Default)]
pub struct Motorway {
    frames: u32,
}

impl Motorway {
    /// One 10 ms frame. `stamp`: when the HDA message last came (0 = never);
    /// `now`: the parser's last update; `link_class`: its LinkClass. Only 1
    /// counts: 2 and 3 are IC/JC ramps that end at lights.
    pub fn update(&mut self, stamp: u64, now: u64, link_class: Option<f64>) -> bool {
        let motorway = stamp > 0
            && now >= stamp
            && now - stamp <= TIMEOUT_NANOS
            && link_class.is_some_and(|value| value.trunc() == 1.);
        self.frames = if motorway {
            self.frames.saturating_add(1)
        } else {
            0
        };
        self.frames >= MOTORWAY_CONFIRM_FRAMES
    }
}

/// carState.naviMotorway from the stock 0x4A3 (0x364 on the PV5). The EV4
/// carries its HDA info on 0x364 too, but the Python reads 0x4A3 there, so it
/// never reports a motorway on that car; kept the same.
pub fn update(state: &mut State, mut ret: car_state::Builder<'_>) -> Result<(), Error> {
    let name = if state.navigation.wrapped {
        "CANFD_HDA_INFO_364"
    } else {
        "HDA_INFO_4A3"
    };
    let stamp = timestamp(state, Channel::Pt, name, None);
    let link_class = state
        .inputs
        .captured("hda_info_4a3")?
        .and_then(|data| data.get("LinkClass").copied());
    let motorway = state
        .motorway
        .update(stamp, state.inputs.pt.last_update, link_class);
    ret.set_navi_motorway(motorway);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    const S: u64 = 1_000_000_000;

    /// `test_hda_motorway_needs_fresh_link_class_1_for_3_s`
    #[test]
    fn needs_a_fresh_link_class_1_for_three_seconds() {
        for link_class in [1., 2.] {
            let mut motorway = Motorway::default();
            for _ in 0..MOTORWAY_CONFIRM_FRAMES - 1 {
                assert!(!motorway.update(S, S, Some(link_class)));
            }
            assert_eq!(motorway.update(S, S, Some(link_class)), link_class == 1.);
            // the message (about 5 Hz) stopped: the last LinkClass must not hold
            assert!(!motorway.update(S, 2 * S + 1, Some(link_class)));
            assert_eq!(motorway.frames, 0);
        }
    }

    #[test]
    fn never_without_the_message() {
        let mut motorway = Motorway::default();
        for _ in 0..2 * MOTORWAY_CONFIRM_FRAMES {
            assert!(!motorway.update(0, S, Some(1.)), "never received");
            assert!(!motorway.update(S, S, None), "not captured yet");
            assert!(
                !motorway.update(2 * S, S, Some(1.)),
                "stamp from the future"
            );
        }
    }
}
