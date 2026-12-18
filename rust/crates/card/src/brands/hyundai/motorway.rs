//! carState.naviMotorway: port of joongyu01/carrot-wip-dev carstate
//! `_update_motorway`. The stock HDA road class is the fallback when the
//! navigation app cannot say (cruise `_paddle_highway`; in the Python branch
//! also the planner's signal detection, the desire helper and carrot_serv).
use super::{parser_inputs::Channel, state::State, state_fields::timestamp, Error};
use openpilot_cereal::car_capnp::car_state;

/// 11-08, 85 segments: the only LinkClass 1 run off a motorway lasted 1.4 s
/// (city road to an IC ramp, limit 30).
const CONFIRM_FRAMES: u32 = 300;
/// 0x4A3 comes at about 5 Hz; a stale one must not keep city light
/// detection off.
const TIMEOUT_NS: u64 = 1_000_000_000;

/// A fresh 0x4A3 says LinkClass 1 (2 and 3 are IC/JC ramps, which end at
/// lights). `stamp` and `now`: its last frame and the parser's last update,
/// in CAN nanoseconds.
fn fresh_motorway(link: f64, stamp: u64, now: u64) -> bool {
    stamp > 0 && now >= stamp && now - stamp <= TIMEOUT_NS && link.trunc() == 1.
}

/// One 10 ms frame; returns naviMotorway.
fn confirm(frames: &mut u32, motorway: bool) -> bool {
    *frames = if motorway {
        frames.saturating_add(1)
    } else {
        0
    };
    *frames >= CONFIRM_FRAMES
}

pub fn update(state: &mut State, mut ret: car_state::Builder<'_>) -> Result<(), Error> {
    // As the source: the wrapped (PV5) message or 0x4A3. EV4 caches 0x364
    // but its time is not read here, so EV4 never confirms a motorway.
    let name = if state.navigation.wrapped {
        "CANFD_HDA_INFO_364"
    } else {
        "HDA_INFO_4A3"
    };
    let stamp = timestamp(state, Channel::Pt, name, None);
    let link = state
        .inputs
        .captured("hda_info_4a3")?
        .and_then(|data| data.get("LinkClass").copied())
        .unwrap_or(0.);
    let motorway = fresh_motorway(link, stamp, state.inputs.pt.last_update);
    ret.set_navi_motorway(confirm(&mut state.motorway_frames, motorway));
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// test_signal_road_policy.py
    /// `test_hda_motorway_needs_fresh_link_class_1_for_3_s`.
    #[test]
    fn a_motorway_needs_a_fresh_link_class_1_for_three_seconds() {
        for link in [1., 2.] {
            let (mut frames, stamp) = (0, 1_000_000_000);
            for _ in 0..CONFIRM_FRAMES - 1 {
                assert!(!confirm(&mut frames, fresh_motorway(link, stamp, stamp)));
            }
            assert_eq!(
                confirm(&mut frames, fresh_motorway(link, stamp, stamp)),
                link == 1.
            );
            // 0x4A3 stopped: the last LinkClass must not hold.
            let late = stamp + TIMEOUT_NS + 1;
            assert!(!confirm(&mut frames, fresh_motorway(link, stamp, late)));
            assert_eq!(frames, 0);
        }
        assert!(!fresh_motorway(1., 0, 5), "0x4A3 never received");
        assert!(fresh_motorway(1., 5, 5 + TIMEOUT_NS));
    }
}
