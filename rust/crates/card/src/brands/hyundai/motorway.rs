//! carState.naviMotorway: port of joongyu01/carrot-wip-dev carstate
//! `_update_motorway`. The stock HDA road class is the fallback when the
//! navigation app cannot say (cruise `_paddle_highway`; in the Python branch
//! also the planner's signal detection, the desire helper and carrot_serv).
use super::{parser_inputs::Channel, state::State, state_fields::timestamp, Error};
use num_traits::ToPrimitive;
use openpilot_cereal::car_capnp::car_state;

/// 11-08, 85 segments: the only LinkClass 1 run off a motorway lasted 1.4 s
/// (city road to an IC ramp, limit 30).
const CONFIRM_FRAMES: u32 = 300;
/// 0x4A3 comes at about 5 Hz; a stale one must not keep city light
/// detection off.
const TIMEOUT_NS: u64 = 1_000_000_000;

fn fresh_link(stamp: u64, now: u64) -> bool {
    stamp > 0 && now >= stamp && now - stamp <= TIMEOUT_NS
}

/// The original motorway signal still means confirmed mainline only.
/// The signal planner separately handles a previously confirmed mainline
/// continuing over a junction.
fn fresh_motorway(link: f64, stamp: u64, now: u64) -> bool {
    fresh_link(stamp, now) && link.trunc() == 1.
}

fn map_limit(source: Option<f64>, value: Option<f64>, metric: bool) -> f32 {
    match (source, value) {
        (Some(1.), Some(v)) if v > 0. && v < 255. => {
            let kph = if metric { v } else { v * 1.609344 };
            kph.to_f32().unwrap_or(0.)
        }
        _ => 0.,
    }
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
    let hda = state.inputs.captured("hda_info_4a3")?;
    let signal = |name| hda.as_ref().and_then(|data| data.get(name).copied());
    let link = signal("LinkClass").unwrap_or(255.);
    // Keep the fresh link separate from speedLimit: camera / section events
    // can replace that value well before the car reaches the event.
    if !state.navigation.wrapped
        && !state.navigation.ev4
        && fresh_link(stamp, state.inputs.pt.last_update)
    {
        ret.set_vehicle_navi_link_class(link.to_u8().unwrap_or(255));
        ret.set_vehicle_navi_link_speed(map_limit(
            signal("MapSource"),
            signal("SPEED_LIMIT"),
            state.metric,
        ));
    }
    let motorway = fresh_motorway(link, stamp, state.inputs.pt.last_update);
    ret.set_navi_motorway(confirm(&mut state.motorway_frames, motorway));
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_fresh_map_limits_can_be_used_as_independent_road_evidence() {
        assert_eq!(map_limit(Some(1.), Some(100.), true), 100.);
        assert!((map_limit(Some(1.), Some(60.), false) - 96.56064).abs() < 0.001);
        for source in [None, Some(0.), Some(2.), Some(7.)] {
            assert_eq!(map_limit(source, Some(40.), true), 0.);
        }
        for limit in [None, Some(0.), Some(255.), Some(f64::NAN)] {
            assert_eq!(map_limit(Some(1.), limit, true), 0.);
        }
        assert!(!fresh_link(0, 10));
        assert!(!fresh_link(2, 1));
        assert!(!fresh_link(1, TIMEOUT_NS + 2));
    }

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
