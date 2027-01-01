//! `CcncFrontRadarSide`: draw the adjacent-lane cars that the front radar sees
//! (radarState leadLeft / leadRight) in the empty LF / RF slots of CCNC 0x162,
//! so an HDA1 cluster without corner radar shows side cars like stock HDA2.
//!
//! The owner's IONIQ 5 PE HDA1 camera sends 0x162 with only FF filled; LF, RF,
//! LR and RR stay 0 (rlog 00000ce3 segs 6 and 11). A slot that the stock
//! sender already fills (corner-radar cars) is never touched. LR / RR stay
//! empty: the front radar does not see beside or behind the car.
//!
//! 0x162 slot meaning, as read by the cluster replay decoder: DISTANCE is metres
//! ahead, LATERAL an unsigned offset (the slot gives the side), DETECT 3 a grey
//! car.

use super::{
    flags as f,
    parser_inputs::Channel,
    state::State,
    wire::{get, Values},
    Error,
};
use openpilot_cereal::{
    car_capnp::car_state::{self, GearShifter},
    log_capnp::radar_state,
};
use openpilot_control_policy::math::clip;

/// 0: off, 1: radar side leads, 2: fixed test cars (LF 15 m, RF 30 m).
pub type Mode = u8;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SideLead {
    pub d_rel: f64,
    /// Lateral offset from the planned path (radard `dPath`).
    pub d_path: f64,
    /// Absolute speed of the side car.
    pub v_lead: f64,
}

/// Distance window the slot is filled for.
pub const MIN_DISTANCE: f64 = 4.;
pub const MAX_DISTANCE: f64 = 60.;
/// radard splits left / centre / right at |dPath| 1.8 m; beyond 5 m it is
/// usually the second lane over or the road edge.
pub const MIN_LATERAL: f64 = 1.8;
pub const MAX_LATERAL: f64 = 5.;
/// A side object slower than this is taken for a parked car or roadside
/// clutter unless we are slow ourselves (a queue beside us in traffic).
pub const STATIONARY_SPEED: f64 = 2.;
pub const SLOW_EGO_SPEED: f64 = 5.;
/// A side object coming toward us (absolute speed below this) is oncoming
/// traffic in the opposite lane, not a car beside us: never drawn. radard
/// still reports it as leadLeft / leadRight for the lane-change guards (#632).
pub const ONCOMING_SPEED: f64 = -1.;
/// Counted in 0x162 frames (20 Hz): 0.15 s to show, 0.5 s held after a drop.
const SHOW_FRAMES: u32 = 3;
const HOLD_FRAMES: u32 = 10;
/// Grey car (1 / 2 are boxes, 4 a white car).
const GREY_CAR: f64 = 3.;
const TEST_CARS: [(f64, f64); 2] = [(15., 3.), (30., 3.5)];
const SLOTS: [&str; 2] = ["LF", "RF"];

#[must_use]
pub fn usable(lead: &SideLead, v_ego: f64) -> Option<(f64, f64)> {
    let lateral = lead.d_path.abs();
    let values_ok = [lead.d_rel, lead.d_path, lead.v_lead]
        .iter()
        .all(|value| value.is_finite());
    let moving = lead.v_lead.abs() >= STATIONARY_SPEED || v_ego < SLOW_EGO_SPEED;
    (values_ok
        && lead.v_lead >= ONCOMING_SPEED
        && (MIN_DISTANCE..=MAX_DISTANCE).contains(&lead.d_rel)
        && (MIN_LATERAL..=MAX_LATERAL).contains(&lateral)
        && moving)
        .then_some((lead.d_rel, lateral))
}

#[derive(Default)]
pub struct Slot {
    seen: u32,
    missing: u32,
    shown: Option<(f64, f64)>,
}

impl Slot {
    fn update(&mut self, sample: Option<(f64, f64)>) -> Option<(f64, f64)> {
        match sample {
            Some(value) => {
                self.seen = self.seen.saturating_add(1);
                self.missing = 0;
                if self.shown.is_some() || self.seen >= SHOW_FRAMES {
                    self.shown = Some(value);
                }
            }
            None => {
                self.seen = 0;
                self.missing = self.missing.saturating_add(1);
                if self.missing > HOLD_FRAMES {
                    self.shown = None;
                }
            }
        }
        self.shown
    }
}

#[derive(Default)]
pub struct SideRadar {
    slots: [Slot; 2],
}

impl SideRadar {
    /// Fill the empty LF / RF slots of one 0x162 frame.
    pub fn apply(
        &mut self,
        data: &mut Values,
        mode: Mode,
        sides: [Option<SideLead>; 2],
        v_ego: f64,
    ) -> Result<(), Error> {
        if mode == 0 {
            *self = Self::default();
            return Ok(());
        }
        for (index, slot) in SLOTS.iter().enumerate() {
            let target = if mode == 2 {
                Some(TEST_CARS[index])
            } else {
                let sample = sides[index].and_then(|lead| usable(&lead, v_ego));
                self.slots[index].update(sample)
            };
            let detect = format!("{slot}_DETECT");
            if get(data, &detect)? != 0. {
                continue;
            }
            let Some((distance, lateral)) = target else {
                continue;
            };
            data.insert(detect.as_str().into(), GREY_CAR);
            data.insert(
                format!("{slot}_DETECT_DISTANCE").as_str().into(),
                clip(distance, 0.1, 204.5),
            );
            data.insert(
                format!("{slot}_DETECT_LATERAL").as_str().into(),
                clip(lateral, 0., 12.7),
            );
        }
        Ok(())
    }
}

/// (distance, lateral offset) of the tracked side car for LF and RF.
pub type Corners = [Option<(f64, f64)>; 2];
/// The car of LF and RF over time, and its radar track id.
pub type CornerSlots = [(Slot, i32); 2];

/// radarState does not name the sensor of a lead. Its id tells a tracked corner radar
/// object (`radarcan` identity) only where no other provider can share the range.
const RADAR_SOURCES: u32 = f::ext::CORNER_235
    | f::ext::CORNER_180
    | f::ext::CORNER_430
    | f::ext::BOSCH_RADAR
    | f::ext::RADAR_GROUP3
    | f::ext::RADAR_GROUP4;
const CORNER_TRACK_IDS: std::ops::Range<i32> = 1000..1_000_000;
const RADAR_AGE_NS: u64 = 150_000_000;
const TEMPLATE_AGE_NS: u64 = 120_000_000;

/// One valid newest frame: an old packet behind a newer one, or two of the same time,
/// is ambiguous. A CRC failure never refreshes the time.
fn fresh_template(state: &State, name: &str, address: u32, now: u64) -> bool {
    let inputs = &state.inputs;
    inputs.message_fresh(Channel::Cam, name, 32, now, TEMPLATE_AGE_NS)
        && inputs.cam.states.get(&address).is_some_and(|message| {
            let stamp = message.timestamps.back().copied().unwrap_or(0);
            !message.ignore_checksum
                && !message.ignore_counter
                && inputs.cam.last_update >= stamp
                && message.timestamps.iter().all(|time| *time <= stamp)
                && message
                    .timestamps
                    .iter()
                    .filter(|time| **time == stamp)
                    .count()
                    == 1
        })
}

/// carrot `_cluster_corner_leads` (8f08b0551), display only: the cars the corner radar
/// tracks ahead in the next lanes, for a side that the stock sender leaves empty in both
/// 0x162 and 0x1EA. A missing frame is not an empty slot.
///
/// The lead flicks at the edge of the lane, where carrot draws it for 0.3 s (median of 36
/// recorded minutes). `slots` shows and holds it as `CcncFrontRadarSide` does.
pub fn corner_leads(
    state: &State,
    radar: Option<radar_state::Reader<'_>>,
    now: u64,
    slots: &mut CornerSlots,
) -> Result<Corners, Error> {
    // Any return before the end forgets the held cars.
    let mut held = std::mem::take(slots);
    let Some(radar) = radar else {
        return Ok([None; 2]);
    };
    let config = &state.config;
    let cs = state.out.get_root_as_reader::<car_state::Reader<'_>>()?;
    let errors = radar.get_radar_errors()?;
    let recent = |time: u64| time > 0 && now >= time && now - time <= RADAR_AGE_NS;
    if !config.longitudinal
        || config.flags & (f::HDA2 | f::CLUSTER_DIRECT_TX) != f::HDA2
        || config.ext_flags & RADAR_SOURCES != f::ext::CORNER_235
        || !cs.get_can_valid()
        || cs.get_gear_shifter()? != GearShifter::Drive
        || errors.get_can_error()
        || errors.get_radar_fault()
        || errors.get_wrong_config()
        || errors.get_radar_unavailable_temporary()
        || !recent(radar.get_car_state_mono_time())
        || !recent(radar.get_md_mono_time())
        || !fresh_template(state, "CCNC_0x162", 0x162, now)
        || !fresh_template(state, "ADRV_0x1ea", 0x1ea, now)
    {
        return Ok([None; 2]);
    }
    let (Some(ccnc), Some(adrv)) = (
        state.inputs.captured("ccnc_0x162")?,
        state.inputs.captured("adrv_0x1ea")?,
    ) else {
        return Ok([None; 2]);
    };
    let center = radar.get_lead_one()?;
    let mut corners = [None; 2];
    for (index, (sign, lead)) in [(1., radar.get_lead_left()?), (-1., radar.get_lead_right()?)]
        .into_iter()
        .enumerate()
    {
        let d_rel = f64::from(lead.get_d_rel());
        let lateral = sign * f64::from(lead.get_y_rel());
        let id = lead.get_radar_track_id();
        let eligible = lead.get_status()
            && lead.get_radar()
            && CORNER_TRACK_IDS.contains(&id)
            && d_rel > 5.
            && d_rel <= 60.
            && (2. ..=5.).contains(&lateral)
            && (1.8..3.5).contains(&(sign * f64::from(lead.get_d_path())))
            && lead.get_v_lead().is_finite()
            && lead.get_v_lead() > 2.
            && !(center.get_status() && center.get_radar_track_id() == id);
        let slot = &mut held[index];
        if eligible {
            slot.1 = id;
        } else if center.get_status() && center.get_radar_track_id() == slot.1 {
            // It cut in and is drawn as the lead car now.
            slot.0 = Slot::default();
        }
        let shown = slot.0.update(eligible.then_some((d_rel, lateral)));
        let mut empty = true;
        for data in [&ccnc, &adrv] {
            for suffix in ["", "_DISTANCE", "_LATERAL"] {
                empty &= get(data, &format!("{}_DETECT{suffix}", SLOTS[index]))? == 0.;
            }
        }
        if empty {
            corners[index] = shown;
        }
    }
    *slots = held;
    Ok(corners)
}

/// Draw them as a grey car: `detect` is 3 in 0x162, 1 in 0x1EA.
pub fn fill(data: &mut Values, corners: Corners, detect: f64) {
    for (slot, corner) in SLOTS.iter().zip(corners) {
        if let Some((distance, lateral)) = corner {
            data.insert(format!("{slot}_DETECT").into(), detect);
            data.insert(format!("{slot}_DETECT_DISTANCE").into(), distance);
            data.insert(format!("{slot}_DETECT_LATERAL").into(), lateral);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame() -> Values {
        let mut data = Values::new();
        for slot in ["LF", "RF"] {
            for suffix in ["DETECT", "DETECT_DISTANCE", "DETECT_LATERAL"] {
                data.insert(format!("{slot}_{suffix}").as_str().into(), 0.);
            }
        }
        data
    }

    fn lead(d_rel: f64, d_path: f64, v_lead: f64) -> Option<SideLead> {
        Some(SideLead {
            d_rel,
            d_path,
            v_lead,
        })
    }

    #[test]
    fn filter_drops_far_close_outer_and_parked() {
        assert_eq!(usable(&lead(20., 3., 15.).unwrap(), 15.), Some((20., 3.)));
        assert_eq!(
            usable(&lead(20., -3.2, 15.).unwrap(), 15.),
            Some((20., 3.2))
        );
        assert!(usable(&lead(3., 3., 15.).unwrap(), 15.).is_none());
        assert!(usable(&lead(89.7, 3., 15.).unwrap(), 15.).is_none());
        assert!(usable(&lead(20., 11.1, 15.).unwrap(), 15.).is_none());
        assert!(usable(&lead(20., 1.0, 15.).unwrap(), 15.).is_none());
        // Parked car while we drive; a stopped queue while we crawl.
        assert!(usable(&lead(20., 3., 0.).unwrap(), 15.).is_none());
        assert!(usable(&lead(20., 3., 0.).unwrap(), 1.).is_some());
        assert!(usable(&lead(f64::NAN, 3., 10.).unwrap(), 15.).is_none());
    }

    #[test]
    fn oncoming_traffic_is_not_drawn_as_a_side_car() {
        // Oncoming at -15 m/s used to pass the |v| >= 2 "moving" test.
        assert!(usable(&lead(20., 3., -15.).unwrap(), 15.).is_none());
        assert!(usable(&lead(20., 3., -1.01).unwrap(), 1.).is_none());
        // Radar noise around a stopped queue stays visible while we crawl.
        for speed in [-1., -0.5] {
            assert!(usable(&lead(20., 3., speed).unwrap(), 1.).is_some());
        }
    }

    #[test]
    fn shows_after_three_frames_and_holds_half_a_second() {
        let mut radar = SideRadar::default();
        let mut data = frame();
        for _ in 0..2 {
            radar
                .apply(&mut data, 1, [lead(20., 3., 15.), None], 15.)
                .unwrap();
            assert_eq!(data["LF_DETECT"], 0.);
        }
        radar
            .apply(&mut data, 1, [lead(20., 3., 15.), None], 15.)
            .unwrap();
        assert_eq!(data["LF_DETECT"], 3.);
        assert_eq!(data["LF_DETECT_DISTANCE"], 20.);
        assert_eq!(data["LF_DETECT_LATERAL"], 3.);
        assert_eq!(data["RF_DETECT"], 0.);
        for _ in 0..10 {
            let mut data = frame();
            radar.apply(&mut data, 1, [None, None], 15.).unwrap();
            assert_eq!(data["LF_DETECT"], 3.);
        }
        let mut data = frame();
        radar.apply(&mut data, 1, [None, None], 15.).unwrap();
        assert_eq!(data["LF_DETECT"], 0.);
    }

    #[test]
    fn stock_slot_wins_and_off_leaves_frame_alone() {
        let mut radar = SideRadar::default();
        let mut data = frame();
        data.insert("RF_DETECT".into(), 3.);
        data.insert("RF_DETECT_DISTANCE".into(), 7.);
        radar.apply(&mut data, 2, [None, None], 15.).unwrap();
        assert_eq!(data["LF_DETECT"], 3.);
        assert_eq!(data["LF_DETECT_DISTANCE"], 15.);
        assert_eq!(data["RF_DETECT_DISTANCE"], 7.);

        let mut data = frame();
        let before = data.clone();
        for _ in 0..5 {
            radar
                .apply(&mut data, 0, [lead(20., 3., 15.); 2], 15.)
                .unwrap();
        }
        assert_eq!(data, before);
    }
}
