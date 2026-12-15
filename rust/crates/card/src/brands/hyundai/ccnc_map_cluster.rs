//! The in-card CCNC display owns the model snapshot and rear handover state.

use super::{lead::Lead, wire::Values};
use ccnc_map::{
    input::map_events::CarState,
    mode0::{self, LocalDisplay, PositionMode},
    pipeline::STALE_NS,
    radar::lanes::GeometryInput,
    rear::{Number, Slot},
};
use openpilot_cereal::{
    car_capnp::car_state::{self, GearShifter},
    log_capnp::{event, model_data_v2, Desire, LaneChangeState},
};

const SLOT_FIELDS: [[&str; 3]; 5] = [
    ["FF_DISTANCE", "FF_LATERAL", "FF_DETECT"],
    ["LF_DETECT_DISTANCE", "LF_DETECT_LATERAL", "LF_DETECT"],
    ["RF_DETECT_DISTANCE", "RF_DETECT_LATERAL", "RF_DETECT"],
    ["LR_DETECT_DISTANCE", "LR_DETECT_LATERAL", "LR_DETECT"],
    ["RR_DETECT_DISTANCE", "RR_DETECT_LATERAL", "RR_DETECT"],
];

#[derive(Clone, Copy)]
pub struct Input<'a> {
    pub radar: mode0::Input<'a>,
    pub model: Option<(u64, model_data_v2::Reader<'a>)>,
}

impl<'a> Input<'a> {
    pub(super) fn from_card(
        display: &crate::core::ApplyInput<'a>,
        car: car_state::Reader<'_>,
        gear: GearShifter,
        lead: Option<&Lead>,
    ) -> Self {
        let now = display.monotonic_ns;
        let topic = |name, max_age| {
            display.subscribers?.topic(name).ok().filter(|topic| {
                topic.valid
                    && topic.alive
                    && now
                        .checked_sub(topic.log_mono_time)
                        .is_some_and(|age| age <= max_age)
            })
        };
        let blinkers = [car.get_left_blinker(), car.get_right_blinker()];
        let yaw = topic("livePose", STALE_NS).and_then(|topic| {
            let event::Which::LivePose(pose) = topic.event().ok()?.which().ok()? else {
                return None;
            };
            let rate = pose.ok()?.get_angular_velocity_device().ok()?;
            rate.get_valid().then(|| -f64::from(rate.get_z()))
        });
        Self {
            radar: mode0::Input {
                now,
                car: CarState {
                    speed: f64::from(car.get_v_ego()),
                    accel: f64::from(car.get_a_ego()),
                    reverse: gear == GearShifter::Reverse,
                    blinker: blinkers.into_iter().any(|active| active),
                    blinkers,
                    steering_pressed: car.get_steering_pressed(),
                    blind: [car.get_left_blindspot(), car.get_right_blindspot()],
                    can_valid: car.get_can_valid(),
                    standstill: car.get_standstill(),
                },
                tracks: topic("liveTracks", mode0::TRACKS_FRESH_NS)
                    .map(|topic| topic.raw_bytes())
                    .filter(|bytes| !bytes.is_empty()),
                motion: position_motion(yaw, lead),
            },
            model: topic("modelV2", STALE_NS)
                .map(|topic| topic.log_mono_time)
                .zip(display.model),
        }
    }
}

fn position_motion(yaw: Option<f64>, lead: Option<&Lead>) -> mode0::Motion {
    mode0::Motion {
        yaw: yaw.filter(|yaw| yaw.is_finite() && yaw.abs() <= 1.),
        lead: lead
            .filter(|lead| lead.status && lead.d_rel.is_finite() && lead.y_rel.is_finite())
            .map(|lead| (lead.d_rel, lead.y_rel)),
    }
}

#[derive(Default)]
pub(super) struct MapLink {
    local: LocalDisplay,
    model: Option<mode0::Model>,
}

impl MapLink {
    /// Draw the local 5-slot map. The caller can fall back to side leads
    /// during radar or model startup while the rear BSD overlay remains usable.
    pub(super) fn draw(&mut self, data: &mut Values, input: Input<'_>) -> bool {
        update_model(&mut self.model, input.radar.now, input.model);
        let ready = input.radar.tracks.is_some()
            && self.model.is_some()
            && input.radar.car.can_valid
            && !input.radar.car.reverse;
        let slots = draw_local(&mut self.local, input.radar, self.model.as_ref(), data);
        apply_local(data, slots);
        ready
    }
}

fn draw_local(
    renderer: &mut LocalDisplay,
    input: mode0::Input<'_>,
    model: Option<&mode0::Model>,
    stock: &Values,
) -> [Slot; 5] {
    renderer.draw(
        input,
        PositionMode::Precise,
        model,
        lane_positions(model),
        SLOT_FIELDS.map(|[distance, lateral, detect]| {
            let field = |name| stock.get(name).copied().map(Number::Float);
            Slot {
                distance: field(distance),
                lateral: field(lateral),
                detect: field(detect),
            }
        }),
    )
}

/// CCNC rear icons use the distances from ego to the two inside lane lines.
/// Use the model's near-field distances when plausible, with a neutral 3 m lane as fallback.
fn lane_positions(model: Option<&mode0::Model>) -> [f64; 2] {
    [1, 2].map(|index| {
        model
            .filter(|model| model.geometry.probs.get(index).is_some_and(|p| *p >= 0.3))
            .and_then(|model| model.geometry.lines.get(index))
            .and_then(|(_, y)| y.first())
            .map(|y| if index == 1 { -*y } else { *y })
            .filter(|y| y.is_finite() && (0. ..=4.5).contains(y))
            .unwrap_or(1.5)
    })
}

pub(super) fn update_model(
    current: &mut Option<mode0::Model>,
    now: u64,
    input: Option<(u64, model_data_v2::Reader<'_>)>,
) {
    if input.is_none() {
        *current = None;
    }
    let fresh = |stamp| now.checked_sub(stamp).is_some_and(|age| age <= STALE_NS);
    if let Some((stamp, data)) = input
        .filter(|(stamp, _)| fresh(*stamp) && current.as_ref().is_none_or(|old| *stamp > old.stamp))
    {
        if let Ok(model) = read_model(stamp, data) {
            *current = Some(model);
        }
    }
    if current.as_ref().is_some_and(|model| !fresh(model.stamp)) {
        *current = None;
    }
}

fn read_model(stamp: u64, data: model_data_v2::Reader<'_>) -> Result<mode0::Model, capnp::Error> {
    let geometry = GeometryInput {
        lines: data
            .get_lane_lines()?
            .iter()
            .take(4)
            .map(|line| {
                Ok((
                    line.get_x()?.iter().map(f64::from).collect(),
                    line.get_y()?.iter().map(f64::from).collect(),
                ))
            })
            .collect::<Result<_, capnp::Error>>()?,
        probs: data
            .get_lane_line_probs()?
            .iter()
            .take(4)
            .map(f64::from)
            .collect(),
        edges: data
            .get_road_edges()?
            .iter()
            .take(2)
            .map(|line| {
                Ok((
                    line.get_x()?.iter().map(f64::from).collect(),
                    line.get_y()?.iter().map(f64::from).collect(),
                ))
            })
            .collect::<Result<_, capnp::Error>>()?,
    };
    let meta = data.get_meta()?;
    let state = meta.get_lane_change_state().unwrap_or(LaneChangeState::Off);
    let path = data.get_position()?;
    let path_std = path.get_y_std()?.iter().map(f64::from).collect();
    let path = (
        path.get_x()?.iter().map(f64::from).collect(),
        path.get_y()?.iter().map(f64::from).collect(),
    );
    let mut leads = Vec::new();
    let mut first_lead = None;
    for (index, lead) in data.get_leads_v3()?.iter().enumerate() {
        let x = lead
            .get_x()?
            .iter()
            .next()
            .map(f64::from)
            .filter(|v| v.is_finite());
        let y = lead
            .get_y()?
            .iter()
            .next()
            .map(f64::from)
            .filter(|v| v.is_finite());
        if let Some((x, y)) = x.zip(y) {
            let v = lead
                .get_v()?
                .iter()
                .next()
                .map(f64::from)
                .filter(|v| v.is_finite());
            leads.push((x - 1.52, -y, v, f64::from(lead.get_prob())));
            if index == 0 && lead.get_prob() >= 0.5 {
                first_lead = Some((x - 1.52, -y));
            }
        }
    }
    Ok(mode0::Model {
        stamp,
        geometry,
        path,
        path_std,
        road_edge_stds: data
            .get_road_edge_stds()?
            .iter()
            .take(2)
            .map(f64::from)
            .collect(),
        first_lead,
        yaw: data
            .get_orientation_rate()?
            .get_z()?
            .iter()
            .next()
            .map_or(f64::NAN, |z| -f64::from(z)),
        lane_change_direction: match meta.get_desire() {
            Ok(Desire::LaneChangeLeft) => Some(0),
            Ok(Desire::LaneChangeRight) => Some(1),
            _ => None,
        },
        lane_change_active: matches!(
            state,
            LaneChangeState::LaneChangeStarting | LaneChangeState::LaneChangeFinishing
        ),
        lane_change_pending: state != LaneChangeState::Off,
        leads,
    })
}

fn vehicle_code(code: f64) -> f64 {
    match code {
        0. => 0.,
        2. | 4. | 6. | 8. | 10. | 12. | 14. => 4.,
        _ => 3.,
    }
}

fn apply_local(values: &mut Values, slots: [Slot; 5]) {
    for (index, ([distance, lateral, detect], slot)) in
        SLOT_FIELDS.into_iter().zip(slots).enumerate()
    {
        if index != 0 && values.get(detect).is_some_and(|code| *code != 0.) {
            continue; // An active OEM corner-radar slot takes precedence.
        }
        let (Some(x), Some(y), Some(code)) = (slot.distance, slot.lateral, slot.detect) else {
            continue;
        };
        let (x, y, code) = (x.value(), y.value(), code.value());
        if code == 0. || ![x, y, code].into_iter().all(f64::is_finite) {
            continue; // In particular, leave the existing radarState FF fallback intact.
        }
        let (x_max, y_min, y_max) = match index {
            0 => (204.7, -6.4, 6.3),
            1 | 2 => (204.7, 0., 12.7),
            _ => (25.5, 0., 12.7),
        };
        values.insert(distance.into(), x.clamp(0., x_max));
        values.insert(lateral.into(), y.clamp(y_min, y_max));
        values.insert(detect.into(), vehicle_code(code));
    }
}

pub(super) fn finalize_slots(data: &mut Values) {
    for [_, _, detect] in SLOT_FIELDS {
        if let Some(code) = data.get_mut(detect) {
            *code = vehicle_code(*code);
        }
    }
}

/// Absolute speed below which a left-side object is travelling against us.
/// Matches the ccnc-map tracker and `side_radar::ONCOMING_DROP_SPEED`.
const ONCOMING_SPEED: f64 = -0.9;
/// Hysteresis for leaving the oncoming state.
const ONCOMING_RELEASE_SPEED: f64 = 0.5;
/// `HudInput::frame` counts 100 Hz ticks.
const FRAME_S: f64 = 0.01;
/// A slot jump this large between two frames is a different object.
const SLOT_JUMP_M: f64 = 8.;
/// Smoothed oncoming evidence needed before the slot is hidden (20 Hz frames).
const ONCOMING_FRAMES: u8 = 4;
/// A slot may be empty this long (20 Hz frames) before its history is dropped.
const MISSING_FRAMES: u8 = 10;

#[derive(Clone, Copy, Default)]
struct SlotTrack {
    last: Option<(u32, f64)>,
    speed: f64,
    measured: bool,
    hits: u8,
    missing: u8,
    oncoming: bool,
}

/// With a yellow left boundary the left lane can be the opposing one. Hide a
/// left slot only when the object in it closes faster than we travel, i.e. it
/// moves against us. Same-direction cars on two or three lane roads, including
/// those beside a misread yellow line, stay on the display.
#[derive(Default)]
pub(super) struct LeftOncomingGuard {
    /// Left front (LF) and left rear (LR).
    tracks: [SlotTrack; 2],
}

impl LeftOncomingGuard {
    pub(super) fn apply(&mut self, data: &mut Values, frame: u32, v_ego: f64, left_yellow: bool) {
        for (track, (index, front)) in self.tracks.iter_mut().zip([(1, true), (3, false)]) {
            let [distance, lateral, detect] = SLOT_FIELDS[index];
            let present = data.get(detect).is_some_and(|code| *code != 0.);
            let x = data.get(distance).copied().filter(|x| x.is_finite());
            let Some(x) = x.filter(|_| present) else {
                track.missing = track.missing.saturating_add(1);
                if track.missing > MISSING_FRAMES {
                    *track = SlotTrack::default();
                }
                continue;
            };
            track.missing = 0;
            let dt = track
                .last
                .map(|(at, _)| f64::from(frame.wrapping_sub(at)) * FRAME_S);
            match (track.last, dt) {
                (Some((_, last_x)), Some(dt))
                    if dt > 0. && dt <= 0.25 && (x - last_x).abs() <= SLOT_JUMP_M =>
                {
                    let rate = (x - last_x) / dt;
                    let speed = if front { v_ego + rate } else { v_ego - rate };
                    track.speed = if track.measured {
                        0.5 * (track.speed + speed)
                    } else {
                        speed
                    };
                    track.measured = true;
                    if track.speed < ONCOMING_SPEED {
                        track.hits = track.hits.saturating_add(1);
                        track.oncoming |= track.hits >= ONCOMING_FRAMES;
                    } else {
                        track.hits = 0;
                        if track.speed > ONCOMING_RELEASE_SPEED {
                            track.oncoming = false;
                        }
                    }
                }
                _ => *track = SlotTrack::default(),
            }
            track.last = Some((frame, x));
            if left_yellow && track.oncoming {
                data.insert(distance.into(), 0.);
                data.insert(lateral.into(), 0.);
                data.insert(detect.into(), 0.);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn slot(x: f64, y: f64, code: i64) -> Slot {
        Slot {
            distance: Some(Number::Float(x)),
            lateral: Some(Number::Float(y)),
            detect: Some(Number::Integer(code)),
        }
    }

    #[test]
    fn bsd_can_draw_both_rear_car_slots_without_live_tracks() {
        let mut link = MapLink::default();
        let mut data = Values::new();
        link.draw(
            &mut data,
            Input {
                radar: mode0::Input {
                    now: 1_000_000_000,
                    car: CarState {
                        speed: 8.,
                        can_valid: true,
                        blind: [true; 2],
                        ..Default::default()
                    },
                    tracks: None,
                    motion: position_motion(Some(0.), None),
                },
                model: None,
            },
        );
        assert_eq!(data["LR_DETECT"], 4.);
        assert_eq!(data["RR_DETECT"], 4.);
    }

    #[test]
    fn only_car_icons_escape_and_left_slots_are_kept() {
        let mut data = Values::new();
        data.insert("RF_DETECT".into(), 11.);
        data.insert("RF_DETECT_DISTANCE".into(), 19.);
        data.insert("FF_DETECT".into(), 8.);
        apply_local(
            &mut data,
            [
                slot(0., 0., 0),
                slot(12., 3., 1),
                slot(24., 3., 2),
                slot(5., 3., 6),
                slot(6., -2., 12),
            ],
        );
        finalize_slots(&mut data);
        assert_eq!(data["FF_DETECT"], 4.);
        assert_eq!(data["LF_DETECT"], 3.);
        assert_eq!(data["LF_DETECT_DISTANCE"], 12.);
        assert_eq!(data["LR_DETECT"], 4.);
        assert_eq!(data["LR_DETECT_DISTANCE"], 5.);
        assert_eq!(data["RF_DETECT"], 3.);
        assert_eq!(data["RF_DETECT_DISTANCE"], 19.);
        assert_eq!(data["RR_DETECT"], 4.);
        assert_eq!(data["RR_DETECT_LATERAL"], 0.);
    }

    /// One 20 Hz frame (five 100 Hz ticks) of left slots; `lf` / `lr` are
    /// distances, `None` for an empty slot.
    fn left_frame(lf: Option<f64>, lr: Option<f64>) -> Values {
        let mut data = Values::new();
        for ([distance, lateral, detect], x) in [(SLOT_FIELDS[1], lf), (SLOT_FIELDS[3], lr)] {
            data.insert(distance.into(), x.unwrap_or(0.));
            data.insert(lateral.into(), if x.is_some() { 3. } else { 0. });
            data.insert(detect.into(), if x.is_some() { 3. } else { 0. });
        }
        data
    }

    #[test]
    fn yellow_left_hides_an_oncoming_front_car_but_not_a_passing_neighbour() {
        let v_ego = 20.;
        // Oncoming: 15 m/s against us closes 35 m/s, 1.75 m per frame.
        let mut oncoming = LeftOncomingGuard::default();
        let mut hidden = 0;
        for n in 0..30 {
            let mut data = left_frame(Some(80. - 1.75 * f64::from(n)), None);
            oncoming.apply(&mut data, n * 5, v_ego, true);
            hidden += u32::from(data["LF_DETECT"] == 0.);
        }
        assert!(hidden >= 24, "oncoming car must be hidden, hidden={hidden}");
        // Same direction at 18 m/s, 0.1 m per frame: stays visible.
        let mut neighbour = LeftOncomingGuard::default();
        for n in 0..30 {
            let mut data = left_frame(Some(30. - 0.1 * f64::from(n)), None);
            neighbour.apply(&mut data, n * 5, v_ego, true);
            assert_eq!(data["LF_DETECT"], 3., "neighbour hidden at frame {n}");
        }
    }

    #[test]
    fn oncoming_guard_needs_a_yellow_left_boundary() {
        let mut guard = LeftOncomingGuard::default();
        for n in 0..30 {
            let mut data = left_frame(Some(80. - 1.75 * f64::from(n)), None);
            guard.apply(&mut data, n * 5, 20., false);
            assert_eq!(data["LF_DETECT"], 3.);
        }
    }

    #[test]
    fn yellow_left_hides_an_oncoming_rear_car_but_not_an_overtaking_one() {
        let v_ego = 20.;
        // Oncoming car just passed: distance behind grows 35 m/s.
        let mut oncoming = LeftOncomingGuard::default();
        let mut hidden = 0;
        for n in 0..20 {
            let mut data = left_frame(None, Some(2. + 1.75 * f64::from(n)));
            oncoming.apply(&mut data, n * 5, v_ego, true);
            hidden += u32::from(data["LR_DETECT"] == 0.);
        }
        assert!(hidden >= 14, "hidden={hidden}");
        // A faster same-direction car closing from behind at 5 m/s.
        let mut overtaking = LeftOncomingGuard::default();
        for n in 0..20 {
            let mut data = left_frame(None, Some(30. - 0.25 * f64::from(n)));
            overtaking.apply(&mut data, n * 5, v_ego, true);
            assert_eq!(data["LR_DETECT"], 3.);
        }
    }

    #[test]
    fn a_new_object_in_the_slot_resets_the_oncoming_state() {
        let mut guard = LeftOncomingGuard::default();
        for n in 0..12 {
            let mut data = left_frame(Some(80. - 1.75 * f64::from(n)), None);
            guard.apply(&mut data, n * 5, 20., true);
        }
        // Slot empty for a second, then a same-direction neighbour appears.
        for n in 12..32 {
            let mut data = left_frame(None, None);
            guard.apply(&mut data, n * 5, 20., true);
        }
        let mut data = left_frame(Some(15.), None);
        guard.apply(&mut data, 32 * 5, 20., true);
        assert_eq!(data["LF_DETECT"], 3.);
    }
}

#[cfg(test)]
mod replay;
