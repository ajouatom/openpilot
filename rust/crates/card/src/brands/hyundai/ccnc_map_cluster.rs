//! The in-card CCNC display owns the model snapshot and rear handover state.

mod mode0;
mod pymath;
mod radar;
mod rear;

use super::wire::Values;
use mode0::{CarState, LocalDisplay};
use radar::lanes::GeometryInput;
use rear::{Number, Slot};

use openpilot_cereal::{
    car_capnp::car_state::{self, GearShifter},
    log_capnp::{event, model_data_v2, Desire, LaneChangeState},
};

const STALE_NS: u64 = 250_000_000;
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
    pub(super) fn usable(&self) -> bool {
        self.radar.car.can_valid && !self.radar.car.reverse
    }

    pub(super) fn from_card(
        display: &crate::core::ApplyInput<'a>,
        car: car_state::Reader<'_>,
        gear: GearShifter,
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
                    blind: [car.get_left_blindspot(), car.get_right_blindspot()],
                    can_valid: car.get_can_valid(),
                },
                tracks: topic("liveTracks", mode0::TRACKS_FRESH_NS).and_then(|topic| {
                    let event::Which::LiveTracks(data) = topic.event().ok()?.which().ok()? else {
                        return None;
                    };
                    Some((topic.log_mono_time, data.ok()?))
                }),
                yaw: yaw.filter(|yaw| yaw.is_finite() && yaw.abs() <= 1.),
            },
            model: topic("modelV2", STALE_NS)
                .map(|topic| topic.log_mono_time)
                .zip(display.model),
        }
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
        let ready = input.radar.tracks.is_some() && self.model.is_some();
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn invalid_can_or_reverse_disables_slot_overrides() {
        for (can_valid, reverse, expected) in [
            (false, false, false),
            (true, true, false),
            (true, false, true),
        ] {
            let input = Input {
                radar: mode0::Input {
                    now: 1,
                    car: CarState {
                        can_valid,
                        reverse,
                        ..Default::default()
                    },
                    tracks: None,
                    yaw: None,
                },
                model: None,
            };
            assert_eq!(input.usable(), expected);
        }
    }

    #[test]
    fn reject_future_and_expired_model_snapshots() {
        let mut msg = capnp::message::Builder::new_default();
        let model = msg.init_root::<model_data_v2::Builder<'_>>().into_reader();
        let mut current = None;
        let now = 1_000_000_000;
        update_model(&mut current, now, Some((now + 1, model)));
        assert!(current.is_none());
        update_model(&mut current, now, Some((now - STALE_NS, model)));
        assert!(current.is_some());
        update_model(&mut current, now + 1, Some((now - STALE_NS, model)));
        assert!(current.is_none());
    }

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
                    yaw: Some(0.),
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
}

#[cfg(test)]
mod replay;
