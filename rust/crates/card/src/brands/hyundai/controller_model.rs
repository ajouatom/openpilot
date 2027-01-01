use super::{blink_hold::ManualInput, lead::Lead, side_radar::SideLead, Error};
use crate::core::ApplyInput;
use openpilot_cereal::car_capnp::{car_control, car_state};
use openpilot_cereal::log_capnp::{model_data_v2, radar_state};

#[derive(Default)]
pub struct Model {
    pub frame_id: Option<u32>,
    pub leads: Vec<Lead>,
    pub x: Vec<f64>,
    pub y: Vec<f64>,
    pub y_std: Option<f64>,
    pub change_available: [bool; 2],
    pub changing: u8,
    pub desire: u16,
    pub lane_pair: Option<[f64; 2]>,
    /// laneLineProbs[1], [2] (CcncClusterDisplay).
    pub lane_probs: Option<[f64; 2]>,
    pub blinker_hold: u8,
    /// Continue the current lever-originated change through the crossing.
    pub manual_hold: bool,
    /// modelV2.meta.laneChangeDouble (cluster_lane_change).
    pub lane_change_double: bool,
    /// modelV2.meta.desireLog tells that a lane change goes nowhere (cluster_lane_change).
    pub lane_change_denied: bool,
    /// radarState leadLeft / leadRight (CcncFrontRadarSide).
    pub sides: [Option<SideLead>; 2],
    /// The same leads where the corner radar tracks them (`side_radar::corner_leads`).
    pub corners: super::side_radar::Corners,
    /// carrotMan speed limit (cluster sign, SLA arrow).
    pub nav: Option<super::cluster_extras::NavLimit>,
}

impl Model {
    /// Keep an explicit lever request separate from automatic lamps. Sample
    /// every control tick so a brief press or a second CANCEL is not missed.
    pub(super) fn manual_input(
        &self,
        input: &ApplyInput<'_>,
        cc: car_control::Reader<'_>,
        cs: car_state::Reader<'_>,
    ) -> Option<ManualInput> {
        use openpilot_cereal::log_capnp::{LaneChangeDirection, LaneChangeState};
        if !cs.get_cruise_cancel_state() || !cc.get_lat_active() || cc.get_long_active() {
            return None;
        }
        let subs = input.subscribers?;
        let now = input.now_ns as f64 * 1e-9;
        for name in ["carControl", "modelV2"] {
            let topic = subs.topic(name).ok()?;
            if !topic.valid || !topic.alive || !(0. ..0.2).contains(&(now - topic.receive_time)) {
                return None;
            }
        }
        let meta = input.model?.get_meta().ok()?;
        let phase = meta.get_lane_change_state().ok()?;
        Some(ManualInput {
            frame: u32::try_from(input.now_ns / 10_000_000).ok()?,
            counts: [
                cs.get_left_blinker_stalk_count(),
                cs.get_right_blinker_stalk_count(),
            ],
            driver: cs.get_turn_signal_driver_direction(),
            lamp: u8::from(cs.get_left_blinker()) + 2 * u8::from(cs.get_right_blinker()),
            eligible: input.initialized
                && input.lateral_ready
                && !input.impact_reboot
                && cs.get_lat_enabled()
                && cs.get_can_valid()
                && !cs.get_can_timeout()
                && cs.get_turn_signal_driver_valid()
                && !cs.get_standstill()
                && cs.get_gear_shifter().ok()? == car_state::GearShifter::Drive
                && !cs.get_vehicle_sensors_invalid()
                && !cs.get_trailer_connected()
                && !cs.get_navi_tunnel()
                && !cs.get_navi_roundabout(),
            cancel: cs
                .get_button_events()
                .ok()?
                .iter()
                .any(|event| matches!(event.get_type(), Ok(car_state::button_event::Type::Cancel))),
            pre: phase == LaneChangeState::PreLaneChange,
            changing: matches!(
                phase,
                LaneChangeState::LaneChangeStarting | LaneChangeState::LaneChangeFinishing
            ),
            side: match meta.get_lane_change_direction().ok()? {
                LaneChangeDirection::Left => 1,
                LaneChangeDirection::Right => 2,
                _ => 0,
            },
            desire: self.desire,
            requested: self.blinker_hold,
            automatic: meta.get_atc_lane_change()
                || self.lane_change_double
                || meta.get_auto_turn_signal_lane_change()
                || !meta.get_assistant_lane_signal_id().ok()?.is_empty(),
        })
    }

    pub fn read(
        model: Option<model_data_v2::Reader<'_>>,
        radar: Option<radar_state::Reader<'_>>,
    ) -> Result<Self, Error> {
        let mut ret = Self::default();
        if let Some(model) = model {
            ret.frame_id = Some(model.get_frame_id());
            let position = model.get_position()?;
            ret.x = position.get_x()?.iter().map(f64::from).collect();
            ret.y = position.get_y()?.iter().map(f64::from).collect();
            let std = position.get_y_std()?;
            ret.y_std = if std.len() > 10 {
                Some(f64::from(std.get(10)))
            } else {
                None
            };
            let meta = model.get_meta()?;
            ret.change_available = [
                meta.get_lane_change_available_left(),
                meta.get_lane_change_available_right(),
            ];
            ret.desire = meta.get_desire()?.into();
            ret.blinker_hold = u8::try_from(u16::from(meta.get_lane_change_blinker_hold()?))
                .map_err(|_| Error::Numeric)?;
            ret.lane_change_double = meta.get_lane_change_double();
            ret.lane_change_denied = meta
                .get_desire_log()?
                .as_bytes()
                .ends_with(openpilot_desire::helper::TOLD.as_bytes());
            let lanes = model.get_lane_lines()?;
            if lanes.len() >= 3 {
                let left = lanes.get(1).get_y()?;
                let right = lanes.get(2).get_y()?;
                if !left.is_empty() && !right.is_empty() {
                    ret.lane_pair = Some([f64::from(left.get(0)), f64::from(right.get(0))]);
                }
            }
            let probs = model.get_lane_line_probs()?;
            if probs.len() >= 3 {
                ret.lane_probs = Some([f64::from(probs.get(1)), f64::from(probs.get(2))]);
            }
            let desire = meta.get_desire_state()?;
            if desire.len() > 4 {
                for index in 1..=4 {
                    if desire.get(index) > 0.9 {
                        ret.changing = u8::try_from(index).map_err(|_| Error::Numeric)?;
                    }
                }
            }
        }
        if let Some(radar) = radar {
            for lead in [radar.get_lead_one()?, radar.get_lead_two()?] {
                ret.leads.push(Lead {
                    status: lead.get_status(),
                    radar: lead.get_radar(),
                    radar_track_id: i64::from(lead.get_radar_track_id()),
                    d_rel: f64::from(lead.get_d_rel()),
                    y_rel: f64::from(lead.get_y_rel()),
                    v_rel: f64::from(lead.get_v_rel()),
                });
            }
            let side = |lead: openpilot_cereal::log_capnp::radar_state::lead_data::Reader<'_>| {
                lead.get_status().then(|| SideLead {
                    d_rel: f64::from(lead.get_d_rel()),
                    d_path: f64::from(lead.get_d_path()),
                    v_lead: f64::from(lead.get_v_lead()),
                })
            };
            ret.sides = [side(radar.get_lead_left()?), side(radar.get_lead_right()?)];
        }
        Ok(ret)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The words of `openpilot_desire`'s helper.
    #[test]
    fn the_cluster_hears_that_a_lane_change_goes_nowhere_only_when_the_driver_is_told() {
        for (log, denied) in [
            ("left:ALC=False, DENIED=lane,TOLD", true),
            ("DENIED=line,TOLD", true),
            ("left:ALC=False, DENIED=lane", false),
            ("left:ALC=False, CROSSED=False", false),
            ("", false),
        ] {
            let mut message = capnp::message::Builder::new_default();
            let mut model = message.init_root::<model_data_v2::Builder<'_>>();
            model.reborrow().init_meta().set_desire_log(log);
            let read = Model::read(Some(model.into_reader()), None).unwrap();
            assert_eq!(read.lane_change_denied, denied, "{log}");
        }
    }
}
