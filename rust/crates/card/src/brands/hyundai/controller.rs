use super::{
    controller_buttons::Buttons,
    controller_control::Steering,
    controller_model::Model,
    controller_settings::Settings,
    flags as f,
    jerk::{CruiseInput, HyundaiJerk, JerkInput},
    lead::LeadLateralFilter,
    limits::TorqueLimits,
    state::State,
    state_fields::float32,
    stopping::CanfdStopping,
    wire::{CanWriter, Values},
    Error,
};
use crate::core::{ApplyInput, ApplyOutput};
use capnp::message::Builder;
use openpilot_can::Frame;
use openpilot_cereal::car_capnp::{car_control, car_state};
use std::collections::BTreeMap;

pub struct Controller {
    pub frame: u32,
    pub writer: CanWriter,
    /// carrot `hudControl.physicalBlinkerHold`: 0 none, 1 release, 2 left, 3 right.
    pub external_hold: u8,
    pub settings: Settings,
    pub steering: Steering,
    pub buttons: Buttons,
    pub jerk: HyundaiJerk,
    pub lateral: LeadLateralFilter,
    pub blink_hold: super::blink_hold::BlinkHold,
    manual_hold: super::blink_hold::ManualHold,
    /// carrot `create_ccnc_messages` state (PR580: camera sync, CCNC display).
    pub cluster: super::canfd_cluster::ClusterState,
    /// CcncClusterDisplay (the cluster_extras items), read every second.
    pub ccnc_extras: bool,
    /// NaviLimitDisplay: a camera holds the car at the limit, so AUTO is green.
    pub navi_limit_holding: bool,
    /// The corner radar cars drawn in empty front side slots.
    pub corner_slots: super::side_radar::CornerSlots,
    /// CcncFrontRadarSide, read every second.
    pub front_radar_side: u8,
    pub stopping: Option<CanfdStopping>,
    /// Frame of the last standstill; None until one is seen (no departure boost right after start-up).
    pub standstill_frame: Option<u32>,
    pub accel_last: f64,
    pub value_last: f64,
    /// The last camera SCC packet left the car to the driver (`canfd_acc::released`).
    pub scc_released: bool,
    pub lkas_active: bool,
    pub lane_check: i32,
    pub steering_template_ready: bool,
    /// VirtualShiftTest: this cycle's exceptions for the cruise message.
    pub virtual_shift: super::virtual_shift::Orders,
    /// A paddle kept SCC away in the last cycle.
    pub paddle_gap: bool,
    /// Comma Pedal command source on configured cars (carrot `PedalInterceptor`).
    pub pedal: Option<super::pedal::Interceptor>,
}

impl Controller {
    pub fn new(state: &State) -> Result<Self, Error> {
        Ok(Self {
            frame: 0,
            external_hold: 0,
            writer: CanWriter::from_dbc(std::sync::Arc::clone(&state.inputs.pt.dbc)),
            pedal: super::pedal::configured(&state.config.candidate, state.config.flags)
                .zip(state.inputs.pedal.as_ref())
                .map(|(profile, parser)| {
                    super::pedal::Interceptor::new(std::sync::Arc::clone(&parser.dbc), profile)
                }),
            settings: Settings::new(
                TorqueLimits::new(&state.config.candidate, state.config.flags),
                &state.settings,
            )?,
            steering: Steering::default(),
            buttons: Buttons::default(),
            jerk: HyundaiJerk::default(),
            lateral: LeadLateralFilter::default(),
            blink_hold: super::blink_hold::BlinkHold::default(),
            manual_hold: super::blink_hold::ManualHold::default(),
            cluster: super::canfd_cluster::ClusterState::default(),
            navi_limit_holding: false,
            ccnc_extras: false,
            corner_slots: Default::default(),
            front_radar_side: 0,
            stopping: if state.config.flags & f::CANFD != 0 && state.config.longitudinal {
                Some(CanfdStopping::default())
            } else {
                None
            },
            standstill_frame: None,
            accel_last: 0.,
            value_last: 0.,
            scc_released: true,
            lkas_active: false,
            lane_check: 0,
            steering_template_ready: false,
            virtual_shift: super::virtual_shift::Orders::default(),
            paddle_gap: false,
        })
    }

    pub fn jerk(
        &mut self,
        input: (car_control::Reader<'_>, &State),
        command: &super::controller_control::Command,
    ) -> Result<(), Error> {
        let (cc, state) = input;
        let cs = state.out.get_root_as_reader::<car_state::Reader<'_>>()?;
        let actuator = cc.get_actuators()?;
        let hud = cc.get_hud_control()?;
        self.jerk.make(JerkInput {
            canfd: state.config.flags & f::CANFD != 0,
            state: actuator.get_long_control_state()?,
            accel: command.accel,
            measured_accel: f64::from(cs.get_a_ego()),
            actuator_jerk: f64::from(actuator.get_jerk()),
            brake: cs.get_brake_pressed(),
            gas: cs.get_gas_pressed(),
        })?;
        if cs.get_standstill() {
            self.standstill_frame = Some(self.frame);
        }
        // joongyu01 update_stop_go_assist: 0.0 (off) unless StopGoLongAssist >= 2
        // with both strengths above 0.
        let depart_jerk = super::stopping::depart_jerk_upper(
            self.settings.stop_go_assist,
            self.settings.stop_go_stop_strength,
            self.settings.stop_go_start_strength,
        );
        if state.config.flags & f::CANFD != 0
            && depart_jerk > 0.
            && command.accel > 0.
            && f64::from(cs.get_v_ego()) < 3.
            && self
                .standstill_frame
                .is_some_and(|frame| f64::from(self.frame.saturating_sub(frame)) * 0.01 < 3.)
        {
            self.jerk.jerk_u = self.jerk.jerk_u.max(depart_jerk);
        }
        // The engine mode is Carrot cruise with the virtual engine's braking. It
        // holds against a Parallax command too, which could push.
        let engine_brake = state.virtual_shift.engine_brake();
        self.jerk.check_cruise(CruiseInput {
            decel: match engine_brake {
                Some(decel) => decel * 100.,
                None => super::settings_float::read(&state.settings, "CarrotCruiseDecel")?,
            },
            atc_decel: match engine_brake {
                Some(_) => -1.,
                None => super::settings_float::read(&state.settings, "CarrotCruiseAtcDecel")?,
            },
            engine_brake: engine_brake.is_some(),
            active: cc.get_long_active(),
            paddle: if state.paddle_gap() {
                Some(false)
            } else {
                (state.paddle > 0).then_some(true)
            },
            atc_distance: f64::from(hud.get_atc_distance()),
            carrot_cruise: if engine_brake.is_some() {
                1
            } else {
                i32::from(cs.get_carrot_cruise())
            },
            override_active: cc.get_cruise_control()?.get_override(),
            parallax: engine_brake.is_none()
                && cc.get_long_active()
                && actuator.get_parallax_active(),
            soft_hold: state.soft_hold != 0,
            stopping: command.stopping,
            speed: f64::from(cs.get_v_ego()),
            // As `Command::accel`: panda drops the whole message under -4 m/s2.
            target_accel: f64::from(actuator.get_a_target()).clamp(-4., 2.5),
            lead: self.virtual_shift.lead,
            accel: command.accel,
            measured_accel: f64::from(cs.get_a_ego()),
        });
        Ok(())
    }

    pub fn apply(
        &mut self,
        state: &mut State,
        input: ApplyInput<'_>,
    ) -> Result<ApplyOutput, Error> {
        let mut guarded_control = Builder::new_default();
        let mut cc = input.control;
        let mut stand_aside = false;
        if !self.steering_template_ready
            && state.config.flags & f::CANFD != 0
            && state.config.flags & f::CAMERA_SCC != 0
        {
            let key = if state.config.flags & f::ANGLE_CONTROL != 0 {
                "lfa_alt"
            } else {
                "lfa"
            };
            self.steering_template_ready = state.inputs.captured(key)?.is_some();
            stand_aside = !self.steering_template_ready;
        }
        // joongyu01 carcontroller `park_assist_active`: the stock parking
        // assist is steering (Ioniq 5 PE), so latActive stands aside.
        if !stand_aside
            && cc.get_lat_active()
            && super::park_assist::yields(&state.config.candidate)
        {
            let v_ego_raw = state
                .out
                .get_root_as_reader::<car_state::Reader<'_>>()?
                .get_v_ego_raw();
            stand_aside = super::park_assist::active(
                state.inputs.captured("lfa")?.as_ref(),
                f64::from(v_ego_raw),
            );
        }
        if stand_aside && cc.get_lat_active() {
            guarded_control.set_root(cc)?;
            guarded_control
                .get_root::<car_control::Builder<'_>>()?
                .set_lat_active(false);
            cc = guarded_control.get_root_as_reader::<car_control::Reader<'_>>()?;
        }
        if self.frame.is_multiple_of(50) {
            self.settings.refresh(&state.settings)?;
            if let Some(stopping) = &mut self.stopping {
                stopping.unheld_brake = self.settings.stop_go_assist >= 1;
            }
        }
        self.settings
            .lane_change(cc.get_hud_control()?.get_model_desire());
        let mut model = Model::read(input.model, input.radar)?;
        // CcncFrontRadarSide draws the same leads in its own way: one of the two.
        if self.frame.is_multiple_of(5) && self.settings.corner > 0 && self.front_radar_side == 0 {
            model.corners = super::side_radar::corner_leads(
                state,
                input.radar,
                input.now_ns,
                &mut self.corner_slots,
            )?;
        }
        if state.config.kick
            && !state.config.kick_no_lever
            && state.config.ext_flags & f::ext::CANFD_INDICATOR_HOLD != 0
        {
            let cs = state.out.get_root_as_reader::<car_state::Reader<'_>>()?;
            let mut lamp = model.manual_input(&input, cc, cs).unwrap_or_default();
            lamp.eligible &= self.external_hold == 0;
            model.manual_hold = self.manual_hold.update(lamp);
        }
        model.nav = input.subscribers.and_then(|subscribers| {
            super::cluster_extras::NavLimit::read(
                subscribers,
                num_traits::ToPrimitive::to_f64(&input.now_ns).unwrap_or(0.) * 1e-9,
            )
        });
        let command = self.steering.update(
            (cc, state, &model, input.now_ns),
            &self.settings,
            self.frame,
        )?;
        let captures: BTreeMap<&str, Values> = state
            .inputs
            .captures
            .keys()
            .map(|key| {
                Ok((
                    *key,
                    state
                        .inputs
                        .captured(key)?
                        .ok_or_else(|| Error::Signal((*key).into()))?,
                ))
            })
            .collect::<Result<_, Error>>()?;
        let seconds = input.monotonic_ns as f64 * 1e-9;
        let radar = input.subscribers.is_some_and(|subscribers| {
            subscribers
                .topic("radarState")
                .is_ok_and(|topic| topic.fresh(seconds, 0.2))
        });
        self.virtual_shift = super::virtual_shift::orders(
            state,
            cc,
            Some(model.leads.as_slice()).filter(|_| radar),
        )?;
        let mut can = Vec::new();
        if self.frame.is_multiple_of(100)
            && state.config.flags & f::CAMERA_SCC == 0
            && state.config.longitudinal
            && self.pedal.is_none()
        {
            let (address, bus) = if state.config.flags & f::HDA2 != 0 {
                (0x730, state.config.bus.ecan)
            } else {
                (
                    0x7d0,
                    if state.config.flags & f::CANFD != 0 {
                        state.config.bus.ecan
                    } else {
                        0
                    },
                )
            };
            can.push(Frame {
                address,
                bus,
                data: vec![2, 0x3e, 0x80, 0, 0, 0, 0, 0],
            });
            if state.config.flags & f::ENABLE_BLINKERS != 0 {
                can.push(Frame {
                    address: 0x7b1,
                    bus: state.config.bus.ecan,
                    data: vec![2, 0x3e, 0x80, 0, 0, 0, 0, 0],
                });
            }
        }
        if state.config.flags & f::CANFD != 0 {
            if cc.get_enabled() && self.frame.is_multiple_of(2) {
                state.stock_adopt.engaged();
            }
            can.extend(super::controller_fd::messages(
                self,
                (cc, state),
                (&command, &model, &captures),
            )?);
        } else {
            can.extend(super::controller_legacy::messages(
                self,
                (cc, state),
                (&command, &captures),
            )?);
        }
        let mut actuators = Builder::new_default();
        actuators.set_root(cc.get_actuators()?)?;
        let mut output = actuators.get_root::<car_control::actuators::Builder<'_>>()?;
        output.set_torque(float32(command.torque / self.settings.limits.max)?);
        output.set_torque_output_can(float32(if state.config.flags & f::ANGLE_CONTROL != 0 {
            command.authority
        } else {
            command.torque
        })?);
        output.set_steering_angle_deg(float32(command.angle)?);
        let camera_angle = f::ANGLE_CONTROL | f::CAMERA_SCC | f::CANFD;
        if state.config.flags & camera_angle == camera_angle {
            let stock = super::canfd_steering::stock_angle(
                captures.get("lfa_alt"),
                captures.get("adrv_0x161"),
            )?;
            output.set_steering_angle_sent_deg(float32(stock.unwrap_or(command.angle))?);
            output.set_stock_steering_sent(stock.is_some());
        }
        output.set_stop_object_active(
            self.stopping
                .as_ref()
                .is_some_and(|stopping| stopping.stop_object_active),
        );
        output.set_accel(float32(command.accel)?);
        self.frame += 1;
        Ok(ApplyOutput { actuators, can })
    }
}
