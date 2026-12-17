use super::{
    bus::{contains, Fingerprints},
    config::CarConfig,
    flags as f,
    limits::TorqueLimits,
    monitor::Monitor,
    navigation::{
        display_route::{Route as DisplayRoute, Tracker as DisplayRouteTracker},
        display_turn::DisplayTurns,
        Navigation,
    },
    parameters::setting_int,
    parser_inputs::{Channel, Inputs},
    Error,
};
use crate::state_helpers::{Blinkers, SpeedFilter, SteeringPressed};
use capnp::message::{Builder, HeapAllocator};
use openpilot_can::Packet;
use openpilot_cereal::car_capnp::car_state::{self, GearShifter};
use openpilot_params::Params;
use std::{
    collections::{BTreeMap, VecDeque},
    path::Path,
};

pub struct Capabilities {
    pub lfa_button: bool,
    pub alt_cruise_button: bool,
    pub alt_lfa_button: bool,
    pub gear: bool,
    pub alt_gear: bool,
    pub tpms: bool,
    pub local_time: bool,
}

pub struct CanSetup<'a> {
    pub path: &'a Path,
    pub fingerprints: &'a Fingerprints,
    pub now_ns: u64,
}

pub struct State {
    pub config: CarConfig,
    pub settings: Params,
    pub inputs: Inputs,
    pub monitor: Monitor,
    pub navigation: Navigation,
    curve_recheck: super::navigation::curve_recheck::Tracker,
    selected_turn: super::navigation::selected_turn::SelectedTurn,
    display_route: DisplayRouteTracker,
    display_turns: DisplayTurns,
    pub vehicle_gps: super::vehicle_gps::VehicleGps,
    pub navigation_policy: super::navigation::policy::Policy,
    pub navigation_config: super::navigation::policy::Config,
    pub navigation_long_press: bool,
    pub soft_hold: i16,
    pub speedcam_engaged: bool,
    pub speedcam_v_cruise: f64,
    pub speedcam_gas_tok_consumed: bool,
    pub out: Builder<HeapAllocator>,
    pub metric: bool,
    pub main_enabled: bool,
    pub manual_main_off: bool,
    pub gear_shifter: GearShifter,
    pub limits: TorqueLimits,
    pub speed_filter: SpeedFilter,
    pub cluster_filter: SpeedFilter,
    pub blinkers: Blinkers,
    pub steering_pressed: SteeringPressed,
    pub steering_touch: super::steering_touch::SteeringTouch,
    pub stalks: super::stalks::Stalks,
    pub cluster_speed: f64,
    pub cluster_counter: u32,
    pub cluster_seen: bool,
    pub cruise_buttons: VecDeque<u8>,
    pub main_buttons: VecDeque<u8>,
    pub paddle: u8,
    /// Frames a released paddle still counts as held (carrot `paddle_hold_frames`).
    pub paddle_hold: u8,
    /// carrot PR580 restart hand-over (`_update_stock_adopt`).
    pub stock_adopt: super::stock_adopt::StockAdopt,
    pub buttons_counter: f64,
    pub main_mode: bool,
    pub acc_mode: f64,
    pub lfa_icon: f64,
    pub bsm_channel: Option<Channel>,
    /// carrot 51058773 `SteeringRateSign`: 0x125 rate direction from the angle.
    pub steering_rate_sign: super::canfd_signals::SteeringRateSign,
    pub trailer_connected: bool,
    pub trailer_count: u32,
    pub avh_latched: bool,
    pub avh_grace: u32,
    pub scc_hold: bool,
    /// Comma Pedal sensor state and OEM cruise blocking (Ray EV adapter).
    pub pedal: super::pedal::State,
    pub pedal_cruise_blocked: bool,
    pub gear_values: BTreeMap<i64, String>,
    pub capabilities: Capabilities,
    pub time_zone: Option<&'static str>,
    pub zone: Option<super::local_time::Zone>,
}

impl State {
    pub fn new(config: CarConfig, settings: Params, can: CanSetup<'_>) -> Result<Self, Error> {
        let CanSetup {
            path,
            fingerprints,
            now_ns,
        } = can;
        let mut inputs = Inputs::new(path, &config, now_ns)?;
        super::diagnostics::constructor(&mut inputs, config.flags & f::CANFD != 0);
        let monitor = Monitor::new(&config, &settings)?;
        let mut navigation = Navigation::new(
            config.candidate == "KIA_PV5",
            config.candidate == "KIA_EV4",
            &settings,
        )?;
        navigation.tucson = config.candidate == super::navigation::TUCSON_RAMP_CANDIDATE;
        let main_enabled = setting_int(&settings, "AutoEngage")? == 2;
        let (gear_message, gear_signal) = if config.flags & f::CANFD != 0 {
            (config.gear_message(), "GEAR")
        } else if config.flags & (f::HYBRID | f::EV) != 0 {
            ("ELECT_GEAR", "Elect_Gear_Shifter")
        } else if config.flags & f::CLUSTER_GEARS != 0 {
            ("CLU15", "CF_Clu_Gear")
        } else if config.flags & f::TCU_GEARS != 0 {
            ("TCU12", "CUR_GR")
        } else if config.flags & f::FCEV != 0 {
            ("EMS20", "HYDROGEN_GEAR_SHIFTER")
        } else {
            ("LVR12", "CF_Lvr_Gear")
        };
        let address = inputs.pt.dbc.message(gear_message)?.address;
        let gear_values = inputs
            .pt
            .dbc
            .definitions()?
            .get(&address)
            .and_then(|signals| signals.get(gear_signal))
            .cloned()
            .ok_or_else(|| Error::Signal(gear_signal.into()))?;
        let capabilities = Capabilities {
            lfa_button: contains(fingerprints, 0, 0x391),
            alt_cruise_button: contains(fingerprints, 0, 0x3ef),
            alt_lfa_button: contains(fingerprints, 0, 0x416),
            gear: contains(fingerprints, config.bus.ecan, 69),
            alt_gear: contains(fingerprints, config.bus.ecan, 64),
            tpms: contains(fingerprints, config.bus.ecan, 0x3a0),
            local_time: contains(fingerprints, config.bus.ecan, 1264),
        };
        let limits = TorqueLimits::new(&config.candidate, config.flags);
        let mut out = Builder::new_default();
        out.init_root::<car_state::Builder>();
        let navigation_config =
            super::navigation::policy::Config::read(&settings, &mut navigation.camera_policy)?;
        let stock_adopt = super::stock_adopt::StockAdopt::new(
            config.flags & f::CANFD != 0
                && config.flags & f::CAMERA_SCC != 0
                && config.longitudinal,
        );
        Ok(Self {
            config,
            settings,
            inputs,
            monitor,
            navigation_config,
            navigation,
            curve_recheck: Default::default(),
            vehicle_gps: super::vehicle_gps::VehicleGps::default(),
            selected_turn: Default::default(),
            display_route: DisplayRouteTracker::default(),
            display_turns: DisplayTurns::default(),
            navigation_policy: super::navigation::policy::Policy::default(),
            navigation_long_press: false,
            soft_hold: 0,
            speedcam_engaged: false,
            speedcam_v_cruise: 0.,
            speedcam_gas_tok_consumed: false,
            out,
            metric: false,
            main_enabled,
            manual_main_off: false,
            gear_shifter: GearShifter::Drive,
            limits,
            speed_filter: SpeedFilter::new()?,
            cluster_filter: SpeedFilter::new()?,
            blinkers: Blinkers::default(),
            steering_pressed: SteeringPressed::default(),
            steering_touch: super::steering_touch::SteeringTouch::default(),
            stalks: super::stalks::Stalks::default(),
            cluster_speed: 0.,
            cluster_counter: 20,
            cluster_seen: false,
            cruise_buttons: VecDeque::from([0; 8]),
            main_buttons: VecDeque::from([0; 8]),
            paddle: 0,
            paddle_hold: 0,
            stock_adopt,
            buttons_counter: 0.,
            main_mode: false,
            acc_mode: 0.,
            lfa_icon: 0.,
            bsm_channel: None,
            steering_rate_sign: super::canfd_signals::SteeringRateSign::default(),
            trailer_connected: false,
            trailer_count: 0,
            avh_latched: false,
            avh_grace: 0,
            scc_hold: false,
            pedal: super::pedal::State::default(),
            pedal_cruise_blocked: true,
            gear_values,
            capabilities,
            time_zone: None,
            zone: None,
        })
    }

    pub fn commit(&mut self, reader: car_state::Reader<'_>) -> Result<(), Error> {
        self.out.set_root(reader)?;
        Ok(())
    }

    pub fn update(
        &mut self,
        packets: &[Packet],
        now: u64,
    ) -> Result<Builder<HeapAllocator>, Error> {
        self.inputs.update(packets)?;
        self.monitor
            .update(&mut self.inputs, &self.config, &self.settings, now)?;
        let mut message = Builder::new_default();
        let mut ret = message.init_root::<car_state::Builder>();
        if self.config.flags & f::CANFD != 0 {
            super::state_canfd::update(self, ret.reborrow(), now)?;
        } else {
            super::state_legacy::update(self, ret.reborrow(), now)?;
        }
        let [valid, timeout] = self.inputs.validity();
        ret.set_can_valid(valid);
        ret.set_can_timeout(timeout);
        if self.navigation.tucson {
            let ego = ret.reborrow_as_reader();
            let speed = f64::from(ego.get_v_ego());
            let driving = ego.get_gear_shifter() == Ok(GearShifter::Drive);
            self.display_route.update(packets, now, valid && !timeout);
            self.curve_recheck.update(
                packets,
                self.inputs.pt.bus,
                &self.inputs.pt.dbc,
                now,
                self.navigation.curve.config,
                ret.reborrow(),
            );
            self.selected_turn
                .set_approach_route(self.display_route.route());
            if let Some((side, distance)) = self.selected_turn.update(
                packets,
                self.inputs.pt.bus,
                now,
                speed,
                driving && valid && !timeout,
            ) {
                ret.set_vehicle_navi_map_turn_side(side);
                ret.set_vehicle_navi_map_turn_distance(distance as f32);
            }
            self.display_turns.update(
                packets,
                self.inputs.pt.bus,
                now,
                speed,
                driving && valid && !timeout,
            );
            self.write_display_route(&mut ret);
        }
        if super::vehicle_gps::supported(&self.inputs.pt.dbc) {
            let stamp = self
                .inputs
                .pt
                .states
                .get(&0x374)
                .and_then(|s| s.timestamps.back())
                .copied()
                .unwrap_or(0);
            let raw = self
                .inputs
                .pt
                .raw
                .get(&0x374)
                .map_or(&[][..], Vec::as_slice);
            let speed = f64::from(ret.reborrow_as_reader().get_v_ego());
            let reverse = ret.reborrow_as_reader().get_gear_shifter()? == GearShifter::Reverse;
            self.vehicle_gps
                .update(
                    self.inputs.pt.last_update,
                    stamp,
                    self.inputs.pt.bus_timeout(),
                    raw,
                    speed,
                    reverse,
                )
                .write(ret.reborrow().init_vehicle_gps());
        }
        let mut cluster = ret.reborrow_as_reader().get_v_ego_cluster();
        if cluster == 0. && !self.cluster_seen {
            cluster = ret.reborrow_as_reader().get_v_ego();
        } else {
            self.cluster_seen = true;
        }
        ret.set_v_ego_cluster(cluster);
        let mut cruise = ret.reborrow().get_cruise_state()?;
        if cruise.reborrow_as_reader().get_speed_cluster() == 0. {
            let speed = cruise.reborrow_as_reader().get_speed();
            cruise.set_speed_cluster(speed);
        }
        let enabled = crate::state_helpers::button_enable(
            self.config.pcm,
            ret.reborrow_as_reader().get_button_events()?,
        )?;
        ret.set_button_enable(enabled);
        self.commit(ret.into_reader())?;
        Ok(message)
    }

    fn write_display_route(&self, car: &mut car_state::Builder<'_>) {
        let route = self.display_route.route();
        let (status, start) = match route {
            DisplayRoute::Idle => (1, 0),
            DisplayRoute::Active(start) => (2, start),
            DisplayRoute::Recalculating(_) => (3, 0),
        };
        let source = car.reborrow_as_reader();
        let city = source.get_vehicle_navi_map_turn_side();
        let city_distance = source.get_vehicle_navi_map_turn_distance();
        let junction = source.get_vehicle_navi_junction_side();
        let junction_type = source.get_vehicle_navi_junction_type();
        let city_stamp = self.selected_turn.candidate_stamp();
        let junction_stamp = self.navigation.curve.display_junction_stamp;
        let turn = if city != 0 && route.includes(city_stamp) {
            Some((city, city_distance, true, city_stamp))
        } else if junction_type == 1 && junction != 0 && route.includes(junction_stamp) {
            Some((
                junction,
                source.get_vehicle_navi_junction_distance(),
                false,
                junction_stamp,
            ))
        } else {
            None
        };
        let approach = if junction_type == 0 {
            self.selected_turn.approach_evidence(city)
        } else {
            None
        };
        let mut display = car.reborrow().init_vehicle_navi_display_route();
        display.set_status(status);
        display.set_start_mono_time(start);
        if let Some((side, distance, city, stamp)) = turn {
            display.set_turn_side(side);
            display.set_turn_distance(distance);
            display.set_city_turn(city);
            display.set_turn_mono_time(stamp);
        }
        self.display_turns
            .preview(route, city, city_distance, approach.as_ref())
            .write(display);
        if let Some(evidence) = approach {
            let mut approach = car.reborrow().init_vehicle_navi_approach();
            approach.set_side(evidence.side);
            approach.set_distance(evidence.distance as f32);
            approach.set_first_mono_time(evidence.first_seen);
            approach.set_last_mono_time(evidence.last_seen);
            approach.set_selection_mono_time(evidence.selection_stamp);
            approach.set_initial_distance(evidence.initial_distance);
        }
    }
}
