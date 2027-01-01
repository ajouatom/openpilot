use super::{
    bus::{contains, Fingerprints},
    config::CarConfig,
    flags as f,
    limits::TorqueLimits,
    monitor::Monitor,
    navigation::Navigation,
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
    /// Stock 5W navigation of a Carnival, until a standard profile comes.
    pub carnival_navi: Option<super::navigation::carnival::CarnivalNavi>,
    pub vehicle_gps: super::vehicle_gps::VehicleGps,
    pub navigation_policy: super::navigation::policy::Policy,
    pub navigation_config: super::navigation::policy::Config,
    pub soft_hold: i16,
    pub speedcam_engaged: bool,
    pub speedcam_v_cruise: f64,
    pub speedcam_gas_tok_consumed: bool,
    pub out: Builder<HeapAllocator>,
    pub metric: bool,
    pub main_enabled: bool,
    /// ModeLimiterSync: MODE handing over to the stock limiter turns main off.
    pub mode_limiter_sync: bool,
    pub limiter_down: bool,
    pub manual_main_off: bool,
    /// Road limit of the stock navigation for the cluster colours (`navi_limit`), 0: none.
    pub navi_road_limit: f64,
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
    /// joongyu01 carstate `bvm_stock_nanos`: the car's own blind-spot view
    /// (stock 0x400), to which the controller's 0x400 yields.
    pub bvm_stock: super::bvm::StockView,
    pub trailer_connected: bool,
    pub trailer_count: u32,
    /// joongyu01/carrot-wip-dev: naviRoundabout / naviTunnel (`lane_hold`),
    /// `[RoundaboutLaneChangeHold, TunnelLaneChangeHold]` and the frames
    /// since they were last read.
    pub lane_hold: super::lane_hold::LaneHold,
    pub lane_hold_settings: [bool; 2],
    pub lane_hold_refresh: u32,
    /// carState.naviMotorway (`motorway`): frames in a row with a fresh
    /// stock HDA LinkClass 1.
    pub motorway_frames: u32,
    /// VirtualShiftTest: engine mode and virtual gear on the paddles.
    pub virtual_shift: super::virtual_shift::VirtualShift,
    pub avh_latched: bool,
    pub avh_grace: u32,
    pub scc_hold: bool,
    /// Comma Pedal sensor state and OEM cruise blocking (Ray EV adapter).
    pub pedal: super::pedal::State,
    pub pedal_cruise_blocked: bool,
    pub(super) casper_fca: super::state_legacy::CasperFca,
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
        let carnival_navi =
            (config.candidate == super::parser_inputs::CARNIVAL).then(Default::default);
        let main_enabled = setting_int(&settings, "AutoEngage")? == 2;
        let mode_limiter_sync = config.longitudinal
            && config.flags & f::CANFD == 0
            && setting_int(&settings, "ModeLimiterSync")? == 1;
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
            alt_cruise_button: !config.clu11_buttons && contains(fingerprints, 0, 0x3ef),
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
        let virtual_shift = super::virtual_shift::VirtualShift::new(&config);
        Ok(Self {
            config,
            settings,
            inputs,
            monitor,
            navigation_config,
            navigation,
            carnival_navi,
            vehicle_gps: super::vehicle_gps::VehicleGps::default(),
            navigation_policy: super::navigation::policy::Policy::default(),
            soft_hold: 0,
            speedcam_engaged: false,
            speedcam_v_cruise: 0.,
            speedcam_gas_tok_consumed: false,
            out,
            metric: false,
            main_enabled,
            mode_limiter_sync,
            limiter_down: false,
            manual_main_off: false,
            navi_road_limit: 0.,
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
            bvm_stock: super::bvm::StockView::default(),
            trailer_connected: false,
            trailer_count: 0,
            lane_hold: super::lane_hold::LaneHold::default(),
            lane_hold_settings: [false; 2],
            lane_hold_refresh: 0,
            motorway_frames: 0,
            virtual_shift,
            avh_latched: false,
            avh_grace: 0,
            scc_hold: false,
            pedal: super::pedal::State::default(),
            pedal_cruise_blocked: true,
            casper_fca: Default::default(),
            gear_values,
            capabilities,
            time_zone: None,
            zone: None,
        })
    }

    /// The held-paddle gap: SCC goes out with ACCMode 0 (`paddle_hold`).
    pub fn paddle_gap(&self) -> bool {
        self.paddle_hold > 0
    }

    pub fn commit(&mut self, reader: car_state::Reader<'_>) -> Result<(), Error> {
        crate::core::replace_root(&mut self.out, reader)?;
        Ok(())
    }

    pub fn update(
        &mut self,
        packets: &[Packet],
        now: u64,
    ) -> Result<Builder<HeapAllocator>, Error> {
        self.inputs.update(packets)?;
        if self.config.flags & f::CANFD != 0 {
            self.bvm_stock.observe(packets, self.config.bus.ecan);
            self.virtual_shift.observe(packets);
        }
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
        let pt = &self.inputs.pt;
        let legacy = super::vehicle_gps::supported(&pt.dbc);
        let canfd = super::vehicle_gps::supported_canfd(&pt.dbc);
        let high_rate = super::vehicle_gps::supported_high_rate(&pt.dbc);
        if legacy || canfd || high_rate {
            let source = |address: u32| super::vehicle_gps::Source {
                stamp: pt
                    .states
                    .get(&address)
                    .and_then(|s| s.timestamps.back())
                    .copied()
                    .unwrap_or(0),
                raw: pt.raw.get(&address).map_or(&[][..], Vec::as_slice),
            };
            // Not v_ego: its filter goes below zero at a stop, and that is no speed.
            let speed = f64::from(ret.reborrow_as_reader().get_v_ego_raw());
            let reverse = ret.reborrow_as_reader().get_gear_shifter()? == GearShifter::Reverse;
            self.vehicle_gps
                .update(
                    pt.last_update,
                    [
                        high_rate.then(|| source(0x2D2)),
                        legacy.then(|| source(0x374)),
                        canfd.then(|| source(0x206)),
                    ],
                    source(0x2D3),
                    pt.bus_timeout(),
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
}
