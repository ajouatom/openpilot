use crate::{
    atc::{earlier_exit, front_clear, DashedConfirm},
    double_tap::DoubleTap,
    indicator::{
        boundary::BoundaryIndicator,
        lane::{manual_boundary, MANUAL_INDICATOR_MIN_SPEED},
        observer::{ModelIndicator, ObserverInput},
    },
    lever::{
        lever_maneuver, LaneCrossing, LeverChoice, LeverForcedTurn, LeverRequestWait, OnLine,
        LATCH_SPRING_FRAMES, LEVER_LATCHED, LEVER_REQUEST_WAIT_S, STALK_QUEUE_GUARD_S,
    },
    rear_release::rear_release_distance,
    refusal::Refusal,
    side::SideState,
    turn_intent::{Take, GAP_S},
    types::{
        maximum, minimum, Config, IndicatorConfig, Input, InvalidModel, Maneuver, Navigation,
        State, DT, MIN_SPEED,
    },
};
use serde::Serialize;

/// Within this distance of an explicit turn, a waiting ATC request belongs to
/// the turn classifier.
const TURN_FIRST_M: f64 = 40.;
/// A lane seen for this long a stretch is not an emergency bay beside lane 1
/// (43 m, 3a/31) or a gap in the median (26 m, 77/107).
const NOT_A_BAY_M: f64 = 60.;
/// desireLog during a lane change: did the model's lines show the car cross?
const CROSSED: &str = "CROSSED=";
/// desireLog while the driver's lane change waits where none can go (`SideState::denied`), and
/// with `TOLD` for 2 s once he is to be told. selfdrived's lane_notice.rs and card read it.
const DENIED: &str = "DENIED=";
pub const TOLD: &str = ",TOLD";
const TOLD_FOR: u32 = 40;
/// A hand that means it pushes for 0.3 s; one that only brushes the wheel does
/// not. Six of the last ten model frames against the driver's own lane change
/// end it, six in a row toward the lit lamp ask for it again. One lever press asks
/// for one lane: neither carries the car on to the next.
const PUSH_FRAMES: u32 = 6;
const PUSH_WINDOW: u32 = (1 << 10) - 1;
const PUSH_IN_A_ROW: u32 = (1 << PUSH_FRAMES) - 1;
/// Up to here (55 km/h) a lit lamp may still mean a turn or be left from one:
/// any touch ends a waiting lane change, and a push asks for none.
const PUSH_SPEED: f64 = 55. / 3.6;
/// The model answers a request within this many frames (0.3 s).
const TOLD_FRAMES: u32 = 6;

#[derive(Serialize)]
pub struct DesireHelper {
    pub frame: u64,
    pub lane_change_state: State,
    pub lane_change_direction: u8,
    /// This frame's lane change waited on NooLaneLineGuard.
    pub noo_line_blocked: bool,
    pub lane_change_timer: f64,
    pub lane_change_ll_prob: f64,
    pub lane_change_delay: f64,
    pub maneuver_type: Maneuver,
    pub desire: u8,
    pub turn_direction: u8,
    pub enable_turn_desires: bool,
    pub turn_desire_state: bool,
    pub desire_disable_count: u32,
    pub turn_disable_count: u32,
    #[serde(skip)]
    turn_sequence: crate::turn_sequence::TurnSequence,
    pub left: SideState,
    pub right: SideState,
    pub blinker_ignore: bool,
    pub driver_blinker_state: u8,
    pub carrot_blinker_state: u8,
    pub carrot_lane_change_count: u32,
    pub carrot_cmd_index_last: i64,
    pub atc_type: String,
    pub atc_active: u8,
    pub auto_lane_change_enable: bool,
    pub next_lane_change: bool,
    pub keep_pulse_timer: f64,
    pub config: Config,
    pub prev_desire_enabled: bool,
    pub desire_log: String,
    pub lane_change_available_left: bool,
    pub lane_change_available_right: bool,
    /// joongyu01/carrot-wip-dev: a lamp opposite to ATC that neither the lever
    /// nor turnSignalDriverDirection confirmed; its change needs torque.
    pub atc_unverified_lamp: u8,
    /// The last ATC change crossed its line before it finished: the next one
    /// may start without torque on the dashed confirmation or a fresh opening.
    pub atc_repeat_crossed: bool,
    /// This frame's driver lamp that cancelled the ATC request.
    #[serde(skip)]
    atc_lamp_conflict: u8,
    #[serde(skip)]
    pub atc_dashed: DashedConfirm,
    /// carrot b90ea9e31: the driver asked for the change now waiting in
    /// preLaneChange, even if the tap has already ended.
    #[serde(skip)]
    waiting_driver_request: bool,
    /// Model frames in which the hand pushed left and right, the last in bit 0.
    #[serde(skip)]
    hand: [u32; 2],
    /// Has the car gone over the line the lever last asked it over?
    #[serde(skip)]
    asked: LaneCrossing,
    /// The hand has touched this change, or asked for it again: the lane after it
    /// takes a new lever press.
    #[serde(skip)]
    one_lane: bool,
    #[serde(skip)]
    stalk_counts: Option<[u8; 2]>,
    #[serde(skip)]
    cancel_button_count: Option<u8>,
    /// A flash after a lamp dropout still belongs to the held lever.
    #[serde(skip)]
    last_lane_stalk: u8,
    #[serde(skip)]
    queued_lane_change: u8,
    /// joongyu01/carrot-wip-dev: a double one-touch asks for a second lane
    /// change after this one.
    #[serde(skip)]
    double_tap: DoubleTap,
    /// modelV2.meta.laneChangeDouble: from the double press until the second
    /// change starts.
    #[serde(skip)]
    pub lane_change_double: bool,
    #[serde(skip)]
    finishing_timer: f64,
    #[serde(skip)]
    queued_wait: f64,
    #[serde(skip)]
    lever_wait: LeverRequestWait,
    #[serde(skip)]
    lever_forced_turn: LeverForcedTurn,
    #[serde(skip)]
    crossing: LaneCrossing,
    #[serde(skip)]
    on_line: OnLine,
    /// `crossing` for desireLog: it also watches laneChangeFinishing and never
    /// decides anything.
    #[serde(skip)]
    logged_crossing: LaneCrossing,
    /// The lever gave a request up: no lamp is the driver's until it moves again.
    #[serde(skip)]
    lever_spent: bool,
    /// The side it gave up: that lamp, still on when the lever moves to the other side,
    /// does not ask for it again.
    #[serde(skip)]
    given_up: u8,
    /// The side the lever was last latched to, and for how many frames it is not.
    #[serde(skip)]
    last_latch: (u8, u32),
    /// The driver refuses the change the model still follows, in this frame:
    /// drivingd takes it out of the model's memory.
    #[serde(skip)]
    refusal: Refusal,
    #[serde(skip)]
    pub lane_change_refused: bool,
    /// The model has forgotten the driver's change with the car still on the line, in this
    /// frame: drivingd tells it once more.
    #[serde(skip)]
    pub lane_change_again: bool,
    /// Nobody can tell the model that runs once more, so nothing waits for it.
    #[serde(skip)]
    pub asked_once: bool,
    /// Frames since then, in the same change.
    #[serde(skip)]
    told_again: Option<u32>,
    /// modelV2.meta.laneChangeBlinkerHold
    #[serde(skip)]
    pub blinker_hold_direction: u8,
    /// modelV2.meta.leverTurn: the turn desire comes from a latched lever.
    #[serde(skip)]
    pub lever_turn: bool,
    /// Physical-indicator observers (carrot `boundary_indicator_supported`:
    /// any non-passive car, or a Kick car).
    #[serde(skip)]
    pub indicator_supported: bool,
    /// Kick observers and journal-based TBT / Bluetooth authorizations.
    #[serde(skip)]
    pub kick_supported: bool,
    /// Independently verified stalk. Does not authorize remote requests.
    #[serde(skip)]
    kick_stalk: bool,
    #[serde(skip)]
    pub indicator_config: IndicatorConfig,
    #[serde(skip)]
    pub boundary_indicator: BoundaryIndicator,
    #[serde(skip)]
    pub model_indicator: ModelIndicator,
    #[serde(skip)]
    pub indicator_journal_time: f64,
    /// modelV2.meta.autoTurnSignal: an ATC- or Bluetooth-remote-originated maneuver.
    #[serde(skip)]
    pub auto_turn_signal: u8,
    #[serde(skip)]
    pub auto_turn_signal_lane_change: bool,
    /// The side of the turn under way, if the navigation asked for it itself.
    #[serde(skip)]
    route_turn: u8,
    /// The navigation is no longer sent and has no such turn: `atc_type` counts for nothing.
    #[serde(skip)]
    pub atc_silent: bool,
    /// The navigation turn of the last frame (`own_kick_turn`): 1 left, 2 right.
    #[serde(skip)]
    kick_turn: u8,
    /// carrot 1aebc9dc4: latched at a maneuver start the ATC itself began;
    /// for its audio only, never steering or lamp admission.
    #[serde(skip)]
    pub atc_lane_change: bool,
    /// carrot bd6e53745/40d6e529a: an admitted native TBT lane permission and
    /// a fresh accepted remote tap, from the ownership journal.
    #[serde(skip)]
    tbt_lane_signal: bool,
    #[serde(skip)]
    bluetooth_lane_signal: u8,
    /// The driver blinker this frame came from the TBT permission.
    #[serde(skip)]
    tbt_lane_input: bool,
    /// Tesla automatic turn signals (carrot `tesla_auto_signals`).
    #[serde(skip)]
    pub tesla: Tesla,
    /// Voice lane-change intent (carrot `AssistantLane`).
    #[serde(skip)]
    pub assistant: crate::indicator::assistant::AssistantLane,
    /// This frame's gates; drivingd's turn-intent log reads them.
    #[serde(skip)]
    pub gates: Gates,
    /// LeverTurnIntent: the last published frame's turn-intent candidate,
    /// direction (1 left, 2 right) and modelV2 time, for the next update.
    #[serde(skip)]
    pub turn_intent: Option<(u8, f64)>,
    /// That candidate is a left turn on a model whose memory it can enter old
    /// (`turn_memory`), and the latch's forced turn came from one, until the
    /// lever leaves the detent.
    #[serde(skip)]
    pub rule_turn: bool,
    #[serde(skip)]
    pub turn_by_rule: bool,
    /// Why a one-touch request went nowhere, for how many frames more the driver is told, and
    /// for how many a latched lever has waited like that.
    #[serde(skip)]
    denied: (&'static str, u32, u32),
    /// What the last update did with it; None when there was none.
    #[serde(skip)]
    pub turn_intent_take: Option<Take>,
}

/// `blocked`, `vehicle_ready` and `turn_allowed` of the last update.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Gates {
    pub blocked: bool,
    pub vehicle_ready: bool,
    pub turn_allowed: bool,
}

/// The Tesla automatic-signal state of carrot's DesireHelper.
#[derive(Clone, Debug, Default)]
pub struct Tesla {
    pub enabled: bool,
    /// modelV2.meta.autoTurnSignalDirection / RequestId.
    pub signal_direction: u8,
    pub signal_request_id: u64,
    counter: u64,
    lane_completed: bool,
    lane_direction: u8,
    app_direction: u8,
    app_wait: f64,
    app_deadline: f64,
    atc_type: String,
    driver_counts: Option<[u8; 2]>,
    manual_direction: u8,
    manual_grace: f64,
    /// `driver_lamps` of the last frame, and whether both are on because the lever was
    /// moved over the other side's lamp.
    lamps: u8,
    over_other: bool,
    journey: crate::indicator::tesla_turn::TeslaTurnJourney,
    last_wheel_event: u64,
}

impl Default for DesireHelper {
    fn default() -> Self {
        Self {
            frame: 0,
            lane_change_state: State::Off,
            lane_change_direction: 0,
            noo_line_blocked: false,
            lane_change_timer: 0.0,
            lane_change_ll_prob: 1.0,
            lane_change_delay: 0.0,
            maneuver_type: Maneuver::None,
            desire: 0,
            turn_direction: 0,
            enable_turn_desires: true,
            turn_desire_state: false,
            desire_disable_count: 0,
            turn_disable_count: 0,
            turn_sequence: Default::default(),
            left: SideState::new("left"),
            right: SideState::new("right"),
            blinker_ignore: false,
            driver_blinker_state: 0,
            carrot_blinker_state: 0,
            carrot_lane_change_count: 0,
            carrot_cmd_index_last: 0,
            atc_type: String::new(),
            atc_active: 0,
            auto_lane_change_enable: false,
            next_lane_change: false,
            keep_pulse_timer: 0.0,
            config: Config::default(),
            prev_desire_enabled: false,
            desire_log: String::new(),
            lane_change_available_left: false,
            lane_change_available_right: false,
            atc_unverified_lamp: 0,
            atc_repeat_crossed: false,
            atc_lamp_conflict: 0,
            atc_dashed: DashedConfirm::default(),
            waiting_driver_request: false,
            hand: [0; 2],
            asked: LaneCrossing::default(),
            one_lane: false,
            stalk_counts: None,
            cancel_button_count: None,
            last_lane_stalk: 0,
            queued_lane_change: 0,
            double_tap: DoubleTap::default(),
            lane_change_double: false,
            finishing_timer: 0.0,
            queued_wait: 0.0,
            lever_wait: LeverRequestWait::default(),
            lever_forced_turn: LeverForcedTurn::default(),
            crossing: LaneCrossing::default(),
            on_line: OnLine::default(),
            logged_crossing: LaneCrossing::default(),
            lever_spent: false,
            given_up: 0,
            last_latch: (0, u32::MAX),
            refusal: Refusal::default(),
            lane_change_refused: false,
            lane_change_again: false,
            asked_once: false,
            told_again: None,
            blinker_hold_direction: 0,
            lever_turn: false,
            indicator_supported: false,
            kick_supported: false,
            kick_stalk: false,
            indicator_config: IndicatorConfig::default(),
            boundary_indicator: BoundaryIndicator::new(
                None,
                manual_boundary,
                MANUAL_INDICATOR_MIN_SPEED,
            ),
            model_indicator: ModelIndicator::default(),
            indicator_journal_time: 0.,
            auto_turn_signal: 0,
            auto_turn_signal_lane_change: false,
            route_turn: 0,
            atc_silent: false,
            kick_turn: 0,
            atc_lane_change: false,
            tbt_lane_signal: false,
            bluetooth_lane_signal: 0,
            tbt_lane_input: false,
            tesla: Tesla::default(),
            assistant: crate::indicator::assistant::AssistantLane::default(),
            gates: Gates::default(),
            turn_intent: None,
            rule_turn: false,
            turn_by_rule: false,
            denied: ("", 0, 0),
            turn_intent_take: None,
        }
    }
}

impl DesireHelper {
    /// carrot's `DesireHelper(boundary_indicator_supported=...)`; `journal`
    /// is `boundary-indicator.json` as `(time, direction, mask)`.
    pub fn new(supported: bool, journal: Option<(f64, i64, Option<i64>)>) -> Self {
        Self {
            indicator_supported: supported,
            boundary_indicator: BoundaryIndicator::new(
                journal.filter(|_| supported),
                manual_boundary,
                MANUAL_INDICATOR_MIN_SPEED,
            ),
            ..Self::default()
        }
    }

    /// carrot `DesireHelper(kick_supported=...)`: also runs the observers.
    pub fn with_kick(mut self, kick: bool) -> Self {
        self.kick_supported = kick;
        self.with_kick_stalk(kick)
    }

    /// Use an independent stalk for driver intent without enabling new
    /// sources of lane-change requests.
    pub fn with_kick_stalk(mut self, supported: bool) -> Self {
        self.kick_stalk = supported;
        self
    }

    /// carrot `DesireHelper(tesla_auto_signals=...)`; `counter_ns` seeds the
    /// request id as `time.monotonic_ns()` does.
    /// carrot `AssistantLane(fingerprint=..., native_signal=...)`.
    pub fn with_assistant(mut self, fingerprint: &str, native_signal: bool) -> Self {
        self.assistant = crate::indicator::assistant::AssistantLane::new(
            crate::indicator::assistant::ROOT,
            fingerprint,
            native_signal,
        );
        self
    }

    /// The stored settings from the first frame on; `update` reads them again only at the 100th.
    pub fn with_config(mut self, config: Config) -> Self {
        self.config = config;
        self
    }

    pub fn with_tesla(mut self, enabled: bool, counter_ns: u64) -> Self {
        self.tesla.enabled = enabled;
        self.tesla.counter = counter_ns;
        self
    }

    /// carrot `_update_driver_blinker` Tesla branch: the stalk, not the lamp.
    /// `lamp` is the masked lamp, `driver_lamps` the lamp compared with the
    /// lever (the raw lamp on a Kick car, carrot 6393f9518).
    fn tesla_driver(
        &mut self,
        car: &crate::types::Car,
        lamp: u8,
        driver_lamps: u8,
        valid: bool,
    ) -> u8 {
        let t = &mut self.tesla;
        let driver = car.turn_signal_driver_direction;
        let counts = car.stalk_counts;
        let last = t.driver_counts.replace(counts);
        let (left, right) = last.map_or((false, false), |l| (counts[0] != l[0], counts[1] != l[1]));
        let press = if left != right {
            if left {
                1
            } else {
                2
            }
        } else {
            0
        };
        let before = std::mem::replace(&mut t.lamps, driver_lamps);
        if driver_lamps == 3 {
            // Hazards end a press. The other side's lamp does not where it was on alone
            // when this one was asked for: carState holds it for 0.5 s after it went out.
            let asked = match (valid && car.turn_signal_driver_valid, driver) {
                (false, _) => 0,
                (true, 0) => press,
                (true, side) => side,
            };
            let side = if asked != 0 {
                asked
            } else {
                t.manual_direction
            };
            if before != 3 {
                t.over_other = before != 0 && before + side == 3;
            }
            t.manual_grace = match asked {
                _ if !t.over_other => 0.,
                0 => t.manual_grace - DT,
                _ => 1.,
            };
            t.manual_direction = if t.manual_grace > 0. { side } else { 0 };
            lamp
        } else if !valid || !car.turn_signal_driver_valid {
            t.manual_direction = 0;
            t.manual_grace = 0.;
            0
        } else if matches!(driver, 1 | 2) || press != 0 {
            t.manual_direction = if driver != 0 { driver } else { press };
            t.manual_grace = 1.;
            t.manual_direction
        } else if driver_lamps == t.manual_direction && driver_lamps != 0 {
            t.manual_grace = 0.5;
            t.manual_direction
        } else if lamp != 3 && t.manual_grace > DT {
            t.manual_grace -= DT;
            0
        } else {
            t.manual_direction = 0;
            t.manual_grace = 0.;
            0
        }
    }

    /// carrot `_update_auto_app_request`.
    fn tesla_app_request(
        &mut self,
        input: &Input,
        remote: Option<&str>,
        driver: u8,
        stalk_press: u8,
    ) {
        let (car, nav) = (&input.car, &input.navigation);
        let new_command =
            nav.command_index != self.carrot_cmd_index_last && nav.command == "LANECHANGE";
        if new_command {
            // Consume even rejected commands: recovery must never replay an old action.
            self.carrot_cmd_index_last = nav.command_index;
        }
        let requested = match remote {
            Some("laneLeft") => 1,
            Some("laneRight") => 2,
            _ if new_command && nav.argument == "LEFT" => 1,
            _ if new_command && nav.argument == "RIGHT" => 2,
            _ => 0,
        };
        let waiting = matches!(self.lane_change_state, State::Off | State::PreLaneChange);
        let now = input.indicator.boot;
        let permitted = input.lateral_active
            && car.can_valid
            && !car.trailer_connected
            && !car.vehicle_sensors_invalid
            && car.drive
            && car.turn_signal_driver_valid
            && driver == 0
            && stalk_press == 0
            && self.tesla.manual_direction == 0
            && !(car.left_blinker && car.right_blinker)
            && (!waiting || car.v_ego >= MIN_SPEED)
            && self.desire_disable_count == 0;
        if self.tesla.app_direction != 0 && waiting {
            self.tesla.app_wait += DT;
        }
        let expired = waiting
            && self.tesla.app_direction != 0
            && (self.tesla.app_wait >= 10. || now >= self.tesla.app_deadline);
        if !permitted || expired {
            if self.tesla.app_direction != 0 && driver == 0 {
                self.lane_change_state = State::Off;
                self.lane_change_direction = 0;
            }
            self.tesla.app_direction = 0;
        }
        if requested != 0
            && permitted
            && self.tesla.app_direction == 0
            && self.lane_change_state == State::Off
            && self.tesla.signal_request_id == 0
        {
            self.tesla.app_direction = requested;
            self.tesla.app_wait = 0.;
            self.tesla.app_deadline = now + 10.;
        }
    }

    /// carrot `_update_auto_signal`.
    fn tesla_auto_signal(
        &mut self,
        input: &Input,
        atc_enabled: bool,
        atc: u8,
        driver: u8,
        previous: State,
    ) {
        let car = &input.car;
        let nav = &input.navigation;
        if self.atc_type != self.tesla.atc_type {
            self.tesla.lane_completed = false;
        }
        self.tesla.atc_type.clone_from(&self.atc_type);
        if previous == State::Finishing && self.lane_change_state != previous {
            self.tesla.lane_completed = true;
        }
        if self.lane_change_state == State::Starting && previous != self.lane_change_state {
            self.tesla.lane_completed = false;
        }
        if (self.carrot_lane_change_count > 0 || self.tesla.app_direction != 0)
            && previous == State::Off
            && self.lane_change_state == State::PreLaneChange
        {
            self.tesla.lane_completed = false;
        }
        let common = !car.cruise_cancel_state
            && car.can_valid
            && !car.trailer_connected
            && !car.vehicle_sensors_invalid
            && car.drive
            && car.turn_signal_driver_valid
            && driver == 0
            && self.tesla.manual_direction == 0
            && !(car.left_blinker && car.right_blinker)
            && self.desire_disable_count == 0;
        let stopped_hold = self.tesla.journey.direction != 0
            && input.indicator.turn_hold_allowed
            && car.standstill
            && car.v_ego.is_finite()
            && car.v_ego.abs() < 0.1
            && self.tesla.signal_request_id != 0
            && car.auto_turn_signal_ready_request_id == self.tesla.signal_request_id;
        let turn_desire = if atc_enabled && matches!(self.desire, 1 | 2) {
            self.desire
        } else {
            0
        };
        let mut direction = self
            .tesla
            .journey
            .update(crate::indicator::tesla_turn::JourneyInput {
                now: input.indicator.now,
                car,
                pose: input.indicator.turn_pose,
                nav: &self.atc_type,
                distance: Some(nav.x_dist_to_turn),
                desire: turn_desire,
                permitted: common && (input.lateral_active || stopped_hold),
                lateral_active: input.lateral_active,
            });
        let permitted = common && input.lateral_active;
        if !permitted || self.lane_change_state == State::Off || self.tesla.lane_completed {
            if !permitted && self.tesla.lane_direction != 0 {
                self.tesla.lane_completed = true;
            }
            self.tesla.lane_direction = 0;
        } else if atc_enabled
            && self.tesla.lane_direction == 0
            && (self.lane_change_state == State::PreLaneChange || previous == State::PreLaneChange)
        {
            // The FSM owns the maneuver, including a bounded App wait.
            self.tesla.lane_direction = if atc == 1 { 1 } else { 2 };
        }
        if permitted && direction == 0 && !self.tesla.journey.consumed {
            if self.tesla.lane_direction != 0 {
                direction = self.tesla.lane_direction;
            } else if !self.tesla.lane_completed
                && self.atc_active != 2
                && !self.blinker_ignore
                && !self.atc_silent
                && matches!(self.atc_type.as_str(), "atc left" | "atc right")
                && matches!(nav.x_turn_info, 1 | 2)
                && 0. < nav.x_dist_to_turn
                && nav.x_dist_to_turn <= (car.v_ego * 8. + 20.).max(40.).min(250.)
            {
                direction = if nav.x_turn_info == 1 { 1 } else { 2 };
            }
        }
        if direction != 0 && direction != self.tesla.signal_direction {
            self.tesla.counter += 1;
        }
        self.tesla.signal_direction = direction;
        self.tesla.signal_request_id = if direction != 0 {
            self.tesla.counter
        } else {
            0
        };
    }

    fn update_indicators(&mut self, input: &Input) {
        let indicator = &input.indicator;
        if self.indicator_supported && (self.frame == 1 || self.frame.is_multiple_of(20)) {
            if let Some(config) = indicator.config {
                self.indicator_config = config;
            }
        }
        let kick = self.kick_supported && self.indicator_config.kick;
        self.tbt_lane_signal =
            kick && self.indicator_config.auto_blinker_mode2 && indicator.tbt_lane_request;
        self.bluetooth_lane_signal = if kick { indicator.bluetooth_lane } else { 0 };
        if self.indicator_supported {
            // Restores masks after a restart and acknowledges low-speed TBT
            // ownership. Read every frame: a lamp the comma lights itself shows
            // up ~40 ms after it is journalled, and read once a second it was
            // taken as the driver's lever (route 00000ccf, 202 s: the turn-lane
            // request below 30 km/h was cancelled 0.1 s after it began).
            if let Some((stamp, direction)) = indicator.journal {
                let now = indicator.now;
                if stamp.is_finite()
                    && self.indicator_journal_time < stamp
                    && stamp <= now
                    && now - stamp < 20.
                    && matches!(direction, 1..=3)
                {
                    self.boundary_indicator.own(now, direction as u8);
                    self.indicator_journal_time = stamp;
                }
            }
        }
        if self.indicator_supported {
            let now = indicator.now;
            // Keep lamp isolation active even when automatic lamps are paused.
            let busy = input.car.auto_blinker_paused
                || matches!(self.lane_change_state, State::Starting | State::Finishing);
            let config = self.indicator_config;
            self.boundary_indicator.update(
                now,
                &input.car,
                &input.model,
                config.boundary,
                indicator.valid,
                busy,
            );
            if self
                .model_indicator
                .active
                .as_ref()
                .is_some_and(|a| a.source() == "manual")
                && !config.boundary
            {
                self.model_indicator.active = None;
            }
            let manual_edge = self.boundary_indicator.request_direction;
            self.model_indicator.update(
                ObserverInput {
                    now,
                    car: &input.car,
                    model: &input.model,
                    valid: indicator.valid,
                    lateral_active: input.lateral_active,
                    desire_enabled: config.model_desire,
                    path_enabled: config.model_path,
                    busy,
                    manual_edge,
                    command_curvature: indicator.curvature,
                    feedback: indicator.feedback.as_ref(),
                    manual_turn_enabled: config.manual_turn,
                    yaw_rate: indicator.yaw_rate,
                    manual_minimum: config.manual_minimum,
                },
                &mut self.boundary_indicator,
            );
        } else if self.boundary_indicator.blocked != 0 || !self.boundary_indicator.initialized {
            // Expire a voice-owned lamp mask without PE-only geometry observation.
            self.boundary_indicator.update(
                indicator.now,
                &input.car,
                &input.model,
                false,
                indicator.assistant_valid,
                false,
            );
        }
    }

    /// `indicatorPrepareDirection/Source`: display only, never actuation.
    pub fn indicator_preparation(&self) -> (u8, &'static str) {
        if self.model_indicator.active.is_some() {
            return (0, "");
        }
        let config = self.indicator_config;
        let mut preparation = self.model_indicator.candidate.filter(|(_, source)| {
            if *source == "model_path" {
                config.model_path
            } else {
                config.model_desire
            }
        });
        if config.boundary {
            if let Some(episode) = &self.boundary_indicator.episode {
                preparation = Some((episode.direction, "manual"));
            }
        }
        if config.manual_turn {
            if let Some(candidate) = self.model_indicator.manual_turn.candidate {
                preparation = Some(candidate);
            }
        }
        preparation.unwrap_or((0, ""))
    }
    /// The model frames in which the hand pushed toward `side`, the last in bit 0.
    fn pushes(&self, side: u8) -> u32 {
        match side {
            1 => self.hand[0],
            2 => self.hand[1],
            _ => 0,
        }
    }

    fn kick_uses_stalk(&self) -> bool {
        self.kick_stalk && (self.indicator_config.kick || self.boundary_indicator.blocked != 0)
    }

    /// Side of a lever press since the last update. The lamp cannot show a press while
    /// already flashing; the counters can, and never miss a press between updates.
    /// With both lamps on it may only end a request, see `update`.
    fn stalk_press(&mut self, car: &crate::types::Car, valid: bool) -> u8 {
        let counts = car.stalk_counts;
        let Some(last) = self.stalk_counts.replace(counts) else {
            return 0;
        };
        if self.tesla.enabled || self.kick_uses_stalk() {
            let (left, right) = (counts[0] != last[0], counts[1] != last[1]);
            if !valid || !car.turn_signal_driver_valid || left == right {
                return 0;
            }
            let direction = if left { 1 } else { 2 };
            let driver = car.turn_signal_driver_direction;
            return if driver == 0 || driver == direction {
                direction
            } else {
                0
            };
        }
        if counts[0] != last[0] {
            1
        } else if counts[1] != last[1] {
            2
        } else {
            0
        }
    }

    /// card's `kick_pulse` lights a navigation turn only when this side's mask bit is set: taken
    /// once as the turn is announced, so the lamp never reads back as the driver's blinker (a
    /// lane change or a turn of its own). It stays until the lamp has been dark for 1 s, also
    /// through a long red light. A lamp that the driver already lit stays the driver's: not
    /// owned, no kick (joongyu01/carrot-wip-dev 3e3cf45e0).
    fn own_kick_turn(
        &mut self,
        atc_type: &str,
        car: &crate::types::Car,
        driver_enabled: bool,
        now: f64,
    ) {
        let side = match atc_type {
            "turn left" if !self.atc_silent => 1,
            "turn right" if !self.atc_silent => 2,
            _ => 0,
        };
        let lamps = u8::from(car.left_blinker) | u8::from(car.right_blinker) << 1;
        if side != self.kick_turn
            && side != 0
            && self.indicator_config.kick_model
            && !driver_enabled
            && lamps & !self.boundary_indicator.blocked == 0
        {
            self.boundary_indicator.own(now, side);
        }
        self.kick_turn = side;
    }

    fn atc_blinker(
        &mut self,
        navigation: &Navigation,
        driver: u8,
        remote: Option<&str>,
        stale: bool,
    ) -> (u8, bool) {
        let kind = navigation.atc_type.as_str();
        // What is no longer sent asks for nothing new. A turn of its own goes on, as does
        // a lane change, which needs no asking once it has begun.
        self.atc_silent = stale && self.route_turn == 0;
        let asks = !self.atc_silent;
        let tesla = self.tesla.enabled;
        let app = self.tesla.app_direction;
        let mut blinker = 0;
        if tesla && app != 0 {
            blinker = app;
        } else if self.carrot_lane_change_count > 0 {
            blinker = self.carrot_blinker_state;
        } else if !tesla && matches!(remote, Some("laneLeft" | "laneRight")) {
            self.carrot_lane_change_count = 4;
            self.carrot_blinker_state = if remote == Some("laneLeft") { 1 } else { 2 };
            blinker = self.carrot_blinker_state;
        } else if !tesla
            && navigation.command_index != self.carrot_cmd_index_last
            && navigation.command == "LANECHANGE"
        {
            self.carrot_cmd_index_last = navigation.command_index;
            // joongyu01/carrot-wip-dev: any argument other than "LEFT" asks
            // for the right lane.
            self.carrot_lane_change_count = 4;
            self.carrot_blinker_state = if navigation.argument == "LEFT" { 1 } else { 2 };
            blinker = self.carrot_blinker_state;
        } else if matches!(kind, "turn left" | "turn right") {
            if self.atc_active != 2 && asks {
                blinker = if kind == "turn left" { 1 } else { 2 };
                self.atc_active = 1;
                self.blinker_ignore = false;
            }
        } else if matches!(kind, "fork left" | "fork right" | "atc left" | "atc right") {
            if self.atc_active != 2 && asks {
                blinker = if matches!(kind, "fork left" | "atc left") {
                    1
                } else {
                    2
                };
                self.atc_active = 1;
            }
        } else {
            self.atc_active = 0;
        }
        // A driver lamp against ATC cancels it; one the lever did not confirm
        // (atc_unverified_lamp) still needs torque to change lanes.
        self.atc_lamp_conflict = 0;
        if driver != 0 && blinker != 0 && driver != blinker {
            blinker = 0;
            self.atc_active = 2;
            if self.carrot_lane_change_count == 0 && app == 0 {
                self.atc_lamp_conflict = driver;
            }
        }
        let mut enabled = matches!(blinker, 1 | 2);
        if tesla && app != 0 && !matches!(self.lane_change_state, State::Off | State::PreLaneChange)
        {
            // The FSM now owns execution: keep the side for torque cancel only.
            enabled = false;
        }
        if driver == 0 {
            self.blinker_ignore = false;
        }
        if self.blinker_ignore {
            blinker = 0;
            enabled = false;
        }
        if self.atc_type != kind && !(tesla && app != 0) {
            enabled = false;
        }
        self.atc_type.clone_from(&navigation.atc_type);
        (blinker, enabled)
    }

    fn sides(&mut self, input: &Input) {
        let model = &input.model;
        for (index, side) in [&mut self.left, &mut self.right].into_iter().enumerate() {
            let (outer, current) = if index == 0 { (0, 1) } else { (3, 2) };
            side.update_geometry(
                &model.lane_lines[outer],
                model.lane_line_probs[outer],
                &model.lane_lines[current],
                &model.road_edges[index],
                model.lane_line_probs[current],
            );
            let (line, blindspot) = if index == 0 {
                (input.car.left_lane_line, input.car.left_blindspot)
            } else {
                (input.car.right_lane_line, input.car.right_blindspot)
            };
            side.update_line(line);
            side.update_obstacles(
                input.car.v_ego,
                &input.leads[index],
                blindspot,
                self.config.bsd < 0,
                &input.objects[index],
                rear_release_distance(
                    input.car.long_dist[index],
                    input.car.rear_long_dist[index],
                    input.car.blindspot_vision[index],
                ),
            );
            let line_allowed = if self.config.line_check >= 1 {
                matches!(side.lane_line_info_mod, 0 | 5)
            } else {
                // On a motorway or its ramp the stock camera reads white lines as
                // yellow for seconds (77/226): a lane seen beyond the line, with no
                // car beside, outweighs its colour. The median's own yellow line
                // does not read dashed there (0.1 of 6403 s), so at any other
                // one the lane has to be longer than a bay.
                let seen_m = side.lane_exist_count.counter as f64 * DT * input.car.v_ego;
                let dashed = matches!(side.lane_line_info_mod, 0 | 5);
                side.lane_line_info_raw.div_euclid(10) != 2
                    || (input.atc.motorway_or_ramp
                        && side.lane_available
                        && seen_m > if dashed { 0. } else { NOT_A_BAY_M }
                        && side.bsd_hold_counter == 0
                        && !side.side_object_detected)
            };
            side.compute_available(line_allowed, self.config.bsd < 0);
            side.update_triggers();
        }
        self.lane_change_available_left = self.left.lane_change_available;
        self.lane_change_available_right = self.right.lane_change_available;
    }

    pub fn update(
        &mut self,
        input: &Input,
        mut config: impl FnMut() -> Config,
        mut command: impl FnMut(bool) -> Option<String>,
    ) -> Result<u8, InvalidModel> {
        // An update that fails validation leaves nothing of an older frame.
        self.gates = Gates::default();
        self.desire_log.clear();
        self.lane_change_refused = false;
        self.lane_change_again = false;
        // A turn-intent candidate is taken by this update or never.
        let intent = self.turn_intent.take();
        let by_rule = std::mem::take(&mut self.rule_turn);
        self.turn_intent_take = None;
        input.validate()?;
        self.frame = self.frame.wrapping_add(1);
        self.noo_line_blocked = false;
        if self.frame.is_multiple_of(100) {
            self.config = config();
        }
        self.update_indicators(input);
        self.carrot_lane_change_count = self.carrot_lane_change_count.saturating_sub(1);
        self.lane_change_delay = maximum(0.0, self.lane_change_delay - DT);
        let car = &input.car;
        let below_speed = car.v_ego < MIN_SPEED;
        let trailer = car.trailer_connected;
        self.sides(input);
        if trailer {
            self.left.lane_change_available = false;
            self.right.lane_change_available = false;
            self.lane_change_available_left = false;
            self.lane_change_available_right = false;
            self.auto_lane_change_enable = false;
            self.next_lane_change = false;
            self.desire_log = "TRAILER:MANEUVER_BLOCKED".to_owned();
        }
        self.turn_desire_state = input.model.desire_state[1] + input.model.desire_state[2] > 0.1;
        // joongyu01/carrot-wip-dev `_check_desire_state`: past 80 deg of wheel with
        // the model's turn rate easing, the turn desire stays off for 10 s.
        if self.maneuver_type == Maneuver::Turn
            && car.steering_angle_deg.abs() > 80.0
            && input.model.orientation_rate_z[15].abs() < input.model.orientation_rate_z[5].abs()
        {
            self.turn_disable_count = 200;
        } else {
            self.turn_disable_count = self.turn_disable_count.saturating_sub(1);
        }
        let guidance = input
            .turn_navigation
            .as_ref()
            .filter(|_| input.lateral_active && input.indicator.atc_valid && car.can_valid);
        let next_turn = self.turn_sequence.update(
            input.indicator.now,
            guidance,
            [car.v_ego, car.steering_angle_deg],
            input.indicator.yaw_rate,
        );
        let raw_lamps = u8::from(car.left_blinker) + 2 * u8::from(car.right_blinker);
        // joongyu01/carrot-wip-dev `_update_driver_blinker`: a lamp the comma
        // journalled as its own is never the driver's, whatever lit it.
        let lamp = self.boundary_indicator.filter_lamp(raw_lamps);
        // The driver's lane-crossing Kick sends its lamp without a journal.
        // Require independent stalk evidence even when the mask is empty.
        let driver_input_valid = !self.kick_stalk || (input.indicator.valid && car.can_valid);
        let (last_lamps, last_asked) = (self.tesla.lamps, self.tesla.manual_direction);
        let mut driver = if self.tesla.enabled || self.kick_uses_stalk() {
            let driver_lamps = if self.kick_stalk { raw_lamps } else { lamp };
            // Grace bridges a press to its first flash only. Once a
            // confirmed lamp goes dark it cannot lend its press to a Kick.
            if self.kick_stalk && raw_lamps == 0 && self.driver_blinker_state != 0 {
                self.tesla.manual_grace = 0.;
            }
            let verified = self.tesla_driver(car, lamp, driver_lamps, driver_input_valid);
            // Keep the existing lamp edge for ordinary presses. A masked
            // lamp still permits the verified lever to override ownership.
            if self.kick_stalk && self.boundary_indicator.blocked == 0 && verified != lamp {
                0
            } else {
                verified
            }
        } else {
            if self.kick_stalk {
                self.tesla.lamps = 0;
                self.tesla.manual_direction = 0;
                self.tesla.manual_grace = 0.;
                self.tesla.driver_counts = Some(car.stalk_counts);
            }
            lamp
        };
        // An admitted native TBT signal or an explicit remote tap is
        // intentional input, unlike manual/model/low-speed indication: it needs
        // the real lamp and a neutral, valid driver lever; ordinary lane, BSD,
        // torque and FSM admission still follows (carrot bd6e53745, 40d6e529a).
        self.tbt_lane_input = false;
        let requested = if self.bluetooth_lane_signal != 0 {
            self.bluetooth_lane_signal
        } else if self.tbt_lane_signal {
            2
        } else {
            0
        };
        let authorized_remote = requested != 0
            && driver_input_valid
            && raw_lamps == requested
            && driver == 0
            && self.tesla.manual_direction == 0
            && car.v_ego >= MIN_SPEED
            && (self.bluetooth_lane_signal != 0 || !car.steering_pressed)
            && car.blinker_lever == 0
            && car.turn_signal_driver_valid
            && car.turn_signal_driver_direction == 0;
        if authorized_remote {
            driver = requested;
            self.tbt_lane_input = self.tbt_lane_signal && self.bluetooth_lane_signal == 0;
        }
        let mut driver_changed = driver != self.driver_blinker_state;
        let last_driver = std::mem::replace(&mut self.driver_blinker_state, driver);
        let mut driver_enabled = matches!(driver, 1 | 2) && self.config.need_torque >= 0;
        let previous_state = self.lane_change_state;
        let pressed = self.stalk_press(car, driver_input_valid);
        // With both lamps on a press asks for nothing: they may be the hazards.
        let physical_stalk_press =
            if raw_lamps == 3 && (self.tesla.enabled || self.kick_uses_stalk()) {
                0
            } else {
                pressed
            };
        let stalk_press = if self.kick_stalk && car.turn_signal_driver_valid {
            physical_stalk_press
        } else {
            self.boundary_indicator.filter_lamp(physical_stalk_press)
        };
        let lever = car.blinker_lever;
        // During a change only the crossing, finishing and double-tap
        // queue rules below may authorize another lane.
        if stalk_press != 0 && matches!(previous_state, State::Off | State::PreLaneChange) {
            self.last_lane_stalk = 0;
        }
        self.double_tap.press(stalk_press, lever, self.frame);
        let forced_turn = self.lever_forced_turn.update(lever, car.blinker_lamp);
        if self.lever_wait.update(
            self.config.lever_wait,
            stalk_press,
            lever,
            driver,
            self.lane_change_state,
            self.config.delay_tenths * 0.1,
        ) {
            // One-touch request timed out: ignore the lamp until it goes dark.
            driver_enabled = false;
            driver_changed = false;
        }
        // The lever to the other side gives up the driver's waiting change, or any change
        // before its line that runs or, over on the screen, is still followed by the model.
        // A tap asks for nothing else, however late its lamp follows; latched, or pressed
        // again, the lever asks for its side as always.
        let (latch_side, unlatched) = self.last_latch;
        let latched = lever == LEVER_LATCHED;
        let latches = latched && unlatched != 0;
        self.last_latch = if latched {
            (car.turn_signal_driver_direction, 0)
        } else {
            // The first press tells whether the lever sprang.
            let side = if pressed == 0 { latch_side } else { 0 };
            (side, unlatched.saturating_add(1))
        };
        if pressed != 0 || latches {
            self.lever_spent = false;
        }
        if driver != self.given_up
            || pressed == driver
            || latches && car.turn_signal_driver_direction == driver
        {
            self.given_up = 0;
        }
        let waited = match previous_state {
            State::PreLaneChange if last_driver == self.lane_change_direction => last_driver,
            _ => 0,
        };
        let runs = matches!(previous_state, State::Starting | State::Finishing);
        let followed = self.refusal.follow(runs, &input.model.lane_lines);
        let waits =
            previous_state == State::PreLaneChange && last_driver == self.lane_change_direction;
        let side = match previous_state {
            State::PreLaneChange if waits => self.lane_change_direction,
            State::PreLaneChange => 0,
            _ => followed,
        };
        // Let go, a latched lever can spring into the other detent (6f/35): that refuses no
        // running change and asks for nothing.
        let sprung = pressed + latch_side == 3 && unlatched < LATCH_SPRING_FRAMES;
        if sprung {
            self.lever_spent = !latched;
        }
        let refused = side != 0
            && (pressed + side == 3 && !sprung
                || latches && car.turn_signal_driver_direction + side == 3);
        // Against the lamp that our Kick lit for a lane change by hand a tap means that
        // lamp: 4 of 4 drivers stayed, 6 of 6 who latched the lever went (100 h).
        let kick_lamp = previous_state == State::Off
            && last_asked == 0
            && self.boundary_indicator.blocked == 0
            && pressed != 0
            && last_lamps + pressed == 3;
        // CANCEL gives up what the driver still waits for, the next lane included. Only
        // the press counts: a lever moved after it asks as always.
        let count = car.cancel_button_count;
        let cancel = self
            .cancel_button_count
            .replace(count)
            .is_some_and(|last| last != count);
        if cancel {
            self.queued_lane_change = 0;
            self.double_tap = DoubleTap::default();
        }
        let gave_up = refused || cancel && waits;
        if gave_up {
            self.given_up = side;
        }
        if gave_up || kick_lamp {
            self.lever_spent = cancel || !latched;
            self.lane_change_refused = refused && followed == side;
            self.double_tap = DoubleTap::default();
        }
        let spent = self.lever_spent || driver != 0 && driver == self.given_up;
        if gave_up || spent && !authorized_remote {
            driver_enabled = false;
            driver_changed = false;
        }
        // The route's request to the side the lever gives up goes with it, as it does once
        // the lamp of the other side is on.
        let kind = input.navigation.atc_type.as_str();
        let sides = [
            ["turn left", "fork left", "atc left"],
            ["turn right", "fork right", "atc right"],
        ];
        if refused && sides[usize::from(side) - 1].contains(&kind) {
            self.atc_active = 2;
        }
        // The hand refuses a change before its line by its own measure.
        let push = match car.steering_torque {
            _ if !car.steering_pressed => 0,
            torque if torque > 0. => 1,
            _ => 2,
        };
        let held = latched && car.turn_signal_driver_direction == followed;
        if self.lane_change_refused {
            self.refusal = Refusal::default();
        } else if self.refusal.by_hand(push, held) {
            self.lane_change_refused = true;
            if runs {
                self.lane_change_state = State::Off;
            }
        }
        let mut lever_decided_turn = false;
        let remote_allowed = input.lateral_active && car.can_valid && !below_speed && !trailer;
        let mut remote = command(remote_allowed);
        // carrot 9ded8689a: a Tesla's right wheel asks as the Bluetooth remote does, once.
        let event = car.wheel_lane_event;
        if event.unsigned_abs() > self.tesla.last_wheel_event {
            self.tesla.last_wheel_event = event.unsigned_abs();
            let age = input.indicator.boot - event.unsigned_abs() as f64 * 1e-9;
            if remote.is_none()
                && remote_allowed
                && !driver_enabled
                && stalk_press == 0
                && lever == 0
                && (0. ..0.15).contains(&age)
            {
                remote = Some(if event > 0 { "laneRight" } else { "laneLeft" }.to_owned());
            }
        }
        // Separate authenticated voice intent: never synthesize remote events,
        // steering torque or a lamp acknowledgement; all FSM gates remain.
        let now = input.indicator.now;
        let assistant_direction = {
            let voice_side = self.assistant.active.as_ref().map(|a| a.direction.as_str());
            let opposite_torque = car.steering_pressed
                && match voice_side {
                    Some("left") => car.steering_torque < 0.,
                    Some("right") => car.steering_torque > 0.,
                    _ => false,
                };
            let owned = !self.assistant.signal_id().is_empty();
            let raw_lamps = u8::from(car.left_blinker) | (u8::from(car.right_blinker) << 1);
            let expected = if owned {
                if voice_side == Some("left") {
                    1
                } else {
                    2
                }
            } else {
                0
            };
            if owned
                && raw_lamps != 0
                && raw_lamps != expected
                && !(lever != 0 || physical_stalk_press != 0)
            {
                // Unexplained opposite/hazard feedback must not re-enter as a driver request.
                self.boundary_indicator.own(now, raw_lamps);
                driver = 0;
                driver_changed = false;
                driver_enabled = false;
            }
            let lever_input = lever != 0 || physical_stalk_press != 0;
            let signal_driver_busy = !self.tesla.enabled
                && ((raw_lamps != 0 && raw_lamps != expected)
                    || (lever_input && !self.assistant.own_tap(now, car)));
            let nav = &input.navigation;
            let side_state =
                |side: &SideState, blindspot: bool| crate::indicator::assistant::SideState {
                    available: side.lane_change_available && side.lane_change_available_geom,
                    blindspot: (blindspot && !side.bsd_rear_receding)
                        || side.bsd_hold_counter != 0
                        || side.side_object_detected,
                };
            let state = crate::indicator::assistant::State {
                valid: input.indicator.assistant_valid
                    && car.can_valid
                    && !car.vehicle_sensors_invalid,
                lateral_active: input.lateral_active,
                drive: car.drive,
                trailer,
                speed: car.v_ego,
                phase: match self.lane_change_state {
                    State::Off => "off",
                    State::PreLaneChange => "preLaneChange",
                    State::Starting => "laneChangeStarting",
                    State::Finishing => "laneChangeFinishing",
                },
                driver_busy: driver_enabled || stalk_press != 0 || opposite_torque,
                indicator_driver_busy: signal_driver_busy,
                driver_override: stalk_press != 0
                    || opposite_torque
                    || (owned && signal_driver_busy),
                other_request: remote.is_some()
                    || self.desire_disable_count != 0
                    || self.turn_desire_state
                    || self.turn_direction != 0
                    || !matches!(
                        nav.atc_type.as_str(),
                        "" | "none" | "none prepare" | "straight" | "straight prepare"
                    )
                    || (nav.command == "LANECHANGE"
                        && nav.command_index != self.carrot_cmd_index_last),
                left: side_state(&self.left, car.left_blindspot),
                right: side_state(&self.right, car.right_blindspot),
            };
            let (direction, cancel) = self.assistant.before(now, &state);
            if cancel {
                self.carrot_lane_change_count = 0;
                self.tesla.app_direction = 0;
                if self.lane_change_state == State::PreLaneChange {
                    self.lane_change_state = State::Off;
                    self.lane_change_direction = 0;
                }
            }
            if let Some(d) = &direction {
                remote = Some(if d == "left" { "laneLeft" } else { "laneRight" }.to_owned());
            }
            direction
        };
        if self.tesla.enabled {
            self.tesla_app_request(input, remote.as_deref(), driver, stalk_press);
        }
        let earlier_exit = earlier_exit(
            &input.atc,
            &input.navigation.atc_type,
            input.navigation.x_dist_to_turn,
            [car.left_lane_line, car.right_lane_line],
        );
        let (atc, atc_enabled) = self.atc_blinker(
            &input.navigation,
            driver,
            remote.as_deref(),
            input.indicator.navigation_stale,
        );
        self.own_kick_turn(&input.navigation.atc_type, car, driver_enabled, now);
        let confirmed_driver = lever != 0
            || physical_stalk_press != 0
            || (car.turn_signal_driver_valid && car.turn_signal_driver_direction == driver);
        // A tap can end before the lamp does: the driver owns the whole wait,
        // even with matching turn guidance.
        if previous_state != State::PreLaneChange {
            self.waiting_driver_request = false;
        }
        if driver_enabled && (confirmed_driver || self.bluetooth_lane_signal != 0) {
            self.waiting_driver_request = true;
        }
        if driver != self.atc_unverified_lamp || confirmed_driver {
            self.atc_unverified_lamp = 0;
        }
        if !confirmed_driver && self.atc_lamp_conflict != 0 {
            self.atc_unverified_lamp = self.atc_lamp_conflict;
        }
        let mut enabled = driver_enabled || atc_enabled;
        let blinker = if driver_enabled { driver } else { atc };
        for (frames, sign) in self.hand.iter_mut().zip([1., -1.]) {
            let toward = car.steering_pressed && car.steering_torque * sign > 0.;
            *frames = *frames << 1 | u32::from(toward);
        }
        let asks = !self.prev_desire_enabled
            || (driver_enabled && (driver_changed || stalk_press == blinker));
        if asks {
            self.asked = LaneCrossing::default();
            self.one_lane = false;
        }
        if blinker != 0 {
            self.asked.update(&input.model.lane_lines, blinker == 1);
        }
        let held_stalk = self.kick_uses_stalk()
            && driver_enabled
            && self.last_lane_stalk == blinker
            && self.queued_lane_change != blinker
            && !authorized_remote;
        let side = match blinker {
            1 => Some(&self.left),
            2 => Some(&self.right),
            _ => None,
        };
        let atc_requested = atc_enabled
            && self.tesla.app_direction == 0
            && matches!(
                self.atc_type.as_str(),
                "fork left" | "fork right" | "atc left" | "atc right"
            );
        // joongyu01/carrot-wip-dev: a left ATC change (fork left, atc left)
        // starts only on the driver's torque.
        let atc_manual_only = atc_requested
            && !driver_enabled
            && matches!(self.atc_type.as_str(), "fork left" | "atc left");
        let atc_only = atc_requested && !driver_enabled;
        // A right ATC change crosses a dashed line without torque only after
        // the complete admission held for DASHED_CONFIRM_S (re-evaluated, not
        // a one-frame line edge: a yellow dashed -> white dashed change has no
        // edge, nor does a dashed line reached while BSD or geometry blocks).
        let right_atc = atc_only
            && blinker == 2
            && matches!(self.atc_type.as_str(), "fork right" | "atc right");
        let target = usize::from(blinker != 1);
        let target_bsd = if blinker == 1 {
            car.left_blindspot
        } else {
            car.right_blindspot || input.atc.right_rear_blocked
        };
        let line_stamp = car.lane_line_info_mono_time as f64 * 1e-9;
        let target_front_clear = front_clear(
            input.atc.radar_error,
            input.objects[target]
                .iter()
                .chain(std::iter::once(&input.leads[target])),
        );
        let inputs_clear = right_atc
            && self.lane_change_state == State::PreLaneChange
            && self.config.need_torque == 0
            && (!self.next_lane_change || self.atc_repeat_crossed)
            && input.indicator.atc_valid
            && input.lateral_active
            && car.can_valid
            && !trailer
            && car.v_ego.is_finite()
            && !below_speed
            && !car.steering_pressed
            && self.desire_disable_count == 0
            && !car.cruise_cancel_state
            && car.drive
            && !car.steer_fault_temporary
            && !car.steer_fault_permanent
            && line_stamp > 0.
            && (0. ..0.35).contains(&(now - line_stamp))
            && side.is_some_and(|side| {
                side.lane_change_available
                    && side.bsd_hold_counter == 0
                    && !side.side_object_detected
            })
            && !target_bsd
            && input.atc.rear_inputs_available
            && target_front_clear;
        // Only known white/blue dashed lines qualify for the continuous retry:
        // Hyundai type 0 is an ordinary dashed line, type 5 DLM inner-dashed;
        // colour 0 is unknown.
        let dashed_clear = inputs_clear
            && side.is_some_and(|side| matches!(side.lane_line_info_raw, 10 | 15 | 30 | 35));
        let dashed_ready = self.atc_dashed.update(now, dashed_clear);
        let retry_blocked =
            atc_only && side.is_some_and(|side| !matches!(side.lane_line_info_mod, 0 | 5));
        let mut auto_trigger = false;
        if let Some(side) = side.filter(|_| enabled && !trailer) {
            auto_trigger = if self.carrot_lane_change_count > 0
                || (self.tesla.enabled && self.tesla.app_direction != 0)
            {
                side.lane_change_available
            } else {
                self.auto_lane_change_enable
                    && !atc_manual_only
                    && side.edge_available
                    && (side.lane_available_trigger || side.lane_appeared)
                    && !side.side_object_detected
                    && side.bsd_hold_counter == 0
            };
            self.desire_log = format!(
                "{}:ALC={}, ",
                side.name,
                if self.auto_lane_change_enable {
                    "True"
                } else {
                    "False"
                }
            );
        } else {
            self.auto_lane_change_enable = false;
            self.next_lane_change = false;
        }
        // The fork cue may already say "canceled" when the driver's countersteer
        // is sampled, and the live blinker side is then gone: the executing ATC
        // change's direction, never a new lamp, decides this veto.
        let left_change = self.lane_change_direction == 1;
        let right_change = self.lane_change_direction == 2;
        let cancel_atc = self.atc_lane_change
            && matches!(previous_state, State::Starting | State::Finishing)
            && (refused
                || (left_change && self.atc_type == "fork left canceled")
                || (right_change && self.atc_type == "fork right canceled")
                || (car.steering_pressed
                    && ((left_change && car.steering_torque < 0.)
                        || (right_change && car.steering_torque > 0.))));
        if cancel_atc {
            self.atc_active = 2;
            self.blinker_ignore = true;
            self.atc_dashed.count = 0;
            self.atc_repeat_crossed = false;
            self.next_lane_change = false;
            self.lane_change_ll_prob = 1.0;
        }
        let vehicle_ready = car.can_valid
            && car.driving_gear
            && !car.vehicle_sensors_invalid
            && car.v_ego.is_finite()
            && car.v_ego >= 0.;
        let blocked = cancel_atc
            || gave_up
            || !input.lateral_active
            || self.lane_change_timer > 10.0
            || trailer
            || self.desire_disable_count > 0;
        // The announced turn after the one that set the count (`turn_sequence`).
        let next_turn = next_turn.is_some_and(|side| {
            atc_enabled
                && atc == side
                && blinker == side
                && input.navigation.atc_type == if side == 1 { "turn left" } else { "turn right" }
        });
        // Input::validate guarantees at least 16 samples.
        let turn_allowed = !blocked
            && vehicle_ready
            && self.enable_turn_desires
            && (self.turn_disable_count == 0 || next_turn)
            && [0_usize, 5, 10, 15]
                .into_iter()
                .all(|i| input.model.orientation_rate_z[i].is_finite());
        self.gates = Gates {
            blocked,
            vehicle_ready,
            turn_allowed,
        };
        // LeverTurnIntent: the last frame's candidate makes this latch the
        // forced turn only where the gesture would give a turn now.
        self.turn_intent_take = intent.map(|(direction, t)| {
            let latched = lever == LEVER_LATCHED
                && car.turn_signal_driver_valid
                && car.turn_signal_driver_direction == direction
                && driver_enabled
                && blinker == direction
                && (0. ..=GAP_S).contains(&(now - t));
            let lever_turn = lever_maneuver(lever, car.v_ego, self.config.latched_turn, true).0
                == Some(LeverChoice::Turn);
            let take = Take::decide(
                self.config.lever_turn_intent,
                latched,
                // On the left the detector itself tells a turn from a lane change
                // that waits or has just begun; one to the right goes on.
                self.lane_change_state == State::Off
                    || direction == 1 && self.lane_change_direction != 2,
                self.gates,
                lever_turn,
            );
            // The score saw the last frame; the warning may have come on in this one.
            if take == Take::Applied && by_rule && self.left.bsd_hold_counter > 0 {
                Take::CarBeside
            } else {
                take
            }
        });
        let applied = self.turn_intent_take == Some(Take::Applied);
        if applied {
            self.lever_forced_turn.force();
            // The driver turns out of a left change that waits or has just begun.
            self.lane_change_state = State::Off;
        }
        self.turn_by_rule = lever == LEVER_LATCHED && (self.turn_by_rule || (applied && by_rule));
        // A stop drops steering assist and the turn with it. With a car in the left
        // blind spot it does not come back with them: the detector asks anew.
        let lost = self.turn_by_rule
            && self.desire == 0
            && !applied
            && turn_allowed
            && self.left.bsd_hold_counter > 0;
        if lost {
            self.lever_forced_turn = LeverForcedTurn::default();
            self.turn_by_rule = false;
        }
        let forced_turn = (forced_turn || applied) && !lost;
        if blocked {
            self.lane_change_state = State::Off;
            self.lane_change_direction = 0;
            self.turn_direction = 0;
            self.maneuver_type = Maneuver::None;
        } else {
            let mut new_type = match side.filter(|_| enabled) {
                Some(side) => classify(
                    input,
                    side,
                    self.turn_desire_state,
                    if self.atc_silent { "" } else { &self.atc_type },
                    self.maneuver_type,
                ),
                None => Maneuver::None,
            };
            if self.tesla.enabled && self.tesla.app_direction != 0 {
                new_type = Maneuver::LaneChange;
            }
            if self.assistant.active.as_ref().is_some_and(|a| !a.began)
                && new_type != Maneuver::LaneChange
            {
                self.assistant.publish(now, "rejected", "not_a_lane_change");
                self.carrot_lane_change_count = 0;
                self.tesla.app_direction = 0;
                enabled = false;
                new_type = Maneuver::None;
            }
            // BlinkerLatchedTurn: the driver's lever replaces the speed/lane-line guess.
            let (lever_type, lever_undecided) = if driver_enabled && side.is_some() {
                lever_maneuver(lever, car.v_ego, self.config.latched_turn, forced_turn)
            } else {
                (None, false)
            };
            let atc_turn_here = self.atc_type
                == if blinker == 1 {
                    "turn left"
                } else {
                    "turn right"
                };
            // The navigation turn to this side is already asked of the model.
            // A lever to the same side agrees with it; read as a lane change it
            // dropped the turn request 21 m before the corner (route 59
            // 2206.8, 12-20). Farther away, or before the turn is asked, the
            // lever still changes lanes first.
            let agrees = atc_enabled
                && atc_turn_here
                && self.maneuver_type == Maneuver::Turn
                && input.navigation.x_dist_to_turn <= TURN_FIRST_M
                && car.v_ego <= self.config.latched_turn;
            match lever_type.filter(|_| !agrees || forced_turn) {
                Some(LeverChoice::Turn) => new_type = Maneuver::Turn,
                Some(LeverChoice::LaneChange) => new_type = Maneuver::LaneChange,
                None => {}
            }
            lever_decided_turn = lever_type == Some(LeverChoice::Turn);
            // carrot b90ea9e31: at an explicit turn an opening passes the 2.5 m
            // lane gate before the turn classifier's 4 m gate. The waiting ATC
            // request is left to that classifier instead of starting a lane
            // change. A crossing, a fork and the driver's request are untouched.
            let neutral_lamp = self.kick_supported
                && input.indicator.valid
                && car.turn_signal_driver_valid
                && car.turn_signal_driver_direction == 0
                && !confirmed_driver;
            let pending_turn = side.filter(|_| {
                atc_enabled
                    && !self.waiting_driver_request
                    && (!driver_enabled || neutral_lamp)
                    && remote.is_none()
                    && self.carrot_lane_change_count == 0
                    && self.tesla.app_direction == 0
                    && self.lane_change_state == State::PreLaneChange
                    && atc_turn_here
                    && (0. ..=TURN_FIRST_M).contains(&input.navigation.x_dist_to_turn)
            });
            if let Some(side) = pending_turn.filter(|_| new_type == Maneuver::Turn) {
                let against = car.steering_pressed
                    && if blinker == 1 {
                        car.steering_torque < 0.
                    } else {
                        car.steering_torque > 0.
                    };
                let clear = input.indicator.atc_valid
                    && car.can_valid
                    && !earlier_exit
                    && !target_bsd
                    && !input.atc.blindspot_oem[target]
                    && !side.side_object_detected
                    && side.bsd_hold_counter == 0
                    && !against
                    && target_front_clear;
                if !clear {
                    new_type = Maneuver::LaneChange;
                }
            }
            let pending_turn = pending_turn.is_some();
            if self.maneuver_type == Maneuver::LaneChange
                && new_type == Maneuver::Turn
                && !matches!(
                    self.lane_change_state,
                    State::PreLaneChange | State::Starting
                )
            {
                self.maneuver_type = Maneuver::Turn;
                self.lane_change_state = State::Off;
            } else if matches!(self.lane_change_state, State::Off | State::PreLaneChange) {
                self.maneuver_type = new_type;
            }
            if enabled && self.maneuver_type == Maneuver::Turn && self.enable_turn_desires {
                self.lane_change_state = State::Off;
                if turn_allowed {
                    self.turn_direction = if blinker == 1 { 1 } else { 2 };
                    self.lane_change_direction = self.turn_direction;
                } else {
                    self.turn_direction = 0;
                    self.lane_change_direction = 0;
                }
            } else {
                self.turn_direction = 0;
                match self.lane_change_state {
                    State::Off => {
                        // A lever press while the lamp still flashes has no lamp
                        // edge but is a fresh request, and so is a push toward the
                        // lit lamp (77/241) with a lane seen there, unless the car
                        // slows for a corner (o04b0/101) or is over the line it was
                        // asked over (o0043/19); an ATC request alone never starts
                        // again until it rises again.
                        if let Some(side) = side.filter(|side| {
                            enabled
                                && (asks
                                    || (driver_enabled
                                        && self.asked.since < 0.
                                        && self.pushes(blinker) & PUSH_IN_A_ROW == PUSH_IN_A_ROW
                                        && car.v_ego > PUSH_SPEED
                                        && car.a_ego > -1.
                                        && side.lane_available
                                        && side.lane_change_available))
                                && !below_speed
                        }) {
                            self.one_lane = !asks;
                            self.lane_change_state = State::PreLaneChange;
                            self.lane_change_direction = blinker;
                            self.lane_change_ll_prob = 1.0;
                            self.lane_change_delay = self.config.delay_tenths * 0.1;
                            self.auto_lane_change_enable = last_lane(side);
                            // On a lamp dropout, resume the same torque/queue
                            // policy as a continuous lever through Finishing.
                            self.next_lane_change = held_stalk;
                        }
                    }
                    State::PreLaneChange => {
                        if let Some(side) = side {
                            self.lane_change_direction = blinker;
                            if self.next_lane_change && driver_enabled && stalk_press == blinker {
                                self.next_lane_change = false;
                            }
                            let torque = car.steering_pressed
                                && if blinker == 1 {
                                    car.steering_torque > 0.0
                                } else {
                                    car.steering_torque < 0.0
                                };
                            let bsd_active = side.bsd_hold_counter > 0 && self.config.bsd >= 0;
                            let clear = (side.lane_available || side.edge_available)
                                && !side.side_object_detected
                                && !bsd_active;
                            // A new lane can trigger ATC, but must pass the
                            // current LaneLineCheck policy.
                            let geometry_release =
                                atc_only && auto_trigger && side.lane_change_available_geom;
                            // In a tunnel announced as no-lane-change, or just
                            // after a roundabout sign, nothing starts without
                            // the driver's own steering torque.
                            let line_release = ((atc_requested && driver_enabled)
                                || geometry_release)
                                && clear
                                && !car.lane_change_banned;
                            // A fresh opening can also admit a repeat after a
                            // confirmed crossing, apart from the dashed
                            // confirmation; a remote command is never an opening.
                            let repeat_ready = dashed_ready
                                || (geometry_release
                                    && inputs_clear
                                    && self.carrot_lane_change_count == 0
                                    && !matches!(side.lane_line_info_mod, 0 | 5));
                            // Arm automatic ATC only once this side is the last
                            // lane, and keep it so a lane appearing later starts it.
                            if atc_only && last_lane(side) {
                                self.auto_lane_change_enable = true;
                            }
                            if !enabled || below_speed {
                                self.lane_change_state = State::Off;
                                self.lane_change_direction = 0;
                            } else {
                                let solid = self.config.line_check >= 2
                                    && !side.lane_change_available_geom
                                    && (side.lane_available || side.edge_available);
                                // A BSD/radar release starts pure ATC only once
                                // armed at a last lane, never across a solid or
                                // unknown line.
                                let block_released = side.lane_change_available_released
                                    && (driver_enabled || self.auto_lane_change_enable)
                                    && !retry_blocked;
                                let gate = (side.lane_change_available_geom
                                    && self.lane_change_delay == 0.0)
                                    || side.lane_line_info_edge_detect
                                    || solid
                                    || block_released
                                    || line_release;
                                let available = side.lane_change_available || line_release;
                                let start = if solid {
                                    line_release
                                        || (torque && !(bsd_active && self.config.bsd == 1))
                                } else if bsd_active {
                                    torque && self.config.bsd != 1
                                } else if self.config.need_torque > 0
                                    || (self.next_lane_change && !repeat_ready)
                                    || car.lane_change_banned
                                {
                                    // A held blinker's next lane needs torque;
                                    // ATC's next lane after a crossing may go on
                                    // the dashed confirmation or a fresh opening.
                                    torque
                                } else if driver_enabled && self.atc_unverified_lamp == blinker {
                                    torque && available
                                } else if driver_enabled {
                                    available
                                } else {
                                    (torque
                                        || (!atc_manual_only
                                            && (auto_trigger
                                                || side.lane_line_info_edge_detect
                                                || block_released
                                                || dashed_ready)))
                                        && available
                                };
                                // Only automatic Tesla requests wait for their own
                                // echoed, physically confirmed lamp session.
                                let signal_ready = !self.tesla.enabled
                                    || driver_enabled
                                    || (self.tesla.signal_request_id != 0
                                        && car.auto_turn_signal_ready_request_id
                                            == self.tesla.signal_request_id);
                                let mut can_start = vehicle_ready
                                    && gate
                                    && start
                                    && !lever_undecided
                                    && signal_ready
                                    && self.pushes(3 - blinker) & 1 == 0;
                                if pending_turn && !torque {
                                    can_start = false;
                                }
                                // Automatic ATC never starts beside the car's own
                                // BSD, into an earlier exit or across a yellow line.
                                // Right ATC across an OEM-typed line needs the dashed
                                // confirmation on a dashed line and fresh inputs on
                                // any other; raw 0 (no OEM lane type) keeps the
                                // geometry admission.
                                if can_start && atc_only && !torque {
                                    can_start = !earlier_exit
                                        && !input.atc.blindspot_oem[target]
                                        && side.lane_line_info_raw.div_euclid(10) != 2;
                                    if right_atc && side.lane_line_info_raw != 0 {
                                        can_start &= if matches!(side.lane_line_info_mod, 0 | 5) {
                                            dashed_ready
                                        } else {
                                            inputs_clear
                                        };
                                    }
                                }
                                // NooLaneLineGuard: the NOO model sees a solid or yellow
                                // line on that side; the change waits for a dashed one.
                                self.noo_line_blocked = noo_line_guarded(
                                    self.config.noo_line_guard,
                                    driver_enabled,
                                    input.navigation.noo_line_block,
                                    blinker,
                                );
                                if self.noo_line_blocked {
                                    can_start = false;
                                }
                                if can_start
                                    && assistant_direction.is_some()
                                    && !self.tesla.enabled
                                    && self.assistant.signal_route() != "ordinary"
                                {
                                    // Reserve our lamp before publishing its intent: a
                                    // delayed blink must never become driver input.
                                    self.boundary_indicator.own(now, blinker);
                                    let d = assistant_direction.as_deref().unwrap_or_default();
                                    can_start = self.assistant.request_signal(now, d, car);
                                } else if !self.assistant.signal_id().is_empty() {
                                    // Once armed, losing admission cancels the attempt.
                                    can_start = false;
                                    self.assistant.publish(
                                        now,
                                        "rejected",
                                        "lane_conditions_changed",
                                    );
                                    self.carrot_lane_change_count = 0;
                                    self.lane_change_state = State::Off;
                                    self.lane_change_direction = 0;
                                }
                                if can_start {
                                    if self.indicator_config.kick_model
                                        && !driver_enabled
                                        && !(car.left_blinker || car.right_blinker)
                                    {
                                        // card's kick_pulse lights this side on
                                        // the Starting edge only when this mask
                                        // bit rides in the same modelV2: the
                                        // kicked lamp must never read back as
                                        // the driver's blinker.
                                        self.boundary_indicator.own(now, blinker);
                                    }
                                    if self.kick_uses_stalk() && driver_enabled {
                                        self.last_lane_stalk = blinker;
                                    }
                                    self.lane_change_state = State::Starting;
                                }
                            }
                        } else {
                            self.lane_change_state = State::Off;
                            self.lane_change_direction = 0;
                        }
                    }
                    State::Starting => {
                        // A press before the centre crossed the line re-lights this
                        // change's lamp and is ignored, never a second request.
                        let since = self
                            .crossing
                            .update(&input.model.lane_lines, self.lane_change_direction == 1);
                        if stalk_press != 0 && since >= 0.0 {
                            self.queued_lane_change = stalk_press;
                        }
                        if since >= 0.0 {
                            self.refusal.crossed();
                        }
                        self.lane_change_ll_prob =
                            maximum(self.lane_change_ll_prob - 2.0 * DT, 0.0);
                        self.on_line
                            .update(&input.model, car, self.lane_change_direction == 1);
                        self.told_again = self.told_again.map(|frames| frames + 1);
                        if input.lane_change_prob < 0.02 && self.lane_change_ll_prob < 0.01 {
                            // Between coloured guide lines the model takes the line itself
                            // for the middle of a lane and stops there until its memory of
                            // the request runs out (83/60). As if the lever were pressed
                            // again, but once and only where it would start at once. At
                            // less speed the lines tell too little of the way sideways.
                            self.lane_change_again = !self.asked_once
                                && self.told_again.is_none()
                                && since < 0.0
                                && self.on_line.stuck()
                                && driver_enabled
                                && blinker == self.lane_change_direction
                                && vehicle_ready
                                && car.v_ego > PUSH_SPEED
                                && !car.lane_change_banned
                                && side.is_some_and(|side| {
                                    side.lane_available && side.lane_change_available
                                });
                            if self.lane_change_again {
                                self.told_again = Some(0);
                                // The model follows it anew, and so does the driver's no.
                                self.refusal.watch(self.lane_change_direction);
                            } else if self.told_again.is_none_or(|frames| frames > TOLD_FRAMES) {
                                self.lane_change_state = State::Finishing;
                                self.finishing_timer = 0.0;
                            }
                        }
                    }
                    State::Finishing => {
                        self.finishing_timer += DT;
                        let crossed = self.crossing.since >= 0.0;
                        if stalk_press != 0
                            && (crossed || self.finishing_timer >= STALK_QUEUE_GUARD_S)
                        {
                            self.queued_lane_change = stalk_press;
                        }
                        self.lane_change_ll_prob = minimum(self.lane_change_ll_prob + DT, 1.0);
                        if self.lane_change_ll_prob > 0.99 {
                            self.lane_change_direction = 0;
                            let queued = driver_enabled && self.queued_lane_change == blinker;
                            if enabled && (queued || !self.one_lane) {
                                self.lane_change_state = State::PreLaneChange;
                                self.lane_change_direction = blinker;
                                self.next_lane_change = !queued;
                                if queued {
                                    self.asked = LaneCrossing::default();
                                    self.one_lane = false;
                                }
                                self.atc_repeat_crossed = crossed;
                                if right_atc {
                                    // Re-arm only at the new last lane: the
                                    // previous opening may still be visible.
                                    self.auto_lane_change_enable = false;
                                }
                                self.queued_wait = 0.0;
                            } else {
                                self.lane_change_state = State::Off;
                            }
                        }
                    }
                }
            }
        }
        if matches!(self.lane_change_state, State::Off | State::PreLaneChange) {
            self.lane_change_timer = 0.0;
        } else {
            self.lane_change_timer += DT;
        }
        self.left.commit_last();
        self.right.commit_last();
        self.prev_desire_enabled = enabled;
        // A running change is judged by its own side: its lamp may be dark by now.
        // The driver's own outlives a touch until the car is over the line with
        // the lamp still on, and the hand that was still pushing when it was asked
        // for (77/220); `cancel_atc` ends ATC's above. Before the line `Refusal` says
        // when it ends, for the screen, the lamp and the model's memory at once.
        let running = matches!(self.lane_change_state, State::Starting | State::Finishing);
        let (asked, outlives) = if running {
            let before_line = self.crossing.since < 0.;
            (self.lane_change_direction, before_line || blinker == 0)
        } else {
            let to_asked_lane = driver_enabled && self.asked.since < 0.;
            (blinker, to_asked_lane && car.v_ego > PUSH_SPEED)
        };
        let against = self.pushes(3 - asked);
        let long = (against & PUSH_WINDOW).count_ones() >= PUSH_FRAMES
            && !(running && self.refusal.watches());
        if against & 1 != 0
            && (long || !outlives)
            && previous_state != State::Off
            && self.lane_change_state != State::Off
        {
            self.lane_change_direction = 0;
            self.lane_change_state = State::Off;
            self.blinker_ignore = true;
        } else if against & 1 != 0 {
            self.one_lane = true;
        }
        if matches!(self.lane_change_state, State::Off | State::PreLaneChange) {
            self.crossing = LaneCrossing::default();
            self.on_line = OnLine::default();
            self.told_again = None;
        }
        if self.lane_change_state == State::PreLaneChange && self.queued_lane_change != 0 {
            self.queued_wait += DT;
        }
        if self.lane_change_state == State::Off
            || (self.lane_change_state == State::Starting && previous_state == State::PreLaneChange)
            || (self.lane_change_state == State::PreLaneChange
                && (self.queued_wait >= LEVER_REQUEST_WAIT_S || self.queued_lane_change != blinker))
        {
            self.queued_lane_change = 0;
        }
        self.lane_change_double = self.double_tap.settle(
            self.lane_change_state,
            previous_state,
            blinker,
            self.frame,
            &mut self.queued_lane_change,
        );
        let hold = self.lever_wait.update_hold(self.lane_change_state, blinker);
        self.blinker_hold_direction = if self.queued_lane_change != 0 {
            self.queued_lane_change
        } else {
            hold
        };
        if self.lane_change_state == State::Off && self.turn_direction == 0 {
            self.lane_change_direction = 0;
        }
        self.lever_turn = lever_decided_turn && self.turn_direction != 0;
        self.desire = if self.turn_direction != 0 {
            self.lane_change_direction = self.turn_direction;
            self.turn_direction
        } else if matches!(self.lane_change_state, State::Starting | State::Finishing)
            && self.lane_change_direction != 0
        {
            self.lane_change_direction + 2
        } else {
            0
        };
        if self.tesla.enabled {
            self.tesla_auto_signal(input, atc_enabled, atc, driver, previous_state);
            if self.lane_change_state == State::Off || self.tesla.lane_completed {
                self.tesla.app_direction = 0;
            }
        }
        // Missing feedback is not completion; the caller reports unknown.
        let phase = match self.lane_change_state {
            State::Off => "off",
            State::PreLaneChange => "preLaneChange",
            State::Starting => "laneChangeStarting",
            State::Finishing => "laneChangeFinishing",
        };
        let direction = match self.lane_change_direction {
            1 => "left",
            2 => "right",
            _ => "none",
        };
        let crossed = self.crossing.since >= 0.;
        self.assistant.after(now, phase, direction, crossed);
        if matches!(self.lane_change_state, State::Off | State::Starting) {
            self.keep_pulse_timer = 0.0;
        } else if self.lane_change_state == State::PreLaneChange {
            self.keep_pulse_timer += DT;
            if self.keep_pulse_timer > 1.0 {
                self.keep_pulse_timer = 0.0;
            } else if matches!(self.desire, 5 | 6) {
                self.desire = 0;
            }
        }
        // Origin is latched before injected lamps can look like driver input.
        // preLaneChange is excluded: indicate only actual lane changes.
        let turning = matches!(self.desire, 1 | 2);
        let changing = matches!(self.lane_change_state, State::Starting | State::Finishing);
        if turning {
            // A turn asked since then has the memory to itself.
            self.refusal = Refusal::default();
        } else if changing && !runs {
            self.lane_change_refused |= self.refusal.watch(self.lane_change_direction);
        }
        // A new text drops the request for a frame, so this one is always to its side.
        let route_asks = atc_enabled && !driver_enabled && !self.atc_silent;
        self.route_turn = match self.desire {
            side @ (1 | 2) if route_asks || side == self.route_turn => side,
            _ => 0,
        };
        // laneChangeFinishing only means the model's lane-change probability
        // fell; 28 of 282 changes in the 12-16 to 12-22 logs ended like that
        // without the lines ever moving over. Say in desireLog whether they
        // did. The last laneChangeFinishing frame holds the verdict.
        if changing {
            let left = self.lane_change_direction == 1;
            let since = self.logged_crossing.update(&input.model.lane_lines, left);
            self.desire_log.push_str(CROSSED);
            self.desire_log
                .push_str(if since >= 0. { "True" } else { "False" });
        } else {
            self.logged_crossing = LaneCrossing::default();
        }
        // A one-touch request ran out where no lane change can go, or a latched lever has waited
        // as long there: 2 of 3 that look like that at first start after all (110 h). At less
        // speed a latched lever may mean a turn. The second lane of a double tap is not told of:
        // the driver got the first, and one press can count as two. Nor is a line that the hand
        // can still start it over: with LaneLineCheck 2, or where the route asks for it too.
        let waits = self.lane_change_state == State::PreLaneChange && driver_enabled;
        let denied = match if waits { blinker } else { waited } {
            1 => self.left.denied(),
            2 => self.right.denied(),
            _ => "",
        };
        let hand_starts = self.config.line_check >= 2 || atc_requested && !car.lane_change_banned;
        let denied = if denied == "line" && hand_starts {
            ""
        } else {
            denied
        };
        let (why, told, waiting) = &mut self.denied;
        let latched = lever == LEVER_LATCHED && car.v_ego > PUSH_SPEED;
        *waiting = if waits && latched && !denied.is_empty() {
            waiting.saturating_add(1)
        } else {
            0
        };
        // What ran out is over with any new wait, change, turn or cancel.
        if stalk_press != 0
            || cancel
            || blocked
            || self.lane_change_state != State::Off
            || self.desire != 0
        {
            *told = 0;
        } else if self.lever_wait.ran_out {
            (*why, *told) = (denied, TOLD_FOR);
        } else {
            *told = told.saturating_sub(1);
        }
        let held = f64::from(*waiting) * DT - LEVER_REQUEST_WAIT_S;
        let (why, tells) = if waits {
            (denied, (0. ..f64::from(TOLD_FOR) * DT).contains(&held))
        } else {
            (*why, true)
        };
        if !why.is_empty() && (waits || *told > 0) {
            let told = if tells { TOLD } else { "" };
            self.desire_log += &format!("{DENIED}{why}{told}");
        }
        // Record the initiator once: a matching route or releasing the driver's
        // lever during a manual change must not make it an ATC announcement
        // (carrot 1aebc9dc4).
        if !changing {
            self.atc_lane_change = false;
        } else if !matches!(previous_state, State::Starting | State::Finishing) {
            self.atc_lane_change = assistant_direction.is_none()
                && self.tesla.app_direction == 0
                && self.carrot_lane_change_count == 0
                && ((atc_enabled && !driver_enabled && atc_only)
                    || (self.tbt_lane_input && driver_enabled && physical_stalk_press == 0));
        }
        let continuing = if self.auto_turn_signal_lane_change {
            changing
        } else {
            turning
        };
        if !continuing || self.lane_change_direction != self.auto_turn_signal {
            self.auto_turn_signal = 0;
            // Left behind, it made card take every later change for ATC's own.
            self.auto_turn_signal_lane_change = false;
        }
        if self.auto_turn_signal == 0 && atc_enabled && !driver_enabled && self.atc_active == 1 {
            if turning && matches!(self.atc_type.as_str(), "turn left" | "turn right") {
                self.auto_turn_signal = self.lane_change_direction;
                self.auto_turn_signal_lane_change = false;
            } else if self.lane_change_state == State::Starting && atc_only {
                self.auto_turn_signal = self.lane_change_direction;
                self.auto_turn_signal_lane_change = true;
            }
        }
        Ok(self.desire)
    }
}

/// NooLaneLineGuard: whether a lane change toward `blinker` (1 left, 2 right)
/// waits on the NOO aux head's solid or yellow line. 1 holds automatic
/// changes only, 2 the driver's too.
pub fn noo_line_guarded(guard: i32, driver: bool, block: [bool; 2], blinker: u8) -> bool {
    let side = match blinker {
        1 => block[0],
        2 => block[1],
        _ => false,
    };
    side && (guard >= 2 || (guard == 1 && !driver))
}

/// No lane on this side: the outer line has been missing for a while and
/// there is no room to the road edge.
fn last_lane(side: &SideState) -> bool {
    side.lane_exist_count.counter <= 0 && !side.lane_change_available_geom
}

/// joongyu01/carrot-wip-dev `classify_maneuver_type`: a turn needs two or
/// more turn points and the road edge over 4 m away on that side, or an ATC
/// turn within 20 m below 35 km/h with no lane beside the car.
fn classify(
    input: &Input,
    side: &SideState,
    turn_desire: bool,
    atc: &str,
    old: Maneuver,
) -> Maneuver {
    let speed = input.car.v_ego * 3.6;
    let mut score = i32::from(speed < 30.0 || (speed < 40.0 && input.car.a_ego < -1.0));
    score += i32::from(speed < 40.0 && !side.lane_available && !side.edge_available);
    score += i32::from(speed < 40.0 && side.lane_exist_count.counter < 10);
    score += i32::from(turn_desire);
    let atc_turn = matches!(atc, "turn left" | "turn right");
    if atc_turn {
        score += 2;
    } else if matches!(atc, "fork left" | "fork right" | "atc left" | "atc right") {
        score -= 2;
    }
    if score < 2 {
        return Maneuver::LaneChange;
    }
    // Urban 90-degree corners keep the road edge within 2.5 m until the car is
    // already turning: near an ATC turn at turn speed in the outer lane the
    // turn desire comes at once.
    let distance = input.navigation.x_dist_to_turn;
    let atc_turn_imminent =
        atc_turn && (0.0..=20.0).contains(&distance) && speed < 35.0 && !side.lane_available;
    if side.dist_to_edge_far > 4.0 || atc_turn_imminent {
        Maneuver::Turn
    } else {
        old
    }
}

/// LeverTurnIntent: a turn-intent candidate and the update after it.
#[cfg(test)]
mod lever_turn_tests {
    use super::DesireHelper;
    use crate::{
        turn_intent::Take,
        types::{Config, Input, Maneuver},
    };

    /// 20 km/h, below lane-change speed, lateral control on.
    fn road() -> Input {
        let mut input = Input::default();
        input.car.v_ego = 20. / 3.6;
        input.car.turn_signal_driver_valid = true;
        input
    }

    /// The right lever latched: its lamp on, the verified lever right.
    fn latched() -> Input {
        let mut input = road();
        input.car.blinker_lever = 2;
        input.car.right_blinker = true;
        input.car.turn_signal_driver_direction = 2;
        input
    }

    struct Drive {
        helper: DesireHelper,
        now: f64,
        /// The helper after each update, serialized, and its meta.leverTurn.
        states: Vec<String>,
    }

    impl Drive {
        /// BlinkerLatchedTurn 50 km/h, LeverTurnIntent `on`.
        fn new(on: bool) -> Self {
            let mut helper = DesireHelper::new(false, None);
            helper.config = Config {
                latched_turn: 50. / 3.6,
                lever_turn_intent: on,
                ..Config::default()
            };
            Self {
                helper,
                now: 100.,
                states: Vec::new(),
            }
        }

        fn step(&mut self, input: &Input) {
            self.now += 0.05;
            let mut input = input.clone();
            input.indicator.now = self.now;
            let config = self.helper.config.clone();
            self.helper
                .update(&input, move || config.clone(), |_| None)
                .expect("valid model");
            let state = serde_json::to_string(&self.helper).expect("serializable");
            self.states
                .push(format!("{state} {}", self.helper.lever_turn));
        }

        fn run(&mut self, input: &Input, frames: usize) {
            for _ in 0..frames {
                self.step(input);
            }
        }

        /// drivingd's hand-over of a right candidate after this frame.
        fn candidate(&mut self) {
            self.helper.turn_intent = Some((2, self.now));
        }
    }

    #[test]
    fn a_candidate_turns_the_latch_on_the_next_update_until_the_lever_is_released() {
        let mut drive = Drive::new(true);
        drive.run(&latched(), 10);
        assert_eq!(
            drive.helper.maneuver_type,
            Maneuver::LaneChange,
            "a plain latch"
        );
        assert_eq!(drive.helper.desire, 0);
        drive.candidate();
        drive.step(&latched());
        assert_eq!(drive.helper.turn_intent_take, Some(Take::Applied));
        assert_eq!(drive.helper.turn_intent, None);
        assert_eq!((drive.helper.desire, drive.helper.lever_turn), (2, true));
        for _ in 0..40 {
            drive.step(&latched());
            assert_eq!(drive.helper.turn_intent_take, None);
            assert_eq!(drive.helper.desire, 2, "held like the gesture");
        }
        drive.step(&road());
        assert_eq!(drive.helper.desire, 0, "released");
        drive.run(&latched(), 20);
        assert_eq!(drive.helper.desire, 0, "the next latch is plain again");
    }

    /// Every frame, the take's included, is as without the candidate.
    #[test]
    fn a_candidate_that_is_not_taken_changes_nothing() {
        let cases: [(Take, bool, fn(&mut Drive, &mut Input)); 11] = [
            (Take::SettingOff, false, |_, _| {}),
            (Take::LatchEnded, true, |_, input| *input = road()),
            (Take::LatchEnded, true, |_, input| {
                input.car.right_blinker = false;
                input.car.left_blinker = true;
                input.car.turn_signal_driver_direction = 1;
            }),
            (Take::LatchEnded, true, |_, input| {
                input.car.turn_signal_driver_valid = false
            }),
            (Take::LatchEnded, true, |drive, _| drive.now += 0.2),
            (Take::LaneChange, true, |drive, _| {
                drive.helper.lane_change_state = crate::types::State::Starting
            }),
            (Take::Blocked, true, |_, input| input.lateral_active = false),
            (Take::NotVehicleReady, true, |_, input| {
                input.car.can_valid = false
            }),
            (Take::NotTurnAllowed, true, |_, input| {
                input.model.orientation_rate_z[5] = f64::NAN
            }),
            (Take::LatchedTurnSpeed, true, |drive, _| {
                drive.helper.config.latched_turn = 15. / 3.6
            }),
            (Take::LatchedTurnSpeed, true, |drive, _| {
                drive.helper.config.latched_turn = 0.
            }),
        ];
        for (take, on, change) in cases {
            let [with, without] = [true, false].map(|candidate| {
                let mut drive = Drive::new(on);
                drive.run(&latched(), 10);
                if candidate {
                    drive.candidate();
                }
                let mut next = latched();
                change(&mut drive, &mut next);
                drive.step(&next);
                assert_eq!(drive.helper.turn_intent_take, candidate.then_some(take));
                drive.helper.config.latched_turn = 50. / 3.6;
                drive.run(&latched(), 40);
                drive.states
            });
            assert_eq!(with, without, "{take:?}");
        }
    }

    #[test]
    fn a_left_candidate_takes_over_from_a_lane_change() {
        let mut left = latched();
        (left.car.right_blinker, left.car.left_blinker) = (false, true);
        left.car.turn_signal_driver_direction = 1;
        for state in [
            crate::types::State::PreLaneChange,
            crate::types::State::Starting,
            crate::types::State::Finishing,
        ] {
            let mut drive = Drive::new(true);
            drive.run(&left, 10);
            drive.helper.lane_change_state = state;
            drive.helper.lane_change_direction = 1;
            drive.helper.turn_intent = Some((1, drive.now));
            drive.helper.rule_turn = true;
            drive.step(&left);
            assert_eq!(drive.helper.turn_intent_take, Some(Take::Applied));
            assert_eq!((drive.helper.desire, drive.helper.lever_turn), (1, true));
            drive.run(&left, 20);
            assert_eq!((drive.helper.desire, drive.helper.turn_by_rule), (1, true));
            let mut off = left.clone();
            off.car.blinker_lever = 0;
            drive.step(&off);
            assert!(!drive.helper.turn_by_rule);
        }
        let mut drive = Drive::new(true);
        drive.run(&left, 10);
        drive.helper.lane_change_state = crate::types::State::Finishing;
        drive.helper.lane_change_direction = 2;
        drive.helper.turn_intent = Some((1, drive.now));
        drive.step(&left);
        assert_ne!(drive.helper.turn_intent_take, Some(Take::Applied));
    }

    #[test]
    fn a_left_candidate_waits_for_a_car_that_came_up_after_its_score() {
        let left = with_lever(road(), 1, 2);
        let mut beside = left.clone();
        beside.car.left_blindspot = true;
        // The other cars' rules do not look beside the car; the gesture does not either.
        for (scored, input, take, desire) in [
            (true, &left, Take::Applied, 1),
            (false, &beside, Take::Applied, 1),
            (true, &beside, Take::CarBeside, 0),
        ] {
            let mut drive = Drive::new(true);
            let ask = |drive: &mut Drive, input: &Input| {
                drive.helper.turn_intent = Some((1, drive.now));
                drive.helper.rule_turn = scored;
                drive.step(input);
                (drive.helper.turn_intent_take, drive.helper.desire)
            };
            drive.run(&left, 10);
            assert_eq!(ask(&mut drive, input), (Some(take), desire));
            if desire == 0 {
                // Like the detector: 2 s after the warning, and then only when asked anew.
                drive.run(&left, 39);
                assert_eq!(ask(&mut drive, &left), (Some(Take::Applied), 1));
            }
        }
    }

    /// Steering assist drops out at a stop: the request comes back with it, but
    /// not beside a car. Then nothing says that the car turns, until it is asked anew.
    #[test]
    fn a_left_request_comes_back_after_a_stop_only_with_nothing_beside() {
        let mut left = with_lever(road(), 1, 2);
        for beside in [false, true] {
            let mut drive = Drive::new(true);
            let ask = |drive: &mut Drive, input: &Input| {
                drive.helper.turn_intent = Some((1, drive.now));
                drive.helper.rule_turn = true;
                drive.step(input);
                assert_eq!((drive.helper.desire, drive.helper.turn_by_rule), (1, true));
            };
            drive.run(&left, 10);
            ask(&mut drive, &left);
            // Asked for already, a car that comes up changes nothing.
            left.car.left_blindspot = beside;
            drive.run(&left, 20);
            assert_eq!(drive.helper.desire, 1);
            left.lateral_active = false;
            drive.run(&left, 40);
            assert_eq!(drive.helper.desire, 0);
            left.lateral_active = true;
            for _ in 0..100 {
                drive.step(&left);
                let turn = (drive.helper.desire, drive.helper.lever_turn);
                assert_eq!(turn, (u8::from(!beside), !beside));
                left.car.left_blindspot = false;
            }
            if beside {
                ask(&mut drive, &left);
            }
        }
    }

    /// 20 km/h, "turn right" from navigation in 15 m, no lane on the right.
    fn nav_turn() -> Input {
        let mut input = road();
        input.navigation.atc_type = "turn right".into();
        input.navigation.x_dist_to_turn = 15.;
        input
    }

    fn with_lever(mut input: Input, side: u8, position: u8) -> Input {
        input.car.blinker_lever = position;
        input.car.left_blinker = side == 1;
        input.car.right_blinker = side == 2;
        input.car.turn_signal_driver_direction = side;
        input
    }

    #[test]
    fn a_lever_toward_the_running_navigation_turn_keeps_it() {
        for on in [false, true] {
            let mut drive = Drive::new(on);
            drive.run(&nav_turn(), 5);
            assert_eq!(drive.helper.desire, 2);
            // A latch passes the one-touch detent; past the turn point too.
            let mut past = with_lever(nav_turn(), 2, 2);
            past.navigation.x_dist_to_turn = -20.;
            for (input, frames) in [
                (with_lever(nav_turn(), 2, 1), 3),
                (with_lever(nav_turn(), 2, 2), 40),
                (past, 20),
                (nav_turn(), 5),
            ] {
                for _ in 0..frames {
                    drive.step(&input);
                    assert_eq!(drive.helper.desire, 2);
                    assert!(!drive.helper.lever_turn);
                }
            }
            // The turn phase is over: the lever left on is a lane change again.
            drive.step(&latched());
            assert_eq!(drive.helper.desire, 0);
            assert_eq!(drive.helper.maneuver_type, Maneuver::LaneChange);
        }
    }

    #[test]
    fn other_levers_near_a_navigation_turn_act_as_before() {
        // The opposite side cancels the turn, and it does not come back.
        let mut drive = Drive::new(true);
        drive.run(&nav_turn(), 5);
        drive.step(&with_lever(nav_turn(), 1, 2));
        assert_eq!(drive.helper.desire, 0);
        drive.run(&nav_turn(), 5);
        assert_eq!(drive.helper.desire, 0);
        // Still 41 m away, above BlinkerLatchedTurn, or before the turn is
        // asked of the model: the driver changes lanes.
        for case in 0..3 {
            let mut drive = Drive::new(true);
            let mut input = nav_turn();
            if case < 2 {
                drive.run(&input, 5);
                assert_eq!(drive.helper.desire, 2);
            }
            match case {
                0 => input.navigation.x_dist_to_turn = 41.,
                1 => input.car.v_ego = 51. / 3.6,
                _ => {}
            }
            drive.run(&with_lever(input, 2, 2), 5);
            assert_ne!(drive.helper.desire, 2, "case {case}");
            assert_eq!(drive.helper.maneuver_type, Maneuver::LaneChange);
        }
    }

    /// One-touch, the lamp lit - dark - lit, then latched: a turn as before,
    /// LeverTurnIntent on or off.
    #[test]
    fn the_one_touch_gesture_still_turns() {
        let turns = [false, true].map(|on| {
            let mut drive = Drive::new(on);
            let mut touch = road();
            touch.car.blinker_lever = 1;
            touch.car.right_blinker = true;
            for lamp in [2, 2, 0, 0, 2] {
                touch.car.blinker_lamp = lamp;
                drive.step(&touch);
                assert_eq!(drive.helper.desire, 0);
            }
            let mut latch = latched();
            latch.car.blinker_lamp = 2;
            drive.run(&latch, 20);
            (drive.helper.desire, drive.helper.lever_turn)
        });
        assert_eq!(turns, [(2, true); 2]);
    }
}

#[cfg(test)]
mod lane_command_tests {
    use super::DesireHelper;
    use crate::types::Navigation;

    /// joongyu01/carrot-wip-dev `_update_atc_blinker`.
    #[test]
    fn a_lane_change_command_other_than_left_asks_for_the_right_lane() {
        for (argument, expected) in [
            ("LEFT", 1),
            ("RIGHT", 2),
            ("", 2),
            ("CANCEL", 2),
            ("left", 2),
        ] {
            let mut helper = DesireHelper::new(false, None);
            let navigation = Navigation {
                command_index: 7,
                command: "LANECHANGE".into(),
                argument: argument.into(),
                ..Navigation::default()
            };
            let (blinker, _) = helper.atc_blinker(&navigation, 0, None, false);
            assert_eq!(blinker, expected, "{argument:?}");
            assert_eq!(helper.carrot_cmd_index_last, 7, "{argument:?} is consumed");
        }
    }

    /// joongyu01/carrot-wip-dev `_update_atc_blinker`: turn, fork and atc
    /// requests blink toward their side from any lane; other kinds (an
    /// on-ramp "merge", a "prepare") ask nothing.
    #[test]
    fn navigation_requests_blink_toward_their_side_and_other_kinds_ask_nothing() {
        for (kind, expected) in [
            ("atc right", 2),
            ("atc left", 1),
            ("fork right", 2),
            ("turn right", 2),
            ("merge left", 0),
            ("fork right prepare", 0),
        ] {
            let mut helper = DesireHelper::new(false, None);
            // the last lane: no outer line for a while and no room to the edge
            helper.right.lane_exist_count.counter = -5;
            let navigation = Navigation {
                atc_type: kind.into(),
                x_dist_to_turn: 190.,
                ..Navigation::default()
            };
            assert_eq!(
                helper.atc_blinker(&navigation, 0, None, false).0,
                expected,
                "{kind}"
            );
        }
    }
}

#[cfg(test)]
mod classify_tests {
    use super::{classify, Maneuver};
    use crate::{side::SideState, types::Input};

    /// joongyu01/carrot-wip-dev `classify_maneuver_type`.
    #[test]
    fn a_turn_needs_a_far_road_edge_or_an_imminent_atc_turn() {
        let mut side = SideState::new("left");
        side.dist_to_edge_far = 2.5; // the centre line of a two-way road
        let mut input = Input::default();
        // below 30 km/h, no lane seen, the model's turn desire: a turn guess that
        // waits for the road edge to recede
        input.car.v_ego = 15. / 3.6;
        assert_eq!(
            classify(&input, &side, true, "", Maneuver::None),
            Maneuver::None
        );
        assert_eq!(
            classify(&input, &side, true, "", Maneuver::LaneChange),
            Maneuver::LaneChange
        );
        side.dist_to_edge_far = 5.;
        assert_eq!(
            classify(&input, &side, true, "", Maneuver::None),
            Maneuver::Turn
        );
        // at speed the score stays under two
        input.car.v_ego = 45. / 3.6;
        assert_eq!(
            classify(&input, &side, true, "", Maneuver::None),
            Maneuver::LaneChange
        );
        // navigation's turn within 20 m below 35 km/h with no lane beside the car
        side.dist_to_edge_far = 2.5;
        for (kph, distance, lane, expected) in [
            (31., 15., false, Maneuver::Turn),
            (36., 15., false, Maneuver::None),
            (31., 25., false, Maneuver::None),
            (31., 15., true, Maneuver::None),
            (31., -1., false, Maneuver::None),
        ] {
            input.car.v_ego = kph / 3.6;
            input.navigation.x_dist_to_turn = distance;
            side.lane_available = lane;
            let got = classify(&input, &side, false, "turn right", Maneuver::None);
            assert_eq!(got, expected, "{kph} {distance} lane {lane}");
        }
        // a fork or an ATC lane request leans to a lane change
        input.car.v_ego = 15. / 3.6;
        side.dist_to_edge_far = 5.;
        side.lane_available = false;
        assert_eq!(
            classify(&input, &side, false, "fork left", Maneuver::None),
            Maneuver::LaneChange
        );
    }
}

/// joongyu01/carrot-wip-dev `test_atc_dashed_lane.py` and the ATC cases of
/// `test_desire_helper.py` and `test_desire_helper_stalk.py`.
#[cfg(test)]
mod atc_tests {
    use super::DesireHelper;
    use crate::types::{Config, Input, Lead, State};

    const N: usize = 33;

    /// The `drive` fixture: 72 km/h in the middle of three lanes, the left line
    /// solid white (11), the right solid yellow (21), fresh OEM rear inputs.
    struct Drive {
        helper: DesireHelper,
        input: Input,
        config: Config,
        now: f64,
        stale_line: bool,
    }

    impl Drive {
        /// The road, settled for 1.5 s with no navigation request.
        fn road() -> Self {
            let mut input = Input::default();
            let line = |y: f64| vec![y; N];
            input.model.lane_lines = [line(-5.4), line(-1.8), line(1.8), line(5.4)];
            input.model.road_edges = [line(-8.), line(8.)];
            input.model.lane_line_probs = [1.; 4];
            input.car.v_ego = 20.;
            input.car.left_lane_line = 11;
            input.car.right_lane_line = 21;
            input.indicator.atc_valid = true;
            input.atc.rear_inputs_available = true;
            input.atc.right_rear_blocked = false;
            input.lane_change_prob = 0.5;
            let mut drive = Self {
                helper: DesireHelper::new(false, None),
                input,
                config: Config::default(),
                now: 10.,
                stale_line: false,
            };
            drive.step(30);
            drive
        }

        /// The road, then "fork right": waiting in preLaneChange beside an
        /// existing lane (the last-lane shortcut is not armed).
        fn new() -> Self {
            let mut drive = Self::road();
            drive.input.navigation.atc_type = "fork right".into();
            assert_eq!(drive.step(3), State::PreLaneChange);
            assert!(!drive.helper.auto_lane_change_enable);
            drive
        }

        fn configure(&mut self, change: impl Fn(&mut Config)) {
            change(&mut self.config);
            change(&mut self.helper.config);
        }

        fn step(&mut self, frames: usize) -> State {
            for _ in 0..frames {
                self.now += 0.05;
                self.input.indicator.now = self.now;
                let age = if self.stale_line { 1.0 } else { 0.01 };
                self.input.car.lane_line_info_mono_time = ((self.now - age) * 1e9) as u64;
                let config = self.config.clone();
                self.helper
                    .update(&self.input, move || config.clone(), |_| None)
                    .expect("valid model");
            }
            self.helper.lane_change_state
        }

        fn step_without_probability(&mut self) -> State {
            self.input.lane_change_prob = 0.;
            let state = self.step(1);
            self.input.lane_change_prob = 0.5;
            state
        }

        /// The car centre crosses the right line.
        fn cross_right(&mut self) {
            self.input.model.lane_lines[2][0] = 0.3;
            self.step(1);
            self.input.model.lane_lines[2][0] = 2.1;
            self.step(1);
            self.input.model.lane_lines[2][0] = 1.8;
        }

        /// The change ends on the model's probability and waits for the next lane.
        fn finish(&mut self) {
            for _ in 0..50 {
                if self.step_without_probability() == State::PreLaneChange {
                    return;
                }
            }
            panic!("the change never finished");
        }

        /// `_open_right_lane`: the car settles in the last lane (the right line
        /// solid white, the road edge on it), then a lane opens beyond `line`.
        fn open_right_lane(&mut self, mode: i32, line: i32) {
            self.configure(|c| c.line_check = mode);
            self.input.car.right_lane_line = 11;
            self.input.model.lane_line_probs[3] = 0.;
            self.input.model.lane_lines[3] = vec![2.8; N];
            self.input.model.road_edges[1] = vec![2.8; N];
            assert_eq!(self.step(30), State::PreLaneChange);
            assert!(self.helper.auto_lane_change_enable);
            self.input.car.right_lane_line = line;
            self.input.model.lane_line_probs[3] = 1.;
            self.input.model.lane_lines[3] = vec![5.4; N];
            self.input.model.road_edges[1] = vec![8.; N];
        }

        /// `_finish_right_atc`: the started right change ends, after crossing
        /// its line when `crossed`, and waits for the next lane.
        fn finish_right(&mut self, crossed: bool) {
            assert_eq!(self.helper.lane_change_state, State::Starting);
            if crossed {
                self.cross_right();
            }
            self.finish();
            assert!(self.helper.next_lane_change);
            assert_eq!(self.helper.atc_repeat_crossed, crossed);
            assert!(!self.helper.atc_lane_change);
        }

        /// 만종 JCT 12-05 (`test_atc_dashed_lane.py` MANJONG): lane 2 of 3 on a
        /// highway, `xd` m before the route's fork.
        fn manjong(&mut self, xd: f64) {
            self.input.navigation.x_dist_to_turn = xd;
            self.input.atc.controlled_access_road = true;
            (self.input.atc.current_lane, self.input.atc.lane_count) = (2, 3);
            for (source, side, rel, length) in [
                (2, 0, -681., 154.),
                (1, 2, -395., 0.),
                (2, 0, -245., 129.),
                (1, 2, -4., 0.),
            ] {
                self.input.atc.exit_points.push(crate::atc::ExitPoint {
                    source,
                    side,
                    distance: xd + rel,
                    length,
                });
            }
        }

        /// A right ATC change started on its own dashed confirmation.
        fn started_right() -> Self {
            let mut drive = Self::new();
            drive.input.car.right_lane_line = 15;
            for _ in 0..40 {
                if drive.step(1) == State::Starting {
                    return drive;
                }
            }
            panic!("the ATC change never started");
        }
    }

    #[test]
    fn a_yellow_dashed_line_turning_permitted_dashed_starts_without_torque() {
        for line in [10, 15, 30, 35] {
            let mut d = Drive::new();
            d.input.car.right_lane_line = 25;
            assert_eq!(d.step(10), State::PreLaneChange, "{line}");
            d.input.car.right_lane_line = line;
            assert_eq!(d.step(2), State::PreLaneChange, "{line}");
            assert_eq!(d.step(8), State::Starting, "{line}");
            assert!(!d.input.car.steering_pressed);
        }
    }

    #[test]
    fn a_dashed_line_waits_for_safety_then_rechecks_without_another_line_edge() {
        for previous in [21, 25] {
            for line in [10, 15] {
                for block in [
                    "object", "closing", "bsd", "rear", "narrow", "stale", "inputs", "radar",
                ] {
                    let why = format!("{previous}->{line} {block}");
                    let mut d = Drive::new();
                    d.input.car.right_lane_line = previous;
                    d.step(2);
                    match block {
                        "object" => {
                            d.input.objects[1] = vec![Lead {
                                status: true,
                                d_rel: 3.,
                                v_rel: Some(-1.),
                                v_lead: Some(19.),
                                radar_track_id: 1,
                                ..Lead::default()
                            }]
                        }
                        // 20 m ahead, closing to 2 m in 3 s: the target lane's
                        // front gap only, not a side object
                        "closing" => {
                            d.input.objects[1] = vec![Lead {
                                status: true,
                                d_rel: 20.,
                                v_rel: Some(-6.),
                                v_lead: Some(14.),
                                radar_track_id: 1,
                                ..Lead::default()
                            }]
                        }
                        "bsd" => d.input.car.right_blindspot = true,
                        "rear" => d.input.atc.right_rear_blocked = true,
                        "narrow" => {
                            d.input.model.lane_lines[3] = vec![2.8; N];
                            d.input.model.road_edges[1] = vec![2.8; N];
                        }
                        "stale" => d.stale_line = true,
                        "inputs" => d.input.indicator.atc_valid = false,
                        _ => d.input.atc.radar_error = true,
                    }
                    d.step(40);
                    d.input.car.right_lane_line = line;
                    assert_eq!(d.step(40), State::PreLaneChange, "{why}");
                    d.input.objects[1].clear();
                    d.input.atc.radar_error = false;
                    d.input.car.right_blindspot = false;
                    d.input.atc.right_rear_blocked = false;
                    d.input.model.lane_lines[3] = vec![5.4; N];
                    d.input.model.road_edges[1] = vec![8.; N];
                    d.stale_line = false;
                    d.input.indicator.atc_valid = true;
                    d.step(60);
                    assert_eq!(d.helper.lane_change_state, State::Starting, "{why}");
                }
            }
        }
    }

    #[test]
    fn a_solid_yellow_or_unknown_line_is_not_a_permitted_dashed_line() {
        for raw in [0, 5, 11, 14, 20, 21, 25, 31, 45, -1] {
            let mut d = Drive::new();
            d.input.car.right_lane_line = 25;
            d.step(3);
            d.input.car.right_lane_line = raw;
            assert_eq!(d.step(20), State::PreLaneChange, "{raw}");
        }
    }

    #[test]
    fn the_second_atc_lane_goes_without_torque_only_after_a_crossing() {
        for crossed in [true, false] {
            for next in [10, 15, 30, 35] {
                let mut d = Drive::new();
                d.input.car.right_lane_line = 15;
                d.input.car.steering_pressed = true;
                d.input.car.steering_torque = -500.;
                assert_eq!(d.step(3), State::Starting);
                d.input.car.steering_pressed = false;
                d.input.car.steering_torque = 0.;
                d.input.car.right_lane_line = next;
                if crossed {
                    d.cross_right();
                    assert!(d.helper.crossing.since >= 0.);
                }
                d.finish();
                assert!(d.helper.next_lane_change);
                assert_eq!(d.helper.atc_dashed.count, 0);
                assert_eq!(d.step(2), State::PreLaneChange);
                let expected = if crossed {
                    State::Starting
                } else {
                    State::PreLaneChange
                };
                assert_eq!(d.step(8), expected, "crossed {crossed} {next}");
            }
        }
    }

    #[test]
    fn three_atc_lanes_each_need_a_crossing_a_finish_and_a_new_admission() {
        let mut d = Drive::new();
        d.input.car.right_lane_line = 15;
        assert_eq!(d.step(25), State::Starting);
        assert!(d.helper.atc_lane_change);
        for lane in 0..2 {
            d.input.car.right_lane_line = 10;
            d.finish_right(true);
            d.input.atc.right_rear_blocked = true;
            assert_eq!(d.step(10), State::PreLaneChange, "lane {lane}");
            d.input.atc.right_rear_blocked = false;
            assert_eq!(d.step(2), State::PreLaneChange, "lane {lane}");
            assert_eq!(d.step(8), State::Starting, "lane {lane}");
            assert!(!d.input.car.steering_pressed);
            assert!(d.helper.atc_lane_change);
        }
    }

    #[test]
    fn the_settings_the_driver_and_the_vehicle_still_hold_an_atc_change() {
        for block in [
            "torque_setting",
            "disabled_setting",
            "left",
            "prepare",
            "cancel",
            "can",
            "rear_missing",
            "fault",
            "trailer",
            "speed",
            "gear",
            "inactive",
            "opposite_torque",
        ] {
            for line in [10, 15] {
                let mut d = Drive::new();
                d.input.car.right_lane_line = 25;
                d.step(3);
                match block {
                    "torque_setting" => d.configure(|c| c.need_torque = 1),
                    "disabled_setting" => d.configure(|c| c.need_torque = -1),
                    "left" => d.input.navigation.atc_type = "fork left".into(),
                    "prepare" => d.input.navigation.atc_type = "fork right prepare".into(),
                    "cancel" => d.input.car.cruise_cancel_state = true,
                    "can" => d.input.car.can_valid = false,
                    "rear_missing" => d.input.atc.rear_inputs_available = false,
                    "fault" => d.input.car.steer_fault_temporary = true,
                    "trailer" => d.input.car.trailer_connected = true,
                    "speed" => d.input.car.v_ego = 5.,
                    "gear" => {
                        d.input.car.drive = false;
                        d.input.car.driving_gear = false;
                    }
                    "inactive" => d.input.lateral_active = false,
                    _ => {
                        d.input.car.steering_pressed = true;
                        d.input.car.steering_torque = 500.;
                    }
                }
                d.input.car.right_lane_line = line;
                for _ in 0..20 {
                    assert_ne!(d.step(1), State::Starting, "{block} {line}");
                }
            }
        }
    }

    #[test]
    fn the_confirmation_restarts_on_jitter_and_honours_the_start_delay() {
        let mut d = Drive::new();
        d.input.car.right_lane_line = 25;
        d.step(3);
        d.input.car.right_lane_line = 15;
        d.step(2);
        d.input.indicator.atc_valid = false;
        d.step(1);
        d.input.indicator.atc_valid = true;
        assert_eq!(d.step(2), State::PreLaneChange);
        d.helper.lane_change_delay = 0.5;
        assert_eq!(d.step(5), State::PreLaneChange);
        assert_eq!(d.step(10), State::Starting);
    }

    #[test]
    fn the_confirmation_restarts_after_a_model_gap() {
        let mut d = Drive::new();
        d.input.car.right_lane_line = 15;
        assert_eq!(d.step(3), State::PreLaneChange);
        d.now += 1.0;
        assert_eq!(d.step(3), State::PreLaneChange);
        assert_eq!(d.step(5), State::Starting);
    }

    /// 3d0 2026-12-05 21:44:39: the right line stayed solid (its stamp stopped
    /// moving) and ATC still crossed it. carrot-wip 61cd4b89f: no extra hold
    /// after a solid reading, whatever LaneLineCheck; the dashed confirmation
    /// alone filters a one-frame flicker.
    #[test]
    fn atc_confirms_dashes_without_an_extra_solid_hold() {
        for mode in [0, 1, 2] {
            let mut d = Drive::new();
            d.configure(|c| c.line_check = mode);
            d.input.car.right_lane_line = 11;
            d.stale_line = true;
            assert_eq!(d.step(40), State::PreLaneChange, "{mode}");
            d.stale_line = false;
            for _ in 0..5 {
                // one-frame dashed flicker inside a solid line
                d.input.car.right_lane_line = 10;
                d.step(1);
                d.input.car.right_lane_line = 11;
                assert_eq!(d.step(4), State::PreLaneChange, "{mode}");
            }
            d.input.car.right_lane_line = 10;
            assert_eq!(d.step(4), State::PreLaneChange, "{mode}");
            assert_eq!(d.step(1), State::Starting, "{mode}");
            assert!(!d.input.car.steering_pressed);
        }
    }

    /// carrot-wip 61cd4b89f, 44540dd5e: a lane opening beside the last lane
    /// starts right ATC without torque only across a line LaneLineCheck allows
    /// (`0`: not yellow; `1`, `2`: dashed only), also as the next change after
    /// a crossed and finished one.
    #[test]
    fn a_new_lane_obeys_lane_line_check() {
        for repeat in [false, true] {
            for mode in [0, 1, 2] {
                for line in [11, 14, 2, 21] {
                    let why = format!("repeat {repeat} mode {mode} line {line}");
                    let mut d = Drive::new();
                    if repeat {
                        d.input.car.right_lane_line = 10;
                        assert_eq!(d.step(10), State::Starting, "{why}");
                        d.finish_right(true);
                    }
                    d.open_right_lane(mode, line);
                    let allowed = mode == 0 && line != 21;
                    let expected = if allowed {
                        State::Starting
                    } else {
                        State::PreLaneChange
                    };
                    assert_eq!(d.step(10), expected, "{why}");
                    assert!(d.helper.right.lane_available_trigger, "{why}");
                    assert!(!d.input.car.steering_pressed);
                    assert_eq!(d.helper.atc_lane_change, allowed, "{why}");
                }
            }
        }
    }

    /// 77/226 2026-12-24: on the motorway the stock camera read the white left
    /// line as yellow and the driver's lever waited 3.4 s. There a lane seen
    /// beyond the line outweighs the colour; a centre line on any other road,
    /// lane 1's shoulder (its edge 2.8 m away) and a 2 m strip still block, and
    /// so does an emergency bay (3a/31: seen for 43 m) beyond a line not dashed.
    #[test]
    fn a_yellow_line_yields_to_a_lane_seen_beyond_it_on_a_motorway_only() {
        for mode in [0, 1, 2] {
            for line in [11, 20, 21, 22, 24, 25, 26] {
                for motorway in [true, false] {
                    for beyond in ["lane", "bay", "shoulder", "strip"] {
                        let mut d = Drive::road();
                        d.configure(|c| c.line_check = mode);
                        d.input.atc.motorway_or_ramp = motorway;
                        d.input.atc.controlled_access_road = true;
                        d.input.car.left_lane_line = line;
                        match beyond {
                            "shoulder" => {
                                d.input.model.lane_line_probs[0] = 0.;
                                d.input.model.road_edges[0] = vec![-4.6; N];
                            }
                            "strip" => d.input.model.lane_lines[0] = vec![-3.8; N],
                            "bay" => {
                                d.input.model.lane_line_probs[0] = 0.;
                                d.step(10);
                                d.input.model.lane_line_probs[0] = 1.;
                            }
                            _ => {}
                        }
                        // 1 m a frame
                        d.step(30);
                        d.input.car.left_blinker = true;
                        let bay = beyond == "bay" && matches!(line, 20 | 25);
                        let starts = if mode == 0 {
                            line == 11 || (motorway && (beyond == "lane" || bay))
                        } else {
                            matches!(line % 10, 0 | 5)
                        };
                        let expected = if starts {
                            State::Starting
                        } else {
                            State::PreLaneChange
                        };
                        let why = format!("mode {mode} line {line} {motorway} {beyond}");
                        assert_eq!(d.step(10), expected, "{why}");
                        assert!(!d.input.car.steering_pressed);
                    }
                }
            }
        }
    }

    /// 77/167 2026-12-24: the driver pushed left while a truck was passing there.
    /// At a white line the push overrides the blind spot, and with
    /// LaneChangeNeedTorque 1 a car beside too; at a yellow one the change waits
    /// until the side is clear.
    #[test]
    fn a_car_beside_keeps_a_yellow_line_shut_on_a_motorway() {
        for need_torque in [0, 1] {
            for bsd in [true, false] {
                for line in [21, 25] {
                    let mut d = Drive::road();
                    d.configure(|c| c.need_torque = need_torque);
                    d.input.atc.motorway_or_ramp = true;
                    d.input.car.left_lane_line = line;
                    d.input.car.left_blindspot = bsd;
                    d.input.leads[0].status = !bsd;
                    d.input.leads[0].d_rel = 3.;
                    d.step(30);
                    d.input.car.left_blinker = true;
                    d.input.car.steering_pressed = true;
                    d.input.car.steering_torque = 400.;
                    let why = format!("need_torque {need_torque} bsd {bsd} line {line}");
                    assert_eq!(d.step(40), State::PreLaneChange, "{why}");
                    d.input.car.left_blindspot = false;
                    d.input.leads[0].status = false;
                    assert_eq!(d.step(45), State::Starting, "{why}");
                }
            }
        }
    }

    /// The motorway exception is the driver's: ATC's own start still waits at a
    /// yellow line, also at a lane opening. A push toward it is the driver's.
    #[test]
    fn atc_waits_at_a_yellow_line_on_a_motorway_until_the_driver_pushes() {
        for motorway in [true, false] {
            for line in [21, 25] {
                let why = format!("{motorway} {line}");
                let mut d = Drive::new();
                d.input.atc.motorway_or_ramp = motorway;
                d.open_right_lane(0, line);
                d.input.model.road_edges[1] = vec![5.6; N];
                assert_eq!(d.step(80), State::PreLaneChange, "{why}");
                assert!(d.helper.right.lane_appeared && d.helper.auto_lane_change_enable);
                assert_eq!(d.helper.right.lane_change_available, motorway, "{why}");
                d.input.car.steering_pressed = true;
                d.input.car.steering_torque = -400.;
                let expected = if motorway {
                    State::Starting
                } else {
                    State::PreLaneChange
                };
                assert_eq!(d.step(2), expected, "{why}");
            }
        }
    }

    /// carrot-wip 44540dd5e: a new lane admits the next change only after the
    /// previous one crossed its line.
    #[test]
    fn a_new_lane_repeat_needs_a_crossing() {
        let mut d = Drive::new();
        d.open_right_lane(0, 11);
        assert_eq!(d.step(10), State::Starting);
        d.finish_right(false);
        d.open_right_lane(0, 11);
        assert_eq!(d.step(15), State::PreLaneChange);
        assert!(d.helper.right.lane_available_trigger);
    }

    #[test]
    fn desire_log_says_only_what_holds_in_this_frame() {
        let mut d = Drive::new();
        assert!(d.helper.desire_log.starts_with("right:ALC="));
        d.input.navigation.atc_type.clear();
        assert_eq!(d.step(1), State::Off);
        assert_eq!(d.helper.desire_log, "");
        d.input.car.trailer_connected = true;
        d.step(1);
        assert_eq!(d.helper.desire_log, "TRAILER:MANEUVER_BLOCKED");
        d.input.car.trailer_connected = false;
        d.step(1);
        assert_eq!(d.helper.desire_log, "");
    }

    #[test]
    fn desire_log_tells_a_finished_change_that_crossed_from_one_that_did_not() {
        // The line is crossed while Starting, while Finishing, or never.
        for (when, verdict) in [(0, "True"), (1, "True"), (2, "False")] {
            let mut d = Drive::started_right();
            assert_eq!(d.helper.desire_log, "right:ALC=False, CROSSED=False");
            if when == 0 {
                d.cross_right();
            }
            while d.helper.lane_change_state == State::Starting {
                d.step_without_probability();
            }
            assert_eq!(d.helper.lane_change_state, State::Finishing);
            if when == 1 {
                d.cross_right();
                assert!(d.helper.crossing.since < 0., "control is as before");
            }
            let mut last = String::new();
            while d.helper.lane_change_state == State::Finishing {
                last.clone_from(&d.helper.desire_log);
                d.step_without_probability();
            }
            assert_eq!(last, format!("right:ALC=False, CROSSED={verdict}"));
            assert!(!d.helper.desire_log.contains("CROSSED"));
        }
    }

    /// carrot-wip 44540dd5e: the lane that opened for the previous change and
    /// is still in view is not a new opening; ATC re-arms at the new last lane.
    #[test]
    fn a_repeat_cannot_reuse_the_previous_opening() {
        let mut d = Drive::new();
        d.open_right_lane(0, 11);
        d.input.model.road_edges[1] = vec![5.6; N];
        assert_eq!(d.step(10), State::Starting);
        d.finish_right(true);
        assert!(d.helper.right.lane_appeared);
        assert_eq!(d.step(20), State::PreLaneChange);
        d.open_right_lane(0, 11);
        assert_eq!(d.step(10), State::Starting);
    }

    /// carrot-wip 44540dd5e: a repeat into a lane opening beyond a dashed line
    /// still waits for the dashed confirmation.
    #[test]
    fn a_repeat_opening_keeps_the_dashed_confirmation() {
        let mut d = Drive::new();
        d.open_right_lane(0, 11);
        assert_eq!(d.step(10), State::Starting);
        d.finish_right(true);
        d.open_right_lane(1, 10);
        assert_eq!(d.step(6), State::PreLaneChange);
        assert_eq!(d.step(6), State::Starting);
    }

    /// carrot-wip 61cd4b89f, 44540dd5e: a new lane still needs a fresh line
    /// type, a clear rear, no OEM BSD, the radar, valid inputs, the front gap,
    /// no earlier exit and LaneChangeNeedTorque 0, also on a repeat.
    #[test]
    fn a_new_lane_still_needs_clear_inputs() {
        for repeat in [false, true] {
            for block in [
                "stale_line",
                "rear",
                "bsd",
                "radar",
                "inputs",
                "front_gap",
                "earlier_exit",
                "torque_setting",
            ] {
                let why = format!("repeat {repeat} {block}");
                let mut d = Drive::new();
                if repeat {
                    d.input.car.right_lane_line = 10;
                    assert_eq!(d.step(10), State::Starting, "{why}");
                    d.finish_right(true);
                }
                d.open_right_lane(0, 11);
                d.stale_line = block == "stale_line";
                d.input.atc.right_rear_blocked = block == "rear";
                d.input.atc.blindspot_oem[1] = block == "bsd";
                d.input.atc.radar_error = block == "radar";
                d.input.indicator.atc_valid = block != "inputs";
                match block {
                    "front_gap" => {
                        d.input.objects[1] = vec![Lead {
                            status: true,
                            d_rel: 32.,
                            v_rel: Some(-10.),
                            v_lead: Some(10.),
                            ..Lead::default()
                        }]
                    }
                    "earlier_exit" => d.manjong(528.),
                    "torque_setting" => d.configure(|c| c.need_torque = 1),
                    _ => {}
                }
                assert_eq!(d.step(15), State::PreLaneChange, "{why}");
            }
        }
    }

    /// joongyu01/carrot-wip-dev 51d48c898 keeps the tunnel / roundabout hold
    /// beside carrot-wip's repeat admission: there a lane opening, also on a
    /// repeat, starts nothing without the driver's torque.
    #[test]
    fn a_new_lane_where_lane_changes_are_banned_waits_for_torque() {
        for repeat in [false, true] {
            let mut d = Drive::new();
            if repeat {
                d.input.car.right_lane_line = 10;
                assert_eq!(d.step(10), State::Starting);
                d.finish_right(true);
            }
            d.open_right_lane(0, 11);
            d.input.car.lane_change_banned = true;
            assert_eq!(d.step(15), State::PreLaneChange, "{repeat}");
            d.input.car.steering_pressed = true;
            d.input.car.steering_torque = -1.;
            assert_eq!(d.step(1), State::Starting, "{repeat}");
        }
    }

    /// carrot-wip 61cd4b89f: at a lane opening beyond a solid line the driver's
    /// torque overrides the block with LaneLineCheck 2 only.
    #[test]
    fn a_solid_line_torque_override_needs_lane_line_check_two() {
        for mode in [1, 2] {
            let mut d = Drive::new();
            d.open_right_lane(mode, 11);
            assert_eq!(d.step(10), State::PreLaneChange, "{mode}");
            d.input.car.steering_pressed = true;
            d.input.car.steering_torque = -1.;
            let expected = if mode == 2 {
                State::Starting
            } else {
                State::PreLaneChange
            };
            assert_eq!(d.step(2), expected, "{mode}");
        }
    }

    /// 3d1 2026-12-06 00:10:20: a left lamp nobody confirmed with the lever
    /// cancelled right ATC and changed lanes to the left.
    #[test]
    fn an_unverified_lamp_against_atc_needs_driver_torque() {
        let mut d = Drive::new();
        d.input.car.left_lane_line = 10;
        d.input.car.right_lane_line = 10;
        // the opposite lamp arrives during the dashed confirmation
        assert_eq!(d.step(3), State::PreLaneChange);
        d.input.car.left_blinker = true;
        assert_eq!(d.step(40), State::PreLaneChange);
        assert_ne!(d.helper.atc_unverified_lamp, 0);
        d.input.car.steering_pressed = true;
        d.input.car.steering_torque = 1.;
        assert_eq!(d.step(8), State::Starting);
    }

    #[test]
    fn the_cars_own_blind_spot_vetoes_automatic_atc() {
        let mut d = Drive::new();
        d.input.car.right_lane_line = 15;
        d.input.atc.blindspot_oem[1] = true;
        assert_eq!(d.step(30), State::PreLaneChange);
        d.input.atc.blindspot_oem[1] = false;
        assert_eq!(d.step(10), State::Starting);
    }

    /// 만종 JCT 12-05 (`test_atc_dashed_lane.py` MANJONG at 528 m): inside a
    /// same-side exit before the route's own, an automatic right fork waits
    /// for the driver's torque.
    #[test]
    fn an_earlier_exit_holds_an_automatic_fork_until_the_driver_steers() {
        let mut d = Drive::new();
        d.manjong(528.);
        d.input.car.right_lane_line = 15;
        assert_eq!(d.step(40), State::PreLaneChange);
        d.input.car.steering_pressed = true;
        d.input.car.steering_torque = -500.;
        assert_eq!(d.step(3), State::Starting);
    }

    #[test]
    fn a_driver_blinker_with_the_same_atc_route_keeps_its_manual_origin() {
        for cancel_first in [false, true] {
            let mut d = Drive::new();
            d.input.car.right_lane_line = 10;
            if cancel_first {
                assert_eq!(d.step(25), State::Starting);
                assert!(d.helper.atc_lane_change);
                d.input.lateral_active = false;
                assert_eq!(d.step(1), State::Off);
                assert!(!d.helper.atc_lane_change);
                d.input.lateral_active = true;
            }
            d.input.car.right_blinker = true;
            d.input.car.turn_signal_driver_valid = true;
            d.input.car.turn_signal_driver_direction = 2;
            d.input.car.steering_pressed = true;
            d.input.car.steering_torque = -500.;
            assert_eq!(d.step(10), State::Starting, "{cancel_first}");
            assert!(!d.helper.atc_lane_change);
            d.input.car.right_blinker = false;
            d.input.car.turn_signal_driver_direction = 0;
            d.input.car.steering_pressed = false;
            d.input.car.steering_torque = 0.;
            assert_eq!(d.step(10), State::Starting, "{cancel_first}");
            assert!(!d.helper.atc_lane_change);
        }
    }

    /// `test_atc_dashed_lane.py` b90ea9e31: 31 m before a right turn the road
    /// edge opens to 4.7 m (a lane fits, a turn does not) beside a dashed line.
    fn before_right_turn() -> Drive {
        let mut d = Drive::new();
        d.input.indicator.valid = true;
        d.input.navigation.atc_type = "turn right".into();
        d.input.navigation.x_dist_to_turn = 31.;
        d.input.car.v_ego = 16.8;
        d.input.model.road_edges[1] = vec![4.7; N];
        d.input.car.right_lane_line = 10;
        d
    }

    #[test]
    fn a_waiting_atc_turn_does_not_lock_into_a_lane_change() {
        for block in ["none", "bsd", "front", "rear", "oem", "stale"] {
            let mut d = before_right_turn();
            assert_eq!(d.step(6), State::PreLaneChange, "{block}");
            assert_eq!(d.helper.desire, 0, "{block}");
            d.input.model.road_edges[1] = vec![6.2; N];
            d.input.navigation.x_dist_to_turn = 18.;
            match block {
                "bsd" => d.input.car.right_blindspot = true,
                "front" => d.input.objects[1].push(Lead {
                    status: true,
                    d_rel: 3.,
                    v_rel: Some(-1.),
                    ..Lead::default()
                }),
                "rear" => d.input.atc.right_rear_blocked = true,
                "oem" => d.input.atc.blindspot_oem[1] = true,
                "stale" => {
                    d.input.indicator.valid = false;
                    d.input.indicator.atc_valid = false;
                }
                _ => {}
            }
            if block == "none" {
                assert_eq!(d.step(1), State::Off);
                assert_eq!(d.helper.desire, 2);
            } else {
                assert_eq!(d.step(4), State::PreLaneChange, "{block}");
                assert_eq!(d.helper.desire, 0, "{block}");
            }
        }
    }

    /// The checks above hold a turn only while the request waits in
    /// preLaneChange, narrower than f86cd03's message says. As in the original,
    /// once that wait ends the turn starts without them.
    #[test]
    fn a_turn_is_held_only_while_its_request_waits() {
        let at_the_corner = || {
            let mut d = before_right_turn();
            assert_eq!(d.step(6), State::PreLaneChange);
            d.input.model.road_edges[1] = vec![6.2; N];
            d.input.navigation.x_dist_to_turn = 18.;
            d
        };
        // Steering away ends the wait for one frame; then the turn starts.
        let mut against = at_the_corner();
        against.input.car.steering_pressed = true;
        against.input.car.steering_torque = 500.;
        assert_eq!(against.step(1), State::Off);
        assert_eq!(against.helper.desire, 0);
        assert_eq!(against.step(1), State::Off);
        assert_eq!(against.helper.desire, 2);
        // Below 30 km/h there is no lane change to wait for.
        let mut slowing = at_the_corner();
        slowing.input.car.right_blindspot = true;
        assert_eq!(slowing.step(2), State::PreLaneChange);
        slowing.input.car.v_ego = 8.;
        assert_eq!(slowing.step(1), State::Off);
        assert_eq!(slowing.helper.desire, 0);
        slowing.step(1);
        assert_eq!(slowing.helper.desire, 2);
    }

    #[test]
    fn a_waiting_atc_turn_still_changes_lanes_past_40_m_or_on_the_drivers_torque() {
        // The line turns dashed while the request waits.
        let waiting = |distance: f64| {
            let mut d = before_right_turn();
            d.input.navigation.x_dist_to_turn = distance;
            d.input.car.right_lane_line = 21;
            assert_eq!(d.step(2), State::PreLaneChange);
            d.input.car.right_lane_line = 10;
            d
        };
        assert_eq!(waiting(40.1).step(6), State::Starting);
        let mut near = waiting(40.);
        assert_eq!(near.step(6), State::PreLaneChange);
        near.input.car.steering_pressed = true;
        near.input.car.steering_torque = -500.;
        assert_eq!(near.step(1), State::Starting);
        assert_eq!(near.helper.desire, 4);
    }

    #[test]
    fn an_atc_turn_does_not_redirect_an_executing_fork() {
        let mut d = Drive::new();
        d.input.car.right_lane_line = 10;
        assert_eq!(d.step(8), State::Starting);
        d.input.navigation.atc_type = "turn right".into();
        d.input.navigation.x_dist_to_turn = 20.;
        assert_eq!(d.step(1), State::Starting);
        assert_eq!(d.helper.desire, 4);
    }

    #[test]
    fn a_turn_wait_tells_a_neutral_kick_lamp_from_a_driver_tap() {
        for manual in [false, true] {
            let mut d = before_right_turn();
            d.helper.kick_supported = true;
            d.input.car.turn_signal_driver_valid = true;
            d.input.car.right_blinker = true;
            d.input.car.turn_signal_driver_direction = if manual { 2 } else { 0 };
            d.input.car.right_lane_line = 21;
            d.input.navigation.x_dist_to_turn = 33.;
            assert_eq!(d.step(1), State::PreLaneChange, "{manual}");
            d.input.car.turn_signal_driver_direction = 0;
            d.input.car.right_lane_line = 10;
            let expected = if manual {
                State::Starting
            } else {
                State::PreLaneChange
            };
            assert_eq!(d.step(5), expected, "{manual}");
        }
    }

    /// The Kick's own left lamp is on and the driver moves the lever to the right:
    /// carState shows both lamps until its 0.5 s hold of ours runs out.
    #[test]
    fn the_lever_against_the_kicks_own_lamp_asks_only_latched_or_pressed_again() {
        // (presses, latched at the end, frames with both lamps) -> does the right change start?
        let run = |presses: &[usize], latched: bool, both: usize| {
            let mut d = Drive::road();
            d.helper.kick_supported = true;
            d.helper.kick_stalk = true;
            d.helper.indicator_config.kick = true;
            d.input.indicator.valid = true;
            d.input.car.can_valid = true;
            d.input.car.turn_signal_driver_valid = true;
            d.input.car.right_lane_line = 10;
            d.input.car.left_blinker = true;
            assert_eq!(d.step(20), State::Off, "our own lamp asks for nothing");
            for frame in 0..3 + both {
                let press = presses.contains(&frame);
                d.input.car.stalk_counts[1] += u8::from(press);
                d.input.car.turn_signal_driver_direction = if press || latched { 2 } else { 0 };
                d.input.car.blinker_lever = if latched { 2 } else { u8::from(press) };
                d.input.car.right_blinker = frame >= 3;
                assert_eq!(d.step(1), State::Off, "{presses:?} {frame}");
            }
            d.input.car.left_blinker = false;
            d.step(5);
            (d.helper.lane_change_state == State::Starting)
                .then_some(d.helper.lane_change_direction)
        };
        assert_eq!(run(&[], false, 12), None);
        assert_eq!(run(&[0], false, 12), None, "a tap means the lamp");
        assert_eq!(run(&[0], true, 12), Some(2));
        assert_eq!(run(&[0, 6], false, 12), Some(2));
        assert_eq!(run(&[0, 2], false, 12), Some(2), "before its lamp follows");
        // Hazards that stay on forget it.
        assert_eq!(run(&[0, 6], false, 30), None);
    }

    /// The driver's own left lamp outlasts his change, which his hand ended. His tap to
    /// the right is not lost while both lamps show (o0006/88: over that line 1.9 s later).
    #[test]
    fn a_tap_against_the_drivers_leftover_lamp_asks_for_its_side() {
        for (both, starts, twice) in [
            (0, true, false),
            (12, true, false),
            (30, false, false),
            (12, true, true),
        ] {
            let mut d = Drive::road();
            d.helper.kick_stalk = true;
            d.helper.indicator_config.kick = true;
            d.input.indicator.valid = true;
            d.input.car.turn_signal_driver_valid = true;
            d.input.car.right_lane_line = 10;
            d.step(1);
            d.input.car.left_blinker = true;
            d.input.car.stalk_counts[0] += 1;
            assert_eq!(d.step(2), State::Starting);
            d.input.car.steering_pressed = true;
            d.input.car.steering_torque = -400.;
            assert_eq!(d.step(6), State::Off);
            d.input.car.steering_pressed = false;
            d.input.car.stalk_counts[1] += 1;
            if twice {
                // Pressed again before its lamp follows (3a/47).
                assert_eq!(d.step(2), State::Off);
                d.input.car.stalk_counts[1] += 1;
                assert_eq!(d.step(1), State::Off);
            }
            d.input.car.right_blinker = true;
            assert_eq!(d.step(both), State::Off);
            d.input.car.left_blinker = false;
            assert_eq!(d.step(5) == State::Starting, starts, "{both}");
        }
    }

    /// `TestAtcNoPreLaneMove`.
    #[test]
    fn prepare_guidance_never_moves_and_a_left_fork_stays_manual() {
        for kind in [
            "fork right prepare",
            "fork left prepare",
            "turn right prepare",
            "turn left prepare",
        ] {
            let mut d = Drive::road();
            d.input.car.left_lane_line = 15;
            d.input.car.right_lane_line = 15;
            d.input.navigation.atc_type = kind.into();
            d.input.navigation.x_dist_to_turn = 400.;
            assert_eq!(d.step(10), State::Off, "{kind}");
        }
        let mut d = Drive::road();
        d.input.car.left_lane_line = 15;
        d.input.navigation.atc_type = "fork left".into();
        d.input.navigation.x_dist_to_turn = 150.;
        for _ in 0..40 {
            assert_ne!(d.step(1), State::Starting);
        }
    }

    /// `TestDesireHelperDriverIntent`: a fresh driver lamp re-arms a lane
    /// change while ATC's request is already on, ATC alone never does.
    #[test]
    fn only_a_fresh_driver_lamp_rearms_a_change_while_atc_is_on() {
        for lamp in [true, false] {
            let mut d = Drive::road();
            d.input.car.left_lane_line = 10;
            d.input.navigation.atc_type = "fork left".into();
            d.step(1); // a new kind's first frame is ignored
            d.input.lateral_active = false;
            assert_eq!(d.step(1), State::Off);
            assert!(d.helper.prev_desire_enabled);
            d.input.lateral_active = true;
            d.input.car.left_blinker = lamp;
            if lamp {
                assert_eq!(d.step(1), State::PreLaneChange);
                assert_eq!(d.step(1), State::Starting);
            } else {
                assert_eq!(d.step(40), State::Off, "the ATC request starts once");
            }
        }
    }

    /// `TestAtcPhysicalIndicator`: the driver's veto ends an ATC change and
    /// its lamp at once, even when the fork cue already says canceled.
    #[test]
    fn a_driver_veto_stops_an_atc_change_and_its_lamp() {
        for (cue, torque, pressed) in [
            ("fork right canceled", 574., true),
            ("fork right canceled", 0., false),
            ("", 574., true),
            ("fork right", 574., true),
        ] {
            for finishing in [false, true] {
                let why = format!("{cue:?} {torque} finishing {finishing}");
                let mut d = Drive::started_right();
                assert_eq!(d.helper.auto_turn_signal, 2, "{why}");
                if finishing {
                    for _ in 0..12 {
                        d.step_without_probability();
                    }
                    assert_eq!(d.helper.lane_change_state, State::Finishing, "{why}");
                }
                d.input.navigation.atc_type = cue.into();
                d.input.car.steering_torque = torque;
                d.input.car.steering_pressed = pressed;
                for _ in 0..5 {
                    assert_eq!(d.step(1), State::Off, "{why}");
                    assert_eq!(d.helper.desire, 0, "{why}");
                    assert_eq!(d.helper.lane_change_direction, 0, "{why}");
                    assert_eq!(d.helper.auto_turn_signal, 0, "{why}");
                    assert!(!d.helper.atc_lane_change, "{why}");
                    d.input.car.steering_torque = 0.;
                    d.input.car.steering_pressed = false;
                }
            }
        }
    }

    /// A change that only the route waits for has no lamp: the driver's tap to the other
    /// side means that side.
    #[test]
    fn a_tap_away_from_a_waiting_atc_change_asks_for_its_side() {
        let mut d = Drive::new();
        d.input.car.left_lane_line = 10;
        d.input.car.stalk_counts[0] += 1;
        d.input.car.left_blinker = true;
        assert_eq!(d.step(2), State::Starting);
        assert_eq!(d.helper.lane_change_direction, 1);
    }

    /// So does the lever to the other side.
    #[test]
    fn the_lever_to_the_other_side_ends_an_atc_change() {
        let mut d = Drive::started_right();
        d.input.car.stalk_counts[0] += 1;
        assert_eq!(d.step(1), State::Off);
        assert!(d.helper.lane_change_refused);
        assert_eq!((d.helper.atc_active, d.helper.auto_turn_signal), (2, 0));
        assert_eq!(d.step(40), State::Off, "ATC does not ask again by itself");
    }

    /// One frame ends an ATC change here; the model forgets it, like the
    /// driver's own, once the push goes on.
    #[test]
    fn a_push_after_the_veto_takes_an_atc_change_out_of_the_models_memory() {
        let mut d = Drive::started_right();
        d.input.car.steering_torque = 500.;
        d.input.car.steering_pressed = true;
        for frame in 1..=10 {
            assert_eq!(d.step(1), State::Off);
            assert_eq!(d.helper.lane_change_refused, frame == 6, "{frame}");
        }
    }

    /// A change to the right was asked a second before the turn to the left: the
    /// lever that asks for the turn, and the hand that turns the car, do not take the
    /// turn out of the memory.
    #[test]
    fn a_turn_asked_after_a_lane_change_stays_in_the_models_memory() {
        let mut d = Drive::road();
        d.input.car.v_ego = 10. / 3.6;
        d.input.navigation.atc_type = "turn left".into();
        d.step(1); // a new kind's first frame is ignored
        d.helper.refusal.watch(2);
        assert_eq!(d.step(1), State::Off);
        assert_eq!(d.helper.desire, 1);
        d.input.car.stalk_counts[0] += 1;
        d.input.car.steering_torque = 500.;
        d.input.car.steering_pressed = true;
        for _ in 0..10 {
            d.step(1);
            assert_eq!(d.helper.desire, 1);
            assert!(!d.helper.lane_change_refused);
        }
    }

    #[test]
    fn a_fork_cancel_does_not_cancel_the_drivers_own_change() {
        let mut d = Drive::road();
        d.input.car.left_lane_line = 10;
        d.input.car.left_blinker = true;
        assert_eq!(d.step(1), State::PreLaneChange);
        assert_eq!(d.step(1), State::Starting);
        assert_eq!(d.helper.auto_turn_signal, 0, "not an ATC lamp");
        d.input.navigation.atc_type = "fork left canceled".into();
        assert_eq!(d.step(1), State::Starting);
    }

    #[test]
    fn losing_the_cue_alone_is_not_a_driver_veto() {
        let mut d = Drive::started_right();
        d.input.navigation.atc_type = String::new();
        d.input.car.steering_torque = 20.;
        assert_eq!(d.step(1), State::Starting);
        d.input.car.steering_torque = -500.;
        d.input.car.steering_pressed = true;
        assert_eq!(d.step(1), State::Starting, "pushing toward the change");
    }

    #[test]
    fn an_atc_turn_lamp_follows_the_turn_desire() {
        let mut d = Drive::road();
        d.input.car.v_ego = 10. / 3.6;
        d.input.navigation.atc_type = "turn left".into();
        d.step(2);
        assert_eq!(d.helper.desire, 1);
        assert_eq!(d.helper.auto_turn_signal, 1);
        assert!(!d.helper.auto_turn_signal_lane_change);
        // the lamp's own feedback is not a driver request against it
        d.input.car.left_blinker = true;
        d.step(1);
        assert_eq!(d.helper.auto_turn_signal, 1);
        d.helper.turn_disable_count = 20;
        d.step(1);
        assert_ne!(d.helper.desire, 1);
        assert_eq!(d.helper.auto_turn_signal, 0);
    }

    /// A left turn ends 44 m before the next one; `steps` is what the guidance says of them.
    fn second_turn(navigation: bool, atc: &str) -> (Vec<u8>, u32) {
        use crate::types::{TurnNavigation, TurnStep};
        let mut d = Drive::road();
        d.input.car.v_ego = 5.;
        d.input.indicator.yaw_rate = Some(0.);
        d.input.navigation.atc_type = atc.into();
        let mut desires = Vec::new();
        for i in 0..63 {
            let steps = if i == 0 {
                vec![1., 44.]
            } else {
                vec![45. - 0.25 * f64::from(i)]
            };
            d.input.turn_navigation = navigation.then(|| TurnNavigation {
                route: 1,
                steps: steps
                    .into_iter()
                    .map(|distance| TurnStep { side: 1, distance })
                    .collect(),
                map_valid: true,
                driver: false,
            });
            d.input.car.steering_angle_deg = if i == 0 { 170. } else { 0. };
            if i == 0 {
                d.helper.turn_disable_count = 200;
            }
            d.step(1);
            desires.push(d.helper.desire);
        }
        (desires, d.helper.turn_disable_count)
    }

    #[test]
    fn a_confirmed_next_turn_is_asked_for_inside_the_ten_seconds() {
        let (desires, count) = second_turn(true, "turn left");
        assert!(count > 100);
        let first = desires.iter().position(|&d| d == 1).unwrap();
        assert!(
            first >= 44 && desires[first..].iter().all(|&d| d == 1),
            "{first}"
        );
        for (navigation, atc) in [
            (false, "turn left"),
            (true, "turn right"),
            (true, "atc left"),
        ] {
            let (desires, _) = second_turn(navigation, atc);
            assert!(!desires.iter().any(|d| matches!(d, 1 | 2)), "{atc}");
        }
    }

    #[test]
    fn an_atc_lamp_waits_for_the_actual_start_and_holds_through_finishing() {
        let mut d = Drive::road();
        // a line type with no colour and no solid reading (unknown, raw 4)
        d.input.car.right_lane_line = 4;
        d.step(25);
        d.input.navigation.atc_type = "atc right".into();
        assert_eq!(d.step(2), State::PreLaneChange);
        for _ in 0..5 {
            assert_eq!(d.step(1), State::PreLaneChange);
            assert_eq!(d.helper.auto_turn_signal, 0);
        }
        // the line turns dashed (raw 0): an edge, and no OEM type to confirm
        d.input.car.right_lane_line = 0;
        assert_eq!(d.step(1), State::Starting);
        assert_eq!(d.helper.auto_turn_signal, 2);
        assert!(d.helper.auto_turn_signal_lane_change);
        for _ in 0..12 {
            d.step_without_probability();
        }
        assert_eq!(d.helper.lane_change_state, State::Finishing);
        assert_eq!(d.helper.auto_turn_signal, 2);
        for _ in 0..24 {
            d.step_without_probability();
        }
        assert_eq!(d.helper.auto_turn_signal, 0);
        assert!(
            !d.helper.auto_turn_signal_lane_change,
            "the next change may be the driver's"
        );
        assert_eq!(
            d.helper.lane_change_state,
            State::PreLaneChange,
            "the next lane waits for torque"
        );
    }

    /// `test_bluetooth_lane_request_rejected_by_existing_gates`.
    #[test]
    fn a_remote_request_is_refused_below_lane_change_speed_and_by_the_other_gates() {
        for block in ["inactive", "can", "speed", "trailer"] {
            let mut d = Drive::road();
            match block {
                "inactive" => d.input.lateral_active = false,
                "can" => d.input.car.can_valid = false,
                "speed" => d.input.car.v_ego = 29. / 3.6,
                _ => d.input.car.trailer_connected = true,
            }
            let mut seen = Vec::new();
            d.helper
                .update(&d.input, Config::default, |allowed| {
                    seen.push(allowed);
                    allowed.then(|| "laneLeft".to_owned())
                })
                .expect("valid model");
            assert_eq!(seen, [false], "{block}");
            assert_eq!(d.helper.lane_change_state, State::Off, "{block}");
        }
    }

    /// `test_bluetooth_lane_request_does_not_skip_blindspot`.
    #[test]
    fn a_remote_request_does_not_skip_the_blind_spot() {
        let mut d = Drive::road();
        d.input.car.left_lane_line = 10;
        d.configure(|c| c.bsd = 1);
        d.input.car.left_blindspot = true;
        for _ in 0..20 {
            let config = d.config.clone();
            d.helper
                .update(
                    &d.input,
                    move || config.clone(),
                    |allowed| allowed.then(|| "laneLeft".to_owned()),
                )
                .expect("valid model");
            assert_ne!(d.helper.lane_change_state, State::Starting);
        }
    }
}

#[cfg(test)]
mod lane_tests {
    use super::DesireHelper;
    use crate::types::{Config, Input, State};

    const N: usize = 33;

    /// Ego lane ±1.75 m. With `open` a left lane 3.5 m wide exists; without it
    /// the left road edge sits right next to the left line and no outer line
    /// is seen.
    fn input(kph: f64, atc: &str, open: bool) -> Input {
        let mut input = Input {
            lateral_active: true,
            ..Input::default()
        };
        input.car.v_ego = kph / 3.6;
        input.car.drive = true;
        input.car.turn_signal_driver_valid = true;
        input.navigation.atc_type = atc.into();
        input.navigation.x_dist_to_turn = 45.;
        let line = |y: f64| vec![y; N];
        input.model.lane_lines = [line(-5.25), line(-1.75), line(1.75), line(5.25)];
        input.model.lane_line_probs = [if open { 0.9 } else { 0.0 }, 0.9, 0.9, 0.0];
        input.model.road_edges = [line(if open { -5.6 } else { -2.0 }), line(5.6)];
        input.model.orientation_rate_z = vec![0.; N];
        input
    }

    fn step(helper: &mut DesireHelper, input: &Input) {
        helper
            .update(input, Config::default, |_| None)
            .expect("valid model");
    }

    fn run(helper: &mut DesireHelper, input: &Input, frames: usize) {
        for _ in 0..frames {
            step(helper, input);
        }
    }

    /// `test_unverified_stalk_and_external_adapter_echo_remain_isolated`: a lamp
    /// the comma journalled as its own (SPAS solo included) and lever presses on
    /// that side are not the driver's request.
    #[test]
    fn presses_on_a_lamp_the_comma_owns_are_not_the_drivers() {
        let mut helper = DesireHelper::new(true, None);
        let mut input = middle_lane(60., "");
        input.indicator.valid = true;
        input.indicator.now = 100.;
        step(&mut helper, &input);
        input.indicator.journal = Some((100., 1));
        input.car.left_blinker = true;
        input.car.blinker_lever = 1;
        input.car.turn_signal_driver_valid = true;
        input.car.turn_signal_driver_direction = 1;
        for i in 1..=10_u8 {
            input.indicator.now = 100. + f64::from(i) * 0.05;
            input.car.stalk_counts = [i, 0];
            step(&mut helper, &input);
            assert_eq!(helper.boundary_indicator.blocked, 1, "{i}");
            assert_eq!(helper.driver_blinker_state, 0, "{i}");
            assert_eq!(helper.lane_change_state, State::Off, "{i}");
        }
    }

    /// joongyu01/carrot-wip-dev: the navigation turn's desire comes once the
    /// classifier says turn (here an ATC turn within 20 m with no lane
    /// beside the car), not by distance alone; slower than 30 km/h nothing
    /// else starts.
    #[test]
    fn a_navigation_turn_near_its_point_gives_the_turn_desire_at_once() {
        let mut helper = DesireHelper::new(false, None);
        let far = input(20., "turn left", false);
        run(&mut helper, &far, 40);
        assert_eq!(helper.desire, 0, "45 m out with the road edge near");
        assert_eq!(helper.lane_change_state, State::Off, "below 30 km/h");
        assert_eq!(helper.auto_turn_signal, 0);
        let mut near = far.clone();
        near.navigation.x_dist_to_turn = 15.;
        step(&mut helper, &near);
        assert_eq!(helper.desire, 1);
        assert_eq!(helper.auto_turn_signal, 1);
    }

    /// 12-22 08:12, 676 s: carrotMan stopped for the rest of the drive.
    #[test]
    fn a_navigation_that_is_no_longer_sent_starts_no_turn_and_ends_none() {
        let mut helper = DesireHelper::new(false, None);
        let far = input(20., "turn left", false);
        run(&mut helper, &far, 40);
        let mut near = far.clone();
        near.navigation.x_dist_to_turn = 15.;
        near.indicator.navigation_stale = true;
        run(&mut helper, &near, 40);
        assert_eq!((helper.desire, helper.auto_turn_signal), (0, 0));
        // Sent again: the turn comes at once, and stays when it stops now, whatever
        // the lever adds.
        near.indicator.navigation_stale = false;
        step(&mut helper, &near);
        assert_eq!((helper.desire, helper.auto_turn_signal), (1, 1));
        near.indicator.navigation_stale = true;
        for lever in [false, true, false] {
            latch(&mut near, lever);
            run(&mut helper, &near, 60);
            assert_eq!((helper.desire, helper.auto_turn_signal), (1, 1));
        }
        // It ended: the old text does not bring it back.
        near.lateral_active = false;
        step(&mut helper, &near);
        near.lateral_active = true;
        run(&mut helper, &near, 60);
        assert_eq!((helper.desire, helper.auto_turn_signal), (0, 0));
    }

    #[test]
    fn a_silent_navigation_asks_no_tesla_for_a_lamp() {
        for (kind, info) in [("atc left", 1), ("atc right", 2)] {
            let mut helper = DesireHelper::new(false, None).with_tesla(true, 1);
            let mut far = input(50., kind, false);
            far.navigation.x_dist_to_turn = 130.;
            far.navigation.x_turn_info = info;
            run(&mut helper, &far, 3);
            assert_eq!(helper.tesla.signal_direction, info as u8, "{kind}");
            far.indicator.navigation_stale = true;
            run(&mut helper, &far, 3);
            assert_eq!(helper.tesla.signal_direction, 0, "{kind}");
            assert_eq!(helper.tesla.signal_request_id, 0, "{kind}");
        }
    }

    /// The left lever latched, its lamp on.
    fn latch(input: &mut Input, on: bool) {
        input.car.left_blinker = on;
        input.car.blinker_lever = if on { 2 } else { 0 };
        input.car.turn_signal_driver_direction = u8::from(on);
    }

    #[test]
    fn a_turn_of_the_levers_ends_with_it_once_the_navigation_is_silent() {
        for kind in ["turn left", "turn right", "fork left", "atc left"] {
            // A corner far from the car, or one the navigation alone takes for a turn.
            for corner in [-6., -2.] {
                let drive = |kind: &str| {
                    let mut helper = DesireHelper::new(false, None);
                    let mut near = input(20., kind, false);
                    near.navigation.x_dist_to_turn = 15.;
                    near.indicator.navigation_stale = true;
                    near.model.road_edges[0] = vec![corner; N];
                    let mut seen = Vec::new();
                    for lever in [false, true, false] {
                        latch(&mut near, lever);
                        for _ in 0..40 {
                            step(&mut helper, &near);
                            seen.push((
                                helper.desire,
                                helper.auto_turn_signal,
                                helper.lane_change_state,
                            ));
                        }
                    }
                    seen
                };
                let seen = drive(kind);
                assert_eq!(seen, drive("none"), "{kind} {corner}");
                assert_eq!(seen[60].0, u8::from(corner == -6.), "{kind}");
                assert_eq!(seen[80], (0, 0, State::Off), "{kind}");
            }
        }
        // It falls silent only while the lever's turn runs.
        let mut helper = DesireHelper::new(false, None);
        let mut near = input(20., "turn left", false);
        run(&mut helper, &near, 40);
        near.navigation.x_dist_to_turn = 15.;
        latch(&mut near, true);
        run(&mut helper, &near, 5);
        assert_eq!((helper.desire, helper.auto_turn_signal), (1, 0));
        near.indicator.navigation_stale = true;
        run(&mut helper, &near, 5);
        latch(&mut near, false);
        run(&mut helper, &near, 5);
        assert_eq!((helper.desire, helper.auto_turn_signal), (0, 0));
    }

    /// A fork that is a turn to the classifier has no turn lamp of its own.
    #[test]
    fn a_turn_at_a_fork_goes_on_when_the_navigation_falls_silent() {
        let mut helper = DesireHelper::new(false, None);
        let mut fork = input(20., "fork left", false);
        fork.model.desire_state[1] = 0.5;
        fork.model.road_edges[0] = (0..N).map(|i| if i < 12 { -2. } else { -8. }).collect();
        run(&mut helper, &fork, 40);
        assert_eq!((helper.desire, helper.auto_turn_signal), (1, 0));
        fork.indicator.navigation_stale = true;
        run(&mut helper, &fork, 40);
        assert_eq!(helper.desire, 1);
    }

    /// An app's tap is not the navigation's turn.
    #[test]
    fn a_tap_does_not_wake_the_old_text() {
        let mut helper = DesireHelper::new(false, None);
        let mut near = input(20., "turn left", false);
        near.navigation.x_dist_to_turn = 15.;
        near.model.road_edges[0] = vec![-6.; N];
        near.indicator.navigation_stale = true;
        run(&mut helper, &near, 40);
        let tap = |_| Some("laneLeft".to_owned());
        helper.update(&near, Config::default, tap).unwrap();
        assert_eq!(helper.desire, 1);
        run(&mut helper, &near, 5);
        assert_eq!(helper.desire, 0);
    }

    #[test]
    fn a_route_lane_change_ends_with_the_messages_only_while_it_waits() {
        let mut fork = middle_lane(60., "fork left");
        for under_way in [false, true] {
            let mut helper = DesireHelper::new(false, None);
            fork.indicator.navigation_stale = true;
            run(&mut helper, &fork, 40);
            assert_eq!(helper.lane_change_state, State::Off);
            fork.indicator.navigation_stale = false;
            step(&mut helper, &fork);
            assert_eq!(helper.lane_change_state, State::PreLaneChange);
            if under_way {
                fork.car.steering_pressed = true;
                fork.car.steering_torque = 1.;
                run(&mut helper, &fork, 5);
                assert_eq!(helper.lane_change_state, State::Starting);
                fork.car.steering_pressed = false;
            }
            fork.indicator.navigation_stale = true;
            run(&mut helper, &fork, 5);
            let (state, side) = if under_way {
                (State::Starting, 1)
            } else {
                (State::Off, 0)
            };
            assert_eq!(
                (helper.lane_change_state, helper.auto_turn_signal),
                (state, side)
            );
        }
    }

    fn turning_ahead(kph: f64, atc: &str, rate: f64, ahead: f64, wheel: f64) -> Input {
        let mut input = input(kph, atc, false);
        input.navigation.x_dist_to_turn = 15.;
        input.model.orientation_rate_z =
            (0..N).map(|i| if i < 10 { rate } else { ahead }).collect();
        input.car.steering_angle_deg = wheel;
        input
    }

    /// `_check_desire_state`: past 80 deg of wheel with the model's turn rate
    /// a second ahead below now, the turn desire is off for 10 s.
    #[test]
    fn a_turn_desire_ends_for_ten_seconds_once_the_turn_eases_past_80_degrees() {
        let mut helper = DesireHelper::new(false, None);
        let near = turning_ahead(20., "turn left", 0., 0., 0.);
        run(&mut helper, &near, 5);
        assert_eq!(helper.desire, 1);
        run(
            &mut helper,
            &turning_ahead(20., "turn left", 0.3, 0.3, 120.),
            20,
        );
        assert_eq!(helper.desire, 1, "the model still turning a second ahead");
        step(
            &mut helper,
            &turning_ahead(20., "turn left", 0.3, 0.05, 120.),
        );
        assert_eq!(helper.desire, 0, "past 80 deg and easing");
        run(&mut helper, &near, 190);
        assert_eq!(helper.desire, 0, "off for 10 s");
        run(&mut helper, &near, 15);
        assert_eq!(helper.desire, 1);
    }

    /// Three lanes, the car in the middle: a lane already exists on both sides.
    fn middle_lane(kph: f64, atc: &str) -> Input {
        let mut input = input(kph, atc, false);
        input.model.lane_line_probs = [0.9; 4];
        input.model.road_edges = [vec![-8.75; N], vec![8.75; N]];
        input
    }

    #[test]
    fn invalid_car_data_cannot_start_a_change() {
        for (can_valid, sensors_invalid, driving_gear) in [
            (false, false, true),
            (true, true, true),
            (true, false, false),
        ] {
            let mut helper = DesireHelper::new(false, None);
            run(&mut helper, &middle_lane(60., ""), 10);
            let mut input = middle_lane(60., "");
            input.car.can_valid = can_valid;
            input.car.vehicle_sensors_invalid = sensors_invalid;
            input.car.driving_gear = driving_gear;
            input.car.right_blinker = true;
            input.car.steering_pressed = true;
            input.car.steering_torque = -1.;
            for _ in 0..60 {
                step(&mut helper, &input);
                assert_ne!(helper.lane_change_state, State::Starting);
            }
        }
    }

    /// joongyu01/carrot-wip-dev: an ATC change to the left (fork left, atc
    /// left) waits for the driver's torque whatever the lane and BSD.
    #[test]
    fn an_atc_change_to_the_left_always_waits_for_the_nudge() {
        for kind in ["atc left", "fork left"] {
            let mut helper = DesireHelper::new(false, None);
            let mut started = false;
            for frame in 0..90 {
                let atc = if frame < 10 { "" } else { kind };
                step(&mut helper, &middle_lane(60., atc));
                started |= helper.lane_change_state == State::Starting;
            }
            assert!(!started, "{kind}: no start by itself");
            assert_eq!(helper.lane_change_state, State::PreLaneChange, "{kind}");
            let mut nudge = middle_lane(60., kind);
            nudge.car.steering_pressed = true;
            nudge.car.steering_torque = 1.;
            for _ in 0..20 {
                step(&mut helper, &nudge);
                started |= helper.lane_change_state == State::Starting;
            }
            assert!(started, "{kind}: the driver's nudge starts it");
        }
    }

    /// Nudges toward the left for up to five frames; whether that started it.
    fn nudged(helper: &mut DesireHelper, mut frame: Input) -> bool {
        frame.car.steering_pressed = true;
        frame.car.steering_torque = 1.;
        (0..5).any(|_| {
            step(helper, &frame);
            helper.lane_change_state == State::Starting
        })
    }

    /// Neither automatic trigger, the line turning dashed nor (LaneLineCheck 2)
    /// a lane opening at the last lane, starts a left ATC change.
    #[test]
    fn a_left_atc_change_ignores_the_automatic_triggers() {
        for kind in ["atc left", "fork left"] {
            // an unknown line type, never solid, turns dashed: a one-frame edge
            let mut helper = DesireHelper::new(false, None);
            let mut frame = middle_lane(60., "");
            frame.car.left_lane_line = 4;
            run(&mut helper, &frame, 10);
            frame.navigation.atc_type = kind.into();
            run(&mut helper, &frame, 5);
            assert_eq!(helper.lane_change_state, State::PreLaneChange, "{kind}");
            frame.car.left_lane_line = 0;
            run(&mut helper, &frame, 20);
            assert_eq!(helper.lane_change_state, State::PreLaneChange, "{kind}");
            assert!(nudged(&mut helper, frame), "{kind}: the nudge starts it");

            // armed at the last lane; a lane opens beyond an unknown line
            let mut helper = DesireHelper::new(false, None);
            helper.config.line_check = 2;
            let mut frame = input(60., kind, false);
            frame.car.left_lane_line = 4;
            run(&mut helper, &frame, 15);
            assert_eq!(helper.lane_change_state, State::PreLaneChange, "{kind}");
            assert!(helper.auto_lane_change_enable, "{kind}");
            let mut open = input(60., kind, true);
            open.car.left_lane_line = 4;
            run(&mut helper, &open, 40);
            assert!(helper.left.lane_appeared && helper.left.edge_available);
            assert_eq!(helper.lane_change_state, State::PreLaneChange, "{kind}");
            assert!(nudged(&mut helper, open), "{kind}: the nudge starts it");
        }
    }

    /// joongyu01/carrot-wip-dev: an ATC request starts once. Ended unfinished
    /// (the driver pushed back, a car came alongside) it is not re-armed while
    /// the same guidance lasts; the driver's push against a fork change ends
    /// it on the first frame.
    #[test]
    fn an_atc_change_the_driver_cancels_is_not_retried() {
        for kind in ["atc right", "fork right"] {
            let mut helper = DesireHelper::new(false, None);
            run(&mut helper, &middle_lane(60., ""), 10);
            let mut nudge = middle_lane(60., kind);
            nudge.car.steering_pressed = true;
            nudge.car.steering_torque = -1.;
            let started = (0..20).any(|_| {
                step(&mut helper, &nudge);
                helper.lane_change_state == State::Starting
            });
            assert!(started, "{kind}");
            let mut back = middle_lane(60., kind);
            back.car.steering_pressed = true;
            back.car.steering_torque = 1.;
            step(&mut helper, &back);
            assert_eq!(helper.lane_change_state, State::Off, "{kind}: first frame");
            run(&mut helper, &middle_lane(60., kind), 300);
            assert_eq!(helper.lane_change_state, State::Off, "{kind}: never again");
        }
    }

    /// joongyu01/carrot-wip-dev: once started, a change goes on until the
    /// model's probability ends it; a car appearing in the blind spot or the
    /// car settling in the next lane does not stop it by itself.
    #[test]
    fn a_change_ends_on_the_models_probability_only() {
        let mut helper = DesireHelper::new(false, None);
        run(&mut helper, &middle_lane(60., ""), 10);
        let mut lamp = middle_lane(60., "");
        lamp.car.right_blinker = true;
        run(&mut helper, &lamp, 2);
        assert_eq!(helper.lane_change_state, State::Starting);
        let mut alongside = middle_lane(60., "");
        alongside.car.right_blindspot = true;
        alongside.lane_change_prob = 0.5;
        run(&mut helper, &alongside, 40);
        assert_eq!(helper.lane_change_state, State::Starting);
        alongside.lane_change_prob = 0.;
        step(&mut helper, &alongside);
        assert_eq!(helper.lane_change_state, State::Finishing);
    }

    #[test]
    fn sport_and_manual_gears_allow_lane_changes_and_turns() {
        let mut helper = DesireHelper::new(false, None);
        let mut frame = middle_lane(60., "");
        frame.car.drive = false;
        run(&mut helper, &frame, 20);
        frame.car.left_blinker = true;
        frame.car.blinker_lever = 1;
        let started = (0..60).any(|_| {
            step(&mut helper, &frame);
            helper.lane_change_state == State::Starting
        });
        assert!(started);

        let mut helper = DesireHelper::new(false, None);
        let mut frame = turning_ahead(20., "turn right", -0.3, -0.15, -60.);
        frame.car.drive = false;
        run(&mut helper, &frame, 30);
        assert_eq!(helper.desire, 2);
    }

    #[test]
    fn pre_lane_change_has_a_direction_on_the_first_frame() {
        for (kind, direction) in [("atc left", 1), ("atc right", 2)] {
            let mut helper = DesireHelper::new(false, None);
            run(&mut helper, &middle_lane(60., ""), 10);
            let frame = middle_lane(60., kind);
            for _ in 0..20 {
                step(&mut helper, &frame);
                if helper.lane_change_state == State::PreLaneChange {
                    break;
                }
            }
            assert_eq!(helper.lane_change_state, State::PreLaneChange, "{kind}");
            assert_eq!(helper.lane_change_direction, direction, "{kind}");
            assert_eq!(helper.desire, 0, "{kind}");
        }
    }

    #[test]
    fn a_fork_lane_change_still_ends_below_lane_change_speed() {
        let mut helper = DesireHelper::new(false, None);
        run(&mut helper, &input(65., "fork left", false), 40);
        assert_eq!(helper.lane_change_state, State::PreLaneChange);
        run(&mut helper, &input(29., "fork left", false), 5);
        assert_eq!(helper.lane_change_state, State::Off);
    }

    /// joongyu01/carrot-wip-dev: below 30 km/h an ATC lane request neither
    /// waits nor starts, also toward a turn pocket opening on its side.
    #[test]
    fn an_atc_lane_request_below_lane_change_speed_does_nothing() {
        for kind in ["atc right", "fork right"] {
            let mut helper = DesireHelper::new(false, None);
            let pocket = input(20., kind, false);
            for _ in 0..60 {
                step(&mut helper, &pocket);
                assert_eq!(helper.lane_change_state, State::Off, "{kind}");
                assert_eq!(helper.desire, 0, "{kind}");
            }
        }
    }

    #[test]
    fn an_atc_change_waits_while_the_noo_model_sees_a_solid_line_on_that_side() {
        let mut helper = DesireHelper::new(false, None);
        run(&mut helper, &middle_lane(60., ""), 10);
        helper.config.noo_line_guard = 1;
        let mut solid = middle_lane(60., "atc right");
        solid.navigation.noo_line_block = [false, true];
        solid.car.steering_pressed = true;
        solid.car.steering_torque = -1.;
        for _ in 0..40 {
            step(&mut helper, &solid);
            assert_ne!(
                helper.lane_change_state,
                State::Starting,
                "solid on the right: waits"
            );
        }
        assert!(helper.noo_line_blocked);
        // The line on the other side does not matter.
        let mut left_only = solid.clone();
        left_only.navigation.noo_line_block = [true, false];
        let started = (0..40).any(|_| {
            step(&mut helper, &left_only);
            helper.lane_change_state == State::Starting
        });
        assert!(started, "dashed on the right: starts");
        assert!(!helper.noo_line_blocked);
    }

    #[test]
    fn the_noo_line_guard_leaves_the_driver_unless_set_to_two() {
        use crate::helper::noo_line_guarded;
        assert!(noo_line_guarded(1, false, [false, true], 2));
        assert!(!noo_line_guarded(1, true, [false, true], 2));
        assert!(noo_line_guarded(2, true, [false, true], 2));
        assert!(!noo_line_guarded(0, false, [true, true], 1));
        assert!(!noo_line_guarded(2, false, [false, true], 1));
    }
}

#[cfg(test)]
mod remote_lane_tests {
    use super::DesireHelper;
    use crate::types::{Config, Input, State};

    const N: usize = 33;

    /// Ego lane ±1.75 m with a 3.5 m lane open on the left.
    fn input(kph: f64) -> Input {
        let mut input = Input {
            lateral_active: true,
            ..Input::default()
        };
        input.car.v_ego = kph / 3.6;
        input.car.drive = true;
        input.car.can_valid = true;
        input.car.turn_signal_driver_valid = true;
        let line = |y: f64| vec![y; N];
        input.model.lane_lines = [line(-5.25), line(-1.75), line(1.75), line(5.25)];
        input.model.lane_line_probs = [0.9, 0.9, 0.9, 0.0];
        input.model.road_edges = [line(-5.6), line(5.6)];
        input.model.orientation_rate_z = vec![0.; N];
        input
    }

    /// Settle on `input`, press the remote's laneLeft once, run on.
    /// Returns (reached Starting, any turn desire, lamp request at Starting).
    fn press(input: &Input) -> (bool, bool, Option<(u8, bool)>) {
        let mut helper = DesireHelper::new(true, None);
        for _ in 0..40 {
            helper
                .update(input, Config::default, |_| None)
                .expect("valid model");
        }
        let mut pending = true;
        let (mut started, mut turned, mut lamp) = (false, false, None);
        for _ in 0..20 {
            helper
                .update(input, Config::default, |allowed| {
                    (allowed && std::mem::take(&mut pending)).then(|| "laneLeft".to_owned())
                })
                .expect("valid model");
            turned |= matches!(helper.desire, 1 | 2);
            if helper.lane_change_state == State::Starting && !started {
                started = true;
                lamp = Some((helper.auto_turn_signal, helper.auto_turn_signal_lane_change));
            }
        }
        (started, turned, lamp)
    }

    #[test]
    fn a_remote_lane_change_below_lane_change_speed_is_not_taken() {
        let (started, turned, _) = press(&input(20.));
        assert!(!started && !turned);
    }

    #[test]
    fn a_remote_lane_change_passes_a_misread_yellow_line_as_the_drivers_does() {
        let mut road = input(60.);
        road.car.left_lane_line = 25;
        assert!(!press(&road).0, "a centre line");
        road.atc.motorway_or_ramp = true;
        assert!(press(&road).0, "a motorway with a lane beyond the line");
    }

    #[test]
    fn a_remote_lane_change_lights_no_atc_lamp() {
        // joongyu01/carrot-wip-dev: autoTurnSignal is only for ATC's own
        // turns and lane changes.
        let (started, _, lamp) = press(&input(60.));
        assert!(started);
        assert_eq!(lamp, Some((0, false)));
    }

    /// carrot 9ded8689a: carState repeats the event for 0.1 s.
    #[test]
    fn a_teslas_wheel_asks_for_one_lane_change_while_it_is_fresh() {
        let change = |event: i64, age: f64| {
            let mut road = input(60.);
            let mut helper = DesireHelper::new(false, None).with_tesla(false, 1);
            for _ in 0..40 {
                helper.update(&road, Config::default, |_| None).unwrap();
            }
            road.indicator.boot = event.unsigned_abs() as f64 * 1e-9 + age;
            road.car.wheel_lane_event = event;
            let mut sides = Vec::new();
            for frame in 0..60 {
                if frame == 2 {
                    road.car.wheel_lane_event = 0;
                }
                helper.update(&road, Config::default, |_| None).unwrap();
                if helper.lane_change_state == State::Starting {
                    sides.push(helper.lane_change_direction);
                }
                road.indicator.boot += 0.05;
            }
            sides.dedup();
            sides
        };
        assert_eq!(change(-10_000_000_000, 0.05), [1]);
        assert_eq!(change(10_000_000_000, 0.05), [2]);
        assert!(change(-10_000_000_000, 0.2).is_empty());
        assert!(change(0, 0.).is_empty());
    }

    #[test]
    fn a_lane_change_start_owns_the_lamp_for_the_kick_model() {
        // joongyu01/carrot-wip-dev: card's kick_pulse lights the lamp on the
        // Starting edge only when this side's mask bit is already set.
        let owned = |kick_model: bool| {
            let input = input(60.);
            let mut helper = DesireHelper::new(true, None);
            helper.indicator_config.kick_model = kick_model;
            for _ in 0..40 {
                helper
                    .update(&input, Config::default, |_| None)
                    .expect("valid model");
            }
            let mut pending = true;
            for _ in 0..20 {
                helper
                    .update(&input, Config::default, |allowed| {
                        (allowed && std::mem::take(&mut pending)).then(|| "laneLeft".to_owned())
                    })
                    .expect("valid model");
                if helper.lane_change_state == State::Starting {
                    return helper.boundary_indicator.blocked;
                }
            }
            panic!("the lane change did not start");
        };
        assert_eq!(owned(true) & 1, 1, "left bit owned at the start");
        assert_eq!(
            owned(false),
            0,
            "KickModelMode 1 or the Kick off: untouched"
        );
    }

    #[test]
    fn a_banned_lane_change_needs_the_drivers_torque() {
        // joongyu01/carrot-wip-dev: carState.naviTunnel / naviRoundabout.
        let mut banned = input(60.);
        banned.car.lane_change_banned = true;
        assert!(!press(&banned).0, "nothing starts by itself there");
        assert!(press(&input(60.)).0, "the same request outside starts");
    }
}

/// The driver's hand during a lane change the lever asked for.
#[cfg(test)]
mod push_tests {
    use super::DesireHelper;
    use crate::{
        ported_tests::{step, three_lanes},
        types::{Input, State},
    };

    /// Three lanes at 72 km/h, the lever latched to `side` (1 left, 2 right).
    struct Drive {
        helper: DesireHelper,
        road: Input,
        side: u8,
    }

    impl Drive {
        fn new(side: u8) -> Self {
            let (mut helper, mut road) = (DesireHelper::new(true, None), three_lanes());
            for _ in 0..20 {
                step(&mut helper, &road);
            }
            road.lane_change_prob = 0.5;
            let mut drive = Self { helper, road, side };
            drive.ask();
            drive
        }

        fn ask(&mut self) {
            self.lamp(self.side);
            let car = &mut self.road.car;
            (car.blinker_lever, car.turn_signal_driver_direction) = (2, self.side);
            car.stalk_counts[usize::from(self.side) - 1] += 1;
        }

        /// The change to `side` runs, the lever is back and its lamp still lit.
        fn started(side: u8) -> Self {
            let mut drive = Self::new(side);
            assert_eq!(drive.push(0, 2), State::Starting);
            drive.latch(false);
            drive
        }

        fn latch(&mut self, on: bool) {
            let car = &mut self.road.car;
            (car.blinker_lever, car.turn_signal_driver_direction) =
                if on { (2, self.side) } else { (0, 0) };
        }

        fn lamp(&mut self, side: u8) {
            let car = &mut self.road.car;
            (car.left_blinker, car.right_blinker) = (side == 1, side == 2);
        }

        /// The hand pushes toward `side` (1), against it (-1) or not at all (0).
        fn push(&mut self, hand: i32, frames: usize) -> State {
            self.road.car.steering_pressed = hand != 0;
            let left = if self.side == 1 { 300. } else { -300. };
            self.road.car.steering_torque = left * f64::from(hand);
            for _ in 0..frames {
                step(&mut self.helper, &self.road);
            }
            self.helper.lane_change_state
        }

        /// The car centre passes the line of `side`.
        fn cross(&mut self) {
            let line = usize::from(self.side);
            for y in [0.3, 2.1, 1.8] {
                self.road.model.lane_lines[line][0] = y;
                self.push(0, 1);
            }
        }
    }

    /// The car goes to the line and stops on it, half a lane from two guide lines (83/60),
    /// until the model has forgotten the request.
    fn on_the_line(side: u8) -> Drive {
        let mut d = Drive::started(side);
        to_the_line(&mut d);
        d
    }

    fn to_the_line(d: &mut Drive) {
        let side = d.side;
        for frame in 0..97 {
            let moving = frame < 50;
            for (n, line) in d.road.model.lane_lines.iter_mut().enumerate() {
                let (at, slope) = match (side, moving) {
                    (1, false) => ([-4.7, -1.3, 2.1, 5.5][n], 0.),
                    (_, false) => ([-5.5, -2.1, 1.3, 4.7][n], 0.),
                    (1, _) => ([-5.4, -1.8, 1.8, 5.4][n] + 0.018 * f64::from(frame), 0.04),
                    _ => ([-5.4, -1.8, 1.8, 5.4][n] - 0.018 * f64::from(frame), -0.04),
                };
                *line = (0..33).map(|i| at + slope * 3. * f64::from(i)).collect();
            }
            assert_eq!(d.push(0, 1), State::Starting);
            assert!(!d.helper.lane_change_again);
        }
        d.road.lane_change_prob = 0.;
    }

    #[test]
    fn a_model_that_cannot_be_told_again_is_not_waited_for() {
        for side in [1, 2] {
            let mut d = on_the_line(side);
            d.helper.asked_once = true;
            assert_eq!(d.push(0, 1), State::Finishing);
            assert!(!d.helper.lane_change_again);
        }
    }

    #[test]
    fn a_change_that_stops_on_the_line_is_asked_of_the_model_once_more() {
        for side in [1, 2] {
            let mut d = on_the_line(side);
            assert_eq!(d.push(0, 1), State::Starting);
            assert!(d.helper.lane_change_again);
            assert_eq!(d.helper.desire, side + 2);
            // The model takes it up, the car goes over, and that is the end of it.
            assert_eq!(d.push(0, 2), State::Starting);
            assert!(!d.helper.lane_change_again, "a single frame");
            d.road.lane_change_prob = 0.9;
            assert_eq!(d.push(0, 40), State::Starting);
            d.road.lane_change_prob = 0.;
            assert_eq!(d.push(0, 1), State::Finishing);
            assert!(!d.helper.lane_change_again, "never twice");
            // A model that does not answer ends the change 0.35 s later.
            let mut d = on_the_line(side);
            assert_eq!(d.push(0, 7), State::Starting);
            assert_eq!(d.push(0, 1), State::Finishing);
            // The next change of the driver has the same chance.
            d.lamp(0);
            assert_eq!(d.push(0, 40), State::Off);
            d.road.model.lane_lines = three_lanes().model.lane_lines;
            d.road.lane_change_prob = 0.5;
            d.push(0, 40);
            d.ask();
            assert_eq!(d.push(0, 2), State::Starting);
            d.latch(false);
            to_the_line(&mut d);
            d.push(0, 1);
            assert!(d.helper.lane_change_again);
            // The steering goes off in the next frame.
            d.road.lateral_active = false;
            assert_eq!(d.push(0, 1), State::Off);
            assert!(!d.helper.lane_change_again);
        }
    }

    #[test]
    fn a_change_that_stops_on_the_line_ends_where_the_lever_would_not_start_one() {
        for side in [1, 2] {
            let ends = |change: &dyn Fn(&mut Drive)| {
                let mut d = on_the_line(side);
                change(&mut d);
                let state = d.push(0, 1);
                assert_eq!(d.helper.lane_change_again, state == State::Starting);
                state == State::Finishing
            };
            assert!(!ends(&|_| ()));
            assert!(ends(&|d| {
                d.road.car.left_blindspot = side == 1;
                d.road.car.right_blindspot = side == 2;
            }));
            assert!(ends(&|d| {
                // The car beside has only just gone.
                (d.road.lane_change_prob, d.road.car.left_blindspot) = (0.5, side == 1);
                d.road.car.right_blindspot = side == 2;
                d.push(0, 5);
                (d.road.car.left_blindspot, d.road.car.right_blindspot) = (false, false);
                d.road.lane_change_prob = 0.;
            }));
            assert!(ends(&|d| {
                // Room, but not between the lines there.
                d.road.lane_change_prob = 0.5;
                let outer = usize::from(side == 2) * 3;
                d.road.model.lane_lines[outer] = vec![if side == 1 { -3.7 } else { 3.7 }; 33];
                d.push(0, 30);
                let to_side = [&d.helper.left, &d.helper.right][outer / 3];
                assert!(!to_side.lane_available && to_side.lane_change_available);
                d.road.lane_change_prob = 0.;
            }));
            assert!(ends(&|d| d.road.car.v_ego = 55. / 3.6));
            assert!(ends(&|d| d.road.car.lane_change_banned = true));
            assert!(ends(&|d| d.road.car.can_valid = false));
            assert!(ends(&|d| d.lamp(0)), "nobody asks any more");
            assert!(ends(&|d| {
                // Only the route still asks for it.
                d.lamp(0);
                d.road.navigation.atc_type =
                    ["fork left", "fork right"][usize::from(side) - 1].into();
            }));
            assert!(ends(&|d| d.helper.crossing.since = 0.), "it is over");
            let mut d = on_the_line(side);
            assert_eq!(d.push(-1, 1), State::Finishing, "the driver steers");
        }
    }

    /// The driver refuses the second go as he does the first: also this near the line, also
    /// when the change is over on the screen, and no longer once the car is past the line.
    #[test]
    fn the_second_go_is_refused_like_the_first() {
        for (side, after) in [1, 2]
            .into_iter()
            .flat_map(|side| ["", "steering off", "no answer", "over"].map(|after| (side, after)))
        {
            let mut d = on_the_line(side);
            d.push(0, 1);
            assert!(d.helper.lane_change_again);
            d.road.lane_change_prob = 0.9;
            match after {
                "steering off" => {
                    d.road.lateral_active = false;
                    assert_eq!(d.push(0, 5), State::Off);
                    d.road.lateral_active = true;
                }
                "no answer" => {
                    d.road.lane_change_prob = 0.;
                    assert_eq!(d.push(0, 8), State::Finishing);
                }
                "over" => {
                    let line = usize::from(side);
                    d.road.model.lane_lines[line][0] = [-2.6, 2.6][line - 1];
                    d.push(0, 1);
                }
                _ => (),
            }
            for frame in 1..=20 {
                d.push(-1, 1);
                let refused = frame == 6 && after != "over";
                assert_eq!(d.helper.lane_change_refused, refused, "{after} {frame}");
            }
            assert_eq!(d.helper.lane_change_state, State::Off);
        }
    }

    #[test]
    fn a_touch_leaves_the_change_running_and_a_push_ends_it() {
        for side in [1, 2] {
            let mut d = Drive::started(side);
            for _ in 0..3 {
                assert_eq!(d.push(-1, 5), State::Starting);
                assert_eq!(d.helper.desire, side + 2);
                assert_eq!(d.push(0, 5), State::Starting);
            }
            assert_eq!(d.push(-1, 6), State::Off);
            assert_eq!(d.helper.desire, 0);
            // The same hand with a break in it, a frame at a time.
            let mut d = Drive::started(side);
            for _ in 0..5 {
                assert_eq!(d.push(-1, 1), State::Starting);
                assert_eq!(d.push(0, 1), State::Starting);
            }
            let mut d = Drive::started(side);
            assert_eq!(d.push(-1, 3), State::Starting);
            assert_eq!(d.push(0, 4), State::Starting);
            assert_eq!(d.push(-1, 2), State::Starting);
            assert_eq!(d.push(-1, 1), State::Off);
        }
    }

    /// The screen, the lamp and the model's memory leave a refused change in one
    /// frame, wherever the car is before the line and however long it has run.
    #[test]
    fn a_refused_change_ends_everywhere_at_once() {
        for (side, latched, near, waited) in [1, 2].into_iter().flat_map(|side| {
            [
                (false, false, 0),
                (true, false, 0),
                (false, true, 0),
                (false, false, 120),
            ]
            .map(|(latched, near, waited)| (side, latched, near, waited))
        }) {
            let mut d = Drive::started(side);
            d.latch(latched);
            d.push(0, waited);
            let line = usize::from(side);
            let y = d.road.model.lane_lines[line][0];
            if near {
                d.road.model.lane_lines[line][0] = y.signum() * 0.4;
            }
            let mut end = None;
            for frame in 1..=80 {
                if near && frame == 40 {
                    d.road.model.lane_lines[line][0] = y.signum() * 1.3;
                }
                let state = d.push(-1, 1);
                assert_eq!(
                    d.helper.lane_change_refused,
                    state == State::Off && end.is_none()
                );
                assert_eq!(
                    d.helper.desire,
                    if state == State::Off { 0 } else { side + 2 }
                );
                if state == State::Off {
                    end.get_or_insert(frame);
                }
            }
            // 0.6 m back at no more than 0.04 m a frame.
            let expected = if near {
                54
            } else if latched {
                15
            } else {
                6
            };
            assert_eq!(end, Some(expected), "{side} {latched} {near} {waited}");
        }
    }

    /// The model was done without a crossing: the wait for more ends by itself.
    #[test]
    fn a_push_ends_the_wait_while_the_old_change_is_still_remembered() {
        for side in [1, 2] {
            let mut d = Drive::started(side);
            d.road.lane_change_prob = 0.;
            d.latch(true);
            assert_eq!(d.push(0, 40), State::PreLaneChange);
            assert_eq!(d.push(-1, 5), State::PreLaneChange);
            assert_eq!(d.push(-1, 1), State::Off);
        }
    }

    /// 77/220: the hand still pushed right in the frame of the lever press to the
    /// left, and nothing was asked of the model.
    #[test]
    fn a_push_that_ends_with_the_lever_press_does_not_refuse_the_request() {
        for side in [1, 2] {
            for (kph, more, state) in [
                (72., 0, State::Starting),
                (72., 1, State::Off),
                (40., 0, State::Starting),
            ] {
                let mut d = Drive::started(side);
                d.road.car.v_ego = kph / 3.6;
                assert_eq!(d.push(-1, 20), State::Off);
                d.ask();
                assert_eq!(d.push(-1, 1), State::PreLaneChange, "{kph} km/h");
                d.push(-1, more);
                assert_eq!(d.push(0, 2), state, "{kph} km/h, {more} more");
            }
        }
    }

    #[test]
    fn a_push_ends_the_change_after_the_lamp_has_gone_dark() {
        for (side, crossed) in [(1, false), (2, false), (1, true), (2, true)] {
            let mut d = Drive::started(side);
            if crossed {
                d.cross();
            }
            d.lamp(0);
            assert_eq!(d.push(1, 10), State::Starting, "with the change");
            assert_eq!(d.push(-1, 5), State::Starting);
            assert_eq!(d.push(-1, 1), State::Off, "crossed {crossed}");
        }
    }

    #[test]
    fn a_touch_still_ends_the_change_over_the_line_with_the_lamp_on() {
        for side in [1, 2] {
            let mut d = Drive::started(side);
            d.cross();
            assert_eq!(d.push(0, 5), State::Starting);
            assert_eq!(d.push(-1, 1), State::Off);
        }
    }

    #[test]
    fn a_push_toward_the_lit_lamp_asks_again() {
        for side in [1, 2] {
            let mut d = Drive::started(side);
            assert_eq!(d.push(-1, 6), State::Off);
            assert_eq!(d.push(0, 60), State::Off, "never by itself");
            assert_eq!(d.push(1, 5), State::Off);
            assert_eq!(d.push(0, 1), State::Off);
            assert_eq!(d.push(1, 5), State::Off, "not in a row");
            assert_eq!(d.push(1, 1), State::PreLaneChange);
            assert_eq!(d.push(0, 1), State::Starting);
            assert_eq!(d.helper.desire, side + 2);
            // Not once the lamp is dark.
            assert_eq!(d.push(-1, 6), State::Off);
            d.lamp(0);
            assert_eq!(d.push(1, 40), State::Off);
        }
    }

    #[test]
    fn a_push_asks_for_nothing_at_turning_speed_or_without_a_free_lane() {
        let cancelled = || {
            let mut d = Drive::started(1);
            assert_eq!(d.push(-1, 6), State::Off);
            d
        };
        let mut slow = cancelled();
        slow.road.car.v_ego = 55. / 3.6;
        assert_eq!(slow.push(1, 40), State::Off);
        slow.road.car.v_ego = 56. / 3.6;
        assert_eq!(slow.push(1, 1), State::PreLaneChange);

        let mut yellow = cancelled();
        yellow.road.car.left_lane_line = 21;
        assert_eq!(yellow.push(1, 40), State::Off);

        // A wide shoulder or the mouth of a corner is no lane.
        let mut no_lane = cancelled();
        no_lane.road.model.lane_lines[0].fill(-3.);
        assert_eq!(no_lane.push(0, 20), State::Off);
        assert_eq!(no_lane.push(1, 40), State::Off);
        assert!(no_lane.helper.lane_change_available_left);

        // LaneChangeBsd 0 lets torque start a waiting change beside a car.
        let mut beside = cancelled();
        beside.road.car.left_blindspot = true;
        assert_eq!(beside.push(1, 40), State::Off);
        beside.road.car.left_blindspot = false;
        assert_eq!(beside.push(1, 39), State::Off, "the 2 s hold");
        assert_eq!(beside.push(1, 2), State::Starting);
    }

    /// o04b0/101: the lever latched right for a corner, 67 km/h and slowing at
    /// 1.6 m/s2, the hand pushes right into it.
    #[test]
    fn a_push_into_a_corner_asks_for_no_lane_change() {
        for (a_ego, asks) in [(-1.6, State::Off), (-0.9, State::Starting)] {
            let mut d = Drive::started(2);
            assert_eq!(d.push(-1, 6), State::Off);
            d.road.car.a_ego = a_ego;
            for frame in 0..40 {
                d.road.car.v_ego = 67. / 3.6 + a_ego * 0.05 * f64::from(frame);
                d.push(1, 1);
            }
            assert_eq!(d.helper.lane_change_state, asks, "{a_ego} m/s2");
        }
    }

    /// The car goes over the line and the model is done with the change; the lever
    /// stays latched, the hand pushes on toward it.
    fn next_lane(d: &mut Drive) -> State {
        d.latch(true);
        d.cross();
        d.road.lane_change_prob = 0.;
        d.push(0, 40);
        d.road.lane_change_prob = 0.5;
        d.push(1, 40)
    }

    /// o0043/19, o0501/3, n0012/45: the lever still latched after its lane, a push
    /// toward it asked for one more lane, 48 times in 100 h.
    #[test]
    fn after_a_touch_the_lane_after_it_takes_a_new_press() {
        for side in [1, 2] {
            // Never touched, a latched lever and torque go on, as before.
            assert_eq!(next_lane(&mut Drive::started(side)), State::Starting);
            let touched = |d: &mut Drive| assert_eq!(d.push(-1, 3), State::Starting);
            let again = |d: &mut Drive| {
                assert_eq!(d.push(-1, 6), State::Off);
                assert_eq!(d.push(1, 7), State::Starting);
            };
            let while_waiting = |d: &mut Drive| {
                *d = Drive::new(side);
                let car = &mut d.road.car;
                (car.left_blindspot, car.right_blindspot) = (side == 1, side == 2);
                assert_eq!(d.push(-1, 1), State::PreLaneChange);
                let car = &mut d.road.car;
                (car.left_blindspot, car.right_blindspot) = (false, false);
                assert_eq!(d.push(0, 60), State::Starting);
            };
            for hand in [&touched as &dyn Fn(&mut Drive), &again, &while_waiting] {
                let mut d = Drive::started(side);
                hand(&mut d);
                assert_eq!(next_lane(&mut d), State::Off);
                d.ask();
                assert_eq!(d.push(0, 2), State::Starting, "a new press");
                assert_eq!(next_lane(&mut d), State::Starting, "not touched since");
                // A press over the line is a new one too.
                let mut d = Drive::started(side);
                hand(&mut d);
                d.cross();
                d.ask();
                d.road.lane_change_prob = 0.;
                assert_eq!(d.push(0, 20), State::Finishing);
                d.road.lane_change_prob = 0.5;
                assert_eq!(d.push(0, 20), State::Starting);
            }
        }
    }

    /// The lane that a new press or a double tap asks for is asked for anew.
    #[test]
    fn a_new_press_starts_afresh() {
        for side in [1, 2] {
            let beside = |d: &mut Drive, there: bool| {
                let car = &mut d.road.car;
                (car.left_blindspot, car.right_blindspot) =
                    (there && side == 1, there && side == 2);
            };
            let mut d = Drive::started(side);
            assert_eq!(d.push(-1, 3), State::Starting);
            d.ask();
            assert_eq!(next_lane(&mut d), State::Starting);
            for double in [false, true] {
                let mut d = Drive::started(side);
                if double {
                    d.road.car.blinker_lever = 1;
                    for _ in 0..2 {
                        d.road.car.stalk_counts[usize::from(side) - 1] += 1;
                        assert_eq!(d.push(0, 2), State::Starting);
                    }
                }
                assert_eq!(d.push(-1, 3), State::Starting);
                d.cross();
                beside(&mut d, true);
                d.road.lane_change_prob = 0.;
                d.push(0, 40);
                if !double {
                    assert_eq!(d.helper.lane_change_state, State::Off);
                    d.ask();
                }
                assert_eq!(d.push(0, 5), State::PreLaneChange);
                assert_eq!(d.push(-1, 1), State::PreLaneChange, "waits on");
            }
        }
    }

    #[test]
    fn over_the_line_a_push_asks_for_nothing() {
        for side in [1, 2] {
            // The driver ends the change and goes over the line by hand.
            let mut d = Drive::started(side);
            assert_eq!(d.push(-1, 6), State::Off);
            d.cross();
            assert_eq!(d.push(1, 40), State::Off);
            // Waiting for the lane after it, a touch ends it.
            let mut d = Drive::started(side);
            d.cross();
            d.road.lane_change_prob = 0.;
            assert_eq!(d.push(0, 40), State::PreLaneChange);
            assert_eq!(d.push(-1, 1), State::Off);
            assert_eq!(d.push(1, 40), State::Off);
        }
    }

    #[test]
    fn a_waiting_change_outlives_a_touch_above_turning_speed_only() {
        for (kph, touched) in [(56., State::PreLaneChange), (55., State::Off)] {
            let mut d = Drive::new(2);
            d.road.car.v_ego = kph / 3.6;
            d.road.car.right_blindspot = true;
            assert_eq!(d.push(0, 10), State::PreLaneChange);
            assert_eq!(d.push(-1, 1), touched, "{kph} km/h");
        }
        // A one-touch request: its lamp is held (LaneChangeLeverWait).
        let mut d = Drive::new(2);
        d.road.car.blinker_lever = 1;
        d.helper.config.lever_wait = true;
        d.road.car.right_blindspot = true;
        assert_eq!(d.push(0, 10), State::PreLaneChange);
        d.road.car.right_blindspot = false;
        assert_eq!(d.push(0, 38), State::PreLaneChange, "the 2 s hold");
        // The lane is free now, but nothing starts against the hand.
        assert_eq!(d.push(-1, 5), State::PreLaneChange);
        assert_eq!(d.helper.blinker_hold_direction, 2);
        assert_eq!(d.push(0, 1), State::Starting);
        d = Drive::new(2);
        d.road.car.right_blindspot = true;
        assert_eq!(d.push(-1, 6), State::Off);
    }
}

#[cfg(test)]
mod denied_tests {
    use super::DesireHelper;
    use crate::{
        ported_tests::three_lanes,
        types::{Config, Input, State},
    };

    /// Three lanes at 72 km/h with the lever and the settings of an Ioniq 5 PE.
    struct Drive {
        helper: DesireHelper,
        road: Input,
        config: Config,
        side: usize,
    }

    impl Drive {
        fn new(side: usize, change: impl Fn(&mut Input, &mut Config)) -> Self {
            let mut drive = Self {
                helper: DesireHelper::new(true, None),
                road: three_lanes(),
                config: Config {
                    lever_wait: true,
                    latched_turn: 50. / 3.6,
                    ..Config::default()
                },
                side,
            };
            drive.road.car.turn_signal_driver_valid = true;
            change(&mut drive.road, &mut drive.config);
            drive.helper.config = drive.config.clone();
            drive.run(40);
            drive
        }

        fn run(&mut self, frames: usize) -> State {
            for _ in 0..frames {
                self.helper
                    .update(&self.road, || self.config.clone(), |_| None)
                    .expect("valid model");
            }
            self.helper.lane_change_state
        }

        fn lamp(&mut self, on: bool) {
            self.road.car.left_blinker = on && self.side == 1;
            self.road.car.right_blinker = on && self.side == 2;
        }

        /// One touch of the lever (1), or latched (2).
        fn ask(&mut self, lever: u8) {
            self.lamp(true);
            self.road.car.stalk_counts[self.side - 1] += 1;
            self.road.car.blinker_lever = lever;
            self.road.car.turn_signal_driver_direction = self.side as u8;
            self.run(1);
            if lever == 1 {
                self.road.car.blinker_lever = 0;
                self.road.car.turn_signal_driver_direction = 0;
            }
        }

        /// What desireLog tells: "", why the change waits, or why with `TOLD`.
        fn says(&self) -> &str {
            let log = &self.helper.desire_log;
            log.split_once("DENIED=").map_or("", |(_, why)| why)
        }
    }

    fn no_lane(side: usize) -> impl Fn(&mut Input, &mut Config) {
        move |road, _| {
            let sign = if side == 1 { -1. } else { 1. };
            road.model.lane_lines[if side == 1 { 0 } else { 3 }].fill(sign * 2.6);
            road.model.road_edges[side - 1].fill(sign * 2.8);
        }
    }

    /// No outer line where a lane would end, but its room up to the edge, behind a yellow line.
    fn room_without_a_line(side: usize) -> impl Fn(&mut Input, &mut Config) {
        move |road, config| {
            let sign = if side == 1 { -1. } else { 1. };
            road.model.lane_lines[if side == 1 { 0 } else { 3 }].fill(sign * 2.6);
            line(side, 21)(road, config);
        }
    }

    fn line(side: usize, kind: i32) -> impl Fn(&mut Input, &mut Config) {
        move |road, _| {
            let car = &mut road.car;
            *[&mut car.left_lane_line, &mut car.right_lane_line][side - 1] = kind;
        }
    }

    /// 0 changes lanes on the lever alone, 1 waits for a push, -1 never does it.
    #[test]
    fn the_stored_settings_count_before_the_100th_frame_of_a_start() {
        for (need_torque, state) in [(0, true), (1, false), (-1, false)] {
            let mut drive = Drive::new(2, |_, config| config.need_torque = need_torque);
            // drivingd has just started.
            drive.helper = DesireHelper::new(true, None).with_config(drive.config.clone());
            drive.run(41);
            drive.ask(2);
            let started = (0..50).any(|_| drive.run(1) == State::Starting);
            assert_eq!(started, state, "{need_torque}");
        }
    }

    #[test]
    fn a_request_that_ran_out_tells_why_for_two_seconds_once() {
        for side in [1, 2] {
            for (mut d, why, told) in [
                (Drive::new(side, no_lane(side)), "lane", "lane,TOLD"),
                (Drive::new(side, line(side, 21)), "line", "line,TOLD"),
                (
                    Drive::new(side, room_without_a_line(side)),
                    "line",
                    "line,TOLD",
                ),
            ] {
                assert_eq!(d.says(), "", "nothing asked");
                d.road.car.v_ego = 45. / 3.6;
                d.ask(1);
                let mut waited = 0;
                while d.helper.lane_change_state == State::PreLaneChange {
                    assert_eq!(d.says(), why, "{waited}");
                    d.run(1);
                    waited += 1;
                }
                assert!((79..=82).contains(&waited), "4 s: {waited}");
                // The comma lets go of the lamp.
                d.lamp(false);
                for frame in 0..40 {
                    assert_eq!(d.says(), told, "{frame}");
                    d.run(1);
                }
                for _ in 0..200 {
                    assert_eq!(d.says(), "");
                    d.run(1);
                }
            }
        }
    }

    #[test]
    fn a_latched_lever_is_told_once_and_only_where_it_cannot_mean_a_turn() {
        for (kph, expected) in [(57., 40), (54., 0)] {
            let mut d = Drive::new(1, no_lane(1));
            d.road.car.v_ego = kph / 3.6;
            d.ask(2);
            let mut told = 0;
            for frame in 1..400 {
                assert_eq!(d.run(1), State::PreLaneChange);
                assert!(d.says().starts_with("lane"));
                let now = d.says().ends_with(super::TOLD);
                assert!(!now || frame >= 79, "{frame}");
                told += usize::from(now);
            }
            assert_eq!(told, expected, "{kph} km/h");
        }
    }

    #[test]
    fn a_latched_lever_that_waited_for_a_car_first_waits_four_seconds_for_the_line_too() {
        let mut d = Drive::new(1, |road, config| {
            road.car.left_blindspot = true;
            line(1, 21)(road, config);
        });
        d.ask(2);
        d.run(100);
        assert_eq!(d.says(), "", "the car");
        d.road.car.left_blindspot = false;
        let says: Vec<_> = (0..200)
            .map(|_| {
                d.run(1);
                d.says().to_owned()
            })
            .collect();
        let first = |what: &str| says.iter().position(|said| said == what);
        assert_eq!(first("line,TOLD").unwrap() - first("line").unwrap(), 79);
    }

    #[test]
    fn a_change_that_starts_or_a_new_press_ends_it() {
        let mut d = Drive::new(1, line(1, 21));
        d.ask(1);
        d.run(60);
        d.road.car.left_lane_line = 10;
        assert_eq!(d.run(1), State::Starting);
        assert_eq!(d.says(), "");

        let mut d = Drive::new(1, line(1, 21));
        d.ask(1);
        d.run(85);
        assert_eq!(d.says(), "line,TOLD");
        d.lamp(false);
        d.run(1);
        d.ask(1);
        for _ in 0..70 {
            assert_eq!(d.says(), "line", "waits anew");
            d.run(1);
        }

        let mut d = Drive::new(1, line(1, 21));
        d.ask(2);
        d.run(85);
        assert_eq!(d.says(), "line,TOLD");
        d.road.car.left_lane_line = 10;
        assert_eq!(d.run(1), State::Starting);
        assert_eq!(d.says(), "");
    }

    #[test]
    fn a_car_beside_the_route_and_a_lamp_alone_are_not_told() {
        let quiet = |mut d: Drive| {
            for _ in 0..200 {
                assert_eq!(d.says(), "");
                d.run(1);
            }
        };
        for blindspot in [true, false] {
            let mut d = Drive::new(1, |road, _| {
                road.car.left_blindspot = blindspot;
                if blindspot {
                    line(1, 21)(road, &mut Config::default());
                } else {
                    road.leads[0].status = true;
                    road.leads[0].d_rel = 3.;
                }
            });
            d.ask(1);
            assert_eq!(d.run(1), State::PreLaneChange);
            quiet(d);
        }
        // A lane is free there, but lane changes are banned: a push starts it.
        let mut d = Drive::new(1, |road, _| road.car.lane_change_banned = true);
        d.ask(1);
        assert_eq!(d.run(1), State::PreLaneChange);
        quiet(d);
        let mut d = Drive::new(2, no_lane(2));
        d.road.navigation.atc_type = "atc right".into();
        d.run(5);
        assert_eq!(d.run(1), State::PreLaneChange, "the route asks");
        quiet(d);
        // At turning speed the lever ends up in a turn or in nothing.
        let mut d = Drive::new(2, no_lane(2));
        d.road.car.v_ego = 25. / 3.6;
        d.ask(1);
        quiet(d);
    }

    #[test]
    fn over_a_solid_line_the_hand_may_still_be_asked_for_with_line_check_two() {
        for (check, lever, waiting, told) in [
            (1, 1, "line", "line,TOLD"),
            (2, 1, "", ""),
            (1, 2, "line", "line,TOLD"),
            (2, 2, "", ""),
        ] {
            let mut d = Drive::new(1, |road, config| {
                road.car.left_lane_line = 11;
                config.line_check = check;
            });
            d.ask(lever);
            d.run(60);
            assert_eq!(d.says(), waiting);
            d.run(25);
            assert_eq!(d.says(), told, "check {check}, lever {lever}");
        }
    }

    #[test]
    fn where_a_push_starts_it_no_reason_is_given() {
        let mut started = 0;
        for (kind, check, torque, banned, route) in (0..48).map(|n| {
            let kind = [21, 11][n % 2];
            (
                kind,
                n as i32 / 2 % 3,
                n as i32 / 6 % 2,
                n / 12 % 2 == 1,
                n / 24 == 1,
            )
        }) {
            for lane in [true, false] {
                let mut d = Drive::new(1, |road, config| {
                    if !lane {
                        no_lane(1)(road, config);
                    }
                    line(1, kind)(road, config);
                    config.line_check = check;
                    config.need_torque = torque;
                    road.car.lane_change_banned = banned;
                    if route {
                        road.navigation.atc_type = "fork left".into();
                    }
                });
                d.ask(2);
                if d.run(100) != State::PreLaneChange {
                    continue;
                }
                let says = d.says().to_owned();
                d.road.car.steering_pressed = true;
                d.road.car.steering_torque = 300.;
                let starts = d.run(1) == State::Starting;
                started += usize::from(starts);
                assert_eq!(
                    starts,
                    says.is_empty(),
                    "line {kind}, check {check}, torque {torque}, banned {banned}, route {route}, lane {lane}: {says}"
                );
            }
        }
        assert!(started > 0);
    }

    #[test]
    fn a_new_wait_of_the_route_ends_the_old_notice() {
        let mut d = Drive::new(2, no_lane(2));
        d.ask(1);
        d.run(85);
        assert_eq!(d.says(), "lane,TOLD");
        d.lamp(false);
        d.run(3);
        assert_eq!(d.says(), "lane,TOLD");
        d.road.navigation.atc_type = "fork left".into();
        while d.run(1) == State::Off {}
        assert_eq!(d.helper.lane_change_direction, 1);
        for _ in 0..40 {
            assert_eq!(d.says(), "", "the hand starts this one");
            assert_eq!(d.run(1), State::PreLaneChange);
        }
        d.road.car.steering_pressed = true;
        d.road.car.steering_torque = 300.;
        assert_eq!(d.run(1), State::Starting);
    }

    #[test]
    fn a_press_before_its_lamp_and_a_turn_of_the_route_end_the_old_notice() {
        let ran_out = || {
            let mut d = Drive::new(1, no_lane(1));
            d.road.car.v_ego = 45. / 3.6;
            d.ask(1);
            d.run(85);
            assert_eq!(d.says(), "lane,TOLD");
            d.lamp(false);
            d.run(1);
            d
        };
        let mut d = ran_out();
        d.road.car.stalk_counts[0] += 1;
        assert_eq!(d.run(1), State::Off, "no lamp yet");
        assert_eq!(d.says(), "");

        let mut d = ran_out();
        d.road.car.v_ego = 28. / 3.6;
        d.road.model.road_edges[0].fill(-9.);
        d.road.navigation.atc_type = "turn left".into();
        d.road.navigation.x_dist_to_turn = 15.;
        for _ in 0..10 {
            d.run(1);
            assert!(d.helper.desire == 0 || d.says().is_empty());
        }
        assert_eq!(
            (d.helper.desire, d.helper.lane_change_state),
            (1, State::Off)
        );
    }

    #[test]
    fn a_cancel_or_the_end_of_steering_ends_the_old_notice() {
        for ends in [
            |road: &mut Input| road.car.cancel_button_count += 1,
            |road: &mut Input| road.lateral_active = false,
        ] {
            // Before, on and after the frame in which the request runs out.
            for after in [0, 1, 10] {
                let mut d = Drive::new(1, no_lane(1));
                d.ask(1);
                d.run(80);
                assert_eq!(d.says(), "lane");
                d.run(after);
                assert_eq!(d.says().ends_with(super::TOLD), after > 0);
                ends(&mut d.road);
                for _ in 0..60 {
                    d.run(1);
                    assert_eq!(d.says(), "", "{after}");
                }
            }
        }
    }

    #[test]
    fn a_latched_lever_tells_only_what_blocks_now() {
        // The lane opens, but in a tunnel the change waits for the hand.
        let mut d = Drive::new(1, |road, config| {
            road.car.lane_change_banned = true;
            line(1, 21)(road, config);
        });
        d.ask(2);
        d.run(85);
        assert_eq!(d.says(), "line,TOLD");
        d.road.car.left_lane_line = 10;
        for _ in 0..60 {
            assert_eq!(d.run(1), State::PreLaneChange);
            assert_eq!(d.says(), "");
        }
        // Another reason comes up while the notice is on.
        let mut d = Drive::new(1, line(1, 21));
        d.ask(2);
        d.run(85);
        assert_eq!(d.says(), "line,TOLD");
        no_lane(1)(&mut d.road, &mut Config::default());
        let mut seen = Vec::new();
        for _ in 0..60 {
            d.run(1);
            if seen.last().is_none_or(|last| last != d.says()) {
                seen.push(d.says().to_owned());
            }
        }
        assert_eq!(seen, ["line,TOLD", "lane,TOLD", "lane"]);
        // Let go, it asks for nothing more.
        let mut d = Drive::new(1, no_lane(1));
        d.ask(2);
        d.run(85);
        assert_eq!(d.says(), "lane,TOLD");
        d.lamp(false);
        d.road.car.blinker_lever = 0;
        d.road.car.turn_signal_driver_direction = 0;
        d.run(1);
        assert_eq!(d.says(), "");
    }
}
