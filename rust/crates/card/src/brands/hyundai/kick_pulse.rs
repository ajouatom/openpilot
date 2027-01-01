//! The CanfdBlinkerKick trigger of joongyu01/carrot-wip-dev: port of
//! `carcontroller.kick_pulse` (28bd7604e). It starts a lamp pulse toward one
//! side (3 left, 4 right) with the lamp off, in D, outside a tunnel or a
//! roundabout:
//!
//! - the driver crossing a lane line, not across a yellow line and not during
//!   a model lane change. The owner's IONIQ 5 PE knows by `over_line`, and its
//!   lamp stays on until the car is in the middle of the new lane or the driver
//!   thinks better of it; its cruise and steering went on through 3.9 s of our
//!   signal in a row (12-20, 66 km/h). Every other car keeps the rule of
//!   `lane_crossing` and two flashes: a Niro and a Sorento HEV turned cruise
//!   and FCA off after 0.5 s (`kick.rs`);
//! - `CanfdBlinkerKickModelMode` other than 1: modelV2 laneChangeState rising
//!   to laneChangeStarting, only when that side's indicatorIsolationMask bit
//!   rides in the same modelV2. Mode 0 holds the lamp through the change,
//!   modes 2/3/4 run a fixed 3/5/7 flashes;
//! - a Bluetooth remote blinker press: one stock one-touch in any gear;
//! - a navigation left/right turn (`nav_turn`, my branch's 3e3cf45e0; also
//!   switched by `CanfdBlinkerKickModelMode`): held from its announcement until
//!   the turn is done, whatever the flash count. It lights only once that
//!   side's indicatorIsolationMask bit is there: desire owns the lamp for the
//!   whole turn, so it never reads back as the driver's blinker. The lever,
//!   leaving D, CANCEL or a request to the other side ends it for this turn.
use super::blink_hold::BlinkHold;
use super::lane_crossing::{LaneCrossing, Model};
use openpilot_control_policy::over_line::{GONE, LAMP, REACH};

/// One control frame (100 Hz).
const DT: f64 = 0.01;
/// About two flashes: the least the driver's own crossing gets.
pub const PULSE_FRAMES: u32 = 100;
/// The driver's crossing never holds its lamp longer (130 recorded changes:
/// 2.5 s of lamp in the middle, 6.3 s at most).
pub const CROSSING_HOLD_MAX_FRAMES: u32 = 800;
/// Mode 0 holds its pulse through the change: renewed by this gap every
/// frame it still holds, never past the maximum.
pub const MODEL_HOLD_GAP_FRAMES: u32 = 20;
pub const MODEL_HOLD_MAX_FRAMES: u32 = 1000;
/// No kick across a yellow line: the camera colour drops to 0 while the line
/// is crossed, so a yellow seen on that side in the last 2 s counts.
const YELLOW_HOLD_FRAMES: u32 = 200;
/// Modes 2/3/4: one stock flash cycle (0.7 s) per flash.
pub const MODEL_FLASH_FRAMES: u32 = 70;
/// A remote press is one stock one-touch.
pub const REMOTE_FLASHES: u32 = 3;

/// modelV2.meta.laneChangeState.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    Off,
    Pre,
    Starting,
    Finishing,
}

/// What the trigger reads from a fresh modelV2.
pub struct ModelView<'a> {
    pub lines: Model<'a>,
    pub phase: Phase,
    /// laneChangeDirection as the `boundary_indicator.own()` bit: 1 left,
    /// 2 right, 0 none.
    pub bit: u8,
    pub isolation_mask: u8,
    /// `y[0]` of the left and the right lane line, when both have points.
    pub hold_lines: Option<[f64; 2]>,
}

/// `over_line` for the last model frame, and the colours it kept: the left line first.
#[derive(Clone, Copy)]
pub struct Score {
    pub over: [f64; 2],
    pub colour: [i32; 2],
}

pub struct Input<'a> {
    pub frame: u32,
    /// `CanfdBlinkerKick`.
    pub enabled: bool,
    /// `CanfdBlinkerKickModelMode`: 0 hold, 1 off, 2/3/4 = 3/5/7 flashes.
    pub model_mode: i32,
    /// Classic CAN (CGW1): the counted flashes also apply to the driver's
    /// crossing, because carState never reads the forged lamp back there.
    pub cgw: bool,
    /// On the car that has it, in place of `lane_crossing`.
    pub score: Option<Score>,
    pub gear_drive: bool,
    /// One CANCEL tap: the lamps openpilot starts wait. With `score` the
    /// driver's own crossing still gets its lamp.
    pub auto_paused: bool,
    /// The model may not initiate a new lamp during a cruise CANCEL latch.
    pub cancel_latch: bool,
    /// carState.blinkerLever: the driver works the lever.
    pub lever: bool,
    pub trailer: bool,
    /// Either lamp is on.
    pub lamp: bool,
    /// carState.naviTunnel or naviRoundabout.
    pub tunnel: bool,
    /// carState.leftLaneLine and rightLaneLine: tens digit 2 is yellow.
    pub lane_colors: [i32; 2],
    pub torque: f64,
    /// The car's steeringPressed threshold.
    pub torque_min: f64,
    /// `None`: no fresh modelV2, which is not a transition.
    pub model: Option<ModelView<'a>>,
    /// A remote blinker press on this frame: 3 left, 4 right.
    pub remote: u8,
    /// The navigation turn under way: 3 left, 4 right, 0 none.
    pub nav: u8,
}

/// The lane-crossing observer, replaceable in tests.
pub trait Crossing {
    fn update(
        &mut self,
        model: Option<&Model<'_>>,
        t: f64,
        allowed: bool,
        torque: Option<f64>,
        torque_min: f64,
    ) -> u8;
}

impl Crossing for LaneCrossing {
    fn update(
        &mut self,
        model: Option<&Model<'_>>,
        t: f64,
        allowed: bool,
        torque: Option<f64>,
        torque_min: f64,
    ) -> u8 {
        LaneCrossing::update(self, model, t, allowed, torque, torque_min)
    }
}

/// Follows the driver's own crossing in the lane lines of modelV2 (20 Hz).
struct CrossingHold {
    frame_id: u32,
    /// The closest the crossed line came, + = still on its own side.
    nearest: f64,
    /// The model gave the crossed line its new name: the car is across.
    crossed: bool,
    /// Model frames in a row the driver was giving it up / in the middle.
    back: u8,
    middle: u8,
}

impl CrossingHold {
    /// Away from the line again by this much: the driver changed their mind.
    const BACK_M: f64 = 0.3;
    /// Both lines at least this far (0.42 of a lane under 2.4 m): the middle
    /// of the new lane.
    const MIDDLE_M: f64 = 1.;
    /// 0.4 s: the model takes up to 0.35 s to rename the lines, which looks
    /// like moving back until it is done.
    const FRAMES: u8 = 8;

    fn new(frame_id: u32) -> Self {
        Self {
            frame_id,
            nearest: f64::INFINITY,
            crossed: false,
            back: 0,
            middle: 0,
        }
    }

    /// False once the change is over: in the new lane, or back in the old one.
    /// `over`: how sure it still is.
    fn update(&mut self, side: u8, [left, right]: [f64; 2], over: f64) -> bool {
        let (near, far) = if side == 3 {
            (-left, right)
        } else {
            (right, -left)
        };
        let count = |run: u8, on: bool| if on { run + 1 } else { 0 };
        self.nearest = self.nearest.min(near);
        self.crossed |= self.nearest < 1. && near - self.nearest > 1.5;
        if self.crossed {
            let width = near + far;
            let middle =
                near.min(far) >= Self::MIDDLE_M.min(0.42 * width) && (2.0..4.8).contains(&width);
            self.middle = count(self.middle, middle);
        } else {
            let gone = over < GONE && near < REACH;
            self.back = count(self.back, gone || near - self.nearest > Self::BACK_M);
        }
        self.middle < Self::FRAMES && self.back < Self::FRAMES
    }
}

pub struct KickPulse<C = LaneCrossing> {
    crossing: C,
    /// While the running pulse still follows the driver's own crossing.
    crossing_hold: Option<CrossingHold>,
    yellow_until: [u32; 2],
    lane_change_prev: Phase,
    /// 3 left, 4 right; 0 before the first pulse.
    pub side: u8,
    pub start: u32,
    pub end: u32,
    /// The running pulse is the driver's crossing on the car with the score.
    own: bool,
    /// The side whose crossing ran to its maximum: no new one before the score has let go of
    /// that line. 0 none.
    worn: u8,
    /// The running pulse came from the model trigger.
    pub model_pulse: bool,
    model_hold: BlinkHold,
    /// The running pulse is a remote press: any gear, no `CanfdBlinkerKick`.
    pub remote_pulse: bool,
    nav: Nav,
}

/// The navigation turn seen last, and what became of its lamp.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Nav {
    #[default]
    None,
    /// Announced, its lamp not owned yet.
    Wait(u8),
    Lit(u8),
    /// The driver or another request took over: dark until the turn is over.
    Done(u8),
}

impl<C: Crossing + Default> Default for KickPulse<C> {
    fn default() -> Self {
        Self {
            crossing: C::default(),
            crossing_hold: None,
            yellow_until: [0; 2],
            lane_change_prev: Phase::Off,
            side: 0,
            start: 0,
            end: 0,
            own: false,
            worn: 0,
            model_pulse: false,
            model_hold: BlinkHold::default(),
            remote_pulse: false,
            nav: Nav::None,
        }
    }
}

impl<C: Crossing> KickPulse<C> {
    /// True while a pulse runs.
    pub fn update(&mut self, input: &Input<'_>) -> bool {
        let frame = input.frame;
        let model_kick = input.model_mode != 1;
        let flashes: u32 = match input.model_mode {
            2 => 3,
            3 => 5,
            4 => 7,
            _ => 0,
        };
        let drive = input.gear_drive && !input.lever && !input.trailer;
        let changing = input
            .model
            .as_ref()
            .is_some_and(|model| matches!(model.phase, Phase::Starting | Phase::Finishing));
        // `lane_crossing` is wrong too often to pass a pause.
        let paused = input.auto_paused && input.score.is_none();
        let allowed = input.enabled
            && drive
            && !paused
            && !input.lamp
            && !input.tunnel
            && !changing
            && !matches!(self.nav, Nav::Lit(_));
        if let Some(score) = input.score.filter(|_| self.worn != 0) {
            if score.over[usize::from(self.worn - 3)] < GONE {
                self.worn = 0;
            }
        }
        let mut side = match &input.score {
            // A pulse that runs is renewed below, not started again.
            Some(score) => (0..2)
                .filter(|_| allowed && frame >= self.end)
                .find(|&line| score.over[line] > LAMP && score.colour[line].div_euclid(10) != 2)
                .map(|line| line as u8 + 3)
                .filter(|&side| side != self.worn)
                .unwrap_or(0),
            None => self.crossing.update(
                input.model.as_ref().map(|model| &model.lines),
                f64::from(frame) * DT,
                allowed,
                Some(input.torque),
                input.torque_min,
            ),
        };
        for (line, colour) in input.lane_colors.iter().enumerate() {
            if colour.div_euclid(10) == 2 {
                self.yellow_until[line] = frame + YELLOW_HOLD_FRAMES;
            }
        }
        // The score has the colour from before the car was on the line.
        let guarded = input.score.is_none();
        if side != 0 && guarded && frame < self.yellow_until[usize::from(side - 3)] {
            side = 0;
        }
        let mut model = false;
        if let Some(view) = &input.model {
            let previous = self.lane_change_prev;
            // No yellow-line guard: the model already decided to change lanes.
            model = view.phase == Phase::Starting
                && previous != view.phase
                && view.bit != 0
                && input.enabled
                && model_kick
                && !input.cancel_latch
                && !input.auto_paused
                && drive
                && !input.lamp
                && !input.tunnel
                && view.isolation_mask & view.bit != 0;
            self.lane_change_prev = view.phase;
            if model {
                side = view.bit + 2;
            } else if flashes != 0 && previous == Phase::Finishing && view.phase != previous {
                // Completed: the counted flashes run out like a stock one-touch.
                self.model_pulse = false;
            } else if view.phase == Phase::Off && self.model_pulse && frame < self.end {
                // The change was cancelled: so is its lamp.
                self.end = frame;
            } else if self.model_pulse
                && flashes == 0
                && changing
                && frame < self.end
                && frame - self.start < MODEL_HOLD_MAX_FRAMES
                && self
                    .model_hold
                    .update(u16::from(self.side), view.hold_lines, 0)
                    != 0
            {
                self.end = self.end.max(frame + MODEL_HOLD_GAP_FRAMES);
            }
        }
        // A remote press is the driver's own request, like a lever tap.
        if input.remote != 0 {
            side = input.remote;
        }
        let nav = if input.enabled && model_kick && !input.cgw {
            input.nav
        } else {
            0
        };
        self.nav = match self.nav {
            _ if nav == 0 => Nav::None,
            Nav::Wait(seen) | Nav::Lit(seen) | Nav::Done(seen) if seen == nav => self.nav,
            _ => Nav::Wait(nav),
        };
        if nav != 0 && (!drive || input.auto_paused || side != 0 && side != nav) {
            self.nav = Nav::Done(nav);
        } else if self.nav == Nav::Wait(nav)
            && nav != 0
            && !input.tunnel
            && input
                .model
                .as_ref()
                .is_some_and(|view| view.isolation_mask & (nav - 2) != 0)
        {
            self.nav = Nav::Lit(nav);
            self.side = nav;
            self.start = frame;
        }
        if let Nav::Lit(_) = self.nav {
            // A lane change or a remote press the same way is part of this
            // turn: it must not shorten the hold.
            side = 0;
            self.end = frame + MODEL_HOLD_GAP_FRAMES;
            self.model_pulse = false;
            self.remote_pulse = false;
            self.own = false;
            self.crossing_hold = None;
        }
        if side != 0 {
            let length = if input.remote != 0 {
                REMOTE_FLASHES * MODEL_FLASH_FRAMES
            } else if flashes != 0 && (model || input.cgw) {
                flashes * MODEL_FLASH_FRAMES
            } else {
                PULSE_FRAMES
            };
            self.side = side;
            self.start = frame;
            self.end = frame + length;
            self.model_pulse = model;
            self.model_hold = BlinkHold::default();
            self.remote_pulse = input.remote != 0;
            self.own = input.score.is_some() && !model && input.remote == 0;
            self.crossing_hold = input
                .model
                .as_ref()
                .filter(|_| self.own)
                .map(|view| CrossingHold::new(view.lines.frame_id));
        } else {
            self.hold_crossing(input, changing);
        }
        if (!drive || input.auto_paused && !self.own) && !self.remote_pulse {
            self.end = self.end.min(frame);
            self.model_pulse = false;
        }
        if frame >= self.end {
            self.remote_pulse = false;
        }
        frame < self.end
    }

    /// Renews the driver's crossing pulse on every new model frame until the
    /// change is over. No new frame or no lines: it runs out in 0.2 s.
    fn hold_crossing(&mut self, input: &Input<'_>, changing: bool) {
        let (Some(hold), Some(view), Some(score)) =
            (&mut self.crossing_hold, &input.model, &input.score)
        else {
            return;
        };
        let frame = input.frame;
        let other_change = changing && view.bit + 2 != self.side;
        let worn = frame - self.start >= CROSSING_HOLD_MAX_FRAMES;
        if worn {
            self.worn = self.side;
        }
        if frame >= self.end || worn || other_change {
            self.crossing_hold = None;
            return;
        }
        let Some(lines) = view.hold_lines.filter(|y| y.iter().all(|y| y.is_finite())) else {
            return;
        };
        if view.lines.frame_id == hold.frame_id {
            return;
        }
        hold.frame_id = view.lines.frame_id;
        // `changing` here is openpilot going on the same way: its lamp too, unless paused.
        let over = score.over[usize::from(self.side - 3)];
        if hold.update(self.side, lines, over) || changing && !input.auto_paused {
            self.end = self.end.max(frame + MODEL_HOLD_GAP_FRAMES);
        } else {
            self.crossing_hold = None;
        }
    }

    /// The APRK handshake ate the start of the pulse: run its full length
    /// again from `frame`.
    pub fn restart(&mut self, frame: u32) {
        let length = if self.own {
            PULSE_FRAMES // never the time its hold had added
        } else {
            self.end.saturating_sub(self.start)
        };
        self.start = frame;
        self.end = frame + length;
    }
}

#[cfg(test)]
mod tests {
    //! The pulse scenarios of `opendbc/car/hyundai/tests/test_aprk_blinkers.py`.
    use super::*;

    /// Reports `side` once, on the first allowed call after it is set.
    #[derive(Default)]
    struct Stub {
        side: u8,
    }
    impl Crossing for Stub {
        fn update(
            &mut self,
            _: Option<&Model<'_>>,
            _: f64,
            allowed: bool,
            _: Option<f64>,
            _: f64,
        ) -> u8 {
            if allowed {
                std::mem::take(&mut self.side)
            } else {
                0
            }
        }
    }

    #[derive(Clone, Copy)]
    struct Md {
        phase: Phase,
        bit: u8,
        mask: u8,
        hold: Option<[f64; 2]>,
    }
    const fn md(phase: Phase, bit: u8, mask: u8) -> Md {
        Md {
            phase,
            bit,
            mask,
            hold: None,
        }
    }
    const OFF: Md = md(Phase::Off, 0, 0);
    const LEFT: Md = md(Phase::Starting, 1, 1);
    const RIGHT: Md = md(Phase::Starting, 2, 2);

    /// A left change with the left (target) and right lane line at the car.
    fn lines(target: f64, other: f64) -> Md {
        Md {
            hold: Some([-target, other]),
            ..LEFT
        }
    }

    #[derive(Clone, Copy)]
    struct Car {
        enabled: bool,
        model_mode: i32,
        drive: bool,
        paused: bool,
        cancel: bool,
        lamp: bool,
        tunnel: bool,
        colours: [i32; 2],
        md: Option<Md>,
        cgw: bool,
        lever: bool,
        /// The car with `over_line`: how sure of the line that is crossed, after it began.
        score: Option<f64>,
    }
    const CAR: Car = Car {
        enabled: true,
        model_mode: 0,
        drive: true,
        paused: false,
        cancel: false,
        lamp: false,
        tunnel: false,
        colours: [10, 10],
        md: None,
        cgw: false,
        lever: false,
        score: None,
    };
    /// The owner's car.
    const OWN: Car = Car {
        score: Some(0.9),
        ..CAR
    };
    fn with(md: Md) -> Car {
        Car {
            md: Some(md),
            ..CAR
        }
    }

    fn own(hold: Option<[f64; 2]>) -> Car {
        Car {
            md: Some(Md { hold, ..OFF }),
            ..OWN
        }
    }

    #[derive(Default)]
    struct Bench {
        pulse: KickPulse<Stub>,
        frame: u32,
        /// modelV2 stopped at this frame id.
        stuck: Option<u32>,
        /// The navigation turn: 3 left, 4 right.
        nav: u8,
    }
    impl Bench {
        /// The lit side (0: no pulse) on each of `frames` frames.
        fn run(&mut self, frames: u32, car: Car, cross: u8, remote: u8) -> Vec<u8> {
            if cross != 0 {
                self.pulse.crossing.side = cross;
            }
            let mut remote = remote;
            (0..frames)
                .map(|k| {
                    let score = car.score.map(|later| Score {
                        over: [3, 4].map(|side| match (k, cross == side) {
                            (0, true) => 1.,
                            (_, _) if cross != 0 && cross != side => 0.,
                            _ => later,
                        }),
                        colour: car.colours,
                    });
                    let model = car.md.map(|m| ModelView {
                        lines: Model {
                            frame_id: self.stuck.unwrap_or(self.frame / 5), // 20 Hz
                            lines: &[],
                            probs: &[],
                            edges: &[],
                        },
                        phase: m.phase,
                        bit: m.bit,
                        isolation_mask: m.mask,
                        hold_lines: m.hold,
                    });
                    let active = self.pulse.update(&Input {
                        frame: self.frame,
                        enabled: car.enabled,
                        model_mode: car.model_mode,
                        cgw: car.cgw,
                        score,
                        gear_drive: car.drive,
                        auto_paused: car.paused,
                        cancel_latch: car.cancel,
                        lever: car.lever,
                        trailer: false,
                        lamp: car.lamp,
                        tunnel: car.tunnel,
                        lane_colors: car.colours,
                        torque: 0.,
                        torque_min: 250.,
                        model,
                        remote: std::mem::take(&mut remote),
                        nav: self.nav,
                    });
                    self.frame += 1;
                    if active {
                        self.pulse.side
                    } else {
                        0
                    }
                })
                .collect()
        }
    }

    fn lit(out: &[u8]) -> usize {
        out.iter().filter(|&&side| side != 0).count()
    }
    fn only(out: &[u8], side: u8) -> bool {
        lit(out) > 0 && out.iter().all(|&v| v == 0 || v == side)
    }
    fn dark(out: &[u8]) -> bool {
        lit(out) == 0
    }

    /// The turn to this side is announced and desire owns its lamp.
    fn turn(car: Car, side: u8) -> (Bench, Car) {
        let mut bench = Bench {
            nav: side,
            ..Bench::default()
        };
        let car = Car {
            md: Some(md(Phase::Off, 0, side - 2)),
            ..car
        };
        assert!(bench.run(20, car, 0, 0).iter().all(|&v| v == side));
        (bench, car)
    }

    #[test]
    fn a_navigation_turn_is_held_until_card_ends_it() {
        for car in [CAR, OWN] {
            for side in [3, 4] {
                let mut bench = Bench {
                    nav: side,
                    ..Bench::default()
                };
                // the lamp could read back as the driver's until desire owns it
                assert!(dark(&bench.run(
                    100,
                    Car {
                        md: Some(OFF),
                        ..car
                    },
                    0,
                    0
                )));
                let (mut bench, car) = turn(car, side);
                // a minute of red light; a lane line in the junction does not touch it
                let out = bench.run(6000, Car { lamp: true, ..car }, 7 - side, 0);
                assert!(out.iter().all(|&v| v == side));
                bench.nav = 0;
                let car = Car {
                    score: car.score.map(|_| 0.),
                    lamp: true,
                    ..car
                };
                assert!(lit(&bench.run(200, car, 0, 0)) < MODEL_HOLD_GAP_FRAMES as usize);
            }
        }
    }

    #[test]
    fn a_navigation_turn_yields_to_the_driver_and_stays_dark() {
        let stops: [fn(Car) -> Car; 3] = [
            |car| Car { lever: true, ..car },
            |car| Car {
                drive: false,
                ..car
            },
            |car| Car {
                paused: true,
                ..car
            },
        ];
        for stop in stops {
            let (mut bench, car) = turn(CAR, 4);
            assert!(dark(&bench.run(2, stop(car), 0, 0)));
            assert!(dark(&bench.run(300, car, 0, 0)));
            bench.nav = 0; // that turn is over: the next one lights
            assert!(dark(&bench.run(5, car, 0, 0)));
            bench.nav = 3;
            let left = Car {
                md: Some(md(Phase::Off, 0, 1)),
                ..car
            };
            assert!(bench.run(50, left, 0, 0).iter().all(|&v| v == 3));
        }
    }

    #[test]
    fn a_navigation_turn_keeps_its_lamp_through_its_own_lane_change() {
        let (mut bench, car) = turn(CAR, 4);
        for phase in [Phase::Starting, Phase::Finishing, Phase::Off] {
            let change = Car {
                md: Some(md(phase, 2, 2)),
                ..car
            };
            assert!(bench.run(300, change, 0, 0).iter().all(|&v| v == 4));
        }
        // a remote press to the other side takes the lamp, for good
        let flashes = (REMOTE_FLASHES * MODEL_FLASH_FRAMES) as usize;
        let out = bench.run(400, car, 0, 3);
        assert!(only(&out, 3) && lit(&out) == flashes);
        assert!(dark(&bench.run(300, car, 0, 0)));
    }

    #[test]
    fn a_navigation_turn_has_the_switches_of_every_other_kick() {
        let owned = with(md(Phase::Off, 0, 2));
        for car in [
            Car {
                enabled: false,
                ..owned
            },
            Car {
                model_mode: 1,
                ..owned
            },
            Car { cgw: true, ..owned },
            Car {
                tunnel: true,
                ..owned
            },
        ] {
            let mut bench = Bench {
                nav: 4,
                ..Bench::default()
            };
            assert!(dark(&bench.run(300, car, 0, 0)));
        }
    }

    #[test]
    fn a_kick_is_short_and_follows_the_crossing_side() {
        let mut bench = Bench::default();
        let kick = bench.run(PULSE_FRAMES + 30, CAR, 4, 0);
        assert!(only(&kick, 4) && lit(&kick) == PULSE_FRAMES as usize);
        assert!(dark(&bench.run(300, CAR, 0, 0)));
        assert!(only(&bench.run(30, CAR, 3, 0), 3));
    }

    /// Lit frames after a left (3) or right (4) crossing kick, then one
    /// `(near, far, model frames)` line position after the other.
    fn crossing(side: u8, track: &[(f64, f64, u32)]) -> (Bench, u32) {
        let mut bench = Bench::default();
        let mut on = 0;
        let mut kick = side;
        for &(near, far, frames) in track {
            let hold = if side == 3 {
                [-near, far]
            } else {
                [-far, near]
            };
            let car = Car {
                md: Some(Md {
                    hold: Some(hold),
                    ..OFF
                }),
                ..OWN
            };
            let out = bench.run(frames * 5, car, std::mem::take(&mut kick), 0);
            assert!(out.iter().all(|&v| v == 0 || v == side));
            on += lit(&out) as u32;
        }
        (bench, on)
    }
    const RUN_OUT: u32 = MODEL_HOLD_GAP_FRAMES + 5;

    #[test]
    fn a_crossing_keeps_its_lamp_until_the_middle_of_the_new_lane() {
        for side in [3, 4] {
            // to the line in 1 s, over it in .5 s (the model still calls it the
            // near one), renamed over .3 s, then 1.5 s to the middle
            let track = [
                (0.8, 2.4, 10),
                (0.3, 2.9, 10),
                (-0.2, 3.4, 10),
                (0.9, 2.3, 3),
                (1.4, 1.8, 3),
                (2.9, 0.3, 10),
                (2.5, 0.7, 20),
                (1.8, 1.4, 40),
            ];
            let across: u32 = track[..7].iter().map(|x| x.2 * 5).sum();
            let (bench, on) = crossing(side, &track);
            // 8 frames in the middle, then the gap
            assert!((across + 40..=across + 40 + RUN_OUT).contains(&on), "{on}");
            assert!(bench.pulse.crossing_hold.is_none());
        }
    }

    #[test]
    fn a_crossing_into_a_narrow_lane_ends_too() {
        // city lanes the model sees 2.1 m wide: nothing is 1 m from both lines
        let track = [(0.8, 1.3, 10), (0.1, 2., 10), (1.9, 0.2, 10), (1.1, 1., 60)];
        let (_, on) = crossing(3, &track);
        assert!((150 + 40..=150 + 40 + RUN_OUT).contains(&on), "{on}");
    }

    #[test]
    fn a_crossing_that_moves_back_goes_dark() {
        // back in the lane 1 s after the kick: 8 frames, then the gap
        let (_, on) = crossing(3, &[(0.8, 2.4, 10), (0.6, 2.6, 15), (1.0, 2.2, 60)]);
        assert!((125 + 40..=125 + 40 + RUN_OUT).contains(&on), "{on}");
        // back at once: never shorter than the two flashes
        let (_, on) = crossing(4, &[(0.8, 2.4, 2), (1.2, 2.0, 60)]);
        assert_eq!(on, PULSE_FRAMES);
    }

    #[test]
    fn a_crossing_hold_has_a_ceiling() {
        // riding on the line for good
        let (_, on) = crossing(3, &[(0.4, 2.8, 400)]);
        assert!(
            (CROSSING_HOLD_MAX_FRAMES..=CROSSING_HOLD_MAX_FRAMES + RUN_OUT).contains(&on),
            "{on}"
        );
        // Nor does it start again as long as the score stays on that line.
        let sure = Car {
            score: Some(0.99),
            ..own(Some([-0.4, 2.8]))
        };
        let mut bench = Bench::default();
        let on = lit(&bench.run(3000, sure, 3, 0)) as u32;
        assert!(on <= CROSSING_HOLD_MAX_FRAMES + RUN_OUT, "{on}");
        let let_go = Car {
            score: Some(0.1),
            ..sure
        };
        assert!(dark(&bench.run(5, let_go, 0, 0)));
        assert!(only(&bench.run(50, sure, 3, 0), 3));
    }

    #[test]
    fn a_crossing_hold_ends_without_fresh_lines() {
        let on_line = own(Some([-0.4, 2.8]));
        let nan = own(Some([f64::NAN, 2.8]));
        for (name, gone) in [("no model", OWN), ("no lines", own(None)), ("NaN", nan)] {
            let mut bench = Bench::default();
            assert_eq!(lit(&bench.run(200, on_line, 3, 0)), 200, "{name}");
            assert!(lit(&bench.run(100, gone, 0, 0)) as u32 <= RUN_OUT, "{name}");
        }
        // the same modelV2 over and over
        let mut bench = Bench::default();
        bench.run(200, on_line, 3, 0);
        bench.stuck = Some(199 / 5);
        assert!(lit(&bench.run(100, on_line, 0, 0)) as u32 <= RUN_OUT);
    }

    #[test]
    fn a_crossing_hold_gives_way_to_the_driver_and_to_another_change() {
        let on_line = own(Some([-0.4, 2.8]));
        // the lever, out of D: both drop `drive`
        let stops = [
            Car {
                lever: true,
                ..on_line
            },
            Car {
                drive: false,
                ..on_line
            },
        ];
        for stop in stops {
            let mut bench = Bench::default();
            bench.run(200, on_line, 3, 0);
            assert!(dark(&bench.run(50, stop, 0, 0)));
            assert!(dark(&bench.run(50, on_line, 0, 0)));
        }
        // openpilot changes the other way: the lamp runs out; the same way: held
        for (change, held) in [(RIGHT, false), (LEFT, true)] {
            let mut bench = Bench::default();
            let car = Car {
                lamp: true,
                ..on_line
            };
            bench.run(1, on_line, 3, 0);
            bench.run(199, car, 0, 0);
            let changing = Car {
                md: Some(Md {
                    hold: Some([-0.4, 2.8]),
                    ..change
                }),
                ..car
            };
            let on = lit(&bench.run(100, changing, 0, 0)) as u32;
            assert!(if held { on == 100 } else { on <= RUN_OUT }, "{on}");
        }
    }

    #[test]
    fn the_score_starts_the_lamp_and_puts_it_out_when_the_driver_gives_up() {
        let on_line = own(Some([-0.7, 2.5]));
        let mut bench = Bench::default();
        assert!(dark(&bench.run(100, on_line, 0, 0)), "0.9 is not enough");
        // Certain, then given up beside the line without moving back: 8 model frames.
        assert_eq!(lit(&bench.run(150, on_line, 3, 0)), 150);
        let given_up = Car {
            score: Some(0.1),
            ..on_line
        };
        let on = lit(&bench.run(300, given_up, 0, 0)) as u32;
        assert!((35..=40 + RUN_OUT).contains(&on), "{on}");
        // Not across a yellow line, nor beside the lamp that is on.
        let yellow = Car {
            colours: [21, 10],
            ..on_line
        };
        assert!(dark(&bench.run(50, yellow, 3, 0)));
        let lamp = Car {
            lamp: true,
            ..on_line
        };
        assert!(dark(&bench.run(50, lamp, 3, 0)));
        // The camera's yellow of the next line does not count.
        bench.run(1, yellow, 0, 0);
        assert!(only(&bench.run(50, on_line, 4, 0), 4));
    }

    #[test]
    fn another_car_keeps_its_two_flashes() {
        let on_line = with(Md {
            hold: Some([-0.4, 2.8]),
            ..OFF
        });
        let out = Bench::default().run(400, on_line, 3, 0);
        assert_eq!(lit(&out) as u32, PULSE_FRAMES);
    }

    #[test]
    fn classic_can_and_a_remote_press_keep_their_length() {
        let classic = Car {
            cgw: true,
            ..with(Md {
                hold: Some([-0.4, 2.8]),
                ..OFF
            })
        };
        let out = Bench::default().run(300, classic, 3, 0);
        assert_eq!(lit(&out) as u32, PULSE_FRAMES);
        let remote = Car {
            cgw: false,
            score: OWN.score,
            ..classic
        };
        let out = Bench::default().run(400, remote, 0, 3);
        assert_eq!(lit(&out) as u32, REMOTE_FLASHES * MODEL_FLASH_FRAMES);
    }

    #[test]
    fn no_kick_while_the_lamp_is_on_or_the_setting_is_off() {
        let lamp = Car { lamp: true, ..CAR };
        assert!(dark(&Bench::default().run(100, lamp, 3, 0)));
        let off = Car {
            enabled: false,
            ..CAR
        };
        assert!(dark(&Bench::default().run(100, off, 3, 0)));
        // parked: a crossing never kicks
        let parked = Car {
            drive: false,
            ..CAR
        };
        assert!(dark(&Bench::default().run(50, parked, 3, 0)));
    }

    #[test]
    fn no_kick_in_a_tunnel_until_out_of_it() {
        let mut bench = Bench::default();
        let tunnel = Car {
            tunnel: true,
            ..CAR
        };
        assert!(dark(&bench.run(50, tunnel, 3, 0)));
        assert!(only(&bench.run(50, CAR, 0, 0), 3));
    }

    #[test]
    fn no_kick_across_a_yellow_line() {
        let mut bench = Bench::default();
        let yellow = Car {
            colours: [20, 10],
            ..CAR
        };
        let none = Car {
            colours: [0, 10],
            ..CAR
        };
        bench.run(50, yellow, 0, 0);
        // yellow 0.5 s ago: no kick, the crossing is consumed
        assert!(dark(&bench.run(50, none, 3, 0)));
        // the white right line still kicks
        assert!(only(&bench.run(50, yellow, 4, 0), 4));
        bench.run(300, none, 0, 0);
        // yellow over 2 s ago
        assert!(only(&bench.run(50, none, 3, 0), 3));
    }

    #[test]
    fn a_model_lane_change_start_kicks_with_the_mask() {
        for (start, side) in [(LEFT, 3), (RIGHT, 4)] {
            let mut bench = Bench::default();
            assert!(dark(&bench.run(50, with(OFF), 0, 0)));
            // the model decided: no yellow-line guard
            let yellow = Car {
                colours: [20, 10],
                ..with(start)
            };
            assert!(only(&bench.run(30, yellow, 0, 0), side));
            // held through Starting and Finishing, off with the change
            let held = bench.run(200, with(start), 0, 0);
            assert!(only(&held, side) && lit(&held) == 200);
            let finishing = md(Phase::Finishing, start.bit, start.mask);
            let held = bench.run(100, with(finishing), 0, 0);
            assert!(only(&held, side) && lit(&held) == 100);
            assert!(dark(&bench.run(101, with(OFF), 0, 0)));
        }
    }

    #[test]
    fn a_model_kick_is_released_once_the_car_is_across() {
        let mut bench = Bench::default();
        bench.run(10, with(OFF), 0, 0);
        // past the 1 s minimum: still held
        assert_eq!(lit(&bench.run(150, with(lines(1.8, 1.8)), 0, 0)), 150);
        // at the line
        assert_eq!(lit(&bench.run(10, with(lines(0.5, 3.1)), 0, 0)), 10);
        // relabelled: across, not 60 % in yet
        assert_eq!(lit(&bench.run(10, with(lines(3.5, 0.3)), 0, 0)), 10);
        // 60 % in: released, the gap runs out
        let tail = lit(&bench.run(40, with(lines(3.3, 0.5)), 0, 0));
        assert!(0 < tail && tail <= MODEL_HOLD_GAP_FRAMES as usize + 1);
        // Starting goes on: no new kick, no new hold
        assert!(dark(&bench.run(100, with(lines(3.3, 0.5)), 0, 0)));
    }

    #[test]
    fn a_model_kick_hold_has_a_ceiling() {
        let mut bench = Bench::default();
        bench.run(10, with(OFF), 0, 0);
        let n = lit(&bench.run(MODEL_HOLD_MAX_FRAMES + 200, with(LEFT), 0, 0)) as u32;
        assert!(
            MODEL_HOLD_MAX_FRAMES - 60 < n && n <= MODEL_HOLD_MAX_FRAMES + MODEL_HOLD_GAP_FRAMES
        );
    }

    #[test]
    fn counted_flashes_outlast_a_completed_change() {
        for (mode, flashes) in [(2, 3), (3, 5), (4, 7)] {
            let counted = |m: Md| Car {
                model_mode: mode,
                ..with(m)
            };
            let mut bench = Bench::default();
            bench.run(10, counted(OFF), 0, 0);
            let finishing = md(Phase::Finishing, 1, 1);
            let mut out = bench.run(50, counted(LEFT), 0, 0);
            out.extend(bench.run(50, counted(finishing), 0, 0));
            assert_eq!(
                bench.pulse.end - bench.pulse.start,
                flashes * MODEL_FLASH_FRAMES
            );
            // the change is over, the flashes are not
            let left = bench.pulse.end - bench.frame;
            out.extend(bench.run(left, counted(OFF), 0, 0));
            assert_eq!(lit(&out) as u32, flashes * MODEL_FLASH_FRAMES);
            assert!(only(&out, 3) && !bench.pulse.model_pulse);
            assert!(dark(&bench.run(50, counted(OFF), 0, 0)));
        }
    }

    #[test]
    fn counted_flashes_outlast_a_change_that_queues_the_next() {
        // a queued next change leaves Finishing through preLaneChange, not off
        let counted = |m: Md| Car {
            model_mode: 4,
            ..with(m)
        };
        let mut bench = Bench::default();
        bench.run(10, counted(OFF), 0, 0);
        bench.run(50, counted(LEFT), 0, 0);
        bench.run(50, counted(md(Phase::Finishing, 1, 1)), 0, 0);
        let mut out = bench.run(20, counted(md(Phase::Pre, 1, 1)), 0, 0);
        out.extend(bench.run(20, counted(OFF), 0, 0));
        assert!(lit(&out) == 40 && !bench.pulse.model_pulse);
    }

    #[test]
    fn a_model_kick_is_cut_when_the_change_is_cancelled() {
        for mode in [0, 4] {
            let car = |m: Md| Car {
                model_mode: mode,
                ..with(m)
            };
            let mut bench = Bench::default();
            bench.run(10, car(OFF), 0, 0);
            assert!(only(&bench.run(30, car(LEFT), 0, 0), 3));
            // Starting -> off: cancelled, not completed
            assert!(dark(&bench.run(51, car(OFF), 0, 0)));
        }
        // a cut never ends the driver's own crossing kick
        let mut bench = Bench::default();
        bench.run(10, with(OFF), 4, 0);
        assert!(!bench.pulse.model_pulse && only(&bench.run(30, with(OFF), 0, 0), 4));
    }

    #[test]
    fn cruise_cancel_blocks_model_starts_but_lamp_pause_controls_crossing() {
        let mut bench = Bench::default();
        assert!(only(
            &bench.run(
                1,
                Car {
                    cancel: true,
                    ..with(OFF)
                },
                3,
                0
            ),
            3
        ));
        assert!(dark(&bench.run(
            1,
            Car {
                paused: true,
                ..with(OFF)
            },
            0,
            0
        )));
        assert!(dark(&bench.run(
            1,
            Car {
                paused: true,
                ..with(LEFT)
            },
            0,
            0
        )));
        assert!(only(
            &bench.run(
                1,
                Car {
                    paused: true,
                    ..with(OFF)
                },
                0,
                4
            ),
            4
        ));
    }

    /// One CANCEL tap paused the lamp of two changes by hand at 65 km/h (7e, 12-29).
    #[test]
    fn a_pause_keeps_the_lamp_of_a_crossing_by_hand_and_no_other() {
        let paused = |car| Car {
            paused: true,
            ..car
        };
        let own = own(Some([-0.4, 2.8]));
        // started in the pause, and the pause coming while it is lit
        assert_eq!(lit(&Bench::default().run(200, paused(own), 3, 0)), 200);
        let mut bench = Bench::default();
        bench.run(50, own, 3, 0);
        assert_eq!(lit(&bench.run(50, paused(own), 0, 0)), 50);
        // openpilot going on the same way neither takes it over nor keeps it
        let going_on = Car {
            md: Some(lines(0.4, 2.8)),
            ..OWN
        };
        let mut bench = Bench::default();
        bench.run(10, paused(own), 3, 0);
        assert_eq!(lit(&bench.run(50, paused(going_on), 0, 0)), 50);
        let given_up = Car {
            md: Some(lines(1.2, 2.)),
            lamp: true,
            ..OWN
        };
        let mut bench = Bench::default();
        bench.run(100, own, 3, 0);
        assert_eq!(lit(&bench.run(100, given_up, 0, 0)), 100);
        assert!(lit(&bench.run(100, paused(given_up), 0, 0)) as u32 <= RUN_OUT);
        // a change openpilot makes: not started, and cut
        let model = Car {
            md: Some(LEFT),
            ..OWN
        };
        assert!(dark(&Bench::default().run(50, paused(model), 0, 0)));
        let mut bench = Bench::default();
        assert!(only(&bench.run(50, model, 0, 0), 3));
        assert!(dark(&bench.run(50, paused(model), 0, 0)));
        // the cars without the score
        assert!(dark(&Bench::default().run(50, paused(CAR), 3, 0)));
    }

    #[test]
    fn no_model_kick_without_ownership_or_outside_the_rules() {
        let left = with(LEFT);
        let cases = [
            ("mask of the other side", with(md(Phase::Starting, 1, 2))),
            ("no mask", with(md(Phase::Starting, 2, 0))),
            ("no direction", with(md(Phase::Starting, 0, 3))),
            ("lamp on", Car { lamp: true, ..left }),
            (
                "cruise CANCEL latch",
                Car {
                    cancel: true,
                    ..left
                },
            ),
            (
                "in P",
                Car {
                    drive: false,
                    ..left
                },
            ),
            (
                "tunnel",
                Car {
                    tunnel: true,
                    ..left
                },
            ),
            (
                "KickModelMode 1",
                Car {
                    model_mode: 1,
                    ..left
                },
            ),
            (
                "Kick off",
                Car {
                    enabled: false,
                    ..left
                },
            ),
        ];
        for (name, case) in cases {
            let mut bench = Bench::default();
            let before = Car {
                md: Some(OFF),
                ..case
            };
            bench.run(10, before, 0, 0);
            assert!(
                dark(&bench.run(50, case, 0, 0)) && bench.pulse.end == 0,
                "{name}"
            );
        }
    }

    #[test]
    fn a_model_kick_only_on_the_edge() {
        let mut bench = Bench::default();
        // Starting when first seen: one kick
        assert!(only(&bench.run(30, with(LEFT), 0, 0), 3) && bench.pulse.model_pulse);
        bench.run(MODEL_HOLD_MAX_FRAMES + 50, with(LEFT), 0, 0);
        // repeated Starting frames: no second kick
        assert!(dark(&bench.run(50, with(LEFT), 0, 0)));
        // no modelV2 is no transition: Starting -> none -> Starting
        assert!(dark(&bench.run(20, CAR, 0, 0)));
        assert_eq!(bench.pulse.lane_change_prev, Phase::Starting);
        assert!(dark(&bench.run(50, with(LEFT), 0, 0)));
        // off -> none -> Starting still kicks once
        let mut bench = Bench::default();
        bench.run(10, with(OFF), 0, 0);
        bench.run(10, CAR, 0, 0);
        assert!(only(&bench.run(30, with(LEFT), 0, 0), 3));
    }

    #[test]
    fn a_crossing_kick_waits_out_a_model_lane_change() {
        // no ownership for the driver's crossing: it must not light up a
        // change DesireHelper is running
        let mut bench = Bench::default();
        for phase in [Phase::Starting, Phase::Finishing] {
            let car = Car {
                model_mode: 1,
                ..with(md(phase, 1, 0))
            };
            assert!(dark(&bench.run(50, car, 3, 0)));
        }
        assert_eq!(bench.pulse.crossing.side, 3);
        let pre = Car {
            model_mode: 1,
            ..with(md(Phase::Pre, 1, 0))
        };
        assert!(only(&bench.run(30, pre, 0, 0), 3));
        // no modelV2: as before
        assert!(only(&Bench::default().run(30, CAR, 4, 0), 4));
    }

    #[test]
    fn the_drivers_crossing_pulse_is_never_counted() {
        for mode in [0, 2, 3, 4] {
            let mut bench = Bench::default();
            let car = Car {
                model_mode: mode,
                ..CAR
            };
            bench.run(5, car, 3, 0);
            assert_eq!(bench.pulse.end - bench.pulse.start, PULSE_FRAMES);
        }
    }

    #[test]
    fn the_drivers_crossing_pulse_is_counted_on_classic_cgw1() {
        // carState reads the stock CGW1 there, never our lamp: the crossing
        // pulse may count like a one-touch
        for (mode, flashes) in [(0, 0), (2, 3), (3, 5), (4, 7)] {
            let mut bench = Bench::default();
            let car = Car {
                model_mode: mode,
                cgw: true,
                ..CAR
            };
            bench.run(5, car, 3, 0);
            let length = if flashes == 0 {
                PULSE_FRAMES
            } else {
                flashes * MODEL_FLASH_FRAMES
            };
            assert_eq!(bench.pulse.end - bench.pulse.start, length);
        }
    }

    #[test]
    fn a_remote_press_blinks_in_park_without_the_kick_setting() {
        let parked = Car {
            enabled: false,
            drive: false,
            ..CAR
        };
        let mut bench = Bench::default();
        let length = REMOTE_FLASHES * MODEL_FLASH_FRAMES;
        let out = bench.run(length + 100, parked, 0, 3);
        assert!(only(&out, 3) && lit(&out) as u32 == length);
        assert!(!bench.pulse.remote_pulse);
        assert!(dark(&bench.run(100, parked, 0, 0)));
    }

    #[test]
    fn restart_keeps_the_pulse_length() {
        let mut bench = Bench::default();
        bench.run(40, CAR, 3, 0);
        bench.pulse.restart(bench.frame);
        assert_eq!(lit(&bench.run(200, CAR, 0, 0)) as u32, PULSE_FRAMES);
        // with what the hold of a model change had added, as before
        let mut bench = Bench::default();
        bench.run(150, with(LEFT), 0, 0);
        let length = bench.pulse.end - bench.pulse.start;
        assert_eq!(length, 149 + MODEL_HOLD_GAP_FRAMES);
        bench.pulse.restart(bench.frame);
        assert_eq!(lit(&bench.run(400, CAR, 0, 0)) as u32, length);
        // never the time the driver's own crossing had added
        let on_line = own(Some([-0.4, 2.8]));
        let mut bench = Bench::default();
        bench.run(500, on_line, 3, 0);
        bench.pulse.crossing_hold = None;
        bench.pulse.restart(bench.frame);
        assert_eq!(lit(&bench.run(200, OWN, 0, 0)) as u32, PULSE_FRAMES);
    }
}
