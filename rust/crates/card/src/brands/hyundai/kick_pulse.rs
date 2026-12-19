//! The CanfdBlinkerKick trigger of joongyu01/carrot-wip-dev: port of
//! `carcontroller.kick_pulse` (28bd7604e). It starts a lamp pulse toward one
//! side (3 left, 4 right) with the lamp off, in D, outside a tunnel or a
//! roundabout:
//!
//! - the driver crossing a lane line (`lane_crossing`), not across a yellow
//!   line and not during a model lane change;
//! - `CanfdBlinkerKickModelMode` other than 1: modelV2 laneChangeState rising
//!   to laneChangeStarting, only when that side's indicatorIsolationMask bit
//!   rides in the same modelV2. Mode 0 holds the lamp through the change,
//!   modes 2/3/4 run a fixed 3/5/7 flashes;
//! - a Bluetooth remote blinker press: one stock one-touch in any gear.
use super::blink_hold::BlinkHold;
use super::lane_crossing::{LaneCrossing, Model};

/// One control frame (100 Hz).
const DT: f64 = 0.01;
/// About two flashes for the driver's own crossing.
pub const PULSE_FRAMES: u32 = 100;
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

pub struct Input<'a> {
    pub frame: u32,
    /// `CanfdBlinkerKick`.
    pub enabled: bool,
    /// `CanfdBlinkerKickModelMode`: 0 hold, 1 off, 2/3/4 = 3/5/7 flashes.
    pub model_mode: i32,
    /// Classic CAN (CGW1): the counted flashes also apply to the driver's
    /// crossing, because carState never reads the forged lamp back there.
    pub cgw: bool,
    pub gear_drive: bool,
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

pub struct KickPulse<C = LaneCrossing> {
    crossing: C,
    yellow_until: [u32; 2],
    lane_change_prev: Phase,
    /// 3 left, 4 right; 0 before the first pulse.
    pub side: u8,
    pub start: u32,
    pub end: u32,
    /// The running pulse came from the model trigger.
    pub model_pulse: bool,
    model_hold: BlinkHold,
    /// The running pulse is a remote press: any gear, no `CanfdBlinkerKick`.
    pub remote_pulse: bool,
}

impl<C: Crossing + Default> Default for KickPulse<C> {
    fn default() -> Self {
        Self {
            crossing: C::default(),
            yellow_until: [0; 2],
            lane_change_prev: Phase::Off,
            side: 0,
            start: 0,
            end: 0,
            model_pulse: false,
            model_hold: BlinkHold::default(),
            remote_pulse: false,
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
        let drive = input.gear_drive && !input.auto_paused && !input.lever && !input.trailer;
        let changing = input
            .model
            .as_ref()
            .is_some_and(|model| matches!(model.phase, Phase::Starting | Phase::Finishing));
        let mut side = self.crossing.update(
            input.model.as_ref().map(|model| &model.lines),
            f64::from(frame) * DT,
            input.enabled && drive && !input.lamp && !input.tunnel && !changing,
            Some(input.torque),
            input.torque_min,
        );
        for (line, colour) in input.lane_colors.iter().enumerate() {
            if colour.div_euclid(10) == 2 {
                self.yellow_until[line] = frame + YELLOW_HOLD_FRAMES;
            }
        }
        if side != 0 && frame < self.yellow_until[usize::from(side - 3)] {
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
        }
        if !drive && !self.remote_pulse {
            self.end = self.end.min(frame);
            self.model_pulse = false;
        }
        if frame >= self.end {
            self.remote_pulse = false;
        }
        frame < self.end
    }

    /// The APRK handshake ate the start of the pulse: run its full length
    /// again from `frame`.
    pub fn restart(&mut self, frame: u32) {
        let length = self.end.saturating_sub(self.start);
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
    };
    fn with(md: Md) -> Car {
        Car {
            md: Some(md),
            ..CAR
        }
    }

    #[derive(Default)]
    struct Bench {
        pulse: KickPulse<Stub>,
        frame: u32,
    }
    impl Bench {
        /// The lit side (0: no pulse) on each of `frames` frames.
        fn run(&mut self, frames: u32, car: Car, cross: u8, remote: u8) -> Vec<u8> {
            if cross != 0 {
                self.pulse.crossing.side = cross;
            }
            let mut remote = remote;
            (0..frames)
                .map(|_| {
                    let model = car.md.map(|m| ModelView {
                        lines: Model {
                            frame_id: self.frame,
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
                        gear_drive: car.drive,
                        auto_paused: car.paused,
                        cancel_latch: car.cancel,
                        lever: false,
                        trailer: false,
                        lamp: car.lamp,
                        tunnel: car.tunnel,
                        lane_colors: car.colours,
                        torque: 0.,
                        torque_min: 250.,
                        model,
                        remote: std::mem::take(&mut remote),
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

    #[test]
    fn a_kick_is_short_and_follows_the_crossing_side() {
        let mut bench = Bench::default();
        let kick = bench.run(PULSE_FRAMES + 30, CAR, 4, 0);
        assert!(only(&kick, 4) && lit(&kick) == PULSE_FRAMES as usize);
        assert!(dark(&bench.run(300, CAR, 0, 0)));
        assert!(only(&bench.run(30, CAR, 3, 0), 3));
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
    }
}
