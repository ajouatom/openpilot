//! Display-only IONIQ 5 PE advisory. Times are monotonic seconds. Advance
//! dwell timers on distinct model messages, not 100 Hz repeats of one forecast.

use std::collections::VecDeque;

pub(in crate::controller) const LIMIT_DEG: f32 = 175.0;
// Quiet period of each cue, indexed by `Cue`. The two reversals of 12-21 E06
// were 2.75 s apart and the driver needed both, so that cue has a short one.
const REARM_S: [f64; 3] = [6.0, 6.0, 2.0];
// A turn request that swings to the other side: >= 10 deg each way within
// 1.5 s at <= 25 km/h. Drives 68 and 6b: the four real reversals only. At 30
// km/h a normal turn end (68 756.59) would sound too.
const REVERSAL_DEG: f32 = 10.0;
const REVERSAL_S: f64 = 1.5;
const REVERSAL_KPH: f32 = 25.0;
pub(super) const MAX_GAP_S: f64 = 0.105;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Stage {
    Expected,
    Reached,
    Needed,
}

#[derive(Clone, Copy)]
enum Cue {
    /// The limit is coming.
    Early,
    /// Held at the limit, short of the request.
    Needed,
    /// The request swung away from the turn the driver asked for.
    Reversal,
}

#[derive(Clone, Copy, Default)]
pub(super) struct Sample {
    pub stamp: f64,
    pub request: f32,
    pub output: f32,
    pub wheel: f32,
    pub forecast: bool,
    /// The turn asked of the model: 1 left, -1 right, 0 none.
    pub turn: f32,
    pub kph: f32,
    pub pressed: bool,
}

#[derive(Default)]
struct Dwell(Option<f64>);

impl Dwell {
    fn held(&mut self, now: f64, condition: bool, seconds: f64) -> bool {
        if !condition {
            self.0 = None;
            return false;
        }
        // Same 2 ms scheduling tolerance as the 20 Hz log comparison.
        now - *self.0.get_or_insert(now) >= seconds - 0.002
    }
}

#[derive(Default)]
struct Turn {
    direction: f32,
    forecast: Dwell,
    early: Dwell,
    limited: Dwell,
    shortfall: Dwell,
    forecast_until: f64,
    limited_until: f64,
    wheel: Option<(f64, f32)>,
    settled: Dwell,
    reversal: Dwell,
    reversed_until: f64,
    prompt_due: Option<Cue>,
    sound_until: f64,
}

#[derive(Default)]
pub(super) struct Detector {
    previous: Option<f64>,
    last_pressed: Option<f64>,
    /// Last published prompt by cue, then by request direction.
    last_prompt: [[Option<f64>; 2]; 3],
    turn: Turn,
    /// Wheel angles of the last 0.2 s, left positive.
    wheels: VecDeque<(f64, f32)>,
    /// The turn side the request last reached, and when. Both this and the
    /// quiet periods outlive a dropped frame; 1.5 s bounds it.
    toward: Option<(f32, f64)>,
    pub stage: Option<Stage>,
}

// Four model points at ~0.98, 1.41, 1.91, 2.50 s. Model yaw is positive
// right, steering angles positive left. This estimate never enters control.
pub(super) fn predicts_limit(request: f32, points: [(f32, f32); 4]) -> bool {
    let curvature = (LIMIT_DEG.to_radians() / 16.11).tan() / 3.0;
    points
        .into_iter()
        .filter(|&(yaw, speed)| {
            yaw.is_finite()
                && speed.is_finite()
                && speed >= 2.0
                && -yaw * request.signum() > curvature * speed
        })
        .count()
        >= 2
}

impl Detector {
    pub fn clear(&mut self) {
        self.turn = Turn::default();
        self.stage = None;
        self.previous = None;
        // A transient dropout or brief disengagement must not re-arm a chime.
    }

    pub fn pressed(&mut self, now: f64) {
        self.last_pressed = Some(now);
    }

    pub fn mute(&mut self) {
        self.turn.prompt_due = None;
        self.turn.sound_until = 0.0;
    }

    // Only called after the current alert has yielded the output slot.
    pub fn publish_prompt(&mut self, now: f64) -> bool {
        if let Some(cue) = self.turn.prompt_due.take() {
            let side = usize::from(self.turn.direction > 0.0);
            self.last_prompt[cue as usize][side] = Some(now);
            if matches!(cue, Cue::Needed) {
                // "Steer manually" also stands for the milder pre-chime.
                self.last_prompt[Cue::Early as usize][side] = Some(now);
            }
            // Let 20 Hz soundd sample even a one-frame cue without holding the red text.
            self.turn.sound_until = now + 0.20;
        }
        self.stage.is_some() && now < self.turn.sound_until
    }

    pub fn update(&mut self, sample: Sample) {
        let Sample {
            stamp: t,
            request,
            output,
            wheel,
            forecast,
            turn: asked,
            kph,
            pressed,
        } = sample;
        if ![request, output, wheel].iter().all(|x| x.is_finite()) || !t.is_finite() || t <= 0.0 {
            self.clear();
            return;
        }
        if let Some(previous) = self.previous {
            if t == previous {
                return;
            }
            if t < previous || t - previous > MAX_GAP_S {
                self.clear();
            }
        }
        self.previous = Some(t);
        let sign = request.signum();
        if self.turn.direction != sign || request == 0.0 {
            self.turn = Turn {
                direction: sign,
                ..Turn::default()
            };
        }
        self.wheels.push_back((t, wheel));
        while self
            .wheels
            .front()
            .is_some_and(|&(past, _)| past > t || t - past > 0.202)
        {
            self.wheels.pop_front();
        }
        // A wheel swinging back out of a turn cannot be nearing its limit.
        let approaching = self
            .wheels
            .front()
            .is_none_or(|&(_, past)| sign * (wheel - past) >= 0.0);
        if asked != 0.0 && request * asked >= REVERSAL_DEG {
            self.toward = Some((asked, t));
        }
        let reversing = asked != 0.0
            && request * asked <= -REVERSAL_DEG
            && kph <= REVERSAL_KPH
            && !pressed
            && self
                .toward
                .is_some_and(|(side, past)| side == asked && t - past <= REVERSAL_S);
        let turn = &mut self.turn;
        let demand = request.abs();
        let actual = sign * wheel;
        let capped = demand > LIMIT_DEG + 0.5 && sign * output >= LIMIT_DEG - 0.01;
        let in_warning_range = (0.0..180.0).contains(&actual);
        let quiet = self.last_pressed.is_none_or(|last| t - last >= 0.5);
        let early = turn.early.held(
            t,
            forecast
                && demand > 60.0
                && sign * output > 0.0
                && in_warning_range
                && quiet
                && approaching,
            0.20,
        );
        // Some cars report zero steeringRateDeg even while the wheel is moving.
        let slow = turn
            .wheel
            .replace((t, actual))
            .is_some_and(|(past, angle)| f64::from((actual - angle).abs()) <= 20.0 * (t - past));
        let settled = turn.settled.held(t, slow, 0.15);
        let shortfall = capped && in_warning_range && demand - actual >= 20.0;
        let needed = turn.shortfall.held(t, shortfall, 0.40) && settled;
        if turn.forecast.held(t, forecast && demand > 25.0, 0.15) {
            turn.forecast_until = t + 0.65;
        }
        if turn.limited.held(t, capped, 0.20) {
            turn.limited_until = t + 0.20;
        }
        let reversal = turn.reversal.held(t, reversing, 0.10);
        if reversal {
            turn.reversed_until = t + 0.20;
        }
        let reversed = t < turn.reversed_until;
        turn.prompt_due = if reversal {
            Some(Cue::Reversal)
        } else if needed {
            Some(Cue::Needed)
        } else if early {
            Some(Cue::Early)
        } else {
            None
        };
        if let Some(cue) = turn.prompt_due {
            let quiet_since = |last: Option<f64>, cue: Cue| {
                last.is_some_and(|past| t - past <= REARM_S[cue as usize])
            };
            let side = usize::from(sign > 0.0);
            if quiet_since(self.last_prompt[cue as usize][side], cue) {
                turn.prompt_due = None;
                // While a limit cue lasts, its quiet period starts over. A
                // reversal lasts under 1.5 s and the next one must be heard.
                if !matches!(cue, Cue::Reversal) {
                    self.last_prompt[cue as usize][side] = Some(t);
                }
            }
            let early = &mut self.last_prompt[Cue::Early as usize][side];
            if matches!(cue, Cue::Needed) && quiet_since(*early, Cue::Early) {
                *early = Some(t);
            }
        } else if !in_warning_range && !reversed {
            turn.sound_until = 0.0;
        }
        self.stage = if needed || reversed {
            Some(Stage::Needed)
        } else if t < turn.limited_until {
            Some(Stage::Reached)
        } else if t < turn.forecast_until {
            Some(Stage::Expected)
        } else {
            None
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(tick: i32, request: f32, output: f32, wheel: f32, forecast: bool) -> Sample {
        Sample {
            stamp: 10.0 + f64::from(tick) * 0.05,
            request,
            output,
            wheel,
            forecast,
            ..Sample::default()
        }
    }

    #[test]
    fn prediction_needs_two_plausible_points_in_the_requested_direction() {
        let points = [(0.4, 5.0), (0.3, 4.0), (0.9, 1.5), (f32::NAN, 5.0)];
        assert!(predicts_limit(-80.0, points));
        assert!(!predicts_limit(80.0, points));
        assert!(!predicts_limit(
            -80.0,
            [(0.4, 5.0), (0.2, 5.0), (0.9, 1.0), (0.9, f32::INFINITY)]
        ));
    }

    #[test]
    fn right_turn_early_chime_then_one_manual_prompt_while_shortfall_persists() {
        // Drive 6b 163.27 then 165.17: the chime used to mute the prompt.
        let mut d = Detector::default();
        for i in 0..=4 {
            let p = frame(i, -85., -75., -62., true);
            d.update(p);
            assert_eq!(d.publish_prompt(p.stamp), i == 4);
            assert_eq!(d.stage, (i >= 3).then_some(Stage::Expected));
        }
        for i in 5..=200 {
            let p = frame(i, -270., -175., -175., true);
            d.update(p);
            let playing = d.publish_prompt(p.stamp);
            if i >= 9 && i != 17 {
                assert_eq!(playing, (13..17).contains(&i));
            }
            if i == 9 {
                assert_eq!(d.stage, Some(Stage::Reached));
            }
            if i >= 13 {
                assert_eq!(d.stage, Some(Stage::Needed));
            }
        }
    }

    #[test]
    fn driver_steered_beyond_cap_does_not_trigger_a_prompt() {
        let mut d = Detector::default();
        for i in 0..=40 {
            let p = if i < 10 {
                frame(i, -85., -75., -86., true)
            } else {
                frame(i, -310., -175., -263., true)
            };
            if i < 14 {
                d.pressed(p.stamp);
            }
            d.update(p);
            assert!(!d.publish_prompt(p.stamp));
            if i >= 14 {
                assert_eq!(d.stage, Some(Stage::Reached));
            }
        }
    }

    #[test]
    fn pressure_without_sufficient_travel_still_prompts_and_recovery_clears() {
        let mut d = Detector::default();
        for i in 0..=8 {
            let p = frame(i, 202., 175., 171., true);
            d.pressed(p.stamp);
            d.update(p);
            assert_eq!(d.publish_prompt(p.stamp), i == 8);
        }
        assert_eq!(d.stage, Some(Stage::Needed));
        d.update(frame(9, 202., 175., 196., true));
        assert_eq!(d.stage, Some(Stage::Reached));
    }

    #[test]
    fn repeated_samples_gaps_and_reversals_do_not_complete_dwell() {
        let mut d = Detector::default();
        for _ in 0..50 {
            d.update(frame(0, 100., 90., 82., true));
        }
        for i in 1..=2 {
            d.update(frame(i, 100., 90., 82., true));
        }
        d.update(frame(3, -100., -90., -82., true));
        assert_eq!(d.stage, None);
        for i in 6..=8 {
            d.update(frame(i, -100., -90., -82., true));
        }
        assert_eq!(d.stage, None);
        d.update(frame(9, -100., -90., f32::NAN, true));
        assert_eq!(d.stage, None);
    }

    #[test]
    fn cooldown_is_per_direction_and_counts_from_last_active_condition() {
        let mut d = Detector::default();
        for i in 0..=150 {
            let p = frame(i, 85., 80., 72., true);
            d.update(p);
            let playing = d.publish_prompt(p.stamp);
            if i == 4 || i > 9 {
                assert_eq!(playing, i == 4);
            }
        }
        assert!(!d.publish_prompt(17.5));
        d.clear();
        for i in 151..=155 {
            d.update(frame(i, 85., 80., 72., true));
        }
        assert!(!d.publish_prompt(17.75));
        for i in 156..=160 {
            d.update(frame(i, -85., -80., -72., true));
        }
        assert!(d.publish_prompt(18.));
        for i in 280..=284 {
            d.update(frame(i, 85., 80., 72., true));
        }
        assert!(d.publish_prompt(24.2));
    }

    #[test]
    fn stationary_shortfall_below_the_cap_and_immediate_recovery() {
        for sign in [-1., 1.] {
            for wheel in [0., 130., 160., 164.9, 165., 175., 179.9] {
                let mut d = Detector::default();
                for i in 0..=8 {
                    let p = frame(i, sign * 220., sign * 175., sign * wheel, false);
                    d.pressed(p.stamp);
                    d.update(p);
                    assert_eq!(d.stage == Some(Stage::Needed), i == 8);
                    assert_eq!(d.publish_prompt(p.stamp), i == 8);
                }
                d.update(frame(9, sign * 220., sign * 175., sign * 180., false));
                assert_eq!(d.stage, Some(Stage::Reached));
                assert!(!d.publish_prompt(10.45));
            }
        }
    }

    #[test]
    fn moving_wheel_does_not_trigger_manual_prompt_until_it_settles() {
        for step in [-3., 3.] {
            let mut d = Detector::default();
            for i in 0_i16..=20 {
                let wheel = 130. + step * f32::from(i.min(12));
                let p = frame(i32::from(i), 220., 175., wheel, false);
                d.update(p);
                if i <= 12 {
                    assert_ne!(d.stage, Some(Stage::Needed));
                    assert!(!d.publish_prompt(p.stamp));
                }
            }
            assert_eq!(d.stage, Some(Stage::Needed));
        }
    }

    #[test]
    fn clearing_the_gap_or_losing_the_cap_cancels_manual_guidance() {
        for recovery in [
            frame(9, 193., 175., 175., true),
            frame(9, 220., 170., 175., false),
        ] {
            let mut d = Detector::default();
            for i in 0..=8 {
                d.update(frame(i, 220., 175., 175., false));
            }
            assert_eq!(d.stage, Some(Stage::Needed));
            d.update(recovery);
            assert_ne!(d.stage, Some(Stage::Needed));
            assert!(!d.publish_prompt(recovery.stamp));
        }
    }

    #[test]
    fn one_frame_shortfall_keeps_one_audio_pulse_without_stale_text() {
        let mut d = Detector::default();
        for i in 0..=8 {
            d.update(frame(i, 181., 175., 159.1, false));
        }
        assert!(d.publish_prompt(10.4));
        d.update(frame(9, 178., 175., 159.1, false));
        assert_eq!(d.stage, Some(Stage::Reached));
        assert!(d.publish_prompt(10.5));
        assert!(!d.publish_prompt(10.61));
    }

    #[test]
    fn a_reversed_turn_request_prompts_each_time() {
        // Drive 68 713.22 and 715.96 (E06), mirrored for a left turn.
        for side in [-1., 1.] {
            let mut d = Detector::default();
            let mut heard = Vec::new();
            for i in 0..=90 {
                let request = match i {
                    0..=9 | 50..=59 => 29.,
                    10..=30 | 60..=90 => -20.,
                    _ => 0.,
                } * side;
                let p = Sample {
                    turn: side,
                    kph: 15.,
                    ..frame(i, request, request, 7.6 * side, false)
                };
                d.update(p);
                let was = d.turn.prompt_due.is_some();
                if d.publish_prompt(p.stamp) && was {
                    heard.push(i);
                    assert_eq!(d.stage, Some(Stage::Needed));
                }
            }
            assert_eq!(heard, [12, 62]);
            // Older than 1.5 s, the first side no longer counts.
            assert_eq!(d.stage, Some(Stage::Needed));
            for i in 91..=95 {
                d.update(Sample {
                    turn: side,
                    kph: 15.,
                    ..frame(i, -20. * side, -20. * side, 0., false)
                });
            }
            assert_eq!(d.stage, None);
        }
    }

    #[test]
    fn reversal_needs_the_turn_low_speed_free_hands_and_ten_degrees() {
        let stage = |turn: f32, kph: f32, pressed: bool, first: f32, then: f32| {
            let mut d = Detector::default();
            for i in 0..=12 {
                let request = if i < 5 { first } else { then };
                d.update(Sample {
                    turn,
                    kph,
                    pressed,
                    ..frame(i, request, request, 0., false)
                });
            }
            d.stage
        };
        assert_eq!(stage(-1., 25., false, -10., 10.), Some(Stage::Needed));
        for (turn, kph, pressed, first, then) in [
            (0., 25., false, -10., 10.),   // no turn: a lane change or a bend
            (1., 25., false, -10., 10.),   // straightening toward the turn
            (-1., 25.1, false, -10., 10.), // 68 756.59 at 25 to 30 km/h
            (-1., 25., true, -10., 10.),
            (-1., 25., false, -9.9, 10.),
            (-1., 25., false, -10., 9.9),
        ] {
            assert_eq!(stage(turn, kph, pressed, first, then), None);
        }
    }

    #[test]
    fn a_reversal_hidden_by_another_alert_sounds_once_the_slot_is_free() {
        // Drive 68 2441.80: the signal slow-down alert owned the slot.
        let mut d = Detector::default();
        for i in 0..=14 {
            let request = if i < 5 { -14. } else { 12. };
            let p = Sample {
                turn: -1.,
                kph: 22.,
                ..frame(i, request, request, -3.7, false)
            };
            d.update(p);
            if i < 10 {
                d.mute();
            } else {
                assert_eq!(d.publish_prompt(p.stamp), i < 14);
            }
        }
    }

    #[test]
    fn no_pre_chime_while_the_wheel_returns_from_the_turn() {
        // Drive 68 729.48: forecast at the limit, wheel falling 88 deg/s.
        for step in [-4.4, -0.1] {
            let mut d = Detector::default();
            for i in 0..=20 {
                let p = frame(i, 85., 75., 150. + step * i as f32, true);
                d.update(p);
                assert!(!d.publish_prompt(p.stamp));
            }
            assert_eq!(d.stage, Some(Stage::Expected));
        }
    }
}
