use crate::Error;
use num_traits::ToPrimitive;
use openpilot_runtime_core::filters::FirstOrderFilter;
use serde::{Deserialize, Serialize};

const PROMPT: u16 = 6;

fn steering_notice(kind: &str) -> bool {
    matches!(
        kind,
        "steeringLimitExpected/warning"
            | "steeringLimitReached/warning"
            | "steeringAssistNeeded/warning"
    )
}

pub struct Sound {
    pub alert: u16,
    pub samples: Vec<f32>,
    pub loops: Option<usize>,
}
pub struct Playback {
    pub sounds: Vec<Sound>,
    pub alert: u16,
    pub alert_type: String,
    pub frame: usize,
    pub volume: f64,
}
impl Playback {
    pub fn new(sounds: Vec<Sound>) -> Self {
        Self {
            sounds,
            alert: 0,
            alert_type: String::new(),
            frame: 0,
            volume: 0.1,
        }
    }
    pub fn update_alert(&mut self, alert: u16) -> Option<u16> {
        self.update_alert_with_type(alert, "")
    }
    pub fn update_alert_with_type(&mut self, alert: u16, alert_type: &str) -> Option<u16> {
        let unsupported = alert != 0 && !self.sounds.iter().any(|sound| sound.alert == alert);
        let new_alert = if unsupported { 0 } else { alert };
        let played = self.alert == 0
            || self
                .sounds
                .iter()
                .find(|sound| sound.alert == self.alert)
                .is_none_or(|sound| self.frame >= sound.samples.len());
        // A short silent gap keeps the first pass alive. An ordinary prompt
        // must start at its own first sample even if it shares the advisory clip.
        if self.alert == PROMPT && new_alert == PROMPT {
            let was_notice = steering_notice(&self.alert_type);
            let is_notice = steering_notice(alert_type);
            if is_notice && !was_notice && !played {
                return None;
            }
            if was_notice != is_notice {
                self.frame = 0;
            }
        }
        if self.alert != new_alert && (new_alert != 0 || played) {
            self.alert = new_alert;
            self.frame = 0;
        }
        if self.alert == new_alert && self.alert_type != alert_type {
            alert_type.clone_into(&mut self.alert_type);
        }
        unsupported.then_some(alert)
    }
    /// `alert` is playing and has not finished its first pass.
    fn first_pass(&self, alert: u16) -> bool {
        self.alert == alert
            && self
                .sounds
                .iter()
                .find(|sound| sound.alert == alert)
                .is_some_and(|sound| self.frame < sound.samples.len())
    }
    pub fn render(&mut self, output: &mut [f32]) -> Result<(), Error> {
        output.fill(0.);
        if self.alert == 0 {
            return Ok(());
        }
        let sound = self
            .sounds
            .iter()
            .find(|sound| sound.alert == self.alert)
            .ok_or(Error::Contract("active sound disappeared"))?;
        let len = sound.samples.len();
        if len == 0 {
            return Err(Error::Contract("empty active sound"));
        }
        // NumPy multiplies the float32 array by its scalar cast to float32.
        let gain = match (self.alert, self.alert_type.as_str()) {
            (5, "driverDistracted3/permanent" | "driverUnresponsive3/permanent") => 1.,
            (8, "driverDistracted2/permanent" | "driverUnresponsive2/permanent") => {
                self.volume.max(0.7)
            }
            _ => self.volume,
        };
        let volume = gain.to_f32().ok_or(Error::Contract("volume conversion"))?;
        // A callback can contain the end of one pass and the start of the next.
        // Only advance the playhead for real samples. The unused tail stays silent.
        let mut written = 0;
        while written < output.len() {
            if sound.loops.is_some_and(|limit| self.frame / len >= limit) {
                break;
            }
            let offset = self.frame % len;
            let count = (len - offset).min(output.len() - written);
            let next = self
                .frame
                .checked_add(count)
                .ok_or(Error::Contract("sample counter overflow"))?;
            let chunk = &mut output[written..written + count];
            for (dst, &src) in chunk.iter_mut().zip(&sound.samples[offset..]) {
                *dst = src * volume;
            }
            self.frame = next;
            written += count;
        }
        Ok(())
    }
}
#[derive(Default, Deserialize)]
#[serde(default)]
pub struct Input {
    pub now: f64,
    pub updated_selfdrive: bool,
    pub updated_carrot: bool,
    pub selfdrive_received: f64,
    pub enabled: bool,
    pub alert: u16,
    pub alert_type: String,
    pub countdown: i32,
    pub pressure: Option<f64>,
    pub main_buttons: Vec<bool>,
}
#[derive(Serialize)]
pub struct Snapshot {
    pub alert: u16,
    pub alert_type: String,
    pub frame: usize,
    pub volume: f64,
    pub adjust: f64,
    pub countdown: i32,
    pub timeout: bool,
    pub filter: f64,
}
/// `AudibleAlert.laneChange`.
const LANE_CHANGE: u16 = 14;
/// joongyu01 (owner 12-13, was 2 s): the dashcam-mode sound follows card's
/// MAIN hold (`card/src/toggle.rs` `LONG_PRESS_SECONDS`).
const MAIN_LONG_PRESS_S: f64 = 1.;
pub struct Policy {
    pub playback: Playback,
    pub adjust: f64,
    pub countdown: i32,
    pub timeout: bool,
    filter: FirstOrderFilter,
    pressed_at: Option<f64>,
    triggered: bool,
    tizi: bool,
}
impl Policy {
    pub fn new(sounds: Vec<Sound>, tizi: bool) -> Self {
        Self {
            playback: Playback::new(sounds),
            adjust: 1.,
            countdown: 0,
            timeout: false,
            filter: FirstOrderFilter::new(0., 2.5, 0.1, false),
            pressed_at: None,
            triggered: false,
            tizi,
        }
    }
    pub fn snapshot(&self) -> Snapshot {
        Snapshot {
            alert: self.playback.alert,
            alert_type: self.playback.alert_type.clone(),
            frame: self.playback.frame,
            volume: self.playback.volume,
            adjust: self.adjust,
            countdown: self.countdown,
            timeout: self.timeout,
            filter: self.filter.value(),
        }
    }
    pub fn step(&mut self, input: &Input) -> Option<u16> {
        if let Some(db) = input.pressure.filter(|_| self.playback.alert == 0) {
            let filtered = self.filter.update(db);
            let ambient = if self.tizi { 30. } else { 24. };
            let base: f64 = if self.tizi { 10. } else { 20. };
            let volume = ((filtered - ambient) / 30.) * 0.9 + 0.1;
            self.playback.volume = base.powf(volume.clamp(0.1, 1.) - 1.) * self.adjust;
        }
        for pressed in &input.main_buttons {
            if *pressed {
                if self.pressed_at.is_none() {
                    self.pressed_at = Some(input.now);
                    self.triggered = false;
                }
            } else {
                self.pressed_at = None;
                self.triggered = false;
            }
        }
        if self
            .pressed_at
            .is_some_and(|at| input.now - at >= MAIN_LONG_PRESS_S)
            && !self.triggered
            && !input.enabled
        {
            self.triggered = true;
            return self.playback.update_alert(PROMPT);
        }
        // carrotMan goes on at 20 Hz when selfdrived has stopped. It must neither hide the
        // call to take over nor keep the last alert alive.
        let missing = input.now - input.selfdrive_received;
        let stale = !input.updated_selfdrive && missing > 5.;
        self.timeout = stale && input.enabled && missing - 5. < 10.;
        if self.timeout {
            return self.playback.update_alert(5);
        }
        let sent = if stale { 0 } else { input.alert };
        if input.updated_selfdrive || input.updated_carrot {
            let mut alert = sent;
            // carrot-wip 563bcf440 soundd.py: the ATC lane-change event lasts 0.2 s but its
            // sentence is longer. It plays out once before a countdown replaces it; the
            // count is not consumed meanwhile. Real alerts still interrupt it.
            if alert == 0
                && !self.playback.first_pass(LANE_CHANGE)
                && self.countdown != input.countdown
            {
                self.countdown = input.countdown;
                alert = match input.countdown {
                    0 => 11,
                    1..=10 => u16::try_from(input.countdown + 23).unwrap_or(0),
                    11 => 8,
                    _ => 0,
                };
            }
            return self
                .playback
                .update_alert_with_type(alert, if sent == 0 { "" } else { &input.alert_type });
        }
        if stale {
            self.playback.update_alert(0);
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn main_held_for_one_second_plays_the_toggle_sound() {
        let sound = Sound {
            alert: 6,
            samples: vec![0.; 4],
            loops: Some(1),
        };
        let mut policy = Policy::new(vec![sound], false);
        let mut step = |now: f64, main_buttons: Vec<bool>| {
            policy.step(&Input {
                now,
                main_buttons,
                ..Input::default()
            });
            policy.playback.alert
        };
        assert_eq!(step(1.0, vec![true]), 0);
        assert_eq!(step(1.9, Vec::new()), 0);
        assert_eq!(step(2.0, Vec::new()), 6);
    }

    #[test]
    fn navigation_does_not_hide_that_selfdrived_stopped() {
        for updated_carrot in [false, true] {
            let sounds = [5, 8, 28].map(|alert| Sound {
                alert,
                samples: vec![1.; 4],
                loops: None,
            });
            let mut policy = Policy::new(sounds.into(), false);
            let mut heard = |now: f64, enabled, updated_selfdrive| {
                policy.step(&Input {
                    now,
                    selfdrive_received: if updated_selfdrive { now } else { 100. },
                    enabled,
                    updated_selfdrive,
                    updated_carrot,
                    alert: 8,
                    alert_type: "driverDistracted2/permanent".into(),
                    countdown: 5,
                    ..Input::default()
                });
                policy.playback.render(&mut [0.; 4]).unwrap();
                policy.playback.alert
            };
            assert_eq!(heard(100., true, true), 8);
            assert_eq!(heard(105., true, false), 8);
            for now in [105.05, 105.1, 114.95] {
                assert_eq!(heard(now, true, false), 5);
            }
            // After 10 s the call ends; the count of the navigation goes on.
            let after = heard(115., true, false);
            assert_eq!(after, if updated_carrot { 28 } else { 0 });
            assert_eq!(heard(115.05, true, true), 8);
            // Nothing was driving: nobody to call, and no old alert either.
            assert_eq!(heard(125., false, false), 0);
        }
    }

    fn playback(loops: Option<usize>) -> Playback {
        let mut player = Playback::new(vec![Sound {
            alert: 1,
            samples: vec![1., 2., 3., 4.],
            loops,
        }]);
        player.volume = 1.;
        assert_eq!(player.update_alert(1), None);
        player
    }

    fn prompt_player() -> Playback {
        let mut player = Playback::new(vec![Sound {
            alert: PROMPT,
            samples: vec![1., 2., 3., 4.],
            loops: Some(1),
        }]);
        player.volume = 1.;
        player
    }

    #[test]
    fn steering_stages_share_one_pass_but_the_next_warning_restarts() {
        for gap in [false, true] {
            let mut player = prompt_player();
            let mut sample = [0.];
            for (stage, expected) in [
                ("steeringLimitExpected/warning", 1.),
                ("steeringLimitReached/warning", 2.),
                ("steeringAssistNeeded/warning", 3.),
            ] {
                player.update_alert_with_type(PROMPT, stage);
                player.render(&mut sample).unwrap();
                assert_eq!(sample, [expected]);
            }
            if gap {
                player.update_alert(0);
            }
            for expected in [1., 2.] {
                player.update_alert_with_type(PROMPT, "radarStationaryLead/warning");
                player.render(&mut sample).unwrap();
                assert_eq!(sample, [expected]);
            }
        }
    }

    #[test]
    fn steering_waits_for_an_ordinary_prompt_to_finish() {
        let mut player = prompt_player();
        let steering = "steeringLimitExpected/warning";
        player.update_alert_with_type(PROMPT, "radarStationaryLead/warning");
        player.render(&mut [0.]).unwrap();
        player.update_alert(0);
        player.update_alert_with_type(PROMPT, steering);
        assert_eq!(player.alert_type, "radarStationaryLead/warning");
        player.update_alert_with_type(PROMPT, "impactDetected/permanent");
        let mut tail = [0.; 3];
        player.render(&mut tail).unwrap();
        assert_eq!(tail, [2., 3., 4.]);
        player.update_alert_with_type(PROMPT, steering);
        assert_eq!(player.frame, 0);
    }

    #[test]
    fn callback_respects_each_clip_boundary() {
        for (loops, expected, frame) in [
            (Some(0), [0., 0., 0., 0., 0., 0., 0.], 2),
            (Some(1), [3., 4., 0., 0., 0., 0., 0.], 4),
            (Some(2), [3., 4., 1., 2., 3., 4., 0.], 8),
            (None, [3., 4., 1., 2., 3., 4., 1.], 9),
        ] {
            let mut player = playback(loops);
            player.frame = 2;
            let mut output = [99.; 7];
            player.render(&mut output).unwrap();
            assert_eq!(output, expected);
            assert_eq!(player.frame, frame);
        }
    }

    #[test]
    fn one_shot_stays_silent_after_the_last_partial_block() {
        let mut player = playback(Some(1));
        player.sounds[0].samples = vec![1.; 24_000];
        player.volume = 0.25;
        let mut block = [0.; 4096];
        for _ in 0..6 {
            player.render(&mut block).unwrap();
        }
        assert_eq!(player.frame, 24_000);
        assert!(block[..3520].iter().all(|&v| v == 0.25));
        assert!(block[3520..].iter().all(|&v| v == 0.));
        player.render(&mut block).unwrap();
        assert_eq!(player.frame, 24_000);
        assert!(block.iter().all(|&v| v == 0.));
    }

    fn lane_sentence() -> Policy {
        let sound = |alert| Sound {
            alert,
            samples: vec![1.; 100],
            loops: Some(1),
        };
        let mut policy = Policy::new(vec![sound(LANE_CHANGE), sound(28), sound(5)], false);
        policy.countdown = 100;
        assert_eq!(policy.playback.update_alert(LANE_CHANGE), None);
        // The short selfdrive event has already ended.
        policy.playback.render(&mut [0.; 20]).unwrap();
        policy
    }

    /// joongyu01 `test_navigation_countdown_waits_for_lane_sentence_but_uses_latest_count`.
    #[test]
    fn countdown_waits_for_the_lane_sentence_but_uses_the_latest_count() {
        let mut policy = lane_sentence();
        let countdown = |countdown| Input {
            updated_carrot: true,
            countdown,
            ..Input::default()
        };
        policy.step(&countdown(7));
        assert_eq!(
            (policy.playback.alert, policy.playback.frame),
            (LANE_CHANGE, 20)
        );
        policy.playback.render(&mut [0.; 80]).unwrap();
        policy.step(&countdown(5));
        assert_eq!((policy.playback.alert, policy.countdown), (28, 5));
    }

    /// joongyu01 `test_urgent_alert_still_interrupts_lane_sentence`.
    #[test]
    fn an_urgent_alert_still_interrupts_the_lane_sentence() {
        let mut policy = lane_sentence();
        policy.step(&Input {
            updated_selfdrive: true,
            alert: 5,
            alert_type: "driverDistracted3/permanent".into(),
            countdown: 7,
            ..Input::default()
        });
        assert_eq!((policy.playback.alert, policy.playback.frame), (5, 0));
    }

    #[test]
    fn driver_alert_gain_is_preserved_across_wraps() {
        for (id, kind, gain) in [
            (8, "driverDistracted2/permanent", 0.7_f32),
            (5, "driverUnresponsive3/permanent", 1.),
        ] {
            let mut player = playback(None);
            player.sounds[0].alert = id;
            assert_eq!(player.update_alert_with_type(id, kind), None);
            player.volume = 0.1;
            player.frame = 3;
            let mut output = [0.; 3];
            player.render(&mut output).unwrap();
            assert_eq!(output, [4. * gain, gain, 2. * gain]);
        }
    }
}
