use crate::{atc_bsd, Error};
use num_traits::ToPrimitive;
use openpilot_runtime_core::filters::FirstOrderFilter;
use serde::{Deserialize, Serialize};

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
    atc_bsd_samples: Vec<f32>,
    atc_bsd_frame: Option<usize>,
    pub(crate) jetlink_delay_samples: Vec<f32>,
    jetlink_delay_frame: Option<usize>,
}
impl Playback {
    pub fn new(sounds: Vec<Sound>) -> Self {
        Self {
            sounds,
            alert: 0,
            alert_type: String::new(),
            frame: 0,
            volume: 0.1,
            atc_bsd_samples: atc_bsd::samples(),
            atc_bsd_frame: None,
            jetlink_delay_samples: Vec::new(),
            jetlink_delay_frame: None,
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
        if self.alert != new_alert && (new_alert != 0 || played) {
            self.alert = new_alert;
            self.frame = 0;
        }
        if self.alert == new_alert && self.alert_type != alert_type {
            alert_type.clone_into(&mut self.alert_type);
        }
        unsupported.then_some(alert)
    }
    /// `alert` is playing and has yet to finish its first pass.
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
            let (samples, frame) = if self.atc_bsd_frame.is_some() {
                (&self.atc_bsd_samples, &mut self.atc_bsd_frame)
            } else {
                (&self.jetlink_delay_samples, &mut self.jetlink_delay_frame)
            };
            if let Some(start) = *frame {
                let remaining = &samples[start..];
                let count = remaining.len().min(output.len());
                let volume = self.volume as f32;
                for (dst, &src) in output.iter_mut().zip(&remaining[..count]) {
                    *dst = src * volume;
                }
                *frame = (count < remaining.len()).then_some(start + count);
            }
            return Ok(());
        }
        self.atc_bsd_frame = None;
        self.jetlink_delay_frame = None;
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

pub(crate) const JETLINK_FRESH_NS: u64 = 500_000_000;
const JETLINK_QUIET_NS: u64 = 2_000_000_000;
const JETLINK_REPEAT_NS: u64 = 10_000_000_000;

pub(crate) struct JetlinkDelay<'a> {
    pub generation: &'a str,
    pub model_time: u64,
    pub delay_time: u64,
}

#[derive(Default)]
struct JetlinkDelayHistory {
    generation: String,
    model_time: u64,
    delay_time: u64,
    announced_at: Option<u64>,
}

impl JetlinkDelayHistory {
    fn observe(&mut self, now: u64, model: JetlinkDelay<'_>) -> bool {
        if model.model_time <= self.model_time
            || model.model_time > now
            || now - model.model_time > JETLINK_FRESH_NS
            || model.delay_time > model.model_time
        {
            return false;
        }
        self.model_time = model.model_time;
        let same_generation = self.generation == model.generation;
        if !same_generation {
            model.generation.clone_into(&mut self.generation);
        }
        if model.generation.is_empty() || model.delay_time <= self.delay_time {
            return false;
        }
        // Count every new timestamp, even if it arrives during another sound.
        let last_delay = self.delay_time;
        self.delay_time = model.delay_time;
        same_generation
            && now - model.delay_time <= JETLINK_FRESH_NS
            && (last_delay == 0 || model.delay_time - last_delay >= JETLINK_QUIET_NS)
            && self
                .announced_at
                .is_none_or(|at| now.saturating_sub(at) >= JETLINK_REPEAT_NS)
    }
}

pub struct Policy {
    pub playback: Playback,
    pub adjust: f64,
    pub countdown: i32,
    pub timeout: bool,
    filter: FirstOrderFilter,
    pressed_at: Option<f64>,
    triggered: bool,
    tizi: bool,
    last_atc_bsd: String,
    jetlink_delay: JetlinkDelayHistory,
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
            last_atc_bsd: String::new(),
            jetlink_delay: JetlinkDelayHistory::default(),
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
        if let Some(db) = input.pressure.filter(|_| {
            self.playback.alert == 0
                && self.playback.atc_bsd_frame.is_none()
                && self.playback.jetlink_delay_frame.is_none()
        }) {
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
        if self.pressed_at.is_some_and(|at| input.now - at >= 2.)
            && !self.triggered
            && !input.enabled
        {
            self.triggered = true;
            return self.playback.update_alert(6);
        }
        if input.updated_selfdrive || input.updated_carrot {
            let mut alert = input.alert;
            // The lane-change event can end before its sentence does. Leave the countdown
            // unconsumed so the latest count can play after the first pass.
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
            return self.playback.update_alert_with_type(
                alert,
                if input.alert == 0 {
                    ""
                } else {
                    &input.alert_type
                },
            );
        }
        let missing = input.now - input.selfdrive_received;
        if missing > 5. && input.enabled && missing - 5. < 10. {
            self.playback.update_alert(5);
            self.timeout = true;
        } else if self.timeout {
            self.playback.update_alert(0);
            self.timeout = false;
        }
        None
    }

    pub(crate) fn step_atc_bsd(&mut self, atc: Option<(&str, bool)>, selfdrive_ready: bool) {
        let Some((id, detected)) =
            atc.filter(|_| selfdrive_ready && self.playback.alert == 0 && !self.timeout)
        else {
            self.playback.atc_bsd_frame = None;
            return;
        };
        // Keep the episode through brief loss of carState, BSD or relight confirmation.
        if self.last_atc_bsd == id {
            return;
        }
        self.playback.atc_bsd_frame = None;
        if detected {
            id.clone_into(&mut self.last_atc_bsd);
            self.playback.atc_bsd_frame = Some(0);
            self.playback.jetlink_delay_frame = None;
        }
    }

    pub(crate) fn step_jetlink_delay(
        &mut self,
        now: u64,
        model: Option<JetlinkDelay<'_>>,
        selfdrive_ready: bool,
    ) {
        let new_episode = model.is_some_and(|model| self.jetlink_delay.observe(now, model));
        if !selfdrive_ready
            || self.playback.alert != 0
            || self.timeout
            || self.playback.atc_bsd_frame.is_some()
        {
            self.playback.jetlink_delay_frame = None;
        } else if new_episode
            && self.playback.jetlink_delay_frame.is_none()
            && !self.playback.jetlink_delay_samples.is_empty()
        {
            self.playback.jetlink_delay_frame = Some(0);
            self.jetlink_delay.announced_at = Some(now);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{Input, JetlinkDelay, Playback, Policy, Sound, LANE_CHANGE};

    const MS: u64 = 1_000_000;

    fn delay_policy() -> Policy {
        let mut policy = Policy::new(
            vec![
                Sound {
                    alert: 5,
                    samples: vec![0.75; 2],
                    loops: None,
                },
                Sound {
                    alert: 28,
                    samples: vec![0.25],
                    loops: Some(1),
                },
            ],
            false,
        );
        policy.playback.volume = 1.;
        policy.playback.jetlink_delay_samples = vec![0.5, -0.5];
        policy
    }

    #[test]
    fn atc_bsd_triggers_on_either_overlap_edge_and_plays_once_per_hold() {
        let mut policy = delay_policy();
        policy.playback.atc_bsd_samples = vec![0.25; 2];
        policy.step_atc_bsd(Some(("left:1", false)), true);
        assert_eq!(output(&mut policy), [0.; 3]);
        policy.step_atc_bsd(Some(("left:1", true)), true);
        assert_eq!(output(&mut policy), [0.25, 0.25, 0.]);
        for atc in [Some(("left:1", false)), None, Some(("left:1", true))] {
            policy.step_atc_bsd(atc, true);
            assert_eq!(output(&mut policy), [0.; 3]);
        }
        policy.step_atc_bsd(Some(("right:2", true)), true);
        assert_eq!(output(&mut policy), [0.25, 0.25, 0.]);
    }

    #[test]
    fn atc_bsd_preempts_delay_yields_to_alerts_and_stops_on_cancellation() {
        let mut policy = delay_policy();
        policy.playback.atc_bsd_samples = vec![0.25; 6];
        delay(&mut policy, 1_000, 0, "peer", true);
        delay(&mut policy, 2_000, 2_000, "peer", true);
        policy.step_atc_bsd(Some(("left:1", true)), true);
        assert_eq!(output(&mut policy), [0.25; 3]);

        policy.step(&Input {
            updated_selfdrive: true,
            alert: 5,
            ..Input::default()
        });
        policy.step_atc_bsd(Some(("left:1", true)), false);
        assert_eq!(output(&mut policy), [0.75; 3]);
        policy.step(&Input {
            updated_selfdrive: true,
            ..Input::default()
        });
        policy.step_atc_bsd(Some(("left:1", true)), true);
        assert_eq!(output(&mut policy), [0.; 3]);

        policy.step_atc_bsd(Some(("right:2", true)), true);
        delay(&mut policy, 12_000, 12_000, "peer", true);
        assert_eq!(output(&mut policy), [0.25; 3]);
        policy.step_atc_bsd(None, true);
        assert_eq!(output(&mut policy), [0.; 3]);
        policy.step_atc_bsd(Some(("right:2", true)), true);
        assert_eq!(output(&mut policy), [0.; 3]);
    }

    #[test]
    fn atc_bsd_waits_only_while_overlap_stays_live_during_an_alert() {
        let mut policy = delay_policy();
        policy.playback.atc_bsd_samples = vec![0.25; 2];
        policy.playback.update_alert(5);
        policy.step_atc_bsd(Some(("left:1", true)), true);
        assert_eq!(output(&mut policy), [0.75; 3]);
        policy.playback.update_alert(0);
        policy.step_atc_bsd(Some(("left:1", false)), true);
        assert_eq!(output(&mut policy), [0.; 3]);
        policy.step_atc_bsd(Some(("left:1", true)), true);
        assert_eq!(output(&mut policy), [0.25, 0.25, 0.]);
    }

    fn delay(policy: &mut Policy, now: u64, stamp: u64, generation: &str, ready: bool) {
        policy.step_jetlink_delay(
            now * MS,
            Some(JetlinkDelay {
                generation,
                model_time: now * MS,
                delay_time: stamp * MS,
            }),
            ready,
        );
    }

    fn output(policy: &mut Policy) -> [f32; 3] {
        let mut block = [99.; 3];
        policy.playback.render(&mut block).unwrap();
        block
    }

    #[test]
    fn real_delay_phrase_renders_once_across_callback_boundaries() {
        let mut policy = delay_policy();
        policy.playback.jetlink_delay_samples =
            crate::wave::mono_48k(include_bytes!("../assets/jetlink_delay_ko.wav")).unwrap();
        let n = policy.playback.jetlink_delay_samples.len();
        assert!((24_000..=96_000).contains(&n));
        delay(&mut policy, 1_000, 0, "jetson", true);
        delay(&mut policy, 1_050, 1_049, "jetson", true);
        let mut rendered = Vec::new();
        for k in 0..n.div_ceil(4096) + 1 {
            delay(&mut policy, 1_060 + k as u64 * 85, 1_049, "jetson", true);
            let mut block = [0.; 4096];
            policy.playback.render(&mut block).unwrap();
            rendered.extend(block);
        }
        assert_eq!(rendered[..n], policy.playback.jetlink_delay_samples);
        assert!(rendered[n..].iter().all(|&s| s == 0.));
    }

    #[test]
    fn retained_duplicate_out_of_order_and_stale_delays_are_silent() {
        let mut policy = delay_policy();
        delay(&mut policy, 1_000, 990, "first", true);
        delay(&mut policy, 1_050, 990, "first", true);
        assert_eq!(output(&mut policy), [0.; 3]);

        delay(&mut policy, 3_000, 3_000, "first", true);
        assert_eq!(output(&mut policy), [0.5, -0.5, 0.]);
        delay(&mut policy, 3_100, 3_000, "first", true);
        delay(&mut policy, 3_110, 2_999, "first", true);
        delay(&mut policy, 20_000, 19_499, "first", true);
        delay(&mut policy, 20_050, 20_051, "first", true);
        assert_eq!(output(&mut policy), [0.; 3]);

        delay(&mut policy, 22_000, 22_000, "second", true);
        delay(&mut policy, 22_100, 22_000, "second", true);
        delay(&mut policy, 24_000, 24_000, "", true);
        delay(&mut policy, 24_010, 24_000, "second", true);
        assert_eq!(output(&mut policy), [0.; 3]);
        delay(&mut policy, 26_000, 26_000, "second", true);
        assert_eq!(output(&mut policy), [0.5, -0.5, 0.]);
    }

    #[test]
    fn repeat_requires_both_two_seconds_of_quiet_and_ten_seconds_between_voices() {
        let mut policy = delay_policy();
        delay(&mut policy, 1_000, 0, "peer", true);
        delay(&mut policy, 2_000, 2_000, "peer", true);
        assert_eq!(output(&mut policy), [0.5, -0.5, 0.]);

        delay(&mut policy, 10_000, 10_000, "peer", true);
        delay(&mut policy, 11_999, 11_999, "peer", true);
        delay(&mut policy, 13_998, 13_998, "peer", true);
        assert_eq!(output(&mut policy), [0.; 3]);
        delay(&mut policy, 15_998, 15_998, "peer", true);
        assert_eq!(output(&mut policy), [0.5, -0.5, 0.]);
        delay(&mut policy, 25_998, 25_998, "peer", true);
        assert_eq!(output(&mut policy), [0.5, -0.5, 0.]);
    }

    #[test]
    fn urgent_alert_preempts_and_countdown_drops_delay_without_queuing_it() {
        let mut policy = delay_policy();
        delay(&mut policy, 1_000, 0, "peer", true);
        delay(&mut policy, 2_000, 2_000, "peer", true);
        let mut first = [0.];
        policy.playback.render(&mut first).unwrap();
        assert_eq!(first, [0.5]);

        policy.step(&Input {
            updated_selfdrive: true,
            alert: 5,
            ..Input::default()
        });
        policy.step_jetlink_delay(2_050 * MS, None, false);
        assert_eq!(output(&mut policy), [0.75; 3]);
        policy.step(&countdown(5));
        delay(&mut policy, 12_000, 12_000, "peer", true);
        assert_eq!(output(&mut policy), [0.25, 0., 0.]);
        policy.step(&countdown(100));
        delay(&mut policy, 12_100, 12_000, "peer", true);
        assert_eq!(output(&mut policy), [0.; 3]);
        delay(&mut policy, 14_000, 14_000, "peer", false);
        delay(&mut policy, 14_100, 14_000, "peer", true);
        assert_eq!(output(&mut policy), [0.; 3]);

        policy.step(&Input {
            now: 16.,
            selfdrive_received: 10.,
            enabled: true,
            ..Input::default()
        });
        delay(&mut policy, 16_000, 16_000, "peer", false);
        assert_eq!(output(&mut policy), [0.75; 3]);
        policy.step(&Input {
            now: 16.1,
            selfdrive_received: 16.1,
            ..Input::default()
        });
        delay(&mut policy, 16_100, 16_000, "peer", true);
        assert_eq!(output(&mut policy), [0.; 3]);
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
        let sound = |alert, loops| Sound {
            alert,
            samples: vec![1.; 100],
            loops,
        };
        let mut policy = Policy::new(
            vec![
                sound(LANE_CHANGE, None),
                sound(28, Some(1)),
                sound(29, Some(1)),
                sound(30, Some(1)),
                sound(5, None),
            ],
            false,
        );
        policy.countdown = 100;
        assert_eq!(policy.playback.update_alert(LANE_CHANGE), None);
        policy.playback.render(&mut [0.; 20]).unwrap();
        policy
    }

    fn countdown(countdown: i32) -> Input {
        Input {
            updated_carrot: true,
            countdown,
            ..Input::default()
        }
    }

    #[test]
    fn countdown_waits_for_the_first_pass_and_plays_only_the_latest_count() {
        let mut policy = lane_sentence();
        policy.step(&countdown(7));
        assert_eq!(
            (
                policy.playback.alert,
                policy.playback.frame,
                policy.countdown
            ),
            (LANE_CHANGE, 20, 100)
        );
        policy.playback.render(&mut [0.; 79]).unwrap();
        policy.step(&countdown(6));
        assert_eq!(
            (
                policy.playback.alert,
                policy.playback.frame,
                policy.countdown
            ),
            (LANE_CHANGE, 99, 100)
        );
        policy.playback.render(&mut [0.; 1]).unwrap();
        policy.step(&countdown(5));
        assert_eq!(
            (
                policy.playback.alert,
                policy.playback.frame,
                policy.countdown
            ),
            (28, 0, 5)
        );
    }

    #[test]
    fn a_countdown_that_ends_during_the_lane_sentence_is_not_replayed() {
        let mut policy = lane_sentence();
        policy.step(&countdown(7));
        policy.playback.render(&mut [0.; 80]).unwrap();
        policy.step(&countdown(100));
        assert_eq!((policy.playback.alert, policy.countdown), (0, 100));
    }

    #[test]
    fn an_urgent_alert_interrupts_the_lane_sentence_with_a_countdown_waiting() {
        let mut policy = lane_sentence();
        policy.step(&countdown(7));
        let alert_type = "driverDistracted3/permanent";
        policy.step(&Input {
            updated_selfdrive: true,
            alert: 5,
            alert_type: alert_type.into(),
            countdown: 7,
            ..Input::default()
        });
        assert_eq!(
            (
                policy.playback.alert,
                policy.playback.frame,
                policy.countdown
            ),
            (5, 0, 100)
        );
        assert_eq!(policy.playback.alert_type, alert_type);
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
