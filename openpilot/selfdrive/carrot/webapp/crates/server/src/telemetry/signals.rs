//! Scheduler inputs only. The manager heartbeat never enters the stream map.
use super::{Duration, Instant, Reading, StateTopic, Telemetry};
use crate::update::RebootSignals;
#[cfg(target_os = "linux")]
use cereal_bridge::ManagerCapture;

#[cfg(target_os = "linux")]
#[derive(Default)]
pub(super) struct Manager {
    last_ns: u64,
    since_ns: Option<u64>,
}

#[cfg(target_os = "linux")]
impl Manager {
    fn fresh(&self, now: u64) -> bool {
        self.last_ns != 0
            && now
                .checked_sub(self.last_ns)
                .is_some_and(|age| age < 2_500_000_000)
    }
}

impl Telemetry {
    #[cfg(target_os = "linux")]
    pub(super) fn observe_manager(&self, capture: ManagerCapture) -> bool {
        let (Some(clock), Ok(mut manager)) = (self.boot_ns, self.manager.lock()) else {
            return false;
        };
        let ManagerCapture::ManagerState {
            log_mono_time,
            received_ns,
            valid,
        } = capture
        else {
            manager.since_ns = None;
            return true;
        };
        let now = clock();
        if log_mono_time == 0 || log_mono_time > received_ns || received_ns > now {
            manager.since_ns = None;
            return false;
        }
        if log_mono_time <= manager.last_ns {
            return false;
        }
        // Check the previous source against the current clock *before* replacing
        // it. A paused receiver cannot bridge a gap by draining buffered frames.
        if !manager.fresh(now) {
            manager.since_ns = None;
        }
        manager.last_ns = log_mono_time;
        if valid && manager.fresh(now) {
            manager.since_ns.get_or_insert(now);
        } else {
            manager.since_ns = None;
        }
        true
    }

    pub(crate) fn manager_ready(&self) -> bool {
        #[cfg(target_os = "linux")]
        if let (Some(clock), Ok(manager)) = (self.boot_ns, self.manager.lock()) {
            // Require a new heartbeat covering the full observation interval.
            // Neither repeated queries nor a duplicate can finish the warmup.
            return manager.fresh(clock())
                && manager
                    .since_ns
                    .is_some_and(|since| manager.last_ns.saturating_sub(since) >= 10_000_000_000);
        }
        false
    }

    pub(crate) fn reboot_signals(&self) -> Option<RebootSignals> {
        let slots = self.slots.lock().ok()?;
        let now = Instant::now();
        let boot_ns = self.boot_ns.map(|clock| clock());
        // Ten service periods, independent of the longer UI sound timeout.
        let live = |topic, ttl_ms| {
            let entry = slots.get(&topic)?.as_ref()?;
            (entry.valid
                && entry.source_ns != 0
                && boot_ns.is_none_or(|ns| ns >= entry.received_ns)
                && entry.age(now, boot_ns) < Duration::from_millis(ttl_ms))
            .then_some(&entry.reading)
        };
        let engaged = match live(StateTopic::SelfdriveState, 100) {
            Some(Reading::SelfdriveState { enabled, .. }) => Some(*enabled),
            _ => None,
        };
        let parked = match live(StateTopic::CarState, 100) {
            Some(Reading::Car {
                gear_shifter: Some(gear),
                ..
            }) => {
                // Native gear names come from the pinned Cap'n Proto enum.
                let gear = gear.trim().rsplit('.').next()?;
                (!gear.is_empty() && !gear.eq_ignore_ascii_case("unknown"))
                    .then(|| gear.eq_ignore_ascii_case("park"))
            }
            _ => None,
        };
        let started = match live(StateTopic::DeviceState, 5000) {
            Some(Reading::Device { started, .. }) => Some(*started),
            _ => None,
        };
        (engaged.is_some() || parked.is_some() || started.is_some()).then_some(RebootSignals {
            engaged,
            parked,
            started,
        })
    }
}

#[tokio::test(start_paused = true)]
async fn reboot_inputs_expire_independently_and_never_infer_park_or_offroad() {
    use StateTopic::{CarState, DeviceState, SelfdriveState};
    let stream = Telemetry::new(&[CarState, DeviceState, SelfdriveState]);
    assert!(!stream.manager_ready());
    assert!(stream.reboot_signals().is_none());
    let state = |enabled| Reading::SelfdriveState {
        enabled,
        alert: 0,
        prompt_sequence: 0,
        gap: None,
    };
    let device = |started| Reading::Device {
        started,
        device_type: String::new(),
        memory_usage_percent: None,
        free_space_percent: None,
        cpu_temp_c: vec![],
    };
    assert!(stream.publish(1, 1, true, Reading::speed_only(0.)));
    assert!(stream.publish(1, 1, false, device(false)));
    assert!(stream.publish(1, 1, true, state(true)));
    let first = stream.reboot_signals().unwrap();
    assert_eq!(
        (first.parked, first.engaged, first.started),
        (None, Some(true), None)
    );
    assert!(stream.publish(2, 2, false, state(false)));
    assert!(stream.reboot_signals().is_none());
    assert!(stream.publish(3, 3, true, state(false)));
    assert!(stream.publish(
        3,
        3,
        true,
        Reading::Car {
            gear_shifter: Some("park".into()),
            v_ego: None,
            a_ego: None,
            steering_angle_deg: None,
            cruise_speed_mps: None,
            cluster: None,
        }
    ));
    assert!(stream.publish(3, 3, true, device(false)));
    let live = stream.reboot_signals().unwrap();
    assert_eq!(
        (live.parked, live.engaged, live.started),
        (Some(true), Some(false), Some(false))
    );
    tokio::time::advance(Duration::from_millis(100)).await;
    assert!(!stream.publish(3, 4, true, state(false)));
    let offroad = stream.reboot_signals().unwrap();
    assert_eq!(
        (offroad.parked, offroad.engaged, offroad.started),
        (None, None, Some(false))
    );
    tokio::time::advance(Duration::from_millis(4900)).await;
    assert!(stream.reboot_signals().is_none());
}
