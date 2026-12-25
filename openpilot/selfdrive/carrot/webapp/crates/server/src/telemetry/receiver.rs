//! Host-supplied local socket. Independent of HTTP, browser count and msgq ABI.
use super::Telemetry;
use carrot_protocol::stream::{Reading, StateTopic};
use cereal_bridge::{Capture, MAX_CAPTURE_BYTES, Value};
use rustix::time::{ClockId, clock_gettime};
use tokio::net::UnixDatagram;

impl Telemetry {
    /// Only a host that supplies the local collector socket can enable this clock.
    /// Dropping the returned future stops ingestion and closes the socket.
    pub fn from_collector(
        socket: UnixDatagram,
    ) -> (Self, impl Future<Output = std::io::Result<()>>) {
        use StateTopic::{
            Accelerometer, CarControl, CarState, CarrotMan, ControlsState, DeviceState,
            LiveCalibration, LongitudinalPlan, ModelV2, RadarState, RoadCameraState,
            SelfdriveState, UiDebug,
        };
        let stream = Self {
            boot_ns: Some(|| {
                let now = clock_gettime(ClockId::Boottime);
                now.tv_sec as u64 * 1_000_000_000 + now.tv_nsec as u64
            }),
            ..Self::new(&[
                CarState,
                ControlsState,
                DeviceState,
                RoadCameraState,
                LiveCalibration,
                UiDebug,
                SelfdriveState,
                CarrotMan,
                ModelV2,
                RadarState,
                CarControl,
                LongitudinalPlan,
                Accelerometer,
            ])
        };
        (stream.clone(), stream.receive(socket))
    }

    async fn receive(self, socket: UnixDatagram) -> std::io::Result<()> {
        // Reserve a byte to distinguish an exact fit from a truncated datagram.
        let mut buf = vec![0; MAX_CAPTURE_BYTES + 1];
        loop {
            let len = socket.recv(&mut buf).await?;
            if len <= MAX_CAPTURE_BYTES {
                self.ingest(&buf[..len]);
            }
        }
    }

    fn ingest(&self, data: &[u8]) -> bool {
        let Ok(Capture {
            received_ns,
            sample,
        }) = serde_json::from_slice(data)
        else {
            return serde_json::from_slice(data).is_ok_and(|capture| self.observe_manager(capture));
        };
        if sample.log_mono_time == 0 {
            return false;
        }
        let reading = match sample.value {
            Value::SpeedMps(speed) => Reading::speed_only(speed),
            Value::Car {
                v_ego,
                a_ego,
                steering_angle_deg,
                gear_shifter,
                cruise_speed_mps,
                cluster,
                ..
            } => Reading::Car {
                v_ego: Some(v_ego),
                a_ego,
                steering_angle_deg,
                gear_shifter,
                cruise_speed_mps,
                cluster,
            },
            Value::Controls {
                curvature,
                lateral_output,
                active_lane_line,
            } => Reading::Controls {
                curvature: Some(curvature),
                lateral_output,
                active_lane_line,
            },
            Value::CarControl {
                lat_active,
                long_active,
            } => Reading::CarControl {
                lat_active,
                long_active,
            },
            Value::Plan {
                driving_mode,
                traffic_light,
                cruise_target_kph,
            } => Reading::Plan {
                driving_mode,
                traffic_light,
                cruise_target_kph,
            },
            Value::Scene(reading @ (Reading::Model { .. } | Reading::Radar { .. })) => reading,
            Value::Scene(_) => return false,
            Value::UiDebug { recording } => Reading::UiDebug { recording },
            Value::SelfdriveState {
                alert,
                enabled,
                prompt_sequence,
                gap,
            } => Reading::SelfdriveState {
                alert,
                enabled,
                prompt_sequence,
                gap,
            },
            Value::CarrotMan {
                countdown,
                speed_limit_kph,
                desired_speed_kph,
                desired_source,
                traffic_light,
            } => Reading::CarrotMan {
                countdown,
                speed_limit_kph,
                desired_speed_kph,
                desired_source,
                traffic_light,
            },
            Value::RoadCamera {
                frame_id,
                timestamp_sof,
                timestamp_eof,
                sensor,
            } => Reading::RoadCamera {
                frame_id,
                timestamp_sof: timestamp_sof.to_string(),
                timestamp_eof: timestamp_eof.to_string(),
                sensor,
            },
            Value::LiveCalibration {
                calibrated,
                out_of_range,
                rpy_calib,
            } => Reading::LiveCalibration {
                calibrated,
                out_of_range,
                rpy_calib,
            },
            Value::Accelerometer {
                acceleration,
                shake,
            } => Reading::Accelerometer {
                acceleration,
                shake,
            },
            Value::Device {
                memory_usage_percent,
                free_space_percent,
                cpu_temp_c,
                device_type,
                started,
            } => Reading::Device {
                memory_usage_percent,
                free_space_percent,
                cpu_temp_c,
                device_type,
                started,
            },
        };
        self.publish(sample.log_mono_time, received_ns, sample.valid, reading)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cereal_bridge::Sample;
    use std::sync::atomic::{AtomicU64, Ordering::Relaxed};

    #[tokio::test]
    async fn manager_is_private_and_gaps_reset_even_without_scheduler_polls() {
        use cereal_bridge::ManagerCapture;
        static NOW: AtomicU64 = AtomicU64::new(0);
        let (mut stream, _receiver) = Telemetry::from_collector(UnixDatagram::unbound().unwrap());
        stream.boot_ns = Some(|| NOW.load(Relaxed));
        let scheduler = stream.clone();
        let topics = stream.topics();
        let offer = |source_ms: u64, now_ms: u64, valid| {
            NOW.store(now_ms * 1_000_000, Relaxed);
            stream.ingest(
                &serde_json::to_vec(&ManagerCapture::ManagerState {
                    log_mono_time: source_ms * 1_000_000,
                    received_ns: now_ms * 1_000_000,
                    valid,
                })
                .unwrap(),
            )
        };
        let heartbeat = |ms| assert!(offer(ms, ms, true));
        assert!(!scheduler.manager_ready());
        for ms in (1000..=10_000).step_by(1000) {
            heartbeat(ms);
        }
        assert!(!offer(10_000, 11_000, true));
        assert!(!scheduler.manager_ready());
        heartbeat(11_000);
        assert!(scheduler.manager_ready());
        assert_eq!(stream.topics(), topics);
        assert!(
            stream
                .snapshot(&topics, &mut Default::default(), true)
                .unwrap()
                .is_empty()
        );

        NOW.store(13_500_000_000, Relaxed);
        assert!(!scheduler.manager_ready());
        assert!(!offer(11_000, 13_500, true));
        heartbeat(13_500);
        assert!(!scheduler.manager_ready());
        // A second gap occurs entirely inside one remote operation.
        for ms in (17_000..=26_000).step_by(1000) {
            heartbeat(ms);
        }
        assert!(!scheduler.manager_ready());
        heartbeat(27_000);
        assert!(scheduler.manager_ready());
        assert!(offer(27_500, 27_500, false));
        assert!(!scheduler.manager_ready());
        assert!(!offer(27_500, 28_000, true));
        for ms in (28_000..=38_000).step_by(1000) {
            heartbeat(ms);
        }
        assert!(scheduler.manager_ready());
        assert!(stream.ingest(&serde_json::to_vec(&ManagerCapture::ManagerLost).unwrap()));
        assert!(!scheduler.manager_ready());
        assert!(!offer(38_000, 38_100, true));
        assert!(!offer(39_000, 38_100, true));
        // Delayed backlog cannot count toward the 10s of live observations.
        for ms in (39_000..=49_000).step_by(1000) {
            assert!(offer(ms, 49_000, true));
        }
        assert!(!scheduler.manager_ready());
    }

    #[tokio::test(start_paused = true)]
    async fn frame_capture_honors_event_validity_and_separate_source_periods() {
        let (mut stream, _receiver) = Telemetry::from_collector(UnixDatagram::unbound().unwrap());
        static CLOCK: AtomicU64 = AtomicU64::new(100);
        stream.boot_ns = Some(|| CLOCK.load(Relaxed));
        let topics = [StateTopic::RoadCameraState, StateTopic::LiveCalibration];
        let capture = |time, valid, value| {
            serde_json::to_vec(&Capture {
                received_ns: time,
                sample: Sample {
                    log_mono_time: time,
                    valid,
                    value,
                },
            })
            .unwrap()
        };
        let camera = || Value::RoadCamera {
            frame_id: u32::MAX,
            timestamp_sof: 10,
            timestamp_eof: 20,
            sensor: None,
        };
        assert!(stream.ingest(&capture(99, false, camera())));
        let mut view = Default::default();
        let invalid = stream.snapshot(&topics, &mut view, false).unwrap();
        assert!(!invalid[0].valid && invalid[0].payload.is_none());
        assert!(stream.ingest(&capture(100, true, camera())));
        assert!(stream.ingest(&capture(
            100,
            true,
            Value::LiveCalibration {
                calibrated: true,
                out_of_range: false,
                rpy_calib: [0.; 3],
            }
        )));
        let live = stream.snapshot(&topics, &mut view, false).unwrap();
        assert_eq!(
            live[0].payload,
            Some(Reading::RoadCamera {
                frame_id: u32::MAX,
                timestamp_sof: "10".into(),
                timestamp_eof: "20".into(),
                sensor: None,
            })
        );
        CLOCK.store(500_000_100, Relaxed);
        let delayed = stream.snapshot(&topics, &mut view, false).unwrap();
        assert!(delayed[0].stale && delayed[0].payload.is_none());
        assert_eq!(
            delayed[1].payload,
            Some(Reading::LiveCalibration {
                calibrated: true,
                out_of_range: false,
                rpy_calib: [0.; 3],
            })
        );
        CLOCK.store(2_500_000_100, Relaxed);
        assert!(stream.snapshot(&topics, &mut view, false).unwrap()[1].stale);
    }

    #[tokio::test(start_paused = true)]
    async fn delayed_delivery_does_not_restart_the_source_clock() {
        let topics = [StateTopic::CarState];
        static CLOCK: AtomicU64 = AtomicU64::new(19_000_000);
        let stream = Telemetry {
            boot_ns: Some(|| CLOCK.load(Relaxed)),
            ..Telemetry::new(&topics)
        };
        let bytes = serde_json::to_vec(&Capture {
            received_ns: 20_000_000,
            sample: Sample {
                log_mono_time: 10_000_000,
                valid: true,
                value: Value::SpeedMps(0.0),
            },
        })
        .unwrap();
        assert!(!stream.ingest(&bytes));
        CLOCK.store(70_000_000, Relaxed);
        assert!(!stream.ingest(&bytes[..bytes.len() - 1]));
        assert!(stream.ingest(&bytes));
        assert_eq!(
            stream
                .snapshot(&topics, &mut Default::default(), true)
                .unwrap()[0]
                .age_ms,
            60
        );
        // Advance only the boot clock, as during suspend.
        CLOCK.store(110_000_000, Relaxed);
        assert!(!stream.ingest(&bytes));
        let sample = stream
            .snapshot(&topics, &mut Default::default(), true)
            .unwrap()
            .pop()
            .unwrap();
        assert_eq!(sample.received_monotonic_ms, 20);
        assert_eq!(sample.age_ms, 100);
        assert!(sample.stale && sample.payload.is_none());
    }
}
