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
        use StateTopic::{CarState, ControlsState, DeviceState};
        let stream = Self {
            boot_ns: Some(|| {
                let now = clock_gettime(ClockId::Boottime);
                now.tv_sec as u64 * 1_000_000_000 + now.tv_nsec as u64
            }),
            ..Self::new(&[CarState, ControlsState, DeviceState])
        };
        (stream.clone(), stream.receive(socket))
    }

    async fn receive(self, socket: UnixDatagram) -> std::io::Result<()> {
        // Reserve a byte to distinguish an exact fit from a truncated datagram.
        let mut buf = [0; MAX_CAPTURE_BYTES + 1];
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
            return false;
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
            } => Reading::Car {
                v_ego: Some(v_ego),
                a_ego,
                steering_angle_deg,
                gear_shifter,
                cruise_speed_mps,
            },
            Value::Curvature(value) => Reading::Controls {
                curvature: Some(value),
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
