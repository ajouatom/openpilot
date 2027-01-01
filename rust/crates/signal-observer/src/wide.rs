//! The first car in line stands under its lamps: above the road camera's picture, or too
//! large in it. While it stands there the wide camera's picture is read too, after every
//! other road picture. In place of every other one it made starts late: in 97 stops of
//! 12-14..12-29 18 came later, by 0.1 to 1.7 s.
use crate::{
    process::{Process, RoadPixels},
    runtime::{monotonic_ns, Error},
    transport,
    worker::{Capture, CapturePolicy},
};
use openpilot_msgq::{VisionClient, VisionStream};
use serde_json::{json, Value};
use std::time::Duration;

/// Every other road picture, 0.2 s, less half a frame for timestamp jitter.
const INTERVAL_NS: u64 = 175_000_000;

#[derive(Default)]
pub struct Wide {
    client: Option<VisionClient>,
    tracker: Process,
    bytes: Vec<u8>,
    capture: CapturePolicy,
    /// The road picture it was last read after.
    last_eof: Option<u64>,
    failed: bool,
    /// What the start guard reads, sent with the next road picture.
    pub latest: Option<Value>,
}
impl Wide {
    /// Whether to read it now, after the road picture of `eof_ns`.
    pub fn turn(&mut self, first_in_line: bool, eof_ns: u64) -> bool {
        if !first_in_line {
            if self.last_eof.is_some() {
                *self = Self {
                    client: self.client.take(),
                    ..Self::default()
                };
            }
            return false;
        }
        let due = !self.failed
            && self
                .last_eof
                .is_none_or(|last| eof_ns.abs_diff(last) >= INTERVAL_NS);
        if due {
            self.last_eof = Some(eof_ns);
        }
        due
    }
    /// Without a wide camera the road camera goes on alone for the rest of the stop.
    pub fn read(
        &mut self,
        pixels: &mut RoadPixels,
        horizon: Option<[f64; 3]>,
        session: &str,
        event: &mut impl FnMut(&str, Value) -> Result<(), Error>,
    ) -> Result<(), Error> {
        let outcome = self.look(pixels, horizon, session, event);
        if let Err(error) = outcome {
            self.failed = true;
            self.client = None;
            self.latest = None;
            event("signalWideFailed", json!({"error":error.to_string()}))?;
        }
        Ok(())
    }
    fn look(
        &mut self,
        pixels: &mut RoadPixels,
        horizon: Option<[f64; 3]>,
        session: &str,
        event: &mut impl FnMut(&str, Value) -> Result<(), Error>,
    ) -> Result<(), Error> {
        if self.client.is_none() {
            self.client = Some(VisionClient::new("camerad", VisionStream::WideRoad, true)?);
        }
        let client = self.client.as_mut().ok_or("wide client absent")?;
        if !client.is_connected() && !client.connect()? {
            return Err("no wide camera".into());
        }
        let Some(frame) = client.receive(Duration::from_millis(100))? else {
            return Ok(());
        };
        let meta = *frame.metadata();
        if (meta.width, meta.height) != (1344, 760) {
            return Err("unsupported wide camera".into());
        }
        let Capture::Process { .. } =
            self.capture
                .receive(meta.frame_id, meta.timestamp_eof, monotonic_ns())
        else {
            return Ok(());
        };
        self.bytes.resize(meta.len, 0);
        frame.copy_into(&mut self.bytes)?;
        if frame.descriptor()?.buffer_frame_id != u64::from(meta.frame_id) {
            return Ok(());
        }
        let result = self.tracker.process_road(
            pixels,
            &self.bytes,
            meta.stride,
            meta.uv_offset,
            meta.timestamp_eof as f64 / 1e9,
            horizon,
            true,
        )?;
        let record = json!({"stream":"wide","session":session,"frame_id":meta.frame_id,"timestamp_eof":meta.timestamp_eof,"tracks":result["tracks"]});
        self.latest = Some(transport::start(&record)?);
        event("signalWideShadow", record)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::worker::next_delay;
    const MS: u64 = 1_000_000;

    /// 60 s of the worker's loop on 20 Hz pictures, each there 20 ms after its exposure:
    /// how many road and wide ones it reads when they take this many ms.
    fn cadence(road_ms: u64, wide_ms: u64) -> (u32, u32) {
        let (mut capture, mut wide) = (CapturePolicy::default(), Wide::default());
        let (mut now, mut id, mut read) = (0, 0_u32, (0, 0));
        while now < 60_000 {
            id = (id + 1).max((now / 50) as u32);
            now = now.max(u64::from(id) * 50);
            let eof = (u64::from(id) * 50 + 1_000) * MS;
            if capture.early(id, eof) {
                // A dropped picture gives no turn.
                assert!(!wide.turn(true, eof));
                continue;
            }
            let start = now;
            assert!(matches!(
                capture.receive(id, eof, eof + (start - u64::from(id) * 50 + 20) * MS),
                Capture::Process { reset: false, .. }
            ));
            read.0 += 1;
            now += road_ms;
            if wide.turn(true, eof) {
                read.1 += 1;
                now += wide_ms;
            }
            let rest = next_delay((now - start) as f64 / 1e3, road_ms as f64 / 1e3, false);
            now += (rest * 1e3).round() as u64;
        }
        read
    }
    #[test]
    fn the_road_camera_keeps_10_hz_beside_the_wide_one_at_5() {
        // By day, at night, and the slowest tenth of the night's.
        for (road, wide) in [(24, 24), (28, 45), (34, 54)] {
            let (r, w) = cadence(road, wide);
            assert!((598..=600).contains(&r), "{road} {wide}: {r}");
            assert!((299..=300).contains(&w), "{road} {wide}: {w}");
        }
    }
    #[test]
    fn only_for_the_first_car() {
        let mut wide = Wide::default();
        let turns =
            |wide: &mut Wide, first| [10, 11, 12, 13].map(|i| wide.turn(first, i * 100 * MS));
        assert_eq!(turns(&mut wide, false), [false; 4]);
        assert_eq!(turns(&mut wide, true), [true, false, true, false]);
        wide.latest = Some(json!({}));
        assert_eq!(turns(&mut wide, false), [false; 4]);
        assert!(wide.latest.is_none());
        wide.turn(true, 0);
        wide.failed = true;
        assert_eq!(turns(&mut wide, true), [false; 4]);
        assert_eq!(turns(&mut wide, false), [false; 4]);
        assert!(!wide.failed);
    }
}
