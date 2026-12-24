use serde_json::{Value, json};
use std::{collections::BTreeMap, net::IpAddr, sync::Arc, time::Duration};
use tokio::time::Instant;

const REPORT_TTL: Duration = Duration::from_secs(15);
const MAX_PEERS: usize = 8;

#[derive(Clone, Default)]
pub(super) struct Diagnostics(BTreeMap<IpAddr, (Instant, Arc<Value>)>);

impl Diagnostics {
    fn expire(&mut self) {
        self.0.retain(|_, (at, _)| at.elapsed() < REPORT_TTL);
    }

    pub(super) fn record(&mut self, peer: IpAddr, value: Value) {
        self.expire();
        if self.0.len() == MAX_PEERS && !self.0.contains_key(&peer) {
            let oldest = self.0.iter().min_by_key(|(_, (at, _))| *at).unwrap();
            let key = *oldest.0;
            self.0.remove(&key);
        }
        self.0.insert(peer, (Instant::now(), Arc::new(value)));
    }

    // Only copy Arc handles while holding the viewer's lock.
    pub(super) fn snapshot(&mut self) -> Self {
        self.expire();
        self.clone()
    }

    pub(super) fn into_json(self) -> Value {
        self.0
            .into_iter()
            .map(|(peer, (at, value))| {
                let mut report = Arc::unwrap_or_clone(value);
                report["peer"] = json!(peer);
                report["ageMs"] = json!(at.elapsed().as_millis() as u64);
                report
            })
            .collect()
    }
}

// A snapshot of the current map subscription. Count the current GOP without
// retaining the video itself: new viewers always wait for their own IDR.
#[derive(Clone, Copy, Default)]
pub(super) struct MapStream {
    pub last: Option<Instant>,
    pub configs: u64,
    pub segments: u64,
    pub error: &'static str,
    frames: u64,
    keyframes: u64,
    sequence: u64,
    source_ms: u64,
    delta_ms: Option<i64>,
    wire_bytes: usize,
    keyframe_at: Option<Instant>,
}

impl MapStream {
    #[cfg(target_os = "linux")]
    pub(super) fn observe(&mut self, meta: &Value, bytes: usize, stamp: u64, keyframe: bool) {
        self.frames += 1;
        if keyframe {
            self.keyframes += 1;
            self.keyframe_at = Some(Instant::now());
        }
        self.sequence = meta["sequence"].as_u64().unwrap_or_default();
        self.delta_ms = if self.source_ms != 0 && stamp != 0 {
            i64::try_from(i128::from(stamp) - i128::from(self.source_ms)).ok()
        } else {
            None
        };
        self.source_ms = stamp;
        // Size of the original CNWB input, before rewriting it for fMP4.
        self.wire_bytes = 9 + serde_json::to_vec(meta).expect("JSON value").len() + bytes;
    }

    pub(super) fn status(&self) -> Value {
        let initialized = self.segments > 0;
        let active = initialized
            && self
                .last
                .is_some_and(|at| at.elapsed() < super::session::FRESH);
        json!({
            "configPresent": initialized,
            "gopFrames": self.segments,
            "configMessages": self.configs,
            "frames": self.frames,
            "keyframes": self.keyframes,
            "lastSequence": self.sequence,
            "lastSourceTimestampMs": self.source_ms,
            "sourceDeltaMs": self.delta_ms,
            "lastWireBytes": self.wire_bytes,
            "keyframeAgeMs": self.keyframe_at.map(|at| at.elapsed().as_millis() as u64),
            "webPipeline": {
                "mode": if active { "server-fmp4" } else { "server-fmp4-waiting" },
                "available": cfg!(target_os = "linux"),
                "active": active,
                "initializationPresent": initialized,
                "gopSegments": self.segments,
                "error": self.error,
            }
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test(start_paused = true)]
    async fn diagnostics_replace_by_peer_evict_oldest_and_expire_independently() {
        let mut reports = Diagnostics::default();
        for n in 1..=MAX_PEERS {
            reports.record([127, 0, 0, n as u8].into(), json!({"n": n}));
            tokio::time::advance(Duration::from_millis(100)).await;
        }
        let forged = json!({"peer": "spoofed", "ageMs": 999, "n": 0});
        reports.record([127, 0, 0, 1].into(), forged);
        reports.record([127, 0, 0, 100].into(), json!({}));
        let all = reports.snapshot().into_json();
        assert_eq!(all.as_array().unwrap().len(), MAX_PEERS);
        assert_eq!(all[0], json!({"peer":"127.0.0.1","ageMs":0,"n":0}));
        assert_eq!(all[1]["peer"], "127.0.0.3");
        tokio::time::advance(REPORT_TTL - Duration::from_millis(10)).await;
        assert_eq!(reports.snapshot().into_json().as_array().unwrap().len(), 2);
        tokio::time::advance(Duration::from_millis(10)).await;
        assert_eq!(reports.snapshot().into_json(), json!([]));
    }
}
