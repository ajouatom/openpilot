use super::{
    NaviHub,
    fmp4::Muxer,
    session::{Demand, FRESH},
};
use axum::extract::ws::Message;
use serde_json::{Value, json};
use tokio::time::Instant;

// A new viewer starts at the next IDR. Retain only a recent decoder config
// across a handoff, never an unbounded video backlog.
#[derive(Default)]
pub(super) struct Pipeline {
    session: String,
    viewer: Option<u64>,
    config: Option<(Vec<u8>, u16, u16)>,
    mux: Muxer,
    last: Option<Instant>,
}

impl Pipeline {
    fn resume(&mut self) {
        self.mux = Muxer::default();
        if let Some((bytes, w, h)) = &self.config {
            let _ = self.mux.configure(bytes, *w, *h);
        }
    }

    pub(super) fn receive(
        &mut self,
        hub: &NaviHub,
        demand: Demand,
        mut meta: Value,
        payload: &[u8],
    ) {
        let Some(serial) = demand.media else { return };
        let Some(session) = meta["sessionId"].as_str() else {
            return;
        };
        if session != self.session {
            *self = Self {
                session: session.into(),
                ..Self::default()
            };
        }
        if self.viewer != Some(serial) || self.last.is_some_and(|at| at.elapsed() >= FRESH) {
            self.last = None;
            self.viewer = Some(serial);
            self.resume();
        }
        let clear = meta["present"] == false || meta["messageType"] == 4;
        if meta["kind"] == "image" {
            if clear || meta["messageType"] == 1 {
                hub.media(serial, wire(&meta, if clear { &[] } else { payload }), None);
            }
            return;
        }
        if !demand.map || meta["kind"] != "render" || meta["name"] != "map_main" {
            return;
        }
        self.last = Some(Instant::now());
        meta["type"] = json!("carrotNaviFmp4");
        meta["kind"] = json!("fmp4");
        if clear {
            self.config = None;
            self.resume();
            meta["messageType"] = json!(4);
            meta["present"] = json!(false);
            hub.media(serial, wire(&meta, &[]), Some(false));
            return;
        }
        if meta["messageType"] == 2 {
            let dimension = |key: &str| {
                meta[key]
                    .as_u64()
                    .and_then(|n| u16::try_from(n).ok())
                    .unwrap_or_default()
            };
            let (width, height) = (dimension("width"), dimension("height"));
            self.config = self
                .mux
                .configure(payload, width, height)
                .ok()
                .map(|_| (payload.to_vec(), width, height));
            return;
        }
        if meta["messageType"] != 3 || self.config.is_none() {
            return;
        }
        let ms = meta["sourceTimestampMillis"].as_u64().unwrap_or_default();
        let key = meta["flags"].as_u64().unwrap_or_default() & 1 != 0;
        let Ok(Some(segment)) = self.mux.push(payload, ms, key) else {
            return;
        };
        if let Some(init) = segment.init {
            let mut header = meta.clone();
            header["messageType"] = json!(2);
            header["mime"] = json!(segment.mime);
            header["flags"] = json!(0);
            header["frameCount"] = json!(0);
            header["durationMs"] = json!(0);
            if let Some((_, w, h)) = &self.config {
                header["width"] = json!(w);
                header["height"] = json!(h);
            }
            hub.media(serial, wire(&header, &init), None);
        }
        meta["durationMs"] = json!(segment.duration_ms);
        meta["frameCount"] = json!(1);
        meta["flags"] = json!(u8::from(segment.keyframe));
        meta["keyframeCount"] = meta["flags"].clone();
        hub.media(serial, wire(&meta, &segment.data), Some(true));
    }
}

fn wire(metadata: &Value, payload: &[u8]) -> Message {
    let mut bytes = Vec::with_capacity(512 + payload.len());
    bytes.extend_from_slice(b"CNWB\x01\0\0\0\0");
    serde_json::to_writer(&mut bytes, metadata).expect("JSON value");
    let len = (bytes.len() - 9) as u32;
    bytes[5..9].copy_from_slice(&len.to_be_bytes());
    bytes.extend_from_slice(payload);
    Message::Binary(bytes.into())
}
