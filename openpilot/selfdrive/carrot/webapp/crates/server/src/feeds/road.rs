//! The packet of the earlier web's road camera address: a big-endian length, its
//! JSON description, and the encoded picture. See `realtime/transports/camera_ws.py`.
use cereal_bridge::{Picture, ROAD};
use serde::Serialize;
use std::time::{Duration, SystemTime, UNIX_EPOCH};
use tokio::time::Instant;

/// The names and their order are the wire format.
#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct Meta<'a> {
    camera: &'a str,
    codec: &'a str,
    frame_id: u32,
    width: u32,
    height: u32,
    flags: u32,
    encode_id: u32,
    segment_id: u32,
    frame_type: &'a str,
    // The encoder's event carries no such field, so this was always null.
    timestamp_sof: Option<u64>,
    timestamp_eof: Option<u64>,
    key_frame: bool,
    size: usize,
    ts: f64,
}

#[derive(Default)]
pub(super) struct Road {
    codec: Option<String>,
    preferred: Option<Instant>,
}

impl Road {
    pub(super) fn pack(&mut self, service: &str, event: &[u8]) -> Option<Vec<u8>> {
        let now = Instant::now();
        if service == ROAD[0] {
            self.preferred = Some(now);
        } else if self
            .preferred
            .is_some_and(|last| now - last < Duration::from_secs(1))
        {
            // Two encoders cannot share one decoder.
            return None;
        }
        let picture = Picture::read(event)?;
        let (header, data) = (&picture.header, &picture.data);
        let size = header.len() + data.len();
        if self.codec.is_none() {
            self.codec = if size < 4096 {
                codec(&[&header[..], data].concat())
            } else {
                codec(&header[..header.len().min(256)])
            };
        }
        let key = picture.flags & 8 != 0
            || if header.is_empty() {
                key_picture(&data[..data.len().min(64)])
            } else {
                key_picture(header)
            };
        let time = SystemTime::now().duration_since(UNIX_EPOCH).ok()?;
        let meta = serde_json::to_vec(&Meta {
            camera: "road",
            codec: self.codec.as_deref().unwrap_or("avc1.640028"),
            frame_id: picture.frame_id,
            width: picture.width,
            height: picture.height,
            flags: picture.flags,
            encode_id: picture.encode_id,
            segment_id: picture.segment_id,
            frame_type: &picture.kind,
            timestamp_sof: None,
            timestamp_eof: None,
            key_frame: key,
            size,
            ts: time.as_secs_f64(),
        })
        .ok()?;
        let mut packet = Vec::with_capacity(4 + meta.len() + size);
        packet.extend((meta.len() as u32).to_be_bytes());
        for part in [&meta, header, data] {
            packet.extend_from_slice(part);
        }
        Some(packet)
    }
}

/// The first bytes of every H.264 unit but one that the end cuts off.
fn units(bytes: &[u8], least: usize) -> impl Iterator<Item = &[u8]> {
    let mut at = 0;
    std::iter::from_fn(move || {
        while at + least < bytes.len() {
            let rest = &bytes[at..];
            let start = match rest {
                [0, 0, 1, ..] => 3,
                [0, 0, 0, 1, ..] => 4,
                _ => {
                    at += 1;
                    continue;
                }
            };
            at += start;
            return Some(&bytes[at..]);
        }
        None
    })
}

pub(super) fn key_picture(bytes: &[u8]) -> bool {
    units(bytes, 5).any(|unit| unit[0] & 0x1f == 5)
}

pub(super) fn codec(bytes: &[u8]) -> Option<String> {
    units(bytes, 6).find_map(|unit| match unit {
        [kind, profile, constraints, level, ..] if kind & 0x1f == 7 => {
            Some(format!("avc1.{profile:02X}{constraints:02X}{level:02X}"))
        }
        _ => None,
    })
}
