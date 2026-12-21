//! Navigation media carried over the Jetlink link (wire message 0x4001,
//! `hud_navi.py`): the comma splits each `carrotNaviMedia` event into 32 KiB
//! pieces with a `<QQII` header (publisher epoch, event id, offset, event
//! length). `Assembler` rebuilds events; `Gate` drops H.264 deltas after a
//! lost event until that stream's next keyframe (`RemoteMediaSocket.drain`).
use std::collections::{BTreeMap, BTreeSet};

pub const HEADER_SIZE: usize = 24;
pub const CHUNK: usize = 32 * 1024;
pub const MAX_EVENT: usize = 1024 * 1024;
/// An event whose pieces take longer than this is abandoned.
const EVENT_SECONDS: f64 = 2.0;

#[derive(Default)]
pub(crate) struct Assembler {
    key: Option<(u64, u64, u32)>,
    data: Vec<u8>,
    started: f64,
}
impl Assembler {
    /// One piece; the whole event (epoch, id, bytes) once its last piece is in.
    pub fn feed(&mut self, packet: &[u8], now: f64) -> Option<(u64, u64, Vec<u8>)> {
        if !(HEADER_SIZE + 1..=HEADER_SIZE + CHUNK).contains(&packet.len()) {
            self.key = None;
            return None;
        }
        let word = |at: usize| u64::from_le_bytes(packet[at..at + 8].try_into().expect("8 bytes"));
        let half = |at: usize| u32::from_le_bytes(packet[at..at + 4].try_into().expect("4 bytes"));
        let (epoch, sequence, offset, total) = (word(0), word(8), half(16), half(20));
        let data = &packet[HEADER_SIZE..];
        let (offset_bytes, total_bytes) = (offset as usize, total as usize);
        if total_bytes == 0 || total_bytes > MAX_EVENT || offset_bytes + data.len() > total_bytes {
            self.key = None;
            return None;
        }
        let key = (epoch, sequence, total);
        if offset == 0 {
            self.key = Some(key);
            self.data.clear();
            self.started = now;
        }
        if self.key != Some(key)
            || offset_bytes != self.data.len()
            || !(0.0..EVENT_SECONDS).contains(&(now - self.started))
        {
            self.key = None;
            return None;
        }
        self.data.extend_from_slice(data);
        if self.data.len() != total_bytes {
            return None;
        }
        self.key = None;
        Some((epoch, sequence, std::mem::take(&mut self.data)))
    }
}

/// After a lost event every stream waits for a keyframe; so does a stream
/// whose own sequence skipped.
#[derive(Default)]
pub(crate) struct Gate {
    previous: Option<(u64, u64)>,
    waiting: BTreeSet<(String, String, String)>,
    sequences: BTreeMap<(String, String, String), u64>,
}
impl Gate {
    /// A whole event arrived (lost ones in between make everything wait).
    pub fn event(&mut self, epoch: u64, sequence: u64) {
        if self.previous != Some((epoch, sequence.wrapping_sub(1))) {
            self.lost();
        }
        self.previous = Some((epoch, sequence));
    }
    /// An event could not be read.
    pub fn lost(&mut self) {
        self.waiting.extend(self.sequences.keys().cloned());
    }
    /// Whether this media message should reach the decoder.
    pub fn admit(
        &mut self,
        key: &(String, String, String),
        message_type: u8,
        sequence: u64,
        keyframe: bool,
    ) -> bool {
        if !self.sequences.contains_key(key) && self.sequences.len() >= 64 {
            self.sequences.clear();
            self.waiting.clear();
        }
        let previous = self.sequences.insert(key.clone(), sequence);
        if message_type != 3 {
            return true;
        }
        if previous.is_none_or(|previous| sequence != previous.wrapping_add(1)) {
            self.waiting.insert(key.clone());
        }
        if keyframe {
            self.waiting.remove(key);
            true
        } else {
            !self.waiting.contains(key)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pieces(raw: &[u8], epoch: u64, sequence: u64) -> Vec<Vec<u8>> {
        raw.chunks(CHUNK)
            .enumerate()
            .map(|(index, chunk)| {
                let mut packet = Vec::new();
                packet.extend(epoch.to_le_bytes());
                packet.extend(sequence.to_le_bytes());
                packet.extend(u32::try_from(index * CHUNK).unwrap().to_le_bytes());
                packet.extend(u32::try_from(raw.len()).unwrap().to_le_bytes());
                packet.extend(chunk);
                packet
            })
            .collect()
    }

    #[test]
    fn assembler_rebuilds_multi_piece_events_and_drops_holes() {
        let raw: Vec<u8> = (0..CHUNK * 2 + 10)
            .map(|i| u8::try_from(i % 251).unwrap())
            .collect();
        let parts = pieces(&raw, 3, 9);
        let mut assembler = Assembler::default();
        assert!(assembler.feed(&parts[0], 0.0).is_none());
        assert!(assembler.feed(&parts[1], 0.1).is_none());
        assert_eq!(assembler.feed(&parts[2], 0.2), Some((3, 9, raw.clone())));
        // A missing middle piece loses the event.
        assert!(assembler.feed(&parts[0], 1.0).is_none());
        assert!(assembler.feed(&parts[2], 1.1).is_none());
        // Too slow.
        assert!(assembler.feed(&parts[0], 2.0).is_none());
        assert!(assembler.feed(&parts[1], 2.1).is_none());
        assert!(assembler.feed(&parts[2], 4.5).is_none());
        let small = pieces(b"hello", 3, 10);
        assert_eq!(
            assembler.feed(&small[0], 5.0),
            Some((3, 10, b"hello".to_vec()))
        );
    }

    #[test]
    fn gate_waits_for_keyframe_after_a_gap() {
        let key = || ("s".to_owned(), "render".to_owned(), "map_main".to_owned());
        let mut gate = Gate::default();
        gate.event(1, 1);
        assert!(gate.admit(&key(), 3, 10, true));
        gate.event(1, 2);
        assert!(gate.admit(&key(), 3, 11, false));
        // Event 3 lost.
        gate.event(1, 4);
        assert!(!gate.admit(&key(), 3, 13, false));
        gate.event(1, 5);
        assert!(!gate.admit(&key(), 3, 14, false));
        gate.event(1, 6);
        assert!(gate.admit(&key(), 3, 15, true));
        gate.event(1, 7);
        assert!(gate.admit(&key(), 3, 16, false));
        // Config and images always pass.
        gate.event(1, 9);
        assert!(gate.admit(&key(), 2, 17, false));
    }
}
