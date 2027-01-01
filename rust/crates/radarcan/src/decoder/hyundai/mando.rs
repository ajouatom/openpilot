//! Scan boundaries of the classic-CAN Mando front radar (carrot `_mando_tracks_ready`).
//! One radar sends 32 slots (0x500-0x51F), another one 64 (0x500-0x53F), and a scan may
//! straddle two card batches.
use crate::{integer_set::IntegerSet, reader::Reader};
use std::collections::BTreeSet;

const FIRST: u32 = 0x500;
const LOWER_END: u32 = 0x51f;
const UPPER_END: u32 = 0x53f;
/// Half a period of 20 Hz: how long a missing tail is waited for.
const HALF_PERIOD_NS: u64 = 25_000_000;
/// Slots of one scan are nearer than this; the same slot of the scan before is 50 ms older.
const SCAN_NS: u64 = 35_000_000;

#[derive(Default)]
pub struct Scan {
    start: Option<u64>,
    ids: BTreeSet<u32>,
    tail_since: Option<u64>,
    /// A complete 64-slot scan was seen: 0x53F ends the scan from then on.
    full: bool,
}

fn stamp(reader: &Reader, address: u32) -> u64 {
    reader
        .parser
        .states
        .get(&address)
        .and_then(|state| state.timestamps.back().copied())
        .unwrap_or(0)
}

/// Without its last and the next first frame, a scan runs into the one after it.
fn drop_older_scan(reader: &Reader, updated: &mut IntegerSet) {
    let newest = updated.iter().map(|a| stamp(reader, a)).max().unwrap_or(0);
    let scan = |a: &u32| newest - stamp(reader, *a) <= SCAN_NS;
    *updated = IntegerSet::from_arrivals(updated.iter().filter(scan));
}

impl Scan {
    /// `arrivals`: the addresses of this batch, `updated`: the ones of the scan to publish.
    /// True when the scan is to be published.
    pub fn ready(
        &mut self,
        reader: &mut Reader,
        updated: &mut IntegerSet,
        mut arrivals: Vec<u32>,
        now: u64,
    ) -> bool {
        if arrivals.contains(&FIRST) {
            // A delayed card batch may contain the previous tail before this scan.
            let start = stamp(reader, FIRST);
            arrivals.retain(|address| stamp(reader, *address) >= start);
            self.start = Some(start);
            self.ids.clear();
            updated.clear();
            self.tail_since = None;
        }
        let lower_end = arrivals.contains(&LOWER_END);
        let upper_end = arrivals.contains(&UPPER_END);
        if !self.full {
            updated.merge(&IntegerSet::from_arrivals(arrivals.iter().copied()));
            if let Some(start) = self.start {
                self.ids.extend(&arrivals);
                self.full = upper_end
                    && self.ids.len() == 64
                    && stamp(reader, UPPER_END)
                        .checked_sub(start)
                        .is_some_and(|age| age <= HALF_PERIOD_NS);
                if self.full {
                    self.require_upper_bank(reader);
                    if !lower_end {
                        // The lower half was already published. Never emit a second scan.
                        updated.clear();
                    }
                }
            }
            if lower_end {
                drop_older_scan(reader, updated);
            }
            return lower_end;
        }
        if lower_end
            || (self.tail_since.is_none() && arrivals.iter().any(|address| *address <= LOWER_END))
        {
            self.tail_since = Some(now);
        }
        let Some(since) = self.tail_since else {
            return false;
        };
        updated.merge(&IntegerSet::from_arrivals(arrivals));
        if !upper_end && now.saturating_sub(since) < HALF_PERIOD_NS {
            return false;
        }
        // A lost last frame must not stall the radar: publish what this scan brought and let
        // the parser flag a sustained loss.
        self.tail_since = None;
        drop_older_scan(reader, updated);
        true
    }

    fn require_upper_bank(&self, reader: &mut Reader) {
        let states = &mut reader.parser.states;
        let threshold = states.get(&LOWER_END).map(|state| state.timeout_threshold);
        for address in LOWER_END + 1..=UPPER_END {
            if let (Some(state), Some(threshold)) = (states.get_mut(&address), threshold) {
                state.ignore_alive = false;
                state.frequency = 20.;
                state.timeout_threshold = threshold;
            }
        }
    }
}

/// Ports of `TestMandoRadar` in carrot opendbc/car/hyundai/tests/test_radar.py.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        base::Base,
        data::Data,
        databases::Databases,
        decoder::{
            hyundai::{Environment, Hyundai},
            Config,
        },
        settings::Settings,
        Error,
    };
    use openpilot_can::{Frame, Packet};
    use std::fmt::Write;

    struct Tracks;
    impl Settings for Tracks {
        fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
            Ok(i32::from(key == "EnableRadarTracks"))
        }
    }

    /// generator/hyundai/hyundai_kia_mando_front_radar.py, the signals read here.
    fn dbc() -> String {
        (FIRST..=UPPER_END).fold(String::new(), |mut text, a| {
            writeln!(
                text,
                "BO_ {a} RADAR_TRACK_{a:x}: 8 RADAR
 SG_ AZIMUTH : 12|10@0- (0.2,0) [-102.4|102.2] \"\" XXX
 SG_ STATE : 15|3@0+ (1,0) [0|7] \"\" XXX
 SG_ LONG_DIST : 18|11@0+ (0.1,0) [0|204.7] \"\" XXX
 SG_ REL_ACCEL : 33|10@0- (0.02,0) [-10.24|10.22] \"\" XXX
 SG_ REL_SPEED : 53|14@0- (0.01,0) [-81.92|81.92] \"\" XXX"
            )
            .unwrap();
            text
        })
    }

    struct Radar(Base, Hyundai);

    impl Radar {
        fn new() -> Self {
            static NEXT: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
            let directory = std::env::temp_dir().join(format!(
                "mando-{}-{}",
                std::process::id(),
                NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
            ));
            std::fs::create_dir_all(&directory).unwrap();
            std::fs::write(
                directory.join("hyundai_kia_mando_front_radar_generated.dbc"),
                dbc(),
            )
            .unwrap();
            let mut base = Base::new(0., 0.05).unwrap();
            let radar = Hyundai::new(
                &Config {
                    candidate: "HYUNDAI_GRANDEUR_IG".into(),
                    brand: None,
                    delay: 0.,
                    period: 0.05,
                    unavailable: false,
                    flags: 0,
                    ext_flags: 0,
                    safety_count: 1,
                },
                &mut base,
                None,
                &mut Environment {
                    databases: &mut Databases::new(directory.clone()),
                    clock: &mut || 0,
                    emit: &mut |_: &str| (),
                    settings: &mut Tracks,
                },
            )
            .unwrap();
            std::fs::remove_dir_all(directory).unwrap();
            Self(base, radar)
        }

        fn scan(&self) -> (bool, bool) {
            let states = &self.1.rcp_tracks.as_ref().unwrap().parser.states;
            (
                self.1.mando.as_ref().unwrap().full,
                states[&0x520].ignore_alive || states[&UPPER_END].ignore_alive,
            )
        }

        /// (track ids, CAN error) of the published scan.
        fn update(&mut self, packets: &[(u64, &[Frame])]) -> Option<(Vec<u64>, bool)> {
            self.data(packets).map(|data| {
                (
                    data.points.iter().map(|p| p.track_id).collect(),
                    data.errors.can_error,
                )
            })
        }

        fn data(&mut self, packets: &[(u64, &[Frame])]) -> Option<Data> {
            let packets: Vec<_> = packets
                .iter()
                .map(|(mono_time, frames)| Packet {
                    mono_time: *mono_time,
                    frames: frames.to_vec(),
                })
                .collect();
            self.1.update(&mut self.0, &packets).unwrap()
        }
    }

    const ACTIVE: [u8; 8] = [0x00, 0x60, 0x58, 0x9b, 0x03, 0xfe, 0xc0, 0xb2];

    fn frame(address: u32, data: &[u8]) -> Frame {
        Frame {
            address,
            data: data.to_vec(),
            bus: 1,
        }
    }
    fn lower() -> Vec<Frame> {
        (FIRST..=LOWER_END).map(|a| frame(a, &[0; 8])).collect()
    }
    /// Every slot, a target in the last one.
    fn full() -> Vec<Frame> {
        (FIRST..UPPER_END)
            .map(|a| frame(a, &[0; 8]))
            .chain([frame(UPPER_END, &ACTIVE)])
            .collect()
    }
    fn at(ms: u64) -> u64 {
        1 + ms * 1_000_000
    }

    #[test]
    fn a_32_slot_radar_publishes_at_its_last_slot_and_reuses_no_point() {
        let mut radar = Radar::new();
        let mut scan = lower();
        scan.push(frame(0x52d, &ACTIVE));
        let data = radar.data(&[(at(0), &scan)]).unwrap();
        assert!(!data.errors.can_error);
        let point = data.points.iter().find(|p| p.track_id == 77).unwrap();
        let angle = 2.2_f64.to_radians();
        assert!((f64::from(point.d_rel) - angle.cos() * 15.5).abs() < 1e-5);
        assert!((f64::from(point.y_rel) + 0.5 * angle.sin() * 15.5).abs() < 1e-5);
        assert!((point.v_rel - 1.78).abs() < 1e-6 && (point.a_rel + 0.04).abs() < 1e-6);
        assert_eq!(
            radar.update(&[(at(50), &lower())]),
            Some((vec![], false)),
            "the optional slot is not measured again"
        );
        // The same for one of the 32 slots: seen once, then left out of the next scan.
        scan = lower();
        scan[1] = frame(0x501, &ACTIVE);
        assert_eq!(radar.update(&[(at(100), &scan)]), Some((vec![33], false)));
        scan.remove(1);
        assert_eq!(radar.update(&[(at(150), &scan)]), Some((vec![], false)));
        assert!(!radar.scan().0);
    }

    #[test]
    fn a_64_slot_radar_is_found_once_and_its_split_scans_are_followed() {
        for split_first in [false, true] {
            let mut radar = Radar::new();
            let full = full();
            if split_first {
                assert!(radar.update(&[(at(0), &full[..32])]).is_some());
                assert!(radar.update(&[(at(10), &full[32..])]).is_none());
            } else {
                assert!(radar.update(&[(at(0), &full)]).is_some());
            }
            assert_eq!(radar.scan(), (true, false));
            for (scan, split) in [37, 29, 34, 64, 32, 63, 41, 28].into_iter().enumerate() {
                let time = (scan as u64 + 1) * 50;
                let mut result = radar.update(&[(at(time), &full[..split])]);
                if split < 64 {
                    assert_eq!(result, None);
                    result = radar.update(&[(at(time + 10), &full[split..])]);
                }
                assert_eq!(result, Some((vec![95], false)), "split at {split}");
            }
        }
    }

    #[test]
    fn an_incomplete_or_malformed_scan_does_not_find_the_upper_bank() {
        let mut radar = Radar::new();
        let full = full();
        let other_bus = Frame {
            bus: 0,
            ..frame(UPPER_END, &ACTIVE)
        };
        for (scan, tail) in [None, Some(other_bus), Some(frame(UPPER_END, &ACTIVE[..7]))]
            .into_iter()
            .enumerate()
        {
            let mut frames = full[..63].to_vec();
            frames.extend(tail);
            let result = radar.update(&[(at(scan as u64 * 50), &frames)]);
            assert_eq!(result, Some((vec![], false)));
        }
        // The last address without the slots between.
        let mut frames = lower();
        frames.push(frame(UPPER_END, &ACTIVE));
        assert_eq!(radar.update(&[(at(150), &frames)]).unwrap().0, [95]);
        assert_eq!(radar.scan(), (false, true));
        assert_eq!(radar.update(&[(at(200), &lower())]), Some((vec![], false)));
        // A short frame brings no point and does not count as the end of a scan.
        let mut frames = lower();
        frames[1] = frame(0x501, &ACTIVE[..7]);
        assert_eq!(radar.update(&[(at(250), &frames)]), Some((vec![], false)));
        frames[31] = frame(LOWER_END, &[0; 7]);
        assert_eq!(radar.update(&[(at(300), &frames)]), None);
    }

    #[test]
    fn a_missing_lower_end_drops_no_upper_slot_and_reuses_no_lower_one() {
        let mut radar = Radar::new();
        let mut full = full();
        full[31] = frame(LOWER_END, &ACTIVE);
        assert_eq!(radar.update(&[(at(0), &full)]).unwrap().0, [63, 95]);
        assert!(radar.update(&[(at(50), &full[..31])]).is_none());
        assert_eq!(radar.update(&[(at(60), &full[32..])]).unwrap().0, [95]);
    }

    #[test]
    fn an_old_tail_in_the_batch_of_the_next_scan_is_not_merged() {
        let mut radar = Radar::new();
        let full = full();
        let (lower, upper) = full.split_at(32);
        let result = radar.update(&[(at(10), upper), (at(50), lower)]);
        assert_eq!(result.unwrap().0, [0; 0]);
        assert!(!radar.scan().0);
        assert!(radar.update(&[(at(60), upper)]).is_none());
        assert!(radar.scan().0);
        assert!(radar.update(&[(at(65), upper), (at(100), lower)]).is_none());
        assert_eq!(radar.update(&[(at(110), upper)]).unwrap().0, [95]);
    }

    #[test]
    fn a_late_upper_bank_is_not_evidence() {
        let mut radar = Radar::new();
        let full = full();
        assert!(radar.update(&[(at(0), &full[..32])]).is_some());
        assert!(radar.update(&[(at(40), &full[32..])]).is_none());
        assert!(!radar.scan().0);
        assert!(radar.update(&[(at(50), &lower())]).unwrap().0.is_empty());
    }

    #[test]
    fn a_scan_after_two_losses_has_no_target_of_the_scan_before() {
        let mut radar = Radar::new();
        let mut old = lower();
        let mut fresh = lower();
        radar.update(&[(at(0), &old)]).unwrap();
        old[1] = frame(0x501, &ACTIVE);
        fresh[2] = frame(0x502, &ACTIVE);
        assert!(radar.update(&[(at(50), &old[..31])]).is_none());
        let next = radar.update(&[(at(100), &fresh[2..])]);
        assert_eq!(next, Some((vec![34], false)));
    }

    #[test]
    fn a_missing_tail_expires_and_recovers_without_the_old_target() {
        let mut radar = Radar::new();
        let full = full();
        assert_eq!(radar.update(&[(at(0), &full)]).unwrap().0, [95]);
        let mut last = None;
        for scan in 1..18 {
            let time = scan * 50;
            assert!(radar.update(&[(at(time), &full[..63])]).is_none());
            last = radar.update(&[(at(time + 30), &[])]);
            assert!(last.as_ref().unwrap().0.is_empty());
            let late = if scan == 1 { &full[63..] } else { &[] };
            assert!(radar.update(&[(at(time + 31), late)]).is_none());
        }
        assert!(last.unwrap().1, "a lasting loss is a CAN error");
        assert_eq!(radar.update(&[(at(900), &full)]), Some((vec![95], false)));
    }
}
