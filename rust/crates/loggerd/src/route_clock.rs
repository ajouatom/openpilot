//! carrot-wip system/loggerd/route_clock.h: a drive that started before the clock was right
//! gets its real times as a note on the segment folder (`user.carrot.clock`). Only this
//! logger's boot times are comparable; video, logs and file times are never rewritten.
use std::path::{Path, PathBuf};

const BILLION: u64 = 1_000_000_000;

#[derive(Default)]
pub struct RouteClock {
    start: u64,
    last_sample: u64,
    initial_offset: u64,
    offset: u64,
    provisional: bool,
    pending: Vec<(PathBuf, u64, u64)>,
}

impl RouteClock {
    pub fn start(&mut self, mono: u64, wall: u64) {
        self.start = mono;
        self.initial_offset = wall.saturating_sub(mono);
    }

    /// A `clocks` message.
    pub fn sample(&mut self, mono: u64, wall: u64, valid: bool) {
        if mono < self.start || mono <= self.last_sample {
            return;
        }
        self.last_sample = mono;
        if !valid || wall <= mono || !(1_704_067_200..2_051_222_400).contains(&(wall / BILLION)) {
            self.offset = 0;
            self.provisional = true;
            return;
        }
        // A later GPS or network fix can step the clock again mid-route.
        let reference = if self.offset != 0 {
            self.offset
        } else {
            self.initial_offset
        };
        self.offset = wall - mono;
        self.provisional |=
            !self.pending.is_empty() || self.offset.abs_diff(reference) >= 10 * BILLION;
        for (path, start, end) in std::mem::take(&mut self.pending) {
            save(&path, start, end, self.offset);
        }
    }

    pub fn close_segment(&mut self, path: &Path, end: u64) {
        if end > self.start {
            if self.offset == 0 {
                self.pending.push((path.to_owned(), self.start, end));
            } else if self.provisional {
                save(path, self.start, end, self.offset);
            }
        }
        self.provisional = false;
        self.start = end;
    }
}

fn save(path: &Path, start: u64, end: u64, offset: u64) {
    let start = start.saturating_add(offset) / BILLION;
    let end = (end.saturating_add(offset) / BILLION).max(start + 1);
    // Optional: without it (a deleted segment, no xattr support) the file times are used.
    let _ = rustix::fs::lsetxattr(
        path,
        "user.carrot.clock",
        format!("{start} {end}").as_bytes(),
        rustix::fs::XattrFlags::empty(),
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The cases of carrot-wip test_route_clock.cc's subject, in seconds after boot.
    #[test]
    fn only_segments_recorded_with_a_wrong_clock_are_noted() {
        let root = tempfile::tempdir().unwrap();
        let dir = |name: &str| {
            let path = root.path().join(name);
            std::fs::create_dir(&path).unwrap();
            path
        };
        let read = |path: &Path| {
            let mut value = [0_u8; 32];
            rustix::fs::lgetxattr(path, "user.carrot.clock", &mut value[..])
                .ok()
                .map(|length| String::from_utf8(value[..length].to_vec()).unwrap())
        };
        let [first, second, third, fourth] = ["a", "b", "c", "d"].map(dir);
        let real = 1_800_000_000 * BILLION;
        let mut clock = RouteClock::default();
        clock.start(10 * BILLION, 1_000 * BILLION);
        // No trusted time yet: the closed segment waits.
        clock.sample(11 * BILLION, 1_001 * BILLION, false);
        clock.close_segment(&first, 70 * BILLION);
        assert_eq!(read(&first), None);
        clock.sample(80 * BILLION, real + 80 * BILLION, true);
        assert_eq!(read(&first).unwrap(), "1800000010 1800000070");
        clock.close_segment(&second, 130 * BILLION);
        assert_eq!(read(&second).unwrap(), "1800000070 1800000130");
        // Right from its start to its end: the file times are good enough.
        clock.sample(140 * BILLION, real + 140 * BILLION, true);
        clock.close_segment(&third, 190 * BILLION);
        assert_eq!(read(&third), None);
        // A step of the clock in the middle of the route.
        clock.sample(200 * BILLION, real + 260 * BILLION, true);
        clock.close_segment(&fourth, 250 * BILLION);
        assert_eq!(read(&fourth).unwrap(), "1800000250 1800000310");
    }
}
