//! Turn-signal stalk edges and one-touch detent, independent of lamp timing.
#[derive(Default, serde::Deserialize, serde::Serialize)]
pub struct Stalks {
    pub left_stalk_prev: bool,
    pub right_stalk_prev: bool,
    pub left_blinker_stalk_count: u8,
    pub right_blinker_stalk_count: u8,
}
impl Stalks {
    pub fn update(&mut self, sample: Option<[bool; 4]>) -> [u8; 3] {
        let mut lever = 0;
        if let Some([left, right, left_tap, right_tap]) = sample {
            if left && !self.left_stalk_prev {
                self.left_blinker_stalk_count = self.left_blinker_stalk_count.wrapping_add(1);
            }
            if right && !self.right_stalk_prev {
                self.right_blinker_stalk_count = self.right_blinker_stalk_count.wrapping_add(1);
            }
            self.left_stalk_prev = left;
            self.right_stalk_prev = right;
            lever = if left_tap || right_tap {
                1
            } else if left || right {
                2
            } else {
                0
            };
        }
        [
            lever,
            self.left_blinker_stalk_count,
            self.right_blinker_stalk_count,
        ]
    }
}

/// On the 0x3C1 lever input a B-CAN remote can repeat the same one-touch
/// frame immediately after the stock neutral frame. Only coalesce the extra
/// press count. The raw lever, driver override, and lamp feedback stay live.
#[derive(Default)]
pub(super) struct OneTouch {
    last: Option<[u8; 8]>,
    neutral_since: Option<u64>,
}

impl OneTouch {
    pub(super) fn repeated(&mut self, ns: u64, direction: u8, tap: u8, data: &[u8]) -> bool {
        const NEUTRAL_NS: u64 = 100_000_000;
        if direction == 0 && tap == 0 {
            self.neutral_since.get_or_insert(ns);
            return false;
        }
        let neutral = self.neutral_since.take();
        let previous = self.last.take();
        if !matches!(direction, 1 | 2) || tap != direction {
            return false;
        }
        // Compare the complete validated sample, including its rolling
        // counter. A distinct stock detent is still an immediate new press.
        self.last = data.try_into().ok();
        previous.is_some_and(|frame| frame == data)
            && neutral.is_some_and(|start| ns.saturating_sub(start) < NEUTRAL_NS)
    }
}

#[cfg(test)]
mod tests {
    use super::OneTouch;

    #[test]
    fn only_identical_one_touch_repeats_need_a_neutral_gap() {
        let mut filter = OneTouch::default();
        let ms = 1_000_000_u64;
        let mut input = |t: u64, dir, tap, tag| filter.repeated(t * ms, dir, tap, &[tag; 8]);
        assert!(!input(0, 0, 0, 0));
        assert!(!input(10, 1, 1, 1));
        assert!(!input(210, 0, 0, 0));
        assert!(input(210, 1, 1, 1)); // neutral and replay within one CAN batch
        assert!(!input(410, 0, 0, 0));
        assert!(input(417, 1, 1, 1));
        assert!(!input(500, 0, 0, 0));
        assert!(input(599, 1, 1, 1));
        assert!(!input(610, 0, 0, 0));
        assert!(!input(670, 0, 0, 0)); // more neutral samples do not restart the gap
        assert!(!input(710, 1, 1, 1));
        assert!(!input(800, 0, 0, 0));
        assert!(!input(801, 1, 1, 2)); // distinct stock press
        assert!(!input(802, 0, 0, 0));
        assert!(!input(803, 2, 2, 3));
        assert!(!input(804, 0, 0, 0));
        assert!(!input(805, 2, 0, 3)); // latched
        assert!(!input(806, 3, 3, 3)); // both sides
    }
}
