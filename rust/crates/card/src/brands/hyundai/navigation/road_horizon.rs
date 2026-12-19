//! joongyu01 `_update_vehicle_navi_segment_road_horizon` / `_sync_vehicle_navi_segment_road_class`:
//! 0x4B9/0x099 SEGMENT streams future horizon segments up to ~2 km ahead (offset m). The
//! functional road class is kept by distance so a distant expressway segment does not mark
//! the current surface road controlled-access (and purge its bumps and 30 cameras).

const INVALID_OFFSET: u32 = 8191;
const UNKNOWN_ROAD: u8 = 7;
const SAME_START_M: f64 = 15.0;
const MAX_ENTRIES: usize = 32;

/// (start odometer m, functional road class), sorted by start.
#[derive(Debug, Default)]
pub struct RoadHorizon {
    entries: Vec<(f64, u8)>,
}

impl RoadHorizon {
    pub fn clear(&mut self) {
        self.entries.clear();
    }

    /// Route recalculation: the horizon restarts at the car; returns the road class.
    pub fn reset(&mut self, total: f64, road: u8) -> u8 {
        self.entries.clear();
        if road != UNKNOWN_ROAD {
            self.entries.push((total, road));
        }
        road
    }

    pub fn add(&mut self, total: f64, offset: u32, road: u8) {
        if road == UNKNOWN_ROAD || offset == INVALID_OFFSET {
            return;
        }
        let start = total + f64::from(offset);
        // The newest entry covering the car stays the current road until the new segment starts.
        let cover = self
            .entries
            .iter()
            .rev()
            .find(|entry| entry.0 <= total)
            .copied();
        self.entries
            .retain(|entry| (entry.0 - start).abs() >= SAME_START_M);
        if let Some(cover) = cover {
            if cover.0 < start && !self.entries.contains(&cover) {
                self.entries.push(cover);
            }
        }
        self.entries.push((start, road));
        self.entries.sort_by(|a, b| a.0.total_cmp(&b.0));
        self.drop_passed(total);
        // Keep the near future: dropping a near boundary misreads the road when passing it.
        self.entries.truncate(MAX_ENTRIES);
    }

    /// The road class at the car, when an entry covers it.
    pub fn sync(&mut self, total: f64) -> Option<u8> {
        self.drop_passed(total);
        self.entries
            .first()
            .filter(|entry| entry.0 <= total)
            .map(|entry| entry.1)
    }

    fn drop_passed(&mut self, total: f64) {
        if let Some(last_behind) = self.entries.iter().rposition(|entry| entry.0 <= total) {
            self.entries.drain(..last_behind);
        }
    }

    #[cfg(test)]
    pub fn entries(&self) -> &[(f64, u8)] {
        &self.entries
    }
}

#[cfg(test)]
mod tests {
    use super::RoadHorizon;

    // joongyu01 test_ev4_segment_road_horizon_preserves_future_boundary_on_nearer_update.
    #[test]
    fn nearer_update_keeps_the_future_boundary() {
        let mut horizon = RoadHorizon::default();
        assert_eq!(horizon.reset(1000.0, 5), 5);
        horizon.add(1000.0, 1800, 6);
        horizon.add(1000.0, 500, 4);
        assert!(horizon.entries().contains(&(2800.0, 6)));
        assert!(horizon.entries().contains(&(1500.0, 4)));
        assert_eq!(horizon.sync(1600.0), Some(4));
        assert_eq!(horizon.sync(2850.0), Some(6));
    }

    #[test]
    fn far_segment_does_not_change_the_current_road() {
        let mut horizon = RoadHorizon::default();
        horizon.add(4900.0, 0, 5);
        assert_eq!(horizon.sync(4900.0), Some(5));
        horizon.add(4947.0, 1248, 1);
        assert_eq!(horizon.sync(4947.0), Some(5));
        assert_eq!(horizon.sync(6200.0), Some(1));
    }

    #[test]
    fn unknown_or_invalid_segments_are_not_recorded() {
        let mut horizon = RoadHorizon::default();
        horizon.add(0.0, 100, 7);
        horizon.add(0.0, 8191, 1);
        assert_eq!(horizon.sync(500.0), None);
        assert_eq!(horizon.reset(0.0, 7), 7);
        assert_eq!(horizon.sync(0.0), None);
    }
}
