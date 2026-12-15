use std::collections::BTreeMap;

// joongyu01 8b6d906c0 (`controls/lib/cutin_alert.py`): 3 s same-track
// memory, no alert for crossing traffic, SCC track 0 or below 15 km/h.
pub const MEMORY_S: f64 = 3.0;
pub const MAX_ABS_V_LAT: f64 = 4.0;
pub const MIN_V_EGO: f64 = 15.0 / 3.6;

#[derive(Clone, Copy, Debug, serde::Serialize)]
pub struct Candidate {
    pub track_id: i32,
    pub d_rel: f64,
    pub y_rel: f64,
    pub v_rel: f64,
    #[serde(skip)]
    pub v_lat: f64,
}

pub fn promoted(candidates: &[Candidate], lead_two: Option<Candidate>) -> Vec<Candidate> {
    promoted_iter(candidates.iter().copied(), lead_two)
}

pub(crate) fn promoted_iter(
    candidates: impl Iterator<Item = Candidate>,
    lead_two: Option<Candidate>,
) -> Vec<Candidate> {
    // Track 0 is the forced-SCC fallback object.
    let Some(lead) = lead_two.filter(|lead| lead.track_id > 0) else {
        return Vec::new();
    };
    candidates
        .filter(|candidate| {
            candidate.track_id == lead.track_id
                && (candidate.d_rel - lead.d_rel).abs() <= 0.1
                && (candidate.y_rel - lead.y_rel).abs() <= 0.1
                && (candidate.v_rel - lead.v_rel).abs() <= 0.1
                // faster sideways is crossing traffic, not a cut-in
                && candidate.v_lat.abs() <= MAX_ABS_V_LAT
        })
        .collect()
}

#[derive(Default)]
pub struct Tracker {
    previous: Vec<Candidate>,
    /// Last sighting of each radar track and its time.
    recent: BTreeMap<i32, (Candidate, f64)>,
}

impl Tracker {
    pub fn previous(&self) -> &[Candidate] {
        &self.previous
    }

    /// `now_s` keeps the per-track memory; without it only the previous
    /// frame counts.
    pub fn update(&mut self, candidates: &[Candidate], enabled: bool, now_s: Option<f64>) -> bool {
        let current = if enabled { candidates } else { &[] };
        if let Some(now) = now_s {
            self.recent.retain(|_, (_, seen)| now - *seen <= MEMORY_S);
        }
        let alert = current.iter().any(|candidate| !self.seen(candidate));
        self.previous.clear();
        self.previous.extend_from_slice(current);
        if let Some(now) = now_s {
            for candidate in current.iter().filter(|candidate| candidate.track_id > 0) {
                self.recent.insert(candidate.track_id, (*candidate, now));
            }
        }
        alert
    }

    fn seen(&self, candidate: &Candidate) -> bool {
        self.previous
            .iter()
            .any(|previous| same_object(candidate, previous))
            || (candidate.track_id > 0
                && self
                    .recent
                    .get(&candidate.track_id)
                    .is_some_and(|(recent, _)| same_track_recently(candidate, recent)))
    }

    pub fn reset(&mut self) {
        self.previous.clear();
        self.recent.clear();
    }
}

fn same_object(current: &Candidate, previous: &Candidate) -> bool {
    let same_track = current.track_id >= 0 && current.track_id == previous.track_id;
    let [distance, lateral, velocity] = if same_track {
        [3.0, 1.0, 5.0]
    } else {
        [1.5, 0.75, 2.5]
    };
    (current.d_rel - previous.d_rel).abs() <= distance
        && (current.y_rel - previous.y_rel).abs() <= lateral
        && (current.v_rel - previous.v_rel).abs() <= velocity
}

// y is not limited: a cutting-in car moves laterally while bouncing between
// leadOne and leadTwo
fn same_track_recently(current: &Candidate, recent: &Candidate) -> bool {
    (current.d_rel - recent.d_rel).abs() <= 3.0 && (current.v_rel - recent.v_rel).abs() <= 5.0
}

#[cfg(test)]
mod tests {
    use super::*;

    // Scenarios of joongyu01 `carrot/tests/test_cutin_alert.py`.
    fn candidate(track_id: i32, d_rel: f64, y_rel: f64, v_rel: f64) -> Candidate {
        Candidate {
            track_id,
            d_rel,
            y_rel,
            v_rel,
            v_lat: 0.0,
        }
    }

    /// One frame without the per-track memory.
    fn frame(tracker: &mut Tracker, candidates: &[Candidate]) -> bool {
        tracker.update(candidates, true, None)
    }

    /// One frame at `now_s` with the per-track memory.
    fn at(tracker: &mut Tracker, candidates: &[Candidate], now_s: f64) -> bool {
        tracker.update(candidates, true, Some(now_s))
    }

    #[test]
    fn alerts_only_once_for_continuous_candidate() {
        let mut tracker = Tracker::default();
        assert!(frame(&mut tracker, &[candidate(10, 20.0, 2.0, 0.0)]));
        assert!(!frame(&mut tracker, &[candidate(10, 19.7, 1.8, 0.0)]));
    }

    #[test]
    fn does_not_repeat_for_continuous_reid() {
        let mut tracker = Tracker::default();
        assert!(frame(&mut tracker, &[candidate(10, 20.0, 2.0, -1.0)]));
        assert!(!frame(&mut tracker, &[candidate(11, 19.5, 1.7, -1.1)]));
    }

    #[test]
    fn repeats_for_new_back_to_back_vehicle() {
        let mut tracker = Tracker::default();
        assert!(frame(&mut tracker, &[candidate(2816, 38.0, 0.0, 9.45)]));
        assert!(frame(&mut tracker, &[candidate(2818, 9.0, -2.75, 8.85)]));
    }

    #[test]
    fn detects_added_vehicle_while_first_remains() {
        let mut tracker = Tracker::default();
        let first = candidate(10, 20.0, 1.5, 0.0);
        let second = candidate(20, 8.0, -2.5, 0.0);
        assert!(frame(&mut tracker, &[first]));
        assert!(frame(&mut tracker, &[first, second]));
        assert!(!frame(&mut tracker, &[first, second]));
    }

    #[test]
    fn resets_when_disabled_or_empty() {
        let mut tracker = Tracker::default();
        let lead = candidate(10, 20.0, 1.5, 0.0);
        assert!(frame(&mut tracker, &[lead]));
        assert!(!tracker.update(&[lead], false, None));
        assert!(frame(&mut tracker, &[lead]));
        assert!(!frame(&mut tracker, &[]));
        assert!(frame(&mut tracker, &[lead]));
    }

    #[test]
    fn waits_until_detected_candidate_is_promoted_to_lead_two() {
        let mut tracker = Tracker::default();
        let detected = candidate(2015, 9.8, -0.13, -1.2);
        assert!(!frame(&mut tracker, &promoted(&[detected], None)));
        assert!(frame(&mut tracker, &promoted(&[detected], Some(detected))));
        assert!(!frame(&mut tracker, &promoted(&[detected], Some(detected))));
    }

    #[test]
    fn ignores_lead_two_that_is_not_the_detected_cutin() {
        let detected = candidate(2015, 9.8, -0.13, -1.2);
        let other_lead_two = candidate(49, 14.0, 0.0, 0.0);
        assert!(promoted(&[detected], Some(other_lead_two)).is_empty());
    }

    #[test]
    fn promotion_match_rejects_cross_sensor_track_id_collision() {
        let detected = candidate(42, 20.0, 2.0, -1.0);
        let other_lead_two = candidate(42, 24.0, 0.0, -1.0);
        assert!(promoted(&[detected], Some(other_lead_two)).is_empty());
    }

    #[test]
    fn remembers_same_track_for_memory_window() {
        let mut tracker = Tracker::default();
        assert!(at(&mut tracker, &[candidate(3752, 45.7, -1.05, 0.0)], 0.0));
        assert!(!at(&mut tracker, &[], 0.05));
        assert!(!at(&mut tracker, &[candidate(3752, 46.1, 0.69, 0.0)], 0.5));
        assert!(!at(&mut tracker, &[], 0.6));
        assert!(at(&mut tracker, &[candidate(3752, 46.6, 1.44, 0.0)], 3.7));
    }

    #[test]
    fn memory_rejects_same_id_far_away() {
        let mut tracker = Tracker::default();
        assert!(at(&mut tracker, &[candidate(42, 9.0, -2.5, -1.0)], 0.0));
        assert!(!at(&mut tracker, &[], 0.1));
        assert!(at(&mut tracker, &[candidate(42, 24.0, 1.8, -6.0)], 1.8));
    }

    #[test]
    fn memory_does_not_reid_new_vehicle_after_gap() {
        let mut tracker = Tracker::default();
        assert!(at(&mut tracker, &[candidate(100, 11.5, -0.9, -0.5)], 1.0));
        assert!(!at(&mut tracker, &[], 1.1));
        assert!(at(&mut tracker, &[candidate(101, 12.3, -1.5, -0.3)], 2.6));
    }

    #[test]
    fn memory_survives_disable_until_reset() {
        let mut tracker = Tracker::default();
        let lead = candidate(10, 20.0, 1.5, 0.0);
        assert!(at(&mut tracker, &[lead], 0.0));
        assert!(!tracker.update(&[lead], false, Some(0.1)));
        assert!(!at(&mut tracker, &[lead], 0.2));
        tracker.reset();
        assert!(at(&mut tracker, &[lead], 0.3));
    }

    #[test]
    fn promoted_rejects_fast_lateral_crossing() {
        let crossing = Candidate {
            v_lat: -8.7,
            ..candidate(1985, 35.5, -0.39, -1.58)
        };
        assert!(promoted(&[crossing], Some(crossing)).is_empty());
    }

    #[test]
    fn promoted_rejects_scc_track_zero() {
        let scc = candidate(0, 30.0, 0.5, -2.0);
        assert!(promoted(&[scc], Some(scc)).is_empty());
    }

    #[test]
    fn no_promoted_track_skips_candidate_decoding() {
        let mut reads = 0;
        let unread = std::iter::from_fn(|| {
            reads += 1;
            None
        });
        assert!(promoted_iter(unread, None).is_empty());
        assert_eq!(reads, 0);
    }

    #[test]
    fn only_matching_cutin_alerts_once_until_tracking_resets() {
        let lead = candidate(23, 20.0, -1.2, 0.5);
        let other = Candidate {
            track_id: 24,
            ..lead
        };
        let candidates = [other, lead];
        let matched = promoted(&candidates, Some(lead));
        assert_eq!(matched.len(), 1);
        assert_eq!(matched[0].track_id, 23);
        let mut tracker = Tracker::default();
        assert!(frame(&mut tracker, &matched));
        assert!(!frame(&mut tracker, &matched));
        tracker.reset();
        assert!(tracker.previous().is_empty());
        assert!(frame(&mut tracker, &matched));
    }
}
