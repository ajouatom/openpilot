#[derive(Clone, Copy, Debug, serde::Serialize)]
pub struct Candidate {
    pub track_id: i32,
    pub d_rel: f64,
    pub y_rel: f64,
    pub v_rel: f64,
}

pub fn promoted(candidates: &[Candidate], lead_two: Option<Candidate>) -> Vec<Candidate> {
    promoted_iter(candidates.iter().copied(), lead_two)
}

pub(crate) fn promoted_iter(
    candidates: impl Iterator<Item = Candidate>,
    lead_two: Option<Candidate>,
) -> Vec<Candidate> {
    let Some(lead) = lead_two.filter(|lead| lead.track_id >= 0) else {
        return Vec::new();
    };
    candidates
        .filter(|candidate| {
            candidate.track_id == lead.track_id
                && (candidate.d_rel - lead.d_rel).abs() <= 0.1
                && (candidate.y_rel - lead.y_rel).abs() <= 0.1
                && (candidate.v_rel - lead.v_rel).abs() <= 0.1
        })
        .collect()
}

#[derive(Default)]
pub struct Tracker {
    previous: Vec<Candidate>,
}

impl Tracker {
    pub fn previous(&self) -> &[Candidate] {
        &self.previous
    }

    pub fn update(&mut self, candidates: &[Candidate], enabled: bool) -> bool {
        let current = if enabled { candidates } else { &[] };
        let alert = current.iter().any(|candidate| {
            !self
                .previous
                .iter()
                .any(|previous| same_object(candidate, previous))
        });
        self.previous.clear();
        self.previous.extend_from_slice(current);
        alert
    }

    pub fn reset(&mut self) {
        self.previous.clear();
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

#[cfg(test)]
mod tests {
    use super::*;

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
        let lead = Candidate {
            track_id: 23,
            d_rel: 20.0,
            y_rel: -1.2,
            v_rel: 0.5,
        };
        let other = Candidate {
            track_id: 24,
            ..lead
        };
        let candidates = [other, lead];
        let matched = promoted(&candidates, Some(lead));
        assert_eq!(matched.len(), 1);
        assert_eq!(matched[0].track_id, 23);
        let mut tracker = Tracker::default();
        assert!(tracker.update(&matched, true));
        assert!(!tracker.update(&matched, true));
        tracker.reset();
        assert!(tracker.previous().is_empty());
        assert!(tracker.update(&matched, true));
    }
}
