use crate::{
    lead::Lead,
    lead_dynamics::LeadAccelTau,
    number,
    radar::{Radar, RadarPoint, RadarSource},
    Error,
};
use openpilot_control_policy::math::maximum;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

mod refresh;

const SELECTION_MAX_AGE_NS: u64 = 150_000_000;

pub(crate) fn selection_fresh(radar_ns: u64, live_ns: u64) -> bool {
    radar_ns != 0
        && live_ns
            .checked_sub(radar_ns)
            .is_some_and(|age| age <= SELECTION_MAX_AGE_NS)
}

// Keep only unique matches for the two leads. A third copy must not undo
// the rejection of a duplicate ID. Both roles may refer to the same lead.
pub(crate) fn select_points<T: Copy>(
    radar: &Radar,
    points: impl IntoIterator<Item = T>,
    track_id: impl Fn(&T) -> u64,
) -> [Option<T>; 2] {
    let ids = [radar.lead_one.radar_track_id, radar.lead_two.radar_track_id]
        .map(|id| u64::try_from(id).ok());
    let mut selected = [None; 2];
    let mut duplicated = [false; 2];
    for point in points {
        let id = Some(track_id(&point));
        for role in 0..2 {
            if id == ids[role] && !duplicated[role] {
                if selected[role].is_some() {
                    selected[role] = None;
                    duplicated[role] = true;
                } else {
                    selected[role] = Some(point);
                }
            }
        }
    }
    selected
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq, Eq)]
#[serde(rename_all = "camelCase")]
pub enum FastReason {
    Inactive,
    NotRadarLead,
    SelectionPending,
    SelectionUnstable,
    TrackMissing,
    TrackUnmeasured,
    NonFinite,
    InvalidDistance,
    DistanceDiscontinuity,
    VelocityDiscontinuity,
    Active,
    RadarStateInvalid,
    LiveTracksInvalid,
    SelectionStale,
}

impl FastReason {
    pub const fn name(self) -> &'static str {
        match self {
            Self::Inactive => "inactive",
            Self::NotRadarLead => "notRadarLead",
            Self::SelectionPending => "selectionPending",
            Self::SelectionUnstable => "selectionUnstable",
            Self::TrackMissing => "trackMissing",
            Self::TrackUnmeasured => "trackUnmeasured",
            Self::NonFinite => "nonFinite",
            Self::InvalidDistance => "invalidDistance",
            Self::DistanceDiscontinuity => "distanceDiscontinuity",
            Self::VelocityDiscontinuity => "velocityDiscontinuity",
            Self::Active => "active",
            Self::RadarStateInvalid => "radarStateInvalid",
            Self::LiveTracksInvalid => "liveTracksInvalid",
            Self::SelectionStale => "selectionStale",
        }
    }
}

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FastInput {
    pub ego_speed: f64,
    pub radar_mono_ns: u64,
    pub live_mono_ns: u64,
    pub radar_valid: bool,
    pub live_valid: bool,
}

#[derive(Debug, Serialize)]
pub struct FastResult {
    pub radar_state: Radar,
    pub lead_mask: u8,
    pub lead_one_track_id: i32,
    pub selection_age_s: f64,
    pub lead_one_reason: FastReason,
}

struct Selection {
    signature: (bool, bool, i32),
    consecutive: u64,
}

impl Default for Selection {
    fn default() -> Self {
        Self {
            signature: (false, false, -1),
            consecutive: 0,
        }
    }
}

pub struct FastRadarOverlay {
    front_delay: f64,
    selections: [Selection; 2],
    last_radar_ns: u64,
    acceleration_tau: BTreeMap<(RadarSource, i32), LeadAccelTau>,
}

impl FastRadarOverlay {
    pub fn new(front_delay: f64) -> Self {
        Self {
            front_delay: maximum(0., front_delay),
            selections: std::array::from_fn(|_| Selection::default()),
            last_radar_ns: 0,
            acceleration_tau: BTreeMap::new(),
        }
    }

    fn clear_selection(&mut self) {
        self.selections = Default::default();
        self.acceleration_tau.clear();
        self.last_radar_ns = 0;
    }

    pub fn observe(&mut self, radar: &Radar, mono_ns: u64, valid: bool) {
        if !valid || mono_ns == 0 || mono_ns < self.last_radar_ns {
            self.clear_selection();
            return;
        }
        if mono_ns == self.last_radar_ns {
            return;
        }
        if !selection_fresh(self.last_radar_ns, mono_ns) {
            self.clear_selection();
        }
        self.last_radar_ns = mono_ns;
        let mut active = [None; 2];
        for (index, (selection, lead)) in self
            .selections
            .iter_mut()
            .zip([&radar.lead_one, &radar.lead_two])
            .enumerate()
        {
            let signature = lead.signature();
            if signature == selection.signature {
                selection.consecutive = selection.consecutive.saturating_add(1);
            } else {
                selection.signature = signature;
                selection.consecutive = 1;
            }
            if signature.0 && signature.1 && signature.2 >= 0 {
                active[index] = Some(signature.2);
            }
        }
        self.acceleration_tau
            .retain(|(_, id), _| active.contains(&Some(*id)));
    }

    fn rejection(&self, role: usize, lead: &Lead) -> Option<FastReason> {
        if !lead.status || !lead.radar || lead.radar_track_id < 0 {
            return Some(FastReason::NotRadarLead);
        }
        let selected = &self.selections[role];
        if selected.signature != lead.signature() {
            return Some(FastReason::SelectionPending);
        }
        if selected.consecutive < 2 {
            return Some(FastReason::SelectionUnstable);
        }
        None
    }

    pub fn lead_one_ready(&self, radar: &Radar) -> bool {
        self.rejection(0, &radar.lead_one).is_none()
    }

    pub fn build(
        &mut self,
        radar: &Radar,
        points: &[RadarPoint],
        input: FastInput,
    ) -> Result<FastResult, Error> {
        let selected = select_points(radar, points.iter(), |point| point.track_id);
        self.build_selected(radar, selected, input)
    }

    pub(crate) fn build_selected(
        &mut self,
        radar: &Radar,
        points: [Option<&RadarPoint>; 2],
        input: FastInput,
    ) -> Result<FastResult, Error> {
        let age = number::age_seconds(input.live_mono_ns, input.radar_mono_ns)?;
        let age_valid = selection_fresh(input.radar_mono_ns, input.live_mono_ns);
        if !input.radar_valid || !input.live_valid || !age_valid {
            for tau in self.acceleration_tau.values_mut() {
                tau.clear_evidence();
            }
        }
        let mut result = FastResult {
            radar_state: *radar,
            lead_mask: 0,
            lead_one_track_id: -1,
            selection_age_s: age,
            lead_one_reason: FastReason::NotRadarLead,
        };
        let rejection = if !input.radar_valid {
            Some(FastReason::RadarStateInvalid)
        } else if !input.live_valid {
            Some(FastReason::LiveTracksInvalid)
        } else if !age_valid {
            Some(FastReason::SelectionStale)
        } else {
            None
        };
        if let Some(reason) = rejection {
            result.lead_one_reason = reason;
            return Ok(result);
        }
        let sample_time = number::timestamp_seconds(input.live_mono_ns)?;
        for (role, lead) in [
            &mut result.radar_state.lead_one,
            &mut result.radar_state.lead_two,
        ]
        .into_iter()
        .enumerate()
        {
            let (active, reason) = self.refresh(
                lead,
                refresh::Refresh {
                    role,
                    point: points[role],
                    ego_speed: input.ego_speed,
                    age,
                    sample_time,
                },
            )?;
            if active {
                result.lead_mask |= 1 << role;
            } else {
                for ((_, id), tau) in &mut self.acceleration_tau {
                    if *id == lead.radar_track_id {
                        tau.clear_evidence();
                    }
                }
            }
            if role == 0 {
                result.lead_one_reason = reason;
            }
        }
        if result.lead_mask & 1 != 0 {
            result.lead_one_track_id = result.radar_state.lead_one.radar_track_id;
        }
        Ok(result)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn radar() -> Radar {
        Radar {
            lead_one: Lead {
                status: true,
                radar: true,
                radar_track_id: 7,
                d_rel: 25.,
                v_lead: 15.,
                a_lead_tau: 1.5,
                ..Lead::default()
            },
            ..Radar::default()
        }
    }

    #[test]
    fn stability_needs_consecutive_distinct_radar_observations() {
        let radar = radar();
        let mut fast = FastRadarOverlay::new(0.);
        fast.observe(&radar, 100_000_000, true);
        fast.observe(&radar, 100_000_000, true);
        assert!(!fast.lead_one_ready(&radar));
        fast.observe(&radar, 150_000_000, true);
        assert!(fast.lead_one_ready(&radar));
        fast.observe(&radar, 150_000_000, false);
        fast.observe(&radar, 200_000_000, true);
        assert!(!fast.lead_one_ready(&radar));
        fast.observe(&radar, 400_000_000, true);
        assert!(!fast.lead_one_ready(&radar));
        fast.observe(&radar, 450_000_000, true);
        assert!(fast.lead_one_ready(&radar));
        fast.observe(&radar, 50_000_000, true);
        assert!(!fast.lead_one_ready(&radar));
        fast.observe(&radar, 100_000_000, true);
        fast.observe(&radar, 150_000_000, true);
        assert!(fast.lead_one_ready(&radar));
    }

    #[test]
    fn live_selection_requires_ordered_nonzero_stamps_within_the_window() {
        assert!(!selection_fresh(0, 1));
        assert!(!selection_fresh(100, 99));
        assert!(selection_fresh(100, 100));
        assert!(selection_fresh(100, 150_000_100));
        assert!(!selection_fresh(100, 150_000_101));
    }

    #[test]
    fn shared_lead_uses_one_measurement_and_nonfinite_ego_cannot_replace_it() {
        let mut radar = radar();
        radar.lead_two = radar.lead_one;
        let mut fast = FastRadarOverlay::new(0.);
        fast.observe(&radar, 950_000_000, true);
        fast.observe(&radar, 1_000_000_000, true);
        let input = FastInput {
            ego_speed: 15.,
            radar_mono_ns: 1_000_000_000,
            live_mono_ns: 1_020_000_000,
            radar_valid: true,
            live_valid: true,
        };
        let point = RadarPoint {
            track_id: 7,
            measured: true,
            d_rel: 24.8,
            a_lead: -2.,
            j_lead: -4.,
            ..RadarPoint::default()
        };
        let first = fast.build(&radar, &[point], input).unwrap();
        assert_eq!(first.lead_mask, 3);
        let tau = first.radar_state.lead_one.a_lead_tau;
        assert_eq!(first.radar_state.lead_two.a_lead_tau, tau);
        let repeated = fast.build(&radar, &[point], input).unwrap();
        assert_eq!(repeated.radar_state.lead_one.a_lead_tau, tau);
        let mut bad = input;
        bad.ego_speed = f64::NAN;
        let skipped = fast.build(&radar, &[point], bad).unwrap();
        assert_eq!(skipped.lead_mask, 0);
        assert_eq!(skipped.lead_one_reason, FastReason::NonFinite);
        assert_eq!(skipped.radar_state.lead_one.v_lead, 15.);
    }
}
