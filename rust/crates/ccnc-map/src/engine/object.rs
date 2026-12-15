/// Lifecycle promotion state of a tracked object in MapWorld.
/// Once `Confirmed`, an object is never demoted back to `Tentative`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum TrackState {
    #[default]
    Tentative,
    Confirmed,
}

/// Vehicle type from camera votes. An unclassified radar object remains Unknown.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum VehicleKind {
    #[default]
    Unknown,
    Car,
    Heavy,
    Motorcycle,
    Pedestrian,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Evidence {
    pub last_radar_t: Option<f64>,
    pub last_vision_t: Option<f64>,
    pub last_lead_t: Option<f64>,
    pub last_bsd_t: Option<f64>,
    pub last_kind_t: Option<f64>,
    pub last_track_id: Option<u64>,
}

// Sparse front detections may be several seconds apart at a stop.
pub(super) const STATIONARY_VISION_WINDOW: f64 = 8.;
pub(super) const REAR_LIMIT: f64 = -10.;
pub(super) const REAR_BSD_EXIT_LIMIT: f64 = -12.5;
pub(super) const REAR_NO_BSD_EXIT_LIMIT: f64 = -20.;
pub(super) const REAR_NO_BSD_MAX_S: f64 = 3.50;
// Without BSD, require the projected pass to finish sooner.
const SPLIT_ORIGIN_WINDOW: f64 = 0.45;

#[derive(Clone, Debug)]
pub struct TrackedObject {
    pub obj_id: u64,
    pub state: TrackState,
    pub s: f64,
    pub v_s: f64,
    pub d: f64,
    // Projection onto a polyline vertex can leave a tangential remainder.
    pub(super) projection_remainder: (f64, f64),
    pub v_d: f64,
    pub var_s: f64,
    pub var_d: f64,
    pub lane_u: f64,
    pub kind: VehicleKind,
    pub existence_log_odds: f64,
    pub evidence: Evidence,
    pub(super) lane: i8,
    pub(super) effective_lane: i8,
    pub(super) lane_filtered: f64,
    pub(super) radar_fresh: bool,
    pub(super) camera_fresh: bool,
    pub(super) radar_hits: u32,
    pub(super) radar_streak: u32,
    pub(super) same_track_streak: u32,
    pub(super) last_radar_motion: [f64; 3],
    pub(super) last_radar_meas: Option<LastRadarMeasurement>,
    pub(super) motion_hits: u8,
    pub(super) radar_sample: Option<RadarSample>,
    pub(super) motion_time: f64,
    pub(super) verified_travel: f64,
    pub(super) moved: bool,
    pub(super) range_consistent: bool,
    pub(super) range_recovered_t: Option<f64>,
    pub(super) handoff_until: f64,
    pub(super) vision_hits: u32,
    pub(super) near_vision_confidence: [f32; 2],
    pub(super) last_vision_conf: f64,
    pub(super) prev_vision_obs: (f64, f64),
    pub(super) front_box_t: Option<f64>,
    pub(super) stationary_vision_t: Option<f64>,
    pub(super) stationary_vision_cand: Option<StationaryVisionCandidate>,
    pub(super) stationary_vision_confirmed: bool,
    /// Radar has measured the same stationary return on every tick since confirmation.
    pub(super) stationary_radar_continuous: bool,
    /// Pre-prediction stationary velocity clamp active on this tick (prevents drift into rear).
    pub(super) stationary_clamped: bool,
    pub(super) last_lead_sample: Option<f64>,
    pub(super) last_ff_t: Option<f64>,
    pub(super) cut_in_latch: bool,
    pub(super) rear: bool,
    pub(super) in_rear_zone: bool,
    pub(super) just_crossed_origin: bool,
    pub(super) virtual_rear_until: f64,
    pub(super) side_reflection: Option<(f64, [f64; 3])>,
    pub(super) side_front_misses: u8,
    pub(super) front_overlap: Option<FrontOverlap>,
    pub(super) bsd_touched: bool,
    pub(super) split_until: f64,
    pub(super) detector_kind: VehicleKind,
    pub(super) kind_vote: f64,
    pub(super) car_streak: u8,
    pub(super) moto_hits: u8,
    pub(super) ped_hits: u8,
    pub(super) last_ped_t: Option<f64>,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct FrontOverlap {
    pub front_id: u64,
    // World-space anchors use PoseAt's left-positive convention.
    pub front_world: (f64, f64),
    pub side_world: (f64, f64),
    pub shared_at: Option<f64>,
    pub separate_at: Option<f64>,
    pub suppressed_at: Option<f64>,
    pub active: bool,
}

impl TrackedObject {
    pub(super) fn side_suppressed(&self) -> bool {
        self.front_overlap.is_some_and(|pair| pair.suppressed_at.is_some())
    }

    pub(super) fn vulnerable(&self) -> bool {
        self.moto_hits > 0
            || [self.kind, self.detector_kind].iter().any(|kind| {
                matches!(kind, VehicleKind::Pedestrian | VehicleKind::Motorcycle)
            })
    }

    pub fn is_confirmed(&self) -> bool {
        self.state == TrackState::Confirmed
    }

    pub(super) fn rear_exit_limit(&self) -> f64 {
        if self.bsd_touched {
            REAR_BSD_EXIT_LIMIT
        } else {
            REAR_NO_BSD_EXIT_LIMIT
        }
    }

    pub(super) fn cartesian(&self, frame: &super::road_frame::RoadFrame) -> (f64, f64) {
        let (x, y) = frame.cartesian(self.s, self.d);
        (
            x + self.projection_remainder.0,
            y + self.projection_remainder.1,
        )
    }

    pub(super) fn radar_age(&self, now: f64) -> f64 {
        self.evidence
            .last_radar_t
            .map_or(f64::INFINITY, |t| now - t)
    }

    /// Extend a confirmed near handoff only while its rear slot stays occupied.
    pub(super) fn rear_coast(&self, now: f64, was_rear: bool, blind: bool) -> bool {
        let age = self.radar_age(now);
        was_rear
            && self.handoff_until.is_finite()
            && ((REAR_LIMIT..0.).contains(&self.s) && age <= 1.65
                || self.s >= 0.
                    && age <= 0.55
                    && (blind && self.s <= 0.65 && self.v_s <= 0.
                        // A previously split car must be closing fast enough to reach zero
                        // within the shorter uncorroborated radar gap allowance.
                        || self.evidence.last_radar_t.is_some_and(|t| t <= self.split_until)
                            && self.v_s < -0.5 && self.s <= -self.v_s * (SPLIT_ORIGIN_WINDOW - age)))
    }

    pub(super) fn pending_stationary_hold(&self, now: f64, speed: f64, wx: f64, wy: f64) -> bool {
        !self.is_confirmed()
            && speed <= 3.0
            && self.v_s.abs() <= 0.8 + 1e-9
            && (1.0..=30.).contains(&self.s)
            && (0.50..=1.45).contains(&self.lane_u.abs())
            && (-0.6..=1.0).contains(&(self.v_s + speed))
            && self.radar_hits >= 3
            && self.stationary_vision_cand.is_some_and(|c| {
                c.frames == 1
                    && now >= c.first_t - 1e-9
                    && now - c.first_t <= 2.2 + 1e-9
                    && (wx - c.world_x).hypot(wy - c.world_y) <= 2.5
                    && (self.d - c.d).abs() <= 1.0
                    && self.lane == c.lane
            })
    }

    pub(super) fn supports_stationary_vision(
        &self,
        now: f64,
        speed: f64,
        wx: f64,
        wy: f64,
    ) -> bool {
        let radar_ok = self.evidence.last_radar_t == Some(now)
            || (self.is_confirmed() && speed <= 1.5 && self.v_s.abs() <= 0.8)
            || self.pending_stationary_hold(now, speed, wx, wy);
        radar_ok
            && self.radar_hits >= 3
            && (1.0..=30.).contains(&self.s)
            && (0.50..=1.45).contains(&self.lane_u.abs())
            && (-0.6..=1.0).contains(&(self.v_s + speed))
    }

    pub fn existence_p(&self) -> f64 {
        1. / (1. + (-self.existence_log_odds).exp())
    }

    pub(super) fn support(&mut self, log_likelihood: f64) {
        self.existence_log_odds = (self.existence_log_odds + log_likelihood).clamp(-5., 4.);
    }

    pub(super) fn vote(&mut self, kind: VehicleKind, confidence: f64) {
        if kind == VehicleKind::Motorcycle {
            if confidence >= 0.45 && self.detector_kind != VehicleKind::Heavy {
                self.moto_hits = self.moto_hits.saturating_add(1);
                self.ped_hits = 0;
                // Rider priority: motorcycle overrides pedestrian. Confirm on N >= 2 or high confidence
                // (require N >= 2 if previously voted Car to prevent single-frame false positives).
                let high_conf = confidence >= 0.75 && self.detector_kind != VehicleKind::Car;
                if self.moto_hits >= 2 || high_conf {
                    self.detector_kind = VehicleKind::Motorcycle;
                }
            }
            return;
        }
        if kind == VehicleKind::Pedestrian {
            return;
        }
        self.car_streak = if kind == VehicleKind::Car && confidence >= 0.6 {
            self.car_streak.saturating_add(1)
        } else {
            0
        };
        self.kind_vote = match kind {
            VehicleKind::Unknown | VehicleKind::Motorcycle | VehicleKind::Pedestrian => return,
            VehicleKind::Car => self.kind_vote - confidence,
            VehicleKind::Heavy => self.kind_vote + confidence,
        }
        .clamp(-4., 4.);
        if self.kind_vote >= 1.25 {
            self.detector_kind = VehicleKind::Heavy;
            self.ped_hits = 0;
        } else if self.kind_vote <= -1.25
            && (self.detector_kind != VehicleKind::Heavy
                || u32::from(self.car_streak) >= crate::vision::kind::N_FLIP)
        {
            self.detector_kind = VehicleKind::Car;
            self.ped_hits = 0;
        }
    }
}
#[derive(Clone, Copy, Debug)]
pub(super) struct RadarSample {
    pub time: f64,
    pub range: f64,
    pub relative_speed: f64,
    pub world_x: f64,
    pub world_y: f64,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct LastRadarMeasurement {
    pub time: f64,
    pub world_x: f64,
    pub world_y: f64,
    pub s: f64,
    pub v_rel: f64,
    pub v_abs: f64,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct StationaryVisionCandidate {
    pub first_t: f64,
    pub last_t: f64,
    pub world_x: f64,
    pub world_y: f64,
    pub d: f64,
    pub lane: i8,
    pub frames: u8,
    pub sparse_front_origin: bool,
    pub last_pair_used_sparse_gap: bool,
}

impl StationaryVisionCandidate {
    pub fn matches(self, world_x: f64, world_y: f64, d: f64, lane: i8) -> bool {
        (world_x - self.world_x).hypot(world_y - self.world_y) <= 2.5
            && (d - self.d).abs() <= 1.0
            && lane == self.lane
    }
}
