use super::Number;
use openpilot_cereal::custom_capnp::carrot_man;
use std::hash::{DefaultHasher, Hash, Hasher};

#[derive(Default)]
pub(super) enum CameraInput {
    Limit(f64),
    Clear,
    #[default]
    Unavailable,
}

impl CameraInput {
    pub(super) fn from_message(cm: carrot_man::Reader<'_>) -> Self {
        let Some(reason) = cm.get_decel_reason().ok().and_then(|r| r.to_str().ok()) else {
            return Self::Unavailable;
        };
        let speed_type = cm.get_x_spd_type();
        let external_camera = speed_type >= 0 && !matches!(speed_type, 4 | 22 | 100 | 101);
        if reason == "cam" {
            return if external_camera && cm.get_x_spd_dist() >= 0 {
                Self::checked_limit(cm.get_x_spd_limit())
            } else {
                Self::Unavailable
            };
        }
        if reason == "hda" && !cm.get_vehicle_navi_section_active() {
            return if cm.get_vehicle_navi_active() {
                Self::checked_limit(cm.get_vehicle_navi_speed())
            } else {
                Self::Unavailable
            };
        }
        if external_camera && cm.get_active_carrot() == 3 && cm.get_x_spd_dist() > 0 {
            return Self::checked_limit(cm.get_x_spd_limit());
        }
        Self::Clear
    }

    fn checked_limit(limit: i32) -> Self {
        if (30..=200).contains(&limit) {
            Self::Limit(f64::from(limit))
        } else {
            Self::Unavailable
        }
    }
}

#[derive(Default)]
pub(super) enum CameraSpeedHold {
    #[default]
    Off,
    Tracking {
        limit: f64,
        adjusted: bool,
        road: Option<RoadLimit>,
    },
    Holding {
        limit: f64,
        adjusted: bool,
        recovery: Recovery,
    },
}

impl CameraSpeedHold {
    pub(super) fn active(&self) -> bool {
        !matches!(self, Self::Off)
    }

    pub(super) fn update(
        &mut self,
        input: CameraInput,
        mut speed: Number,
        road_limit: Option<RoadLimit>,
        manual: bool,
    ) -> Number {
        match input {
            CameraInput::Limit(limit) => {
                let adjusted = match self {
                    Self::Tracking {
                        limit: previous,
                        adjusted,
                        ..
                    }
                    | Self::Holding {
                        limit: previous,
                        adjusted,
                        ..
                    } if *previous == limit => {
                        // A source handoff or short clear can report the same camera again.
                        *adjusted || manual
                    }
                    Self::Tracking {
                        limit: previous,
                        adjusted,
                        ..
                    } => {
                        if *previous < limit && !manual && !*adjusted {
                            speed = speed.min(Number::float(*previous));
                        }
                        manual
                    }
                    _ => manual,
                };
                let road = match self {
                    Self::Tracking { road, .. } => *road,
                    Self::Holding { recovery, .. } => recovery.road_limit,
                    Self::Off => road_limit,
                };
                // The planner applies the approach cap. The selected speed is
                // independent of ego speed, which can be limited by a lead car.
                *self = Self::Tracking {
                    limit,
                    adjusted,
                    road,
                };
            }
            CameraInput::Clear | CameraInput::Unavailable => {
                if let Self::Tracking {
                    limit,
                    adjusted,
                    road,
                } = self
                {
                    if !manual && !*adjusted {
                        speed = speed.min(Number::float(*limit));
                    }
                    // Missing data can remove the planner's cap before the
                    // camera disappears. Retain its identity across the gap.
                    if matches!(input, CameraInput::Clear) {
                        *self = Self::Holding {
                            limit: *limit,
                            adjusted: *adjusted,
                            recovery: Recovery {
                                road_limit: *road,
                                ..Default::default()
                            },
                        };
                    }
                }
            }
        }
        speed
    }

    pub(super) fn driver_adjusted(&mut self) {
        match self {
            Self::Tracking { adjusted, .. } => *adjusted = true,
            Self::Holding {
                adjusted, recovery, ..
            } => {
                *adjusted = true;
                recovery.model_reference = None;
                recovery.model = Default::default();
                recovery.lead = Default::default();
                recovery.road.reset();
            }
            Self::Off => {}
        }
    }

    pub(super) fn road_speed_applied(&mut self, speed: f64) {
        if let Self::Holding { recovery, .. } = self {
            recovery.model_reference = Some(speed);
            recovery.model = Default::default();
            recovery.lead = Default::default();
        }
    }

    pub(super) fn auto_increases(
        &mut self,
        inputs: SpeedInputs,
        speed: f64,
        model_target: Option<f64>,
        lead_target: f64,
        lead_quiet: bool,
        lead_requested: bool,
    ) -> Increase {
        match self {
            Self::Off => Increase::ALL,
            Self::Tracking { .. } => Increase::default(),
            Self::Holding { recovery, .. } => recovery.increases(
                inputs,
                speed,
                model_target,
                lead_target,
                lead_quiet,
                lead_requested,
            ),
        }
    }
}

// These windows require successive, fresh source samples. Passage alone never
// rearms a request, and the model/radar may briefly settle as the cap clears.
const QUIET_SECS: f64 = 3.;
const REQUEST_SECS: f64 = 0.3;
pub(super) const NAV_MAX_AGE: f64 = 1.;
pub(super) const MOTION_MAX_AGE: f64 = 0.35;

#[derive(Clone, Copy, Default)]
pub(super) struct SpeedInputs {
    pub(super) nav: Option<NavSample>,
    pub(super) road_limit: i32,
    pub(super) model: Option<f64>,
    pub(super) radar: Option<f64>,
}

impl SpeedInputs {
    pub(super) fn road_sample(self) -> Option<(RoadLimit, f64)> {
        self.nav.map(|nav| {
            (
                RoadLimit {
                    limit: self.road_limit,
                    source: nav.source,
                },
                nav.stamp,
            )
        })
    }
}

#[derive(Clone, Copy, PartialEq)]
pub(super) struct RoadLimit {
    limit: i32,
    source: u64,
}

#[derive(Clone, Copy)]
pub(super) struct NavSample {
    stamp: f64,
    source: u64,
}

impl NavSample {
    pub(super) fn from_message(cm: carrot_man::Reader<'_>, stamp: f64) -> Option<Self> {
        let owner = cm.get_navi_owner().ok()?.to_str().ok()?;
        let session = cm.get_navi_session_id().ok()?.to_str().ok()?;
        if !owner.is_empty()
            && (!cm.get_navi_control_allowed() || !(0..=1000).contains(&cm.get_navi_owner_age_ms()))
        {
            return None;
        }
        let mut source = DefaultHasher::new();
        (owner, session).hash(&mut source);
        Some(Self {
            stamp,
            source: source.finish(),
        })
    }
}

#[derive(Clone, Copy, Default)]
pub(super) struct Increase {
    pub(super) model: bool,
    pub(super) lead: bool,
    pub(super) road: bool,
    pub(super) confirmed_road_increase: bool,
}

impl Increase {
    pub(super) const ALL: Self = Self {
        model: true,
        lead: true,
        road: true,
        confirmed_road_increase: false,
    };

    pub(super) fn explicit(inputs: SpeedInputs) -> Self {
        Self {
            model: inputs.nav.is_some() && inputs.model.is_some(),
            lead: inputs.nav.is_some() && inputs.radar.is_some(),
            road: inputs.nav.is_some(),
            confirmed_road_increase: false,
        }
    }
}

#[derive(Default)]
pub(super) struct Recovery {
    road_limit: Option<RoadLimit>,
    road: Confirmation<RoadLimit>,
    model_reference: Option<f64>,
    model: RequestRecovery,
    lead: RequestRecovery,
}

impl Recovery {
    fn increases(
        &mut self,
        inputs: SpeedInputs,
        speed: f64,
        model_target: Option<f64>,
        lead_target: f64,
        lead_quiet: bool,
        lead_requested: bool,
    ) -> Increase {
        let road = inputs.road_sample();
        let same_road = self.road.continues(road, NAV_MAX_AGE);
        let confirmed = self.road.observe(road, QUIET_SECS, NAV_MAX_AGE);
        if !same_road {
            self.model = Default::default();
            self.lead = Default::default();
        }
        let mut road_increase = false;
        if let Some((current, _)) = road.filter(|_| confirmed) {
            // A new owner or session can establish a baseline after it settles.
            road_increase = self.road_limit.is_some_and(|previous| {
                previous.source == current.source
                    && previous.limit > 0
                    && previous.limit < current.limit
            });
            if current.limit > 0
                || self
                    .road_limit
                    .is_none_or(|previous| previous.source != current.source)
            {
                self.road_limit = Some(current);
            }
        }
        // Negative ApplyModelSpeed can lower the set speed along with the
        // target. Compare the old request against the set speed at passage.
        let model_reference = *self.model_reference.get_or_insert(speed);
        let model = self.model.observe(
            inputs.model.filter(|_| road.is_some()).zip(model_target),
            model_target.is_some_and(|target| target <= model_reference),
            model_target.is_some_and(|target| target > speed),
        );
        let lead = self.lead.observe(
            inputs
                .radar
                .filter(|_| road.is_some())
                .map(|stamp| (stamp, lead_target)),
            lead_quiet,
            lead_requested,
        );
        Increase {
            model: confirmed && model,
            lead: confirmed && lead,
            road: road_increase,
            confirmed_road_increase: road_increase,
        }
    }
}

struct Confirmation<T> {
    samples: Option<(T, f64, f64)>,
}

impl<T> Default for Confirmation<T> {
    fn default() -> Self {
        Self { samples: None }
    }
}

impl<T: Copy + PartialEq> Confirmation<T> {
    fn reset(&mut self) {
        self.samples = None;
    }

    fn continues(&self, value: Option<(T, f64)>, max_gap: f64) -> bool {
        self.samples
            .zip(value)
            .is_some_and(|((previous, _, last), (current, stamp))| {
                current == previous && (0. ..max_gap).contains(&(stamp - last))
            })
    }

    fn observe(&mut self, value: Option<(T, f64)>, duration: f64, max_gap: f64) -> bool {
        let Some((value, stamp)) = value else {
            self.reset();
            return false;
        };
        let first = if self.continues(Some((value, stamp)), max_gap) {
            self.samples.map_or(stamp, |(_, first, _)| first)
        } else {
            stamp
        };
        self.samples = Some((value, first, stamp));
        stamp - first >= duration
    }
}

#[derive(Default)]
struct RequestRecovery {
    last: Option<f64>,
    phase: RequestPhase,
}

enum RequestPhase {
    WaitingForQuiet(Confirmation<()>),
    WaitingForIncrease {
        quiet_target: f64,
        samples: Confirmation<()>,
    },
    Restored,
}

impl Default for RequestPhase {
    fn default() -> Self {
        Self::WaitingForQuiet(Confirmation::default())
    }
}

impl RequestRecovery {
    fn observe(&mut self, sample: Option<(f64, f64)>, quiet: bool, increasing: bool) -> bool {
        let Some((stamp, target)) = sample else {
            *self = Self::default();
            return false;
        };
        if !self
            .last
            .is_some_and(|last| (0. ..MOTION_MAX_AGE).contains(&(stamp - last)))
        {
            self.phase = Default::default();
        }
        self.last = Some(stamp);
        match &mut self.phase {
            RequestPhase::WaitingForQuiet(samples) => {
                if samples.observe(quiet.then_some(((), stamp)), QUIET_SECS, MOTION_MAX_AGE) {
                    self.phase = RequestPhase::WaitingForIncrease {
                        quiet_target: target,
                        samples: Confirmation::default(),
                    };
                }
                false
            }
            RequestPhase::WaitingForIncrease {
                quiet_target,
                samples,
            } => {
                if quiet {
                    *quiet_target = quiet_target.min(target);
                }
                // Require a change in the request itself. A separate source
                // lowering the set speed cannot revive the previous request.
                let new_request = increasing && target >= *quiet_target + 2.;
                if !samples.observe(
                    new_request.then_some(((), stamp)),
                    REQUEST_SECS,
                    MOTION_MAX_AGE,
                ) {
                    return false;
                }
                self.phase = RequestPhase::Restored;
                true
            }
            RequestPhase::Restored => true,
        }
    }
}

#[cfg(test)]
mod tests;
