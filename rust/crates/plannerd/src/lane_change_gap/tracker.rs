use super::{GapLead, Plan, Reason};
use crate::{lead::Lead, Error};
use std::collections::VecDeque;
mod path;

#[derive(Clone, Debug, serde::Deserialize)]
pub struct Input<P = Vec<f64>> {
    pub now: f64,
    pub direction: i32,
    pub speed: f64,
    pub yaw_rate: f64,
    pub path_t: P,
    pub path_x: P,
    pub path_y: P,
    pub primary: Option<Lead>,
    pub secondary: Option<Lead>,
    pub blindspot: bool,
    pub valid: bool,
    pub legacy_side_input: bool,
}

#[derive(Debug)]
pub struct Tracker {
    direction: i32,
    started: f64,
    last_time: f64,
    heading: f64,
    ego_y: f64,
    primary_id: i32,
    history: VecDeque<(f64, f64, f64)>,
    target_id: Option<i32>,
    targets_since: f64,
    previous_leads: [Option<GapLead>; 2],
    entry_ids: [i32; 2],
    selection_changed: bool,
}

impl Default for Tracker {
    fn default() -> Self {
        Self {
            direction: 0,
            started: 0.,
            last_time: 0.,
            heading: 0.,
            ego_y: 0.,
            primary_id: -1,
            history: VecDeque::new(),
            target_id: None,
            targets_since: 0.,
            previous_leads: [None; 2],
            entry_ids: [-1; 2],
            selection_changed: false,
        }
    }
}

impl Tracker {
    pub const fn direction(&self) -> i32 {
        self.direction
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn update(&mut self, input: &Input) -> Result<Plan, Error> {
        self.update_frame(input, Plan::default(), false)
    }

    pub(crate) fn update_frame(
        &mut self,
        input: &Input<impl AsRef<[f64]>>,
        mut base: Plan,
        repeated: bool,
    ) -> Result<Plan, Error> {
        let active = matches!(input.direction, -1 | 1);
        if input.legacy_side_input
            || !active
            || !input.valid
            || !input.now.is_finite()
            || (repeated && (input.direction != self.direction || input.now != self.last_time))
        {
            self.reset();
            let reason = if input.legacy_side_input {
                Reason::LegacySideInput
            } else if active {
                Reason::InvalidInput
            } else {
                Reason::Inactive
            };
            return Ok(Plan {
                active,
                reason,
                ..Plan::default()
            });
        }
        let lead = GapLead::read(input.primary.as_ref());
        let second = GapLead::read(input.secondary.as_ref());
        let target = second.filter(|lead| lead.distance > 0.);
        let invalid_target = input.secondary.is_some_and(|lead| lead.status) && second.is_none();
        let selected_ids = [lead, second].map(|lead| lead.map_or(-1, |lead| lead.id));
        if self.direction != input.direction {
            self.reset();
            self.direction = input.direction;
            self.started = input.now;
            self.last_time = input.now;
            self.primary_id = lead.map_or(-1, |lead| lead.id);
            self.entry_ids = selected_ids;
        } else if !repeated
            && !(0. < input.now - self.last_time && input.now - self.last_time <= 0.15)
        {
            self.selection_changed = true;
        }
        self.selection_changed |= self.entry_ids != selected_ids;

        // Reuse the plan buffers, but never carry relief through a failed check.
        let prior_reason = base.reason;
        let prior_clearance = base.clearance;
        let prior_confidence = base.confidence;
        base.active = true;
        base.primary_id = self.primary_id;
        base.targets.clear();
        base.targets.extend(target);
        base.entry_ids.clear();
        base.entry_ids.extend(self.entry_ids);
        base.selected_ids.clear();
        base.selected_ids.extend(selected_ids);
        base.clearance = 0.;
        base.confidence = 0.;
        if ![input.speed, input.yaw_rate].iter().all(|v| v.is_finite())
            || !(5. ..=35.).contains(&input.speed)
            || input.yaw_rate.abs() > 0.08
        {
            self.history.clear();
            self.selection_changed = true;
            self.last_time = input.now;
            return Ok(Plan {
                reason: Reason::PoseOrSpeed,
                ..base
            });
        }
        if self.selection_changed {
            self.history.clear();
            self.last_time = input.now;
            return Ok(Plan {
                reason: Reason::SelectedLeadsChanged,
                ..base
            });
        }
        let dt = input.now - self.last_time;
        self.ego_y += input.speed * (self.heading + input.yaw_rate * dt * 0.5).sin() * dt;
        self.heading += input.yaw_rate * dt;
        self.last_time = input.now;
        // There are only two roles. A duplicate ID is rejected below.
        let current = [lead.filter(|a| target.is_none_or(|b| a.id != b.id)), target];
        let discontinuous = current.iter().flatten().any(|lead| {
            self.previous_leads
                .iter()
                .flatten()
                .find(|old| old.id == lead.id)
                .is_some_and(|old| {
                    (lead.distance - old.distance - old.relative_speed * dt).abs() > 2.
                        || (lead.speed - old.speed).abs() > 3.
                        || (lead.lateral - old.lateral).abs() > 0.8
                })
        });
        if !repeated {
            self.previous_leads = current;
        }
        if discontinuous {
            self.history.clear();
            self.targets_since = input.now;
            return Ok(Plan {
                reason: Reason::TrackDiscontinuity,
                ..base
            });
        }
        if input.now - self.started > 6. || self.heading.abs() > 0.15 {
            return Ok(Plan {
                reason: Reason::SessionLimit,
                ..base
            });
        }
        let Some(lead) = lead
            .filter(|lead| lead.id == self.primary_id && 8. < lead.distance && lead.distance < 60.)
        else {
            self.history.clear();
            return Ok(Plan {
                reason: Reason::PrimaryChanged,
                ..base
            });
        };
        if input.blindspot
            || invalid_target
            || second.is_some_and(|lead| lead.distance <= 3.)
            || base.targets.is_empty()
            || base.targets.iter().any(|target| target.id == lead.id)
        {
            self.targets_since = input.now;
            return Ok(Plan {
                reason: Reason::DestinationUnconfirmed,
                ..base
            });
        }
        let id = target.map(|target| target.id);
        if id != self.target_id {
            self.targets_since = input.now;
            self.target_id = id;
        }
        if repeated && prior_reason != Reason::ConfirmedDeparture {
            base.reason = prior_reason;
            return Ok(base);
        }
        let mut plan = self.check_path(input, lead, base, repeated)?;
        // A faster radar tick may withdraw or restrict clearance, never add it.
        if repeated && plan.reason == Reason::ConfirmedDeparture {
            plan.clearance = plan.clearance.max(prior_clearance);
            plan.confidence = plan.confidence.min(prior_confidence);
        }
        Ok(plan)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn confirmed() -> Result<(Tracker, Input, Plan), Error> {
        let lead = Lead {
            status: true,
            radar: true,
            radar_track_id: 17,
            d_rel: 20.,
            v_lead: 30.,
            ..Lead::default()
        };
        let mut input = Input {
            now: 1.,
            direction: 1,
            speed: 30.,
            yaw_rate: 0.075,
            path_t: vec![0., 0.5, 1., 1.5, 2., 2.5, 3.],
            path_x: vec![0., 15., 30., 45., 60., 75., 90.],
            path_y: vec![0.; 7],
            primary: Some(lead),
            secondary: Some(Lead {
                radar_track_id: 21,
                d_rel: 75.,
                y_rel: 3.,
                ..lead
            }),
            blindspot: false,
            valid: true,
            legacy_side_input: false,
        };
        let mut tracker = Tracker::default();
        let mut plan = Plan::default();
        for i in 0..=20 {
            let t = f64::from(i) * 0.05;
            input.now = 1. + t;
            // Keep the front vehicle fixed in world coordinates.
            let heading = input.yaw_rate * t;
            let y = input.speed * (1. - heading.cos()) / input.yaw_rate;
            input.primary.as_mut().unwrap().y_rel =
                (y + lead.d_rel * heading.sin()) / heading.cos();
            plan = tracker.update(&input)?;
        }
        assert_eq!(plan.reason, Reason::ConfirmedDeparture);
        assert!(plan.confidence > 0.);
        Ok((tracker, input, plan))
    }

    #[test]
    fn a_faster_radar_tick_can_refresh_the_target_but_not_count_motion() -> Result<(), Error> {
        let (mut tracker, mut input, plan) = confirmed()?;
        let history = tracker.history.clone();
        let clearance = plan.clearance;
        input.secondary.as_mut().unwrap().d_rel -= 1.;
        let plan = tracker.update_frame(&input, plan, true)?;
        assert_eq!(tracker.history, history);
        assert_eq!(plan.targets[0].distance, 74.);
        assert_eq!(plan.clearance, clearance);
        input.blindspot = true;
        let plan = tracker.update_frame(&input, plan, true)?;
        assert_eq!(plan.reason, Reason::DestinationUnconfirmed);
        assert_eq!((plan.clearance, plan.confidence), (0., 0.));
        input.blindspot = false;
        let plan = tracker.update_frame(&input, plan, true)?;
        assert_eq!((plan.clearance, plan.confidence), (0., 0.));
        Ok(())
    }

    #[test]
    fn a_lateral_shift_is_rechecked_without_advancing_the_path() -> Result<(), Error> {
        let (mut tracker, mut input, plan) = confirmed()?;
        let history = tracker.history.clone();
        input.primary.as_mut().unwrap().y_rel += 0.2;
        let plan = tracker.update_frame(&input, plan, true)?;
        assert_eq!(plan.reason, Reason::UnconfirmedMotion);
        assert_eq!(plan.confidence, 0.);
        assert_eq!(tracker.history, history);
        Ok(())
    }

    #[test]
    fn target_swap_or_bad_pose_cancels_relief_between_frames() -> Result<(), Error> {
        let (mut tracker, mut input, plan) = confirmed()?;
        input.secondary.as_mut().unwrap().radar_track_id += 1;
        let plan = tracker.update_frame(&input, plan, true)?;
        assert_eq!(plan.reason, Reason::SelectedLeadsChanged);
        assert_eq!(plan.confidence, 0.);

        let (mut tracker, mut input, plan) = confirmed()?;
        input.yaw_rate = f64::NAN;
        let plan = tracker.update_frame(&input, plan, true)?;
        assert_eq!(plan.reason, Reason::PoseOrSpeed);
        assert_eq!(plan.confidence, 0.);
        Ok(())
    }
}
