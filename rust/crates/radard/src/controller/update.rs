use super::{constants::*, forced_scc, range::central_vision, scc, Controller, Input, Output};
use crate::{
    association,
    lead::{self, Entry},
    load_shed,
    math::maximum,
    path::Path,
    point::{Point, TrackId},
    predictor,
    primary::{self, constants::*, source, stationary_geometry::cross_position_cost},
    scope,
    selection::{Candidate, Identity as CandidateIdentity},
    trajectory_cutin, trajectory_cutout, Error, Lead,
};
use std::collections::HashSet;

fn pick_side(leads: &[Lead]) -> Option<Lead> {
    leads
        .iter()
        .filter(|lead| lead.d_rel > 5. && lead.d_path.abs() < 3.5)
        .min_by(|a, b| a.d_rel.total_cmp(&b.d_rel))
        .copied()
}
fn pick_two(leads: &[Lead]) -> Vec<Lead> {
    let mut usable = leads
        .iter()
        .filter(|lead| lead.v_lead > 2. && lead.d_path.abs() < 4.2 && lead.d_rel > 2.);
    let Some(first) = usable.next() else {
        return Vec::new();
    };
    let mut result = vec![*first];
    if let Some(second) = usable.find(|lead| lead.d_rel - first.d_rel >= 5.) {
        result.push(*second);
    }
    result
}
/// The nearest moving front-radar point in our lane beyond the lead. Not from
/// `leads_center`: that list has the corner radars, whose far points are too
/// noisy in acceleration, and no front points that we close in on fast.
fn next_in_lane<'a>(points: &'a [Point], path: &Path, lead: &Lead) -> Option<(&'a Point, f64)> {
    points
        .iter()
        .filter(|p| p.source == "frontRadar" && p.v_lead > 2. && p.d_rel > lead.d_rel + 6.)
        .map(|point| (point, path.project(point.d_rel, point.y_rel).d_path))
        .filter(|(_, d_path)| d_path.abs() < 1.3)
        .min_by(|(a, _), (b, _)| a.d_rel.total_cmp(&b.d_rel))
}
fn candidate(lead: Lead, point: &Point) -> Candidate {
    Candidate {
        lead,
        source: point.source.clone(),
        track_id: point.track_id,
        continuity_id: 0,
        retainable: true,
        confirmed_cutin: false,
        confirmed_stationary_shadow: false,
        allow_low_speed: false,
    }
}

impl<P: crate::predictor::CutOutPredictor> Controller<P> {
    fn display_leads(
        &self,
        scoped: &[scope::Scoped<'_>],
        estimates: &[trajectory_cutin::Estimate],
        // joongyu01 RadarCutInLoadShed: shed points that count as estimated.
        shed: &[&Point],
    ) -> Result<[Vec<Lead>; 3], Error> {
        let protected: HashSet<_> = estimates
            .iter()
            .map(|e| &e.point)
            .chain(shed.iter().copied())
            .map(|p| (p.source.as_str(), p.track_id))
            .collect();
        let visible = scope::visible_scoped(scoped, None, |point| {
            !protected.is_empty() && protected.contains(&(point.source.as_str(), point.track_id))
        });
        let mut result = [Vec::new(), Vec::new(), Vec::new()];
        for value in visible {
            // A repeated track ID must not overwrite another observation's lane.
            let d_path = value.projection.d_path;
            let lead = self.radar_lead(value.point, d_path, 0.03, 0.)?;
            let index = if d_path.abs() < 1.8 {
                1
            } else if d_path > 0. {
                0
            } else {
                2
            };
            result[index].push(lead);
        }
        for values in &mut result {
            values.sort_by(|a, b| a.d_rel.total_cmp(&b.d_rel));
        }
        Ok(result)
    }
    pub fn update(&mut self, input: &Input) -> Result<Output, Error> {
        let Input {
            time_s: time,
            v_ego,
            points: raw_points,
            model,
            yaw_rate_rad_s: yaw,
            steering_angle_deg,
            radar_to_model_time_s: skew,
        } = input;
        let (time, v_ego, yaw, skew) = (*time, *v_ego, *yaw, *skew);
        let path_points = model.path();
        if path_points.len() < 2 {
            self.reset_invalid_path();
            return Ok(Output::default());
        }
        let path = Path::new(&path_points)?;
        let points = self.points_at_model_time(raw_points, v_ego, skew);
        self.lead_dynamics.update(&points, time - skew);
        let matches = self.front_kinematic_associator.update(&points);
        let selected = source::dpath_primary(&points, self.enable_radar_tracks);
        // The stationary matcher discards every SCC point. In radar modes all
        // other points are eligible for that filter, including corner tracks.
        let stationary = if self.enable_radar_tracks > 0 {
            points.as_slice()
        } else {
            &[]
        };
        let allowed: HashSet<String> = if self.enable_radar_tracks <= -2 {
            HashSet::new()
        } else if self.enable_radar_tracks <= 0 {
            HashSet::from(["scc".to_owned()])
        } else if self.enable_radar_tracks == 2 {
            HashSet::from(["scc".to_owned(), "frontRadar".to_owned()])
        } else {
            HashSet::from(["frontRadar".to_owned()])
        };
        let mut matched = self.primary_matcher.update(
            &primary::Frame {
                vision: model.primary_vision(),
                points: &selected,
                path: &path,
                time: Some(time),
                prefer_corner: false,
                prefer_primary: true,
                yaw_rate: yaw,
                allowed_output_sources: Some(&allowed),
            },
            Some(stationary),
        );
        let vision = self.primary_matcher._vision_fallback;
        if matches!(self.enable_radar_tracks, -1 | 0) {
            matched = source::unconditional_scc(&points);
            self.reset_range_mismatch();
            self._moving_range_last_point = None;
            self._moving_range_last_time_s = None;
            self.reset_stationary_range();
        } else if self.reject_farther(matched.as_ref(), vision, &path, time) {
            matched = None;
        }
        let mut forced_scc_body = false;
        if matched.is_none() && self.enable_radar_tracks == 3 {
            matched = source::unconditional_scc(&points);
            if matched.as_ref().is_some_and(|m| {
                self.reject_forced_scc(&m.point, &points, &path, vision, model, time)
            }) {
                matched = None;
            } else if let Some(scc) = &matched {
                // joongyu01 `_forced_scc_front_body`: the front track of the
                // same body, when there is one, is what gets published.
                if let Some(body) = forced_scc::front_body(scc, &points, &path, vision) {
                    matched = Some(body);
                    forced_scc_body = true;
                }
            } else {
                self.forced_scc_rejected_s = None;
                self._forced_scc_previous = None;
            }
        } else {
            self.forced_scc_rejected_s = None;
            self._forced_scc_previous = None;
        }
        if matched.is_some() {
            self.scc_primary_fallback_matcher.reset();
        } else if self.enable_radar_tracks == 2 {
            let selected: Vec<_> = source::scc_points(&points, 2).cloned().collect();
            let allowed = HashSet::from(["scc".to_owned()]);
            matched = self.scc_primary_fallback_matcher.update(
                &primary::Frame {
                    vision: model.primary_vision(),
                    points: &selected,
                    path: &path,
                    time: Some(time),
                    prefer_corner: false,
                    prefer_primary: true,
                    yaw_rate: yaw,
                    allowed_output_sources: Some(&allowed),
                },
                Some(&[]),
            );
        } else {
            self.scc_primary_fallback_matcher.reset();
        }
        let vision_candidate = vision
            .filter(|_| self.enable_radar_tracks <= 0 || central_vision(vision, &path))
            .map(|vision| lead::from_vision(&vision, &path, [v_ego, model.ego_speed(v_ego)]));
        let matched = self.confirm_vision_transition(
            matched,
            vision_candidate.as_ref(),
            &points,
            &path,
            time,
        );
        if forced_scc_body {
            // Still an SCC fallback frame: like the SCC object, it never
            // delays the next frame's switch to vision.
            self._vision_transition_radar = None;
        }
        let mut lead_one = if let Some(matched) = &matched {
            Some(self.radar_lead(
                &matched.point,
                matched.d_path,
                matched.probability,
                matched.score,
            )?)
        } else {
            vision_candidate
        };
        let stopping_corner =
            if self.enable_radar_tracks > 0 && self.motion_sensor == "corner" && lead_one.is_none()
            {
                self.stopping_lane_corner_tracker.update(
                    time,
                    v_ego,
                    model,
                    &points,
                    model.primary_vision(),
                )
            } else {
                self.stopping_lane_corner_tracker.reset();
                None
            };
        let in_lane_corner = if self.enable_radar_tracks > 0 && self.motion_sensor == "corner" {
            self.in_lane_corner_tracker.update(
                time,
                v_ego,
                model,
                &points,
                model.primary_vision(),
                Some(time - skew),
            )
        } else {
            self.in_lane_corner_tracker.reset();
            None
        };
        let cutout_point = matched
            .as_ref()
            .filter(|_| self.enable_radar_tracks > 0)
            .map(|matched| &matched.point);
        let paired: Vec<_> = points
            .iter()
            .filter(|point| {
                cutout_point.is_some_and(|cutout| {
                    point.corner()
                        && matches
                            .get(&point.identity())
                            .is_some_and(|front| front.track_id == cutout.track_id)
                        && (point.d_rel - cutout.d_rel).abs() <= 1.5
                        && (point.v_rel - cutout.v_rel).abs() <= 2.
                })
            })
            .collect();
        let lateral = cutout_point.and_then(|cutout| {
            paired
                .into_iter()
                .min_by(|a, b| {
                    (a.d_rel - cutout.d_rel)
                        .abs()
                        .total_cmp(&(b.d_rel - cutout.d_rel).abs())
                })
                .or(Some(cutout))
        });
        let cutout = self.trajectory_cutout.update(trajectory_cutout::Input {
            time_s: time,
            point: cutout_point,
            lateral,
            vision: vision.as_ref(),
            path: Some(&path),
            v_ego,
            yaw_rate: yaw,
        })?;
        if let Some(lead) = &mut lead_one {
            lead.cut_out_time = cutout.time_s;
            lead.cut_out_confidence = cutout.confidence;
        }
        let mut motion = self.select_motion_points(&points);
        if self.motion_sensor == "corner" {
            let matched_front: HashSet<_> = matches
                .values()
                .filter(|point| point.source == "frontRadar")
                .map(|point| point.track_id)
                .collect();
            motion.extend(
                points
                    .iter()
                    .filter(|point| {
                        point.source == "frontRadar"
                            && point.v_rel.abs() <= 5.
                            && !matched_front.contains(&point.track_id)
                    })
                    .cloned(),
            );
        }
        let scoped = scope::points(&motion, &path);
        // joongyu01 RadarCutInLoadShed: while radard is falling behind, the
        // detector gets only the points it could use.
        let shed = self
            .cutin_load_shed
            .then(|| load_shed::shed_cutin_points(&motion, lead_one.as_ref(), v_ego, &matches));
        let estimates = self
            .trajectory_cutin
            .update(trajectory_cutin::Frame {
                time_s: time,
                v_ego,
                points: shed.as_deref().unwrap_or(&motion),
                path: &path,
                model,
                yaw_rate: yaw,
                steering_angle_deg: *steering_angle_deg,
                vision_required_front: self.motion_sensor == "corner",
                primary: lead_one.as_ref(),
                matches: Some(&matches),
            })?
            .to_vec();
        // Display and lane-change inputs stay as they were: display_leads
        // shows an occluded point only with an estimate, and the full
        // detector gives every in-scope point one. A shed point keeps the
        // visibility it had.
        let shed_in_scope: Vec<&Point> = shed.as_ref().map_or_else(Vec::new, |kept| {
            let kept: HashSet<_> = kept.iter().map(Point::identity).collect();
            motion
                .iter()
                .filter(|point| {
                    !kept.contains(&point.identity()) && load_shed::in_cutin_scope(point, &path)
                })
                .collect()
        });
        let [leads_left, leads_center, leads_right] =
            self.display_leads(&scoped, &estimates, &shed_in_scope)?;
        let active = self.lead_two_tracker.active_identity.clone();
        let mut candidates = Vec::new();
        let mut confirmed_leads = Vec::new();
        let mut risk_leads = Vec::new();
        self._same_row_suppressed_until
            .retain(|_, until| time <= *until);
        for estimate in &estimates {
            let point = &estimate.point;
            let lead_point = association::prefer_front(point, &matches);
            let d_path = if point.corner() && matches.contains_key(&point.identity()) {
                path.project(lead_point.d_rel, lead_point.y_rel).d_path
            } else {
                estimate.d_path
            };
            let lead = self.radar_lead(&lead_point, d_path, 0.03, estimate.confidence)?;
            let source = if estimate.cross_sensor_supported {
                lead_point
                    .kinematics_source
                    .clone()
                    .unwrap_or_else(|| point.source.clone())
            } else {
                point.source.clone()
            };
            let track_id = if estimate.cross_sensor_supported {
                lead_point.kinematics_track_id.unwrap_or(point.track_id)
            } else {
                point.track_id
            };
            let continuity_id = if estimate.cross_sensor_supported {
                u64::try_from(track_id.0)
                    .map_err(|_| Error::Contract("negative cross-sensor continuity identity"))?
            } else {
                estimate.continuity_id
            };
            let identity = CandidateIdentity(source.clone(), track_id, continuity_id);
            let same_row = estimate.cross_sensor_supported
                && !estimate.vision_supported
                && lead_one.is_some_and(|primary| {
                    primary.status && lead.d_rel > 8. && (lead.d_rel - primary.d_rel).abs() <= 3.
                });
            if same_row {
                self._same_row_suppressed_until
                    .insert(identity.clone(), time + 0.75);
            }
            let suppressed = !estimate.vision_supported
                && time
                    <= self
                        ._same_row_suppressed_until
                        .get(&identity)
                        .copied()
                        .unwrap_or(f64::NEG_INFINITY);
            if lead::duplicates_primary(&lead, lead_one.as_ref()) || suppressed {
                if active.as_ref() == Some(&identity) {
                    self.lead_two_tracker.reset();
                }
                continue;
            }
            let compete = lead::can_compete(
                &lead,
                lead_one.as_ref(),
                Entry {
                    projected: estimate.time_to_overlap_s.is_some() || estimate.confirmed_cutin,
                    horizon: estimate.time_to_overlap_s,
                },
            );
            let detected = self.cut_in_sensitivity > 0 && estimate.confirmed_cutin && compete;
            if detected {
                confirmed_leads.push(lead);
            }
            if self.cut_in_sensitivity > 0 && estimate.predecel_risk && compete {
                risk_leads.push(lead);
            } else if self.cut_in_sensitivity > 0 && estimate.early_entry {
                // `compete` needs a predicted overlap; the early entry has its
                // own margin to the lead instead.
                risk_leads.push(Lead {
                    score: maximum(
                        lead.score,
                        trajectory_cutin::constants::EARLY_ENTRY_MIN_SCORE,
                    ),
                    ..lead
                });
            }
            if estimate.entry_withdrawn
                || estimate.passing_before_overlap
                || estimate.parallel_drift
                || estimate.rear_pass
                || estimate.stationary_pair_alias
            {
                if active.as_ref() == Some(&identity) {
                    self.lead_two_tracker.reset();
                }
                continue;
            }
            candidates.push(Candidate {
                lead,
                source,
                track_id,
                continuity_id,
                retainable: estimate.current_path || estimate.d_path * estimate.d_path_rate <= 0.,
                confirmed_cutin: detected && estimate.control_eligible,
                allow_low_speed: estimate.cross_sensor_supported,
                confirmed_stationary_shadow: false,
            });
        }
        let lead_cutin_risk = risk_leads.into_iter().min_by(|a, b| {
            (a.d_rel, -a.score)
                .partial_cmp(&(b.d_rel, -b.score))
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        let front_points;
        let front_projections;
        let (front_motion, front_scoped) = if self.motion_sensor == "front" {
            (&motion, &scoped)
        } else {
            front_points = points
                .iter()
                .filter(|point| point.source == "frontRadar")
                .cloned()
                .collect::<Vec<_>>();
            front_projections = scope::points(&front_points, &path);
            (&front_points, &front_projections)
        };
        let primary_id = lead_one
            .filter(|lead| lead.radar)
            .map_or(TrackId(-1), |lead| TrackId(i128::from(lead.radar_track_id)));
        let requested: HashSet<_> = front_motion
            .iter()
            .filter(|point| point.track_id == primary_id)
            .map(Point::identity)
            .collect();
        let predictions = self.primary_cut_out_predictor.predict(predictor::Frame {
            time_s: time,
            v_ego,
            yaw_rate: yaw,
            points: front_motion,
            path: &path,
            requested: &requested,
            scoped: Some(front_scoped),
        })?;
        let probability = predictions
            .iter()
            .filter(|(identity, _)| identity.1 == primary_id)
            .fold(0., |value, (_, prob)| maximum(value, *prob));
        let mut stationary_candidates = Vec::new();
        for value in &scoped {
            if !value.point.corner() {
                continue;
            }
            let probability = self
                .primary_matcher
                ._vision_fallback
                .filter(|vision| {
                    (value.point.v_lead - vision.velocity).abs()
                        <= STATIONARY_MAX_VISION_SPEED_DELTA_MPS
                        && cross_position_cost(Some(*vision), value.point).is_some()
                })
                .map_or(0., |vision| vision.probability);
            let lead = self.radar_lead(value.point, value.projection.d_path, probability, 0.)?;
            stationary_candidates.push(candidate(lead, value.point));
        }
        let handoff = self.stationary_primary_handoff_tracker.update(
            time,
            lead_one.as_ref(),
            &stationary_candidates,
            active.as_ref(),
        );
        if let Some(handoff) = handoff {
            if !candidates
                .iter()
                .any(|candidate| candidate.identity() == handoff.identity())
            {
                candidates.push(handoff);
            }
        }
        let mut shadow_inputs = Vec::new();
        for value in front_scoped {
            let point = value.point;
            let identity = CandidateIdentity(point.source.clone(), point.track_id, 0);
            let retained = active.as_ref() == Some(&identity);
            let supported = scc::shadow_supported(point, &points, &path);
            if point.radar_track_state < 2 || !(supported || retained) {
                continue;
            }
            let lead = self.radar_lead(point, value.projection.d_path, 0.03, probability)?;
            let candidate = candidate(lead, point);
            if supported {
                shadow_inputs.push(candidate.clone());
            }
            if retained && point.track_id != primary_id {
                candidates.push(candidate);
            }
        }
        let shadow = self.stationary_shadow_tracker.update(
            time,
            lead_one.as_ref(),
            probability,
            &shadow_inputs,
        );
        if let Some(shadow) = shadow {
            if shadow.confirmed_stationary_shadow
                && shadow.track_id != primary_id
                && !candidates
                    .iter()
                    .any(|candidate| candidate.identity() == shadow.identity())
            {
                candidates.push(shadow);
            }
        }
        if let Some(active) = &active {
            if !candidates
                .iter()
                .any(|candidate| candidate.identity() == *active)
            {
                if let Some(point) = points
                    .iter()
                    .find(|point| point.source == active.0 && point.track_id == active.1)
                {
                    let lead_point = association::prefer_front(point, &matches);
                    let d_path = path.project(lead_point.d_rel, lead_point.y_rel).d_path;
                    let lead = self.radar_lead(&lead_point, d_path, 0.03, 0.)?;
                    if !lead::duplicates_primary(&lead, lead_one.as_ref()) {
                        candidates.push(Candidate {
                            continuity_id: active.2,
                            ..candidate(lead, point)
                        });
                    }
                }
            }
        }
        let selection = self
            .lead_two_tracker
            .update(time, lead_one.as_ref(), &candidates);
        let scc_point = points
            .iter()
            .filter(|point| {
                self.enable_radar_tracks >= 2
                    && point.measured
                    && point.source == "scc"
                    && 0.8 < point.d_rel
                    && point.d_rel <= SCC_LEAD_TWO_MAX_DREL_M
                    && point.v_lead < SCC_LEAD_TWO_MAX_VLEAD_MPS
            })
            .min_by(|a, b| a.d_rel.total_cmp(&b.d_rel));
        let physical =
            scc_point.and_then(|scc| scc::physical_support(scc, points.iter(), &path, true));
        let supported = scc_point.is_some_and(|scc| {
            scc::independently_supported(
                scc,
                physical,
                &points,
                &path,
                model.primary_vision(),
                lead_one.as_ref(),
            )
        });
        let scc_point = self.scc_lead_two_tracker.update(time, scc_point, supported);
        let mut scc_lead = None;
        if let Some(scc) = &scc_point {
            let point = physical.unwrap_or(scc);
            let lead = self.radar_lead(
                point,
                path.project(point.d_rel, point.y_rel).d_path,
                0.03,
                if physical.is_some() { 1. } else { 0.5 },
            )?;
            if scc::can_compete(&lead, lead_one.as_ref()) {
                scc_lead = Some(lead);
            }
        }
        let mut lead_two = selection.lead_two;
        if let Some((point, offset)) = in_lane_corner.filter(|_| lead_one.is_none_or(|v| !v.radar))
        {
            if lead_two.is_none_or(|v| point.d_rel < v.d_rel) {
                lead_two = Some(self.radar_lead(
                    &point,
                    offset,
                    model.primary_vision().map_or(0., |v| v.probability),
                    1.,
                )?);
            }
        }
        if let Some((point, offset)) = stopping_corner {
            if lead_two.is_none_or(|v| point.d_rel < v.d_rel) {
                lead_two = Some(self.radar_lead(
                    &point,
                    offset,
                    model.primary_vision().map_or(0., |v| v.probability),
                    1.,
                )?);
            }
        }
        if scc_lead.is_some_and(|scc| lead_two.is_none_or(|lead| scc.d_rel < lead.d_rel)) {
            lead_two = scc_lead;
        }
        let lead_next = lead_one
            .filter(|lead| lead.radar)
            .and_then(|lead| next_in_lane(&points, &path, &lead))
            // only logged, so a failure here must not cost the leads above
            .and_then(|(point, d_path)| self.radar_lead(point, d_path, 0.03, 0.).ok());
        confirmed_leads.sort_by(|a, b| a.d_rel.total_cmp(&b.d_rel));
        Ok(Output {
            lead_one,
            lead_two,
            lead_left: pick_side(&leads_left),
            lead_right: pick_side(&leads_right),
            leads_left2: pick_two(&leads_left),
            leads_right2: pick_two(&leads_right),
            leads_left,
            leads_center,
            leads_right,
            leads_cutin: confirmed_leads,
            lead_cutin_risk,
            lead_next,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_next_car_is_a_moving_front_point_in_our_lane_beyond_the_lead() -> Result<(), Error> {
        let path = Path::new(&[[0., 0.], [100., 0.]])?;
        let point = |track_id, source: &str, d_rel, y_rel, v_lead| Point {
            track_id: TrackId(track_id),
            source: source.into(),
            d_rel,
            y_rel,
            v_lead,
            ..Point::default()
        };
        let lead = Lead {
            d_rel: 20.,
            ..Lead::default()
        };
        let points = [
            point(1, "frontRadar", 60., 0., 15.),
            point(2, "frontRadar", 50., 0.5, 15.),
            point(3, "corner235", 40., 0., 15.),
            point(4, "frontRadar", 40., 2., 15.),
            point(5, "frontRadar", 40., 0., 0.5),
            point(6, "frontRadar", 25., 0., 15.),
        ];
        let next = next_in_lane(&points, &path, &lead);
        assert_eq!(next.map(|(p, _)| p.track_id), Some(TrackId(2)));
        assert!(next_in_lane(&points[2..], &path, &lead).is_none());
        Ok(())
    }

    #[test]
    fn duplicate_track_ids_keep_separate_visibility_and_projection() -> Result<(), Error> {
        let controller: Controller = Controller::new(crate::controller::Options::default());
        let point = |d_rel| Point {
            source: "frontRadar".into(),
            track_id: TrackId(8),
            measured: true,
            d_rel,
            ..Point::default()
        };
        let points = [point(10.), point(12.), point(25.)];
        let scoped: [scope::Scoped<'_>; 3] = std::array::from_fn(|i| scope::Scoped {
            point: &points[i],
            distance: points[i].d_rel,
            projection: crate::path::Projection {
                d_path: [0., 3., 3.][i],
                ..Default::default()
            },
        });
        let [left, center, right] = controller.display_leads(&scoped, &[], &[])?;
        assert_eq!((left.len(), center.len(), right.len()), (1, 1, 0));
        assert_eq!((left[0].d_rel, left[0].d_path), (12., 3.));
        assert_eq!((center[0].d_rel, center[0].d_path), (10., 0.));
        Ok(())
    }

    /// What the planner gets: a risk lead it does not ignore, and nothing that
    /// rings or becomes a lead.
    #[test]
    fn early_entry_is_published_as_risk_only() -> Result<(), Error> {
        let options = |cut_in_sensitivity| crate::controller::Options {
            prefer_corner_radar: true,
            enable_radar_tracks: 3,
            cut_in_sensitivity,
            ..Default::default()
        };
        let mut controller: Controller = Controller::new(options(3));
        let mut off: Controller = Controller::new(options(0));
        let mut risk = None;
        for frame in 0..4 {
            let time_s = 0.05 * f64::from(frame);
            let input = Input {
                time_s,
                v_ego: 18.,
                points: vec![Point {
                    source: "corner235".into(),
                    track_id: TrackId(4875),
                    measured: true,
                    d_rel: 17.5 - 1.7 * time_s,
                    y_rel: 2.5 - 0.4 * time_s,
                    v_rel: -1.7,
                    yv_rel: -0.4,
                    ..Point::default()
                }],
                model: crate::model::Model {
                    position: crate::model::Position {
                        x: vec![0., 100.],
                        y: vec![0., 0.],
                    },
                    ..Default::default()
                },
                yaw_rate_rad_s: 0.,
                steering_angle_deg: 0.,
                radar_to_model_time_s: 0.,
            };
            let output = controller.update(&input)?;
            assert!(output.leads_cutin.is_empty() && output.lead_two.is_none());
            assert!(off.update(&input)?.lead_cutin_risk.is_none());
            risk = risk.or(output.lead_cutin_risk.map(|lead| (frame, lead)));
        }
        let (frame, lead) = risk.ok_or(Error::Contract("no early entry"))?;
        assert_eq!((frame, lead.radar_track_id), (2, 4875));
        assert!(openpilot_plannerd::lead_obstacles::predecel_limit(&lead).is_some());
        Ok(())
    }
}
