use super::{EventType, Input, Navigation, Output, Profile};
use crate::brands::hyundai::Error;

impl Navigation {
    fn consume_alternate_profile(
        &mut self,
        input: &Input<'_>,
        output: &Output,
        camera: bool,
        controlled_access: bool,
    ) -> Result<(), Error> {
        if let Some(data) = input.profile_4b8 {
            let timestamp = input.profile_4b8_timestamp;
            if timestamp > self.profile_4b8_timestamp {
                self.profile_4b8_timestamp = timestamp;
                self.handle_profile(data, timestamp, output, camera, controlled_access)?;
            }
        }
        Ok(())
    }

    pub fn update_events(
        &mut self,
        input: &Input<'_>,
        output: &mut Output,
        camera: bool,
    ) -> Result<bool, Error> {
        output.bump_distance = 0.;
        output.school_zone = false;
        output.active = false;
        output.section_active = false;
        output.speed = 0.;
        // joongyu01 order: the merge state first, so a PV5 section edge sees this frame's merge.
        let (link_class, _, hda_fresh) =
            super::curve::hda_state(input.hda, input.hda_timestamp, input.last_update);
        let hda_value = |key: &str| {
            input
                .hda
                .filter(|_| hda_fresh)
                .and_then(|data| data.get(key))
                .copied()
                .unwrap_or(0.)
                .trunc()
        };
        let hda_limit = hda_value("SPEED_LIMIT");
        let hda_speed = if hda_limit > 0. && hda_limit < 255. {
            hda_limit * if input.metric { 1. } else { 1.609344 }
        } else {
            0.
        };
        self.merge.update(
            (link_class, hda_fresh),
            (
                camera || hda_value("MapSource") == 2.,
                if output.speed_limit > 0. {
                    output.speed_limit
                } else {
                    hda_speed
                },
            ),
            input.last_update,
            self.total_distance,
        );
        if self.wrapped {
            self.pv5_section(input)?;
        }
        self.update_ev4_status(input);
        let hda = (self.wrapped || self.ev4) && input.hda_timestamp > 0;
        self.available = self.available
            || input.profile_timestamp > 0
            || input.profile_4b8_timestamp > 0
            || hda
            || self.speed_zone_active;
        output.available = self.available;
        self.camera_target = None;
        let camera_speed = if camera { output.speed_limit } else { 0. };
        if camera_speed != self.camera_speed {
            self.section_exit_sample = None;
            self.section_warning_tail = false;
            self.camera_status_target = if camera_speed > 0. {
                Some(self.camera_warning_target(camera_speed))
            } else {
                None
            };
            self.camera_speed = camera_speed;
        }
        let position_seen = input.position_timestamp > 0;
        let position_age = i128::from(input.last_update) - i128::from(input.position_timestamp);
        let recent = position_seen && (0..=1_000_000_000).contains(&position_age);
        let range = if recent {
            input
                .position
                .and_then(|data| data.get("POS_RANGE_AVG_SPEED"))
                .copied()
                .unwrap_or(0.)
                .trunc()
        } else {
            0.
        };
        // 1..255 km/h: rejects 510 (EV4 0x363 boot invalid) and 511 (0x1FF).
        let mut section = range > 0. && range <= 255.;
        let alt_section = self.update_alt_position(input);
        self.update_route(input)?;
        let alt = self.alt.active();
        // Their 0x4B4 has the road class at the place of the average.
        if alt {
            section = alt_section == Some(true);
        }
        let position_seen = position_seen || alt;
        let curve_reset = self
            .route_reset_timestamp
            .max(self.curve.route_reset_timestamp);
        if let Some(proshort) = input.proshort {
            if self.ev4 && input.proshort_timestamp > self.curve.proshort_timestamp.max(curve_reset)
            {
                self.latch_ev4_section(proshort);
            }
            self.curve.consume_proshort(
                proshort,
                input.proshort_timestamp,
                curve_reset,
                self.total_distance,
                false,
            );
        }
        // joongyu01 `_is_alt_legacy_navi_arch`: the 8-byte 0x4B7/0x4B0 belong to head units that
        // never send a 0x4B9 segment (GV80 family); a 0x4B9 car never reads them.
        if alt && input.proshort_4b7_size == 8 {
            if let Some(proshort) = input.proshort_4b7 {
                self.curve.consume_proshort(
                    proshort,
                    input.proshort_4b7_timestamp,
                    curve_reset,
                    self.total_distance,
                    true,
                );
            }
        }
        if let Some(ramp) = input.ramp {
            self.curve.consume_ramp(
                ramp,
                input.ramp_timestamp,
                curve_reset,
                self.total_distance,
                false,
            );
        }
        if alt && input.ramp_4b0_size == 8 {
            if let Some(ramp) = input.ramp_4b0 {
                self.curve.consume_ramp(
                    ramp,
                    input.ramp_4b0_timestamp,
                    curve_reset,
                    self.total_distance,
                    true,
                );
            }
        }
        if input.stub.is_some() {
            self.curve
                .consume_stub_batch(input.stub_batch, curve_reset, self.total_distance);
        }
        let tbt_pending = self.tbt.update(
            input.tbt,
            (link_class, self.ev4, self.total_distance, input.v_ego),
            &mut output.tbt,
            &mut output.available,
        );
        // Only the explicit TBT arms ramps (ADASIS turns are published after this).
        let ramp = super::curve::RampInput {
            turn_info: output.tbt.turn_info,
            turn_distance: output.tbt.distance,
            anchor: self.tbt.anchor_key.map(|key| (key, self.tbt.anchor_odom)),
            pending: tbt_pending,
            yaw_rate: input.yaw_rate,
            ev4: self.ev4,
        };
        output.curve = self.curve.update_outputs(
            self.total_distance,
            input.hda,
            input.hda_timestamp,
            input.last_update,
            input.blinkers,
            &ramp,
        );
        output.exit_points = self
            .curve
            .exit_points
            .iter()
            .map(|p| (p.source, p.side, p.position - self.total_distance, p.length))
            .collect();
        if let Some(road) = self.road_horizon.sync(self.total_distance) {
            self.road_class = road;
        }
        let segment_age = i128::from(input.last_update) - i128::from(self.segment_timestamp);
        output.controlled_access_road = hda_fresh
            && (link_class == 1
                || (recent
                    && self.segment_timestamp > 0
                    && (0..=super::curve::HDA_TIMEOUT_NS).contains(&segment_age)
                    && matches!(self.route_state, 0 | 1)
                    && input.segment.is_some()
                    && matches!(self.road_class, 1 | 2)));
        let controlled_access = self.controlled_access(input);
        self.on_controlled_access = controlled_access;
        if controlled_access {
            self.clear_school();
        }
        if self.mode == 0 && !self.school_control {
            return Ok(false);
        }
        self.section_alert = self.ev4_section_alert(hda_fresh, input.last_update);
        // The primary wins if newer. On a tie the alternate runs last.
        let alternate_first = input.profile_4b8_timestamp < input.profile_timestamp;
        if alternate_first {
            self.consume_alternate_profile(input, output, camera, controlled_access)?;
        }
        if let Some(data) = input.profile {
            let timestamp = input.profile_timestamp;
            if timestamp > self.profile_timestamp {
                self.profile_timestamp = timestamp;
                self.handle_profile(data, timestamp, output, camera, controlled_access)?;
                if let Some(profile) = input.profile_slot1 {
                    self.apply_profile(profile, timestamp, output, camera, controlled_access);
                }
            }
        }
        if !alternate_first {
            self.consume_alternate_profile(input, output, camera, controlled_access)?;
        }
        let in_ev4_section =
            self.update_ev4_section(input, hda_fresh, (camera, output.speed_limit));
        let mut status_event = self.camera_event.clone().map(|cached| {
            self.events
                .iter()
                .find(|event| event.id == cached.id)
                .cloned()
                .unwrap_or(cached)
        });
        // 0x4B4 can end while 0x4A3 is still announcing the camera
        // already passed. Wait for a second distinct zero frame before
        // retiring that warning. A dropout can last several card ticks.
        let first_zero = self.section_exit_sample.take();
        if self.wrapped || alt || !self.section_avg_control || self.mode == 0 || section {
            self.section_warning_tail = false;
        } else if recent
            && input.position.and_then(|p| p.get("POS_RANGE_AVG_SPEED")) == Some(&0.)
            && self.prev_range_active
            && self.speed_zone_active
            && !self.section_merge_ignored
            && camera_speed == self.speed_zone_speed
            && self
                .camera_status_target
                .is_some_and(|d| d <= self.total_distance)
            && status_event
                .as_ref()
                .is_some_and(|e| e.speed == camera_speed && e.target <= self.total_distance)
        {
            if first_zero.is_some_and(|ts| input.position_timestamp > ts) {
                self.section_warning_tail = true;
            } else {
                // Keep the section policy and cached camera intact until confirmed.
                self.section_exit_sample = Some(input.position_timestamp);
                section = true;
            }
        }
        let mut range_active = false;
        if position_seen {
            if !section || self.mode == 0 || (output.speed_limit > 0. && output.speed_limit <= 30.)
            {
                self.clear_speed_zone();
            } else if output.speed_limit > 30. && output.speed_limit < 255. {
                range_active = true;
                self.speed_zone_active = true;
                self.speed_zone_speed = output.speed_limit;
            }
        }
        // A section starting right after a merge without a start camera is not averaged.
        if range_active && !self.prev_range_active {
            self.section_merge_ignored = self.merge.recent_merge_without_start_camera(
                output.speed_limit,
                input.last_update,
                self.total_distance,
            );
            if !self.section_merge_ignored {
                self.merge.pending = false;
            }
        } else if !range_active && self.prev_range_active {
            self.section_merge_ignored = false;
        }
        self.prev_range_active = range_active;
        let minimum = self.total_distance - 30.;
        self.events.retain(|event| {
            event.target >= minimum
                && (!controlled_access
                    || (event.kind != EventType::Bump
                        && !(event.kind == EventType::Camera && event.speed == 30.)))
        });
        // Keep all route-validated profiles, including a second camera at
        // the same limit. Only the old status must stop owning the distance.
        let camera = camera && !self.section_warning_tail;
        if self.wrapped {
            if status_event
                .as_ref()
                .is_some_and(|cached| !self.events.iter().any(|event| event.id == cached.id))
            {
                status_event = None;
            }
            if status_event.is_none() && camera {
                status_event = self
                    .events
                    .iter()
                    .find(|event| {
                        event.kind == EventType::Camera
                            && event.speed == camera_speed
                            && event.target > self.total_distance
                            && event.target
                                <= self.camera_status_target.unwrap_or(self.total_distance) + 40.
                    })
                    .cloned();
            }
            self.camera_event = status_event;
        } else if camera {
            if let Some(cached) = &status_event {
                if cached.speed != camera_speed {
                    self.events.retain(|event| event.id != cached.id);
                    status_event = None;
                }
            }
            if status_event.is_none() {
                status_event = self
                    .events
                    .iter()
                    .find(|event| {
                        event.kind == EventType::Camera
                            && event.speed == camera_speed
                            && event.target >= self.total_distance - 30.
                            && event.target
                                <= self.camera_status_target.unwrap_or(self.total_distance) + 40.
                    })
                    .cloned();
            }
            self.camera_event = status_event;
        } else if let Some(cached) = status_event {
            self.events.retain(|event| event.id != cached.id);
            self.camera_event = None;
        }
        let bump = self.events.iter().find(|event| {
            event.target > self.total_distance
                && event.kind == EventType::Bump
                && !event.cancelled
                && self.bump_allowed(event, input.v_ego, output.speed_limit)
        });
        if let Some(event) = bump {
            output.bump_distance = event.target - self.total_distance;
        }
        let has_bump = bump.is_some();
        if self.speed_zone_active && self.speed_zone_uses_status {
            let mut lost = self.speed_zone_lost;
            if self.status_zone_ended(self.speed_zone_speed, &mut lost, input.last_update) {
                self.clear_speed_zone();
            } else {
                self.speed_zone_lost = lost;
            }
        } else if self.speed_zone_active && !self.wrapped && !position_seen && (self.ev4 || !camera)
        {
            self.clear_speed_zone();
        }
        let mut school_lost = self.school_lost;
        let school_status_ended = self.school_active
            && self.school_uses_navi_status
            && self.status_zone_ended(30., &mut school_lost, input.last_update);
        self.school_lost = school_lost;
        if self.school_active
            && ((self.school_uses_status && (!camera || output.speed_limit != 30.))
                || school_status_ended
                || self.total_distance - self.school_start_distance >= 1000.)
        {
            self.clear_school();
        }
        if self.school_control
            && (self.school_active || self.alt_school_zone_ahead())
            && !controlled_access
        {
            output.school_zone = true;
            output.speed_limit = 30.;
            if self.mode != 0 {
                output.active = true;
                output.speed = 30.;
            }
            return Ok(false);
        }
        // joongyu01 (D4): VehicleNaviSectionAvgControl 0 holds the section cap through the
        // zone; at 1 a merge-ignored section is not controlled. Either way an ignored section
        // decelerates only for a real upcoming camera at the warning speed. An EV4 follows
        // carrot: 0 is no section control at all.
        self.ev4_section.route_exit =
            self.ev4_route_exits_early(output.tbt.turn_info, output.tbt.distance);
        let section_ignored =
            !self.section_avg_control || self.section_merge_ignored || self.ev4_section.route_exit;
        let ev4_speed = self
            .ev4_section
            .current
            .filter(|_| in_ev4_section)
            .map(|section| section.speed);
        let any_section = self.speed_zone_active || ev4_speed.is_some();
        let section_held = any_section && !self.section_avg_control && !self.ev4;
        let section_suppressed = self.mode != 0 && any_section && section_ignored;
        if self.mode != 0 && ((any_section && !section_ignored) || section_held) {
            output.active = true;
            output.section_active = true;
            output.speed = ev4_speed.unwrap_or(self.speed_zone_speed);
        }
        let target = if section_suppressed {
            // No 1 m virtual distance from a warning held through the section, and no side-road
            // camera at another speed.
            self.events
                .iter()
                .find(|event| {
                    event.kind == EventType::Camera
                        && event.target > self.total_distance
                        && event.speed == camera_speed
                })
                .filter(|_| camera)
                .cloned()
        } else if self.wrapped || alt {
            if camera {
                self.camera_event.clone()
            } else {
                None
            }
        } else if camera {
            self.camera_event.clone()
        } else {
            self.events
                .iter()
                .find(|event| event.kind == EventType::Camera && event.target > self.total_distance)
                .cloned()
        };
        let mut has_camera = false;
        if let Some(event) = target {
            self.camera_target = Some(event.target);
            output.speed_limit = event.speed;
            output.active = true;
            if output.speed <= 0. {
                output.speed = event.speed;
            }
            has_camera = true;
        }
        if has_bump {
            output.active = true;
        }
        Ok(has_camera)
    }

    fn handle_profile(
        &mut self,
        data: &super::Values,
        timestamp: u64,
        output: &Output,
        camera: bool,
        controlled_access: bool,
    ) -> Result<(), Error> {
        let profile = Profile::decode(data)?;
        self.apply_profile(profile, timestamp, output, camera, controlled_access);
        Ok(())
    }

    fn apply_profile(
        &mut self,
        profile: Profile,
        timestamp: u64,
        output: &Output,
        camera: bool,
        controlled_access: bool,
    ) {
        if profile.profile_type == 16
            && !self.wrapped
            && timestamp > self.route_reset_timestamp
            && self.on_active_path(profile)
        {
            self.camera_policy.add_preview(
                profile.value,
                f64::from(profile.offset),
                self.total_distance,
            );
        }
        if profile.school_zone()
            && self.alt.active()
            && self.school_control
            && !controlled_access
            && timestamp > self.route_reset_timestamp
            && self.profile_allowed(EventType::School, profile)
        {
            self.add_event(EventType::School, 30., 9, profile.offset);
        }
        if let Some((kind, speed, subtype)) = profile.classify() {
            if timestamp > self.route_reset_timestamp {
                match kind {
                    EventType::SpeedZone => {
                        if !self.wrapped {
                            // From an `alt_head_unit` it is only a new speed limit.
                            if !self.alt.active()
                                && self.profile_allowed(EventType::Camera, profile)
                                && speed > 30.
                            {
                                let confirmed = self.section_alert == Some(speed);
                                // A repeat of the profile without the alert changes nothing.
                                if confirmed
                                    || !(self.speed_zone_uses_status
                                        && self.speed_zone_speed == speed)
                                {
                                    self.speed_zone_uses_status = confirmed;
                                    self.speed_zone_lost = None;
                                }
                                self.speed_zone_active = true;
                                self.speed_zone_speed = speed;
                            }
                            if self.school_control {
                                // The 30 km/h profile also appears outside school zones.
                                let map = camera && output.speed_limit == 30.;
                                let status = self
                                    .ev4_section
                                    .status
                                    .is_some_and(|status| status.limit == 30);
                                if speed == 30. && (map || status) && !controlled_access {
                                    self.school_active = true;
                                    self.school_start_distance = self.total_distance;
                                    self.school_uses_status = map;
                                    self.school_uses_navi_status = !map;
                                    self.school_lost = None;
                                } else {
                                    self.clear_school();
                                }
                            }
                        }
                    }
                    EventType::School => {}
                    EventType::Camera | EventType::Bump => {
                        if self.profile_allowed(kind, profile)
                            && (!controlled_access
                                || (kind != EventType::Bump
                                    && !(kind == EventType::Camera && speed == 30.)))
                        {
                            self.add_event(kind, speed, subtype, profile.offset);
                            if kind == EventType::Camera && subtype == 0 {
                                self.snap_ev4_section_end(speed, profile.offset);
                            }
                        }
                    }
                }
            }
        }
    }
}
