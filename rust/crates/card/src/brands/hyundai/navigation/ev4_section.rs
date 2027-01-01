//! KIA_EV4 stock navigation: the A-CAN 0x380 status (carrot `_update_ev4_navi_status`) and the
//! section enforcement that 0x094 announces 2 km ahead (carrot `_update_ev4_navi_section`).
use super::{Input, Navigation, Profile, Values};

/// 0x380 byte 10 for about 5 s at a section start (0x1B and others are not one).
const SECTION_ALERT: u8 = 0x10;
const STATUS_TIMEOUT_NS: i128 = 1_000_000_000;
/// 0x380 drops its 30 display for up to 4 s inside a school zone.
const ZONE_RELEASE_NS: u64 = 8_000_000_000;
const DISTANCE_SCALE: f64 = 20.;
const START_SYNC_M: f64 = 150.;
const START_APPROACH_M: f64 = 500.;
const END_SNAP_M: f64 = 300.;
const END_SYNC_M: f64 = 250.;
const MIN_LENGTH_FOR_SNAP_M: f64 = 500.;
const SAME_START_M: f64 = 200.;
const MISMATCH_NS: u64 = 3_000_000_000;
/// A maneuver this far before the end leaves the section: no average can be measured.
const ROUTE_EXIT_MARGIN_M: f64 = 200.;

/// What the instrument cluster shows on A-CAN 0x380.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    pub limit: u8,
    pub warning: u8,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Section {
    pub start: f64,
    pub end: f64,
    pub speed: f64,
    pub entered: bool,
    end_snapped: bool,
    start_camera_seen: bool,
    hda_seen_before_start: bool,
}

#[derive(Debug, Default)]
pub struct Sections {
    pub current: Option<Section>,
    pub next: Option<Section>,
    pub status: Option<Status>,
    mismatch_since: Option<u64>,
    camera: bool,
    camera_speed: f64,
    /// The route leaves the section before its end camera.
    pub route_exit: bool,
}

impl Sections {
    /// A new route: a section the car is in stays (a tunnel also resets the route).
    pub fn route_reset(&mut self) {
        if !self.current.is_some_and(|section| section.entered) {
            self.current = None;
            self.mismatch_since = None;
        }
        self.next = None;
    }

    pub fn clear(&mut self) {
        self.current = None;
        self.route_reset();
    }

    /// Distance left to the end of the section the car is in.
    pub fn remaining(&self, total: f64) -> Option<f64> {
        self.current
            .filter(|section| section.entered && section.end > total)
            .map(|section| section.end - total)
    }
}

fn same_speed(a: f64, b: f64) -> bool {
    (a - b).abs() < 1.
}

/// (offset m, length m, limit km/h, path index) of a 0x094 section announcement.
fn decode(values: &Values) -> Option<(f64, f64, f64, u8)> {
    let integer = |key: &str, missing: f64| {
        let value = values.get(key).copied().unwrap_or(missing).trunc();
        (0. ..=8191.).contains(&value).then_some(value as u32)
    };
    if integer("PROSHORT_PROFILE_TYPE", 31.)? != 16 || integer("PROSHORT_VALUE_0", 1023.)? != 0 {
        return None;
    }
    let value = integer("PROSHORT_VALUE_1", 0.)?;
    let offset = integer("PROSHORT_OFFSET", 8191.)?;
    let length = integer("PROSHORT_DISTANCE", 0.)?;
    // 35..150 km/h
    if value & 0x1f != 0
        || !(8..=31).contains(&(value >> 5))
        || !(1..=2500).contains(&offset)
        || length == 0
    {
        return None;
    }
    Some((
        f64::from(offset),
        f64::from(length) * DISTANCE_SCALE,
        f64::from(((value >> 5) - 1) * 5),
        u8::try_from(integer("PROSHORT_PATH_INDEX", 0.)?).ok()?,
    ))
}

impl Navigation {
    pub(super) fn update_ev4_status(&mut self, input: &Input<'_>) {
        let age = i128::from(input.last_update) - i128::from(input.status_timestamp);
        self.ev4_section.status = input.status_codes.filter(|_| {
            self.ev4
                && input.metric
                && input.status_timestamp > 0
                && (0..=STATUS_TIMEOUT_NS).contains(&age)
                && !input.alt_timeout
                && input.status_size == 24
        });
    }

    /// The limit at which a kind-7 profile starts a section now: 0x380 alerts, and while 0x364
    /// is alive the start camera was passed (or the announced section entered) too.
    pub(super) fn ev4_section_alert(&self, hda_fresh: bool, now: u64) -> Option<f64> {
        let speed = self
            .ev4_section
            .status
            .filter(|status| status.warning == SECTION_ALERT)
            .map(|status| f64::from(status.limit))?;
        let entered = self
            .ev4_section
            .current
            .is_some_and(|section| section.entered && same_speed(section.speed, speed));
        let total = self.total_distance;
        let started = !hda_fresh
            || ((entered || self.merge.start_camera_passed(speed, now, total))
                && !self
                    .merge
                    .recent_merge_without_start_camera(speed, now, total));
        started.then_some(speed)
    }

    /// The zone a 0x380 limit confirmed ends with another limit, with 0x380 itself, or after
    /// 8 s without limit and warning. `lost` is the start of that time.
    pub(super) fn status_zone_ended(&self, speed: f64, lost: &mut Option<u64>, now: u64) -> bool {
        let Some(status) = self.ev4_section.status else {
            return true;
        };
        let limit = f64::from(status.limit);
        if limit != 0. && limit != speed {
            return true;
        }
        if limit == speed || status.warning != 0 {
            *lost = None;
            return false;
        }
        now.saturating_sub(*lost.get_or_insert(now)) >= ZONE_RELEASE_NS
    }

    pub(super) fn latch_ev4_section(&mut self, proshort: &Values) {
        let Some((offset, length, speed, path)) = decode(proshort) else {
            return;
        };
        let profile = Profile {
            value: 0,
            offset: 0,
            counter: 0,
            update: 0,
            path,
            profile_type: 16,
        };
        if !self.profile_allowed(super::EventType::Camera, profile) {
            return;
        }
        let total = self.total_distance;
        let start = total + offset;
        let sections = &mut self.ev4_section;
        let known = sections.current.filter(|section| {
            !section.entered
                && section.speed == speed
                && (section.start - start).abs() <= SAME_START_M
        });
        let camera_now = sections.camera
            && (sections.camera_speed == 0. || same_speed(sections.camera_speed, speed));
        let section = Section {
            start,
            end: start + length,
            speed,
            entered: false,
            end_snapped: false,
            start_camera_seen: camera_now || known.is_some_and(|known| known.start_camera_seen),
            hda_seen_before_start: known.is_some_and(|known| known.hda_seen_before_start),
        };
        if sections.current.is_some_and(|current| {
            (current.entered || total >= current.start) && start > current.end - 100.
        }) {
            sections.next = Some(section);
        } else {
            sections.current = Some(section);
            sections.next = None;
            sections.mismatch_since = None;
        }
    }

    /// The end camera of the section, seen on 0x093.
    pub(super) fn snap_ev4_section_end(&mut self, speed: f64, offset: u32) {
        let target = self.total_distance + f64::from(offset);
        if let Some(section) = self.ev4_section.current.as_mut().filter(|section| {
            section.speed == speed
                && target > section.start + MIN_LENGTH_FOR_SNAP_M
                && (target - section.end).abs() <= END_SNAP_M
        }) {
            section.end = target;
            section.end_snapped = true;
        }
    }

    fn finish_ev4_section(&mut self) {
        let finished = self.ev4_section.current.take();
        self.ev4_section.current = self.ev4_section.next.take();
        self.ev4_section.mismatch_since = None;
        if finished.is_some_and(|section| {
            self.speed_zone_active
                && self.speed_zone_uses_status
                && same_speed(self.speed_zone_speed, section.speed)
        }) {
            self.clear_speed_zone();
        }
    }

    /// Whether the car is inside an announced section now, at that section's limit.
    pub(super) fn update_ev4_section(
        &mut self,
        input: &Input<'_>,
        hda_fresh: bool,
        (mut camera, mut camera_speed): (bool, f64),
    ) -> bool {
        if !self.ev4 {
            return false;
        }
        let hda = |key: &str| {
            input
                .hda
                .filter(|_| hda_fresh)
                .and_then(|data| data.get(key))
                .map_or(0., |value| value.trunc())
        };
        let raw = hda("SPEED_LIMIT");
        let road_limit = if raw > 0. && raw < 255. {
            raw * if input.metric { 1. } else { 1.609344 }
        } else {
            0.
        };
        if !camera && hda("MapSource") == 2. {
            camera = true;
            if camera_speed <= 0. {
                camera_speed = road_limit;
            }
        }
        let total = self.total_distance;
        let now = input.last_update;
        let sections = &mut self.ev4_section;
        let camera_ended = hda_fresh && sections.camera && !camera;
        let ended_speed = sections.camera_speed;
        sections.camera = camera;
        if !camera {
            sections.camera_speed = 0.;
        } else if camera_speed > 0. {
            sections.camera_speed = camera_speed;
        }
        if self.mode == 0 {
            sections.clear();
        }
        while self
            .ev4_section
            .current
            .is_some_and(|section| total >= section.end)
        {
            self.finish_ev4_section();
        }
        let Some(mut section) = self.ev4_section.current else {
            return false;
        };
        if !section.entered {
            if hda_fresh && (section.start - START_APPROACH_M..section.start).contains(&total) {
                section.hda_seen_before_start = true;
            }
            if camera && (camera_speed == 0. || same_speed(camera_speed, section.speed)) {
                section.start_camera_seen = true;
            }
        }
        if camera_ended && (ended_speed == 0. || same_speed(ended_speed, section.speed)) {
            if (section.entered || total >= section.start)
                && (total - section.end).abs() <= END_SYNC_M
            {
                self.finish_ev4_section();
                match self.ev4_section.current {
                    Some(next) => section = next,
                    None => return false,
                }
            } else if !section.entered && (total - section.start).abs() <= START_SYNC_M {
                if !section.end_snapped {
                    section.end += total - section.start;
                }
                section.start = total;
                section.start_camera_seen = true;
                section.entered = true;
            }
        }
        self.ev4_section.current = Some(section);
        // The announcement often arrives on an approach road with another limit.
        if total < section.start {
            return false;
        }
        // Joined past the start gate: 0x364 was alive on the approach and never warned of the
        // start camera, or a ramp merged behind it.
        if !section.entered
            && !section.start_camera_seen
            && (section.hda_seen_before_start
                || self
                    .merge
                    .recent_merge_without_start_camera(section.speed, now, total))
        {
            if total >= section.start + START_SYNC_M {
                self.finish_ev4_section();
            }
            return false;
        }
        section.entered = true;
        self.ev4_section.current = Some(section);
        let limit = match self.ev4_section.status {
            Some(status) if status.limit > 0 => f64::from(status.limit),
            _ => road_limit,
        };
        if limit > 0. && !same_speed(limit, section.speed) {
            let since = *self.ev4_section.mismatch_since.get_or_insert(now);
            if now.saturating_sub(since) >= MISMATCH_NS {
                self.finish_ev4_section();
            }
            return false;
        }
        self.ev4_section.mismatch_since = None;
        true
    }

    /// carrot `_vehicle_navi_section_route_exits_early`, on the explicit TBT.
    pub(super) fn ev4_route_exits_early(&self, turn_info: i8, distance: f64) -> bool {
        self.ev4_section.current.is_some_and(|section| {
            matches!(turn_info, 1..=4 | 7 | 8)
                && self.total_distance + distance.max(0.) <= section.end - ROUTE_EXIT_MARGIN_M
        })
    }
}
