use super::{Event, Input, Navigation};
use crate::brands::hyundai::{wire::Values, Error};
use num_traits::ToPrimitive;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EventType {
    Camera,
    Bump,
    SpeedZone,
    /// Start of a school zone, only from the head units of `alt_head_unit`.
    School,
}

#[derive(Clone, Copy)]
pub struct Profile {
    pub value: u32,
    pub offset: u32,
    pub counter: u32,
    pub update: u32,
    pub path: u8,
    pub profile_type: u8,
}

fn integer(data: &Values, name: &str, default: u32) -> Result<u32, Error> {
    data.get(name)
        .map(|v| v.to_u32().ok_or(Error::Numeric))
        .unwrap_or(Ok(default))
}

impl Profile {
    pub fn decode(data: &Values) -> Result<Self, Error> {
        Ok(Self {
            value: integer(data, "PROLONG_VALUE", u32::MAX)?,
            offset: integer(data, "PROLONG_OFFSET", 8191)?,
            counter: integer(data, "PROLONG_CYCLIC_COUNTER", 0)?,
            update: integer(data, "PROLONG_UPDATE", 0)?,
            path: u8::try_from(integer(data, "PROLONG_PATH_INDEX", 0)?)
                .map_err(|_| Error::Numeric)?,
            profile_type: u8::try_from(integer(data, "PROLONG_PROFILE_TYPE", 31)?)
                .map_err(|_| Error::Numeric)?,
        })
    }

    /// The wrapped 0x093 can carry a second PROLONG in bytes 16..24.
    pub fn slot1(raw: &[u8]) -> Option<Self> {
        let bits = u64::from_le_bytes(raw.get(16..24)?.try_into().ok()?);
        if bits == 0 || bits == u64::MAX {
            return None;
        }
        Some(Self {
            value: u32::try_from(bits & 0xffff_ffff).ok()?,
            offset: u32::try_from((bits >> 32) & 0x1fff).ok()?,
            counter: u32::try_from((bits >> 45) & 3).ok()?,
            update: u32::try_from((bits >> 47) & 1).ok()?,
            path: u8::try_from((bits >> 48) & 0x3f).ok()?,
            profile_type: u8::try_from((bits >> 54) & 0x1f).ok()?,
        })
    }

    pub fn classify(self) -> Option<(EventType, f64, u8)> {
        if self.profile_type != 16 {
            return None;
        }
        let kind = u8::try_from(self.value & 15).ok()?;
        let speed = self.value >> 4;
        if self.value > 0
            && self.value <= 511
            && kind == 7
            && self.offset == 0
            && speed > 1
            && speed <= 31
        {
            return Some((EventType::SpeedZone, f64::from((speed - 1) * 5), kind));
        }
        if self.offset == 0 || self.offset > 2500 {
            return None;
        }
        if self.value == 6 {
            return Some((EventType::Bump, 0., 6));
        }
        if self.value == 0
            || self.value > 511
            || ![0, 1, 2].contains(&kind)
            || speed <= 1
            || speed > 31
        {
            return None;
        }
        Some((EventType::Camera, f64::from((speed - 1) * 5), kind))
    }
}

pub struct Segment {
    pub route: u8,
    pub path: u8,
    pub road: u8,
    /// Horizon offset of this segment's start, m (8191 invalid).
    pub offset: u32,
}

impl Segment {
    pub fn decode(data: &Values) -> Result<Self, Error> {
        let mut raw = 0u64;
        for index in 0..8 {
            let byte = data
                .get(format!("BYTE_{}", index + 1).as_str())
                .copied()
                .unwrap_or(0.)
                .to_u64()
                .ok_or(Error::Numeric)?;
            raw = raw.wrapping_add(byte << (index * 8));
        }
        Ok(Self {
            route: u8::try_from((raw >> 22) & 3).map_err(|_| Error::Numeric)?,
            path: u8::try_from((raw >> 13) & 63).map_err(|_| Error::Numeric)?,
            road: u8::try_from((raw >> 24) & 7).map_err(|_| Error::Numeric)?,
            offset: u32::try_from(raw & 0x1fff).map_err(|_| Error::Numeric)?,
        })
    }
}

impl Navigation {
    /// joongyu01 `_vehicle_navi_profile_on_active_path`: mainline/MPP profiles, not
    /// off-path branch stubs (e.g. a path-9 off-ramp camera).
    pub fn on_active_path(&self, profile: Profile) -> bool {
        if profile.path == 63 {
            return false;
        }
        if let Some(path) = self.route_path {
            return profile.path == 0 || profile.path == path;
        }
        // Wrapped ADASIS (0x093): path 8 is the MPP mainline, >= 9 are branch sub-paths.
        !((self.ev4 || self.wrapped) && profile.path > 8)
    }

    pub fn profile_allowed(&self, kind: EventType, profile: Profile) -> bool {
        if self.mode == 0 {
            return false;
        }
        let route = self.mode == 3 || (self.mode == 2 && kind == EventType::Bump);
        if !route {
            return self.on_active_path(profile);
        }
        self.route_state == 1 && self.route_path == Some(profile.path)
    }

    pub fn add_event(&mut self, kind: EventType, speed: f64, subtype: u8, offset: u32) {
        let target = self.total_distance + f64::from(offset);
        if let Some(event) = self.events.iter_mut().find(|event| {
            event.kind == kind
                && event.speed == speed
                && event.subtype == subtype
                && (event.target - target).abs() < 20.
        }) {
            event.target = target;
            event.reconfirmed |= f64::from(offset) < event.min_offset - 20.;
            event.min_offset = event.min_offset.min(f64::from(offset));
            return;
        }
        self.events.push(Event {
            cancelled: false,
            min_offset: f64::from(offset),
            reconfirmed: false,
            id: self.next_event,
            kind,
            speed,
            subtype,
            target,
        });
        self.next_event += 1;
        self.events.sort_by(|a, b| a.target.total_cmp(&b.target));
        self.events.truncate(32);
    }

    pub fn update_route(&mut self, input: &Input<'_>) -> Result<(), Error> {
        if let Some(data) = input.segment {
            // Legacy 0x4B9 and wrapped 0x099 send all-FF padding after sparse route
            // updates. It neither invalidates the route nor renews its timeout.
            let padding = (1..=8).all(|index| {
                data.get(format!("BYTE_{index}").as_str())
                    .copied()
                    .unwrap_or(0.)
                    == 255.
            });
            if input.segment_timestamp > 0 && !padding {
                if self.alt.active() {
                    // What was read as an `alt_head_unit` goes, not the rest of this packet.
                    self.end_alt_route(input.segment_timestamp - 1);
                }
                self.alt.standard_seen = true;
            }
            if input.segment_timestamp > self.segment_timestamp && !padding {
                self.segment_timestamp = input.segment_timestamp;
                let segment = Segment::decode(data)?;
                let curve_age = i128::from(input.last_update) - i128::from(input.segment_timestamp);
                if input.segment_timestamp > 0
                    && (0..=super::curve::HDA_TIMEOUT_NS).contains(&curve_age)
                {
                    self.curve.apply_segment(
                        &segment,
                        input.segment_timestamp,
                        self.total_distance,
                    );
                }
                let previous = (self.route_state, self.route_path);
                self.route_state = segment.route;
                self.route_path = if [0, 1].contains(&segment.route) {
                    Some(segment.path)
                } else {
                    None
                };
                // Road class by distance: a far expressway segment must not mark the current road.
                if segment.route == 2 {
                    self.road_class = self.road_horizon.reset(self.total_distance, segment.road);
                } else {
                    if previous.1.is_some()
                        && self.route_path.is_some()
                        && previous.1 != self.route_path
                    {
                        self.road_horizon.clear();
                        self.road_class = 7;
                    }
                    self.road_horizon
                        .add(self.total_distance, segment.offset, segment.road);
                }
                if segment.route == 2 {
                    self.route_reset_timestamp = input.segment_timestamp;
                    self.clear_events();
                    self.clear_speed_zone();
                    self.clear_school();
                } else if self.mode >= 2
                    && (segment.route != 1 || (previous.0 == 1 && previous.1 != Some(segment.path)))
                {
                    self.clear_route_filtered();
                    if self.mode == 3 && segment.route == 1 {
                        // Another path: the section announced on the old one is not ours.
                        self.ev4_section.route_reset();
                    }
                }
            }
        }
        self.update_alt_route(input);
        let age = i128::from(input.last_update) - i128::from(self.segment_timestamp);
        let owned = self.alt.active() && self.alt.guidance;
        if self.mode >= 2 && !owned && self.route_state == 1 && !(0..=2_000_000_000).contains(&age)
        {
            self.route_state = 0;
            self.route_path = None;
            self.clear_route_filtered();
        }
        // PV5 (source `navi_curve_segment_099`): 0x099 drives only the curve route state.
        if let Some(data) = input.curve_segment {
            let padding = (1..=8).all(|index| {
                data.get(format!("BYTE_{index}").as_str())
                    .copied()
                    .unwrap_or(0.)
                    == 255.
            });
            if input.segment_timestamp > self.curve.segment_timestamp && !padding {
                let segment = Segment::decode(data)?;
                self.curve
                    .apply_segment(&segment, input.segment_timestamp, self.total_distance);
            }
        }
        self.curve.expire_route(input.last_update);
        Ok(())
    }
}
