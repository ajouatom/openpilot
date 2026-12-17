use super::NavigationRuntime;
use crate::sources::{Control, Instruction, Lifecycle, SafetyItem, Snapshot, Source};
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default, rename_all = "camelCase")]
pub struct Meta {
    pub present: bool,
    pub sequence: u64,
    pub received_mono_time_nanos: u64,
}
#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default, rename_all = "camelCase")]
pub struct Guidance {
    pub meta: Meta,
    pub distance_m: i64,
    pub turn_type: i64,
    pub main_text: String,
    pub near_direction: String,
    pub far_direction: String,
}
#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default, rename_all = "camelCase")]
pub struct Vehicle {
    pub meta: Meta,
    pub latitude: f64,
    pub longitude: f64,
    pub heading_deg: f64,
    pub speed_kph: f64,
    pub road_name: String,
}
#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default, rename_all = "camelCase")]
pub struct Route {
    pub meta: Meta,
    pub remaining_distance_m: i64,
    pub remaining_time_sec: i64,
    pub polyline: Vec<Coordinate>,
}
#[derive(Clone, Copy, Debug, Default, Deserialize, Serialize)]
pub struct Coordinate {
    pub latitude: f64,
    pub longitude: f64,
}
#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default, rename_all = "camelCase")]
pub struct Status {
    pub meta: Meta,
    pub mode: String,
    pub off_route: bool,
    pub guidance_active: bool,
}
#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default, rename_all = "camelCase")]
pub struct Lane {
    pub meta: Meta,
    pub road_category: i64,
    /// TMAP lane guidance: visible, lane count, the car's lane from the left
    /// (1-based, -1 unknown), distance to the guided point and per-lane
    /// `available` flags (non-zero = the lane keeps to the route).
    pub visible: bool,
    pub count: i64,
    pub current_lane: i64,
    pub distance_m: i64,
    pub available: Vec<i64>,
}
#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default, rename_all = "camelCase")]
pub struct Traffic {
    pub meta: Meta,
    pub visible: bool,
    pub distance_m: i64,
    pub source: String,
    pub red_valid: bool,
    pub red_on: bool,
    pub red_remain_sec: i64,
    pub left_valid: bool,
    pub left_on: bool,
    pub left_remain_sec: i64,
    pub green_valid: bool,
    pub green_on: bool,
    pub green_remain_sec: i64,
    pub right_valid: bool,
    pub right_on: bool,
    pub right_remain_sec: i64,
    pub uturn_valid: bool,
    pub uturn_on: bool,
    pub uturn_remain_sec: i64,
    pub ui_counter_valid: bool,
    pub ui_counter_remain_sec: i64,
}
#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default, rename_all = "camelCase")]
pub struct Speed {
    pub meta: Meta,
    pub road_limit_valid: bool,
    pub road_limit_kph: i64,
    pub sdi_present: bool,
    pub sdi_type: i64,
    pub sdi_distance_m: i64,
    pub sdi_speed_limit_kph: i64,
    pub sdi_section_type: i64,
    pub sdi_block_type: i64,
    pub sdi_block_speed_kph: i64,
    pub sdi_block_distance_m: i64,
    pub secondary_sdi_present: bool,
    pub secondary_sdi_type: i64,
    pub secondary_sdi_distance_m: i64,
    pub secondary_sdi_speed_limit_kph: i64,
    pub secondary_sdi_section_type: i64,
    pub secondary_sdi_block_type: i64,
    pub secondary_sdi_block_speed_kph: i64,
    pub secondary_sdi_block_distance_m: i64,
    pub section_present: bool,
    pub section_active: bool,
    pub section_suspended: bool,
    pub section_off_route: bool,
    pub section_speed_limit_kph: i64,
    pub section_remaining_distance_m: f64,
}
#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default, rename_all = "camelCase")]
pub struct Payload {
    #[serde(skip)]
    pub route_claims: Option<openpilot_navd::external::V2RouteClaims>,
    pub schema_version: i64,
    pub connected: bool,
    pub session_id: String,
    pub guidance_current: Guidance,
    pub guidance_next: Guidance,
    pub vehicle: Vehicle,
    pub speed: Speed,
    pub route: Route,
    pub navigation_status: Status,
    pub lane_current: Lane,
    pub traffic_signal: Traffic,
}

fn number(value: i64) -> f64 {
    num_traits::ToPrimitive::to_f64(&value).unwrap_or(0.)
}
fn receipt(meta: &Meta, previous: Option<&(u64, f64)>, now: f64) -> f64 {
    if meta.received_mono_time_nanos > 0 {
        num_traits::ToPrimitive::to_f64(&meta.received_mono_time_nanos).unwrap_or(0.) / 1e9
    } else {
        previous
            .filter(|p| p.0 == meta.sequence)
            .map_or(now, |p| p.1)
    }
}

impl NavigationRuntime {
    /// Use the lane item's receipt, not the time of the last app heartbeat.
    pub fn lane_for(&self, view: &super::Projected, now: f64) -> Option<&Lane> {
        let owner = view.selection.snapshot.as_ref()?;
        let (received, lane) = self.v2_lane.as_ref()?;
        (owner.source == Source::CarrotNaviV2
            && owner.session_id == self.v2_session
            && !owner.control.off_route
            && (0. ..=3.).contains(&(now - received)))
        .then_some(lane)
    }

    pub fn v2_transport_lost(&mut self, now: f64) -> bool {
        self.v2_lane = None;
        self.store
            .record_transport_loss(Source::CarrotNaviV2, &self.v2_session, now)
    }

    pub fn accept_v2(&mut self, payload: Payload, now: f64) -> bool {
        self.v2_lane = None;
        if payload.schema_version != 1 || !payload.connected || payload.session_id.is_empty() {
            self.v2_transport_lost(now);
            return false;
        }
        let same_session = self.v2_session == payload.session_id;
        let items = [
            ("speed", &payload.speed.meta),
            ("guidanceCurrent", &payload.guidance_current.meta),
            ("guidanceNext", &payload.guidance_next.meta),
            ("vehicle", &payload.vehicle.meta),
            ("route", &payload.route.meta),
            ("trafficSignal", &payload.traffic_signal.meta),
            ("laneCurrent", &payload.lane_current.meta),
            ("navigationStatus", &payload.navigation_status.meta),
        ];
        let times = items.map(|(name, meta)| {
            let previous = self.v2_items.get(name).filter(|_| same_session);
            receipt(meta, previous, now)
        });
        if !now.is_finite() || times.iter().any(|t| !t.is_finite() || *t > now) {
            return false;
        }
        let session = (!same_session).then(|| payload.session_id.clone());
        let revisions = items.map(|(name, meta)| (name, meta.sequence));
        let sequence = self.v2_sequence + 1;
        let off_route =
            payload.navigation_status.meta.present && payload.navigation_status.off_route;
        let rerouting =
            payload.navigation_status.meta.present && payload.navigation_status.mode == "rerouting";
        // V2 repeats cached items independently. A return to guiding alone
        // cannot make a pre-reroute turn, polyline or lane instruction valid.
        let rerouted_at = if rerouting {
            Some(times[7])
        } else {
            self.v2_rerouted_at.filter(|_| same_session)
        };
        let usable = |time: f64| !rerouting && rerouted_at.is_none_or(|at| time > at);
        let route_present = payload.route.meta.present && usable(times[4]);
        let guidance_active =
            payload.navigation_status.meta.present && payload.navigation_status.guidance_active;
        let status_claim = payload
            .route_claims
            .map_or(guidance_active || off_route || rerouting, |c| c.status);
        let route_claim = payload.route_claims.is_some_and(|c| c.route);
        let guidance = |g: Guidance, time: f64| {
            let present = g.meta.present && !off_route && usable(time);
            Instruction {
                present,
                distance_m: if present {
                    number(g.distance_m.max(0))
                } else {
                    0.
                },
                turn_type: if present { g.turn_type } else { -1 },
                main_text: if present { g.main_text } else { String::new() },
                near_direction: if present {
                    g.near_direction
                } else {
                    String::new()
                },
                far_direction: if present {
                    g.far_direction
                } else {
                    String::new()
                },
                received_mono_s: present.then_some(time),
                ..Instruction::default()
            }
        };
        let s = &payload.speed;
        let safety = |secondary: bool| -> Option<SafetyItem> {
            let (present, kind, distance, speed, section, block, block_speed, block_distance) =
                if secondary {
                    (
                        s.secondary_sdi_present,
                        s.secondary_sdi_type,
                        s.secondary_sdi_distance_m,
                        s.secondary_sdi_speed_limit_kph,
                        s.secondary_sdi_section_type,
                        s.secondary_sdi_block_type,
                        s.secondary_sdi_block_speed_kph,
                        s.secondary_sdi_block_distance_m,
                    )
                } else {
                    (
                        s.sdi_present,
                        s.sdi_type,
                        s.sdi_distance_m,
                        s.sdi_speed_limit_kph,
                        s.sdi_section_type,
                        s.sdi_block_type,
                        s.sdi_block_speed_kph,
                        s.sdi_block_distance_m,
                    )
                };
            (s.meta.present && present && !off_route).then(|| SafetyItem {
                kind,
                distance_m: number(distance.max(0)),
                speed_limit_kph: number(speed.max(0)),
                received_mono_s: times[0],
                reason: if kind == 22 { "bump" } else { "cam" }.into(),
                section: false,
                section_type: section,
                block_type: block,
                block_speed_kph: number(block_speed.max(0)),
                block_distance_m: number(block_distance.max(0)),
                revision: None,
            })
        };
        let mut primary = safety(false);
        if s.meta.present
            && s.section_present
            && s.section_active
            && !s.section_suspended
            && !s.section_off_route
            && !off_route
            && s.section_speed_limit_kph > 0
        {
            let distance = s.section_remaining_distance_m.round_ties_even().max(0.);
            primary = Some(SafetyItem {
                kind: 4,
                distance_m: distance,
                speed_limit_kph: number(s.section_speed_limit_kph),
                received_mono_s: times[0],
                reason: "section".into(),
                section: true,
                section_type: 1,
                block_type: 2,
                block_speed_kph: number(s.section_speed_limit_kph),
                block_distance_m: distance,
                revision: None,
            });
        }
        let road = (s.meta.present
            && s.road_limit_valid
            && s.road_limit_kph > 0
            && s.road_limit_kph <= 200
            && s.road_limit_kph % 10 == 0)
            .then(|| number(s.road_limit_kph));
        let p = &payload.vehicle;
        let position = p.meta.present
            && (-90. ..=90.).contains(&p.latitude)
            && (-180. ..=180.).contains(&p.longitude);
        let t = &payload.traffic_signal;
        let visible = t.meta.present && t.visible;
        let lamps = [
            ("red", t.red_valid, t.red_on, t.red_remain_sec),
            ("left", t.left_valid, t.left_on, t.left_remain_sec),
            ("green", t.green_valid, t.green_on, t.green_remain_sec),
            ("right", t.right_valid, t.right_on, t.right_remain_sec),
            ("uturn", t.uturn_valid, t.uturn_on, t.uturn_remain_sec),
        ];
        let (lamp, remain) = lamps
            .into_iter()
            .find(|(_, valid, on, _)| visible && *valid && *on)
            .map_or(("", 0), |(name, _, _, remain)| {
                (
                    name,
                    if remain > 0 {
                        remain
                    } else if t.ui_counter_valid {
                        t.ui_counter_remain_sec.max(0)
                    } else {
                        0
                    },
                )
            });
        let c = Control {
            current: guidance(payload.guidance_current, times[1]),
            next: guidance(payload.guidance_next, times[2]),
            safety: primary,
            secondary_safety: safety(true),
            speed_present: s.meta.present,
            speed_received_mono_s: s.meta.present.then_some(times[0]),
            road_limit_kph: road,
            road_limit_received_mono_s: road.map(|_| times[0]),
            road_category: payload
                .lane_current
                .meta
                .present
                .then_some(payload.lane_current.road_category),
            road_category_received_mono_s: payload.lane_current.meta.present.then_some(times[6]),
            route_present,
            route_revision: route_present.then_some(payload.route.meta.sequence),
            route_received_mono_s: route_present.then_some(times[4]),
            remaining_distance_m: if route_present {
                number(payload.route.remaining_distance_m.max(0))
            } else {
                0.
            },
            remaining_time_s: if route_present {
                number(payload.route.remaining_time_sec.max(0))
            } else {
                0.
            },
            route_points: if route_present {
                payload
                    .route
                    .polyline
                    .iter()
                    .take(256)
                    .filter(|p| {
                        (-90. ..=90.).contains(&p.latitude)
                            && (-180. ..=180.).contains(&p.longitude)
                    })
                    .map(|p| (p.latitude, p.longitude))
                    .collect()
            } else {
                Vec::new()
            },
            off_route,
            rerouting,
            status_present: payload.navigation_status.meta.present,
            status_received_mono_s: payload.navigation_status.meta.present.then_some(times[7]),
            position_present: position,
            position_received_mono_s: position.then_some(times[3]),
            position_latitude: if position { p.latitude } else { 0. },
            position_longitude: if position { p.longitude } else { 0. },
            position_heading_deg: if position && p.heading_deg.is_finite() {
                p.heading_deg.rem_euclid(360.)
            } else {
                0.
            },
            position_speed_kph: if position && p.speed_kph.is_finite() {
                p.speed_kph.max(0.)
            } else {
                0.
            },
            position_road_name: if position {
                p.road_name.clone()
            } else {
                String::new()
            },
            traffic_present: t.meta.present,
            traffic_received_mono_s: t.meta.present.then_some(times[5]),
            traffic_visible: visible,
            traffic_distance_m: if t.meta.present {
                number(t.distance_m.max(0))
            } else {
                0.
            },
            traffic_source: if t.meta.present {
                t.source.clone()
            } else {
                String::new()
            },
            traffic_lamp: lamp.into(),
            traffic_remain_s: remain,
            ..Control::default()
        };
        let guiding = guidance_active
            || c.speed_present
            || c.current.present
            || c.next.present
            || c.route_present;
        if !self.accept(Snapshot {
            source: Source::CarrotNaviV2,
            session_id: payload.session_id,
            sequence,
            lifecycle: if guiding {
                Lifecycle::Guiding
            } else {
                Lifecycle::Idle
            },
            received_mono_s: now,
            activation_epoch: 0,
            control: c,
            owner_received_mono_s: None,
            original_json: None,
        }) {
            return false;
        }
        // Status and geometry can veto a handover even without a usable TBT.
        for (claim, receipt) in [(status_claim, times[7]), (route_claim, times[4])] {
            if claim {
                self.route_until = self.route_until.max(receipt + Source::CarrotNaviV2.lease());
            }
        }
        // Only an accepted snapshot may establish the receipt of an item.
        if let Some(session) = session {
            self.v2_items.clear();
            self.v2_session = session;
        }
        for ((name, revision), time) in revisions.into_iter().zip(times) {
            self.v2_items.insert(name, (revision, time));
        }
        self.v2_sequence = sequence;
        self.v2_rerouted_at = rerouted_at;
        if !off_route && payload.lane_current.meta.present && usable(times[6]) {
            self.v2_lane = Some((times[6], payload.lane_current));
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::{NavigationRuntime, Payload};

    fn guiding() -> Payload {
        let mut p = Payload {
            schema_version: 1,
            connected: true,
            session_id: "first".into(),
            ..Payload::default()
        };
        p.navigation_status.meta.present = true;
        p.navigation_status.guidance_active = true;
        p.lane_current.meta.present = true;
        p.lane_current.meta.sequence = 1;
        p.lane_current.visible = true;
        p
    }

    #[test]
    fn speed_updates_do_not_renew_old_route_items_but_standstill_holds_the_turn() {
        for stopped in [false, true] {
            let mut nav = NavigationRuntime::default();
            let mut p = guiding();
            p.speed.meta.present = true;
            p.guidance_current.meta.present = true;
            p.guidance_current.turn_type = 12;
            p.guidance_current.distance_m = 200;
            p.guidance_next.meta.present = true;
            p.guidance_next.turn_type = 13;
            p.route.meta.present = true;
            assert!(nav.accept_v2(p.clone(), 10.));
            assert!(nav.select(10., Some(0.)).unwrap().external_route_active);
            p.speed.meta.sequence += 1;
            assert!(nav.accept_v2(p.clone(), 20.));
            let view = nav
                .select(20., Some(if stopped { 0. } else { 60. }))
                .unwrap();
            assert_eq!(view.external_route_active, stopped);
            assert!(view.selection.snapshot.unwrap().control.speed_present);
            assert!(!nav.select(21., Some(61.)).unwrap().external_route_active);
            p.navigation_status.meta.sequence += 1;
            assert!(nav.accept_v2(p, 22.));
            assert!(nav.select(22., Some(62.)).unwrap().external_route_active);
        }
    }

    #[test]
    fn a_heartbeat_cannot_refresh_the_lane_or_restore_it_after_disconnect() {
        let mut nav = NavigationRuntime::default();
        let mut p = guiding();
        assert!(nav.accept_v2(p.clone(), 10.));
        let view = nav.select(10., None).unwrap();
        assert!(nav.lane_for(&view, 10.).is_some());
        assert!(nav.accept_v2(p.clone(), 14.));
        let view = nav.select(14., None).unwrap();
        assert!(nav.lane_for(&view, 14.).is_none());
        p.lane_current.meta.sequence += 1;
        assert!(nav.accept_v2(p.clone(), 15.));
        let view = nav.select(15., None).unwrap();
        assert!(nav.lane_for(&view, 15.).is_some());
        p.connected = false;
        assert!(!nav.accept_v2(p, 15.1));
        assert!(nav.lane_for(&view, 15.1).is_none());
    }

    #[test]
    fn rejected_session_cannot_refresh_the_original_lane() {
        let mut nav = NavigationRuntime::default();
        let p = guiding();
        assert!(nav.accept_v2(p.clone(), 10.));
        let mut old = p.clone();
        old.session_id = "older".into();
        assert!(!nav.accept_v2(old, 9.));
        assert!(nav.accept_v2(p, 14.));
        let view = nav.select(14., None).unwrap();
        assert!(view.selection.snapshot.is_some());
        assert!(nav.lane_for(&view, 14.).is_none());
    }

    #[test]
    fn route_sequence_tracks_the_coordinates_even_if_the_revision_is_reused() {
        use super::Coordinate;

        let mut nav = NavigationRuntime::default();
        let mut p = guiding();
        p.route.meta.present = true;
        p.route.meta.sequence = 9;
        p.route.polyline = vec![
            Coordinate {
                latitude: 37.,
                longitude: 127.,
            },
            Coordinate {
                latitude: 37.001,
                longitude: 127.,
            },
        ];
        assert!(nav.accept_v2(p.clone(), 10.));
        let first = nav.select(10., None).unwrap().sequences[4];
        assert!(nav.accept_v2(p.clone(), 10.5));
        assert_eq!(nav.select(10.5, None).unwrap().sequences[4], first);
        p.route.polyline[1].longitude = 127.001;
        assert!(nav.accept_v2(p, 11.));
        assert_eq!(nav.select(11., None).unwrap().sequences[4], first + 1);
    }

    #[test]
    fn stale_future_and_cross_session_lanes_are_unavailable() {
        let mut nav = NavigationRuntime::default();
        let mut p = guiding();
        p.lane_current.meta.received_mono_time_nanos = 1_000_000_000;
        assert!(nav.accept_v2(p.clone(), 10.));
        let first = nav.select(10., None).unwrap();
        assert!(nav.lane_for(&first, 10.).is_none());
        p.lane_current.meta.received_mono_time_nanos = 99_000_000_000;
        assert!(!nav.accept_v2(p.clone(), 11.));
        assert!(nav.lane_for(&first, 11.).is_none());
        p.session_id = "second".into();
        p.lane_current.meta.received_mono_time_nanos = 0;
        assert!(nav.accept_v2(p, 12.));
        let second = nav.select(12., None).unwrap();
        assert!(nav.lane_for(&first, 12.).is_none());
        assert!(nav.lane_for(&second, 12.).is_some());
    }
}
