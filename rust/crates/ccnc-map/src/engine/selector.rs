use super::object::{TrackedObject, VehicleKind};
use super::road_frame::RoadFrame;
use super::EngineSlot;

pub(super) const SIDE_FRONT_LIMIT: f64 = 70.0;
pub(super) const SIDE_FRONT_GRACE_TICKS: u8 = 2;
const STICKY_HYST_M: f64 = 0.8;
/// A camera-classified pedestrian or motorcycle beyond the adjacent lane (sidewalk, shoulder,
/// parking row) may take an empty LF/RF slot: up to one more lane out, short of the far band.
const VULNERABLE_OUTSIDE_MAX_U: f64 = 2.5;
const VULNERABLE_OUTSIDE_MAX_S: f64 = 50.0;

/// The camera has matched this object: a wide or road camera box (the same evidence that marks a
/// published slot as camera-seen), a stopped-view confirmation, or a camera kind vote.
fn camera_confirmed(o: &TrackedObject) -> bool {
    o.evidence.last_vision_t.is_some() || o.stationary_vision_confirmed || o.kind != VehicleKind::Unknown
}

fn is_vulnerable(o: &TrackedObject) -> bool {
    matches!(o.kind, VehicleKind::Pedestrian | VehicleKind::Motorcycle)
}

pub(super) fn dynamic_side_limit(frame: &RoadFrame) -> f64 {
    let by_curv = (0.45 / (frame.curvature().abs() + 0.005)).clamp(22.0, SIDE_FRONT_LIMIT);
    if frame.is_diverging() {
        by_curv.min(35.0)
    } else {
        by_curv
    }
}

fn nearest_cost(o: &TrackedObject, incumbent: Option<u64>) -> f64 {
    o.s.abs()
        - if incumbent == Some(o.obj_id) {
            STICKY_HYST_M
        } else {
            0.0
        }
}

fn is_lane_splitting_moto_challenger(
    o: &TrackedObject,
    incumbent: Option<u64>,
    objects: &[TrackedObject],
    lane: i8,
) -> bool {
    let moto = o.kind == VehicleKind::Motorcycle || o.detector_kind == VehicleKind::Motorcycle;
    moto && (0.35..=0.65).contains(&o.lane_u.abs())
        && incumbent.is_some_and(|id| {
            id != o.obj_id
                && objects.iter().any(|inc| {
                    inc.obj_id == id
                        && inc.is_confirmed()
                        && !inc.in_rear_zone
                        && inc.effective_lane == lane
                })
        })
}

/// Pure geometric nearest-5-slot selector (&[TrackedObject] immutable, zero re-auditing).
pub(super) fn select(
    frame: &RoadFrame,
    objects: &[TrackedObject],
    previous: [Option<EngineSlot>; 5],
    primary: Option<u64>,
    // No lane evidence: the side and rear slots take camera-confirmed objects only. FF is unchanged.
    camera_only: bool,
) -> [Option<EngineSlot>; 5] {
    let side_limit = dynamic_side_limit(frame);
    let prev_id = previous.map(|s| s.map(|e| e.obj_id));
    let mut slots = [None; 5];

    // 1. FF: verified primary first, else nearest Confirmed in effective_lane == 0 (0..=100 m).
    slots[0] = primary
        .and_then(|id| objects.iter().find(|o| o.obj_id == id))
        .or_else(|| {
            objects
                .iter()
                .filter(|o| {
                    o.is_confirmed()
                        && !o.side_suppressed()
                        && !o.in_rear_zone
                        && o.effective_lane == 0
                        && (0.0..=100.0).contains(&o.s)
                })
                .min_by(|a, b| nearest_cost(a, prev_id[0]).total_cmp(&nearest_cost(b, prev_id[0])))
        })
        .map(|o| to_slot(frame, o, false));

    // 2. LF/RF (s >= 0, min s) and LR/RR (s <= 0 in_rear_zone, min |s|).
    let ff_id = slots[0].map(|s| s.obj_id);
    for side in 0..2 {
        let lane = if side == 0 { -1 } else { 1 };
        let in_lane = |o: &&TrackedObject| {
            o.is_confirmed()
                && Some(o.obj_id) != ff_id
                && o.effective_lane == lane
                && (!camera_only || camera_confirmed(o))
        };

        slots[side + 3] = objects
            .iter()
            .filter(in_lane)
            .filter(|o| o.in_rear_zone && (o.rear_exit_limit()..=0.0).contains(&o.s))
            .min_by(|a, b| {
                nearest_cost(a, prev_id[side + 3]).total_cmp(&nearest_cost(b, prev_id[side + 3]))
            })
            .map(|o| {
                to_slot(
                    frame,
                    o,
                    prev_id[side + 3].is_some_and(|prev| prev != o.obj_id),
                )
            });

        let crossing_origin =
            slots[side + 3].is_some_and(|r| r.x == 0.0 && prev_id[side + 1] == Some(r.obj_id));
        if !crossing_origin {
            slots[side + 1] = objects
                .iter()
                .filter(in_lane)
                .filter(|o| !o.side_suppressed() && !o.in_rear_zone && (0.0..=side_limit).contains(&o.s))
                .filter(|o| !is_lane_splitting_moto_challenger(o, prev_id[side + 1], objects, lane))
                .min_by(|a, b| {
                    nearest_cost(a, prev_id[side + 1])
                        .total_cmp(&nearest_cost(b, prev_id[side + 1]))
                })
                .map(|o| to_slot(frame, o, false))
                .or_else(|| {
                    // Normal candidates take precedence over a briefly ineligible incumbent.
                    objects.iter().find(|o| {
                        prev_id[side + 1] == Some(o.obj_id)
                            && o.is_confirmed()
                            && !o.side_suppressed()
                            && !o.in_rear_zone
                            && Some(o.obj_id) != ff_id
                            && (!camera_only || camera_confirmed(o))
                            && (1..=SIDE_FRONT_GRACE_TICKS).contains(&o.side_front_misses)
                    }).map(|o| to_slot(frame, o, false))
                })
                .or_else(|| {
                    // No vehicle in the adjacent lane: show a pedestrian or motorcycle that the
                    // lane and road-edge bounds placed outside (effective_lane == 2 * lane).
                    objects
                        .iter()
                        .filter(|o| {
                            o.is_confirmed()
                                && !o.in_rear_zone
                                && Some(o.obj_id) != ff_id
                                && o.effective_lane == 2 * lane
                                && is_vulnerable(o)
                                && o.lane_u.abs() <= VULNERABLE_OUTSIDE_MAX_U
                                && (0.0..=side_limit.min(VULNERABLE_OUTSIDE_MAX_S)).contains(&o.s)
                        })
                        .min_by(|a, b| {
                            nearest_cost(a, prev_id[side + 1])
                                .total_cmp(&nearest_cost(b, prev_id[side + 1]))
                        })
                        .map(|o| to_slot(frame, o, false))
                });
        }
    }
    slots
}

fn to_slot(frame: &RoadFrame, o: &TrackedObject, rear_takeover: bool) -> EngineSlot {
    let (cart_x, y) = o.cartesian(frame);
    let (x, rear_animated) = if o.in_rear_zone {
        (
            if o.just_crossed_origin || rear_takeover {
                0.0
            } else {
                o.s
            },
            true,
        )
    } else {
        (cart_x, false)
    };
    EngineSlot {
        obj_id: o.obj_id,
        s: o.s,
        d: o.d,
        x,
        y,
        display_d: o.d,
        rear_animated,
        v_s: o.v_s,
        kind: o.kind,
        existence_p: o.existence_p(),
        last_track_id: o.evidence.last_track_id,
        lane_u: o.lane_u,
        camera_seen: o.camera_fresh,
        radar_seen: o.radar_fresh,
    }
}
