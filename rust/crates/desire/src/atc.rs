//! joongyu01/carrot-wip-dev ATC lane-change admission (`desire_helper.py`,
//! carrot-wip 563bcf440, 28827bbf9, 1cf494712; `desire_lib/atc_gap.py`): the
//! target lane's front gap, the dashed right line confirmed before ATC crosses
//! it without torque, and the stock navigation's earlier exits on a highway.
use crate::types::{Lead, DT};
use serde::{Deserialize, Serialize};

pub const FRONT_GAP_MIN_M: f64 = 5.0;
pub const FRONT_PREDICT_SEC: f64 = 3.0;
/// The dashed right line stays admissible this long before ATC crosses it.
pub const DASHED_CONFIRM_S: f64 = 0.2;
/// The route exit's stub may sit this far from the TBT point (logs: -109..+14 m).
const EARLIER_EXIT_ROUTE_WINDOW_M: f64 = 250.0;
const EARLIER_EXIT_MIN_GAP_M: f64 = 100.0;
const EARLIER_EXIT_MARGIN_M: f64 = 30.0;
const EARLIER_EXIT_TAPER_SEARCH_M: f64 = 450.0;

/// One stock-navi exit point ahead (carState.vehicleNaviExitPoints): source 1
/// a stub (the branch point, with its side), 2 a taper (lane zone start,
/// `length` long); `distance` from the car, negative once passed.
#[derive(Clone, Copy, Debug, Default, Deserialize, Serialize, PartialEq)]
#[serde(default)]
pub struct ExitPoint {
    pub source: u8,
    pub side: u8,
    pub distance: f64,
    pub length: f64,
}

/// Inputs only the ATC lane-change admission reads.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(default)]
pub struct Atc {
    /// Any radarState.radarErrors flag (CAN error, fault, wrong config,
    /// temporarily unavailable).
    pub radar_error: bool,
    /// carState.left/rightBlindspotOem: the car's own BSD before the vision merge.
    pub blindspot_oem: [bool; 2],
    /// carState.tbtRearInputsAvailable: fresh CAN-FD OEM BSD input.
    pub rear_inputs_available: bool,
    /// carState.tbtRightRearBlocked (capnp default true).
    pub right_rear_blocked: bool,
    /// vehicleNaviControlledAccessRoad, naviMotorway or vehicleNaviCurveRoadAllowed.
    pub controlled_access_road: bool,
    /// vehicleNaviCurveRoadAllowed: the stock link class is a motorway or its
    /// IC/JC ramp. The flag above can also come from the route's road class,
    /// which a two-way road may share. The driver's change reads this one too.
    pub motorway_or_ramp: bool,
    /// vehicleNaviJunctionType/Side/Distance: the stock junction pointer.
    pub junction_type: u8,
    pub junction_side: u8,
    pub junction_distance: f64,
    /// vehicleNaviCurrentLane (from the left) and vehicleNaviLaneCount; 0 unknown.
    pub current_lane: u8,
    pub lane_count: u8,
    pub exit_points: Vec<ExitPoint>,
}

impl Default for Atc {
    fn default() -> Self {
        Self {
            radar_error: false,
            blindspot_oem: [false; 2],
            rear_inputs_available: false,
            right_rear_blocked: true,
            controlled_access_road: false,
            motorway_or_ramp: false,
            junction_type: 0,
            junction_side: 0,
            junction_distance: 0.0,
            current_lane: 0,
            lane_count: 0,
            exit_points: Vec::new(),
        }
    }
}

/// `atc_gap.target_front_clear`: every tracked car ahead in the target lane
/// (the single lead omits gaps within 5 m) is FRONT_GAP_MIN_M ahead now and
/// FRONT_PREDICT_SEC from now. A car behind is the OEM BSD's job.
pub fn front_clear<'a>(radar_error: bool, leads: impl IntoIterator<Item = &'a Lead>) -> bool {
    if radar_error {
        return false;
    }
    for lead in leads.into_iter().filter(|lead| lead.status) {
        let distance = lead.d_rel;
        if !distance.is_finite() {
            return false;
        }
        if distance < 0. {
            continue;
        }
        let Some(relative) = lead.v_rel.filter(|v| v.is_finite()) else {
            return false;
        };
        if distance < FRONT_GAP_MIN_M || distance + relative * FRONT_PREDICT_SEC < FRONT_GAP_MIN_M {
            return false;
        }
    }
    true
}

/// `atc_dashed_count`: consecutive model frames the dashed admission held; a
/// frame gap over 0.15 s starts over.
#[derive(Debug, Default)]
pub struct DashedConfirm {
    pub count: u32,
    time: f64,
}

impl DashedConfirm {
    /// Whether the admission has held longer than DASHED_CONFIRM_S.
    pub fn update(&mut self, now: f64, clear: bool) -> bool {
        if !(0. ..=0.15).contains(&(now - self.time)) {
            self.count = 0;
        }
        self.time = now;
        self.count = if clear {
            self.count.saturating_add(1)
        } else {
            0
        };
        f64::from(self.count) > (DASHED_CONFIRM_S / DT).round()
    }
}

/// `_earlier_exit`: on a highway fork, the car is inside a same-side exit that
/// leaves before the route's own, and the move would take it into the exit
/// lane. Automatic ATC must not start there (만종 JCT, 12-05).
pub fn earlier_exit(atc: &Atc, kind: &str, x_dist_to_turn: f64, lines: [i32; 2]) -> bool {
    if atc.exit_points.is_empty()
        || !matches!(
            kind,
            "fork right prepare" | "fork left prepare" | "fork right" | "fork left"
        )
        || !atc.controlled_access_road
    {
        return false;
    }
    let side = if kind.contains("right") { 2 } else { 1 };
    let blocked = match earlier_exit_zones(&atc.exit_points, x_dist_to_turn, side) {
        // No stock stub or taper positions: the junction pointer.
        None => {
            atc.junction_type == 1
                && (atc.junction_side == 0 || atc.junction_side == side)
                && (0.0..=250.0).contains(&atc.junction_distance)
                && x_dist_to_turn - atc.junction_distance > 100.0
        }
        Some(zones) => zones.iter().any(|&(start, end)| start <= 0.0 && 0.0 <= end),
    };
    blocked && into_exit_lane(atc, side, lines[usize::from(side - 1)])
}

/// `_into_exit_lane`: the move toward `side` targets the outermost (exit)
/// lane; unknown lane data counts as yes.
fn into_exit_lane(atc: &Atc, side: u8, line: i32) -> bool {
    if matches!(line, 15 | 25) {
        return true;
    }
    let (lane, count) = (atc.current_lane, atc.lane_count);
    if !(1 <= lane && lane <= count && count < 15) {
        return true;
    }
    if side == 2 {
        lane + 1 >= count
    } else {
        lane <= 2
    }
}

/// `_earlier_exit_zones`: car-relative (start, end) zones of same-side exits
/// that leave before the route exit, or None without stock data. Stubs carry
/// the real branch point and side: the route exit is the stub nearest the TBT
/// point, and a same-side stub more than EARLIER_EXIT_MIN_GAP_M before it is
/// an earlier exit, blocked from its taper start until just past its branch.
/// Without stubs the taper ending nearest the TBT point is the route lane.
pub fn earlier_exit_zones(points: &[ExitPoint], xd: f64, side: u8) -> Option<Vec<(f64, f64)>> {
    let stubs: Vec<&ExitPoint> = points
        .iter()
        .filter(|p| {
            p.source == 1
                && (p.side == 0 || p.side == side)
                && -60.0 < p.distance
                && p.distance <= xd + EARLIER_EXIT_ROUTE_WINDOW_M
        })
        .collect();
    let tapers: Vec<&ExitPoint> = points
        .iter()
        .filter(|p| p.source == 2 && p.distance + p.length > -60.0)
        .collect();
    let zone = |branch: f64| {
        let start = tapers
            .iter()
            .map(|t| t.distance)
            .filter(|&d| branch - EARLIER_EXIT_TAPER_SEARCH_M <= d && d <= branch + 20.0)
            .reduce(f64::max)
            .unwrap_or(branch - EARLIER_EXIT_TAPER_SEARCH_M);
        (
            start - EARLIER_EXIT_MARGIN_M,
            branch + EARLIER_EXIT_MARGIN_M,
        )
    };
    if let Some((route_index, route)) = nearest(&stubs, |p| (p.distance - xd).abs()) {
        let mut earlier: Vec<f64> = stubs
            .iter()
            .enumerate()
            .filter(|&(i, p)| {
                i != route_index && p.distance < route.distance - EARLIER_EXIT_MIN_GAP_M
            })
            .map(|(_, p)| p.distance)
            .collect();
        // Route stub not received yet: an exit taper starting past this stub
        // and ending near the TBT point is the route lane.
        if route.distance < xd - EARLIER_EXIT_ROUTE_WINDOW_M
            && tapers.iter().any(|t| {
                t.distance > route.distance + EARLIER_EXIT_MARGIN_M
                    && (t.distance + t.length - xd).abs() < 300.0
            })
        {
            earlier.push(route.distance);
        }
        return Some(earlier.into_iter().map(zone).collect());
    }
    let (route_index, route) = nearest(&tapers, |t| (t.distance + t.length - xd).abs())?;
    if (route.distance + route.length - xd).abs() > 400.0 {
        return None;
    }
    Some(
        tapers
            .iter()
            .enumerate()
            .filter(|&(i, t)| {
                i != route_index
                    && t.distance + t.length
                        < route.distance + route.length - EARLIER_EXIT_MIN_GAP_M
            })
            .map(|(_, t)| {
                (
                    t.distance - EARLIER_EXIT_MARGIN_M,
                    (t.distance + t.length + 150.0).min(route.distance - 10.0),
                )
            })
            .collect(),
    )
}

/// The first point with the smallest `key` (Python's `min`).
fn nearest<'a>(
    points: &[&'a ExitPoint],
    key: impl Fn(&ExitPoint) -> f64,
) -> Option<(usize, &'a ExitPoint)> {
    points
        .iter()
        .copied()
        .enumerate()
        .min_by(|a, b| key(a.1).total_cmp(&key(b.1)))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `test_atc_dashed_lane.py`: the recorded 만종 junction, relative to the
    /// route turn: (source, side, distance from the turn, length).
    const MANJONG: [(u8, u8, f64, f64); 4] = [
        (2, 0, -681., 154.),
        (1, 2, -395., 0.),
        (2, 0, -245., 129.),
        (1, 2, -4., 0.),
    ];

    fn points(layout: &[(u8, u8, f64, f64)], xd: f64, drop: &[usize]) -> Vec<ExitPoint> {
        layout
            .iter()
            .enumerate()
            .filter(|(i, _)| !drop.contains(i))
            .map(|(_, &(source, side, rel, length))| ExitPoint {
                source,
                side,
                distance: xd + rel,
                length,
            })
            .collect()
    }

    /// `_fork`: lane `lane` of `count` on a controlled-access road.
    fn fork(lane: u8, count: u8, exits: Vec<ExitPoint>) -> Atc {
        Atc {
            controlled_access_road: true,
            current_lane: lane,
            lane_count: count,
            exit_points: exits,
            ..Atc::default()
        }
    }

    fn blocked(atc: &Atc, xd: f64, right_line: i32) -> bool {
        earlier_exit(atc, "fork right prepare", xd, [10, right_line])
    }

    #[test]
    fn the_earlier_exit_uses_the_stub_branch_position() {
        // ATC started at 528 m on 12-05; past its branch the route exit lane is open.
        for (xd, expected) in [
            (660., true),
            (528., true),
            (450., true),
            (340., false),
            (232., false),
        ] {
            let mut atc = fork(2, 3, points(&MANJONG, xd, &[]));
            // the stock pointer had already moved on to the route exit
            (atc.junction_type, atc.junction_side, atc.junction_distance) = (1, 2, 280.);
            assert_eq!(blocked(&atc, xd, 25), expected, "{xd}");
        }
    }

    #[test]
    fn the_earlier_exit_only_blocks_moves_into_the_exit_lane() {
        // lane 1 -> 2 of 3 is a through-lane move
        let mut atc = fork(1, 3, points(&MANJONG, 528., &[]));
        assert!(!blocked(&atc, 528., 10));
        // unknown lanes stay conservative
        (atc.current_lane, atc.lane_count) = (0, 0);
        assert!(blocked(&atc, 528., 10));
    }

    #[test]
    fn a_missing_route_stub_falls_back_to_the_tapers() {
        assert!(blocked(&fork(2, 3, points(&MANJONG, 528., &[3])), 528., 25));
        // no stubs at all: taper order
        assert!(blocked(
            &fork(2, 3, points(&MANJONG, 600., &[1, 3])),
            600.,
            25
        ));
        assert!(!blocked(
            &fork(2, 3, points(&MANJONG, 232., &[1, 3])),
            232.,
            25
        ));
    }

    #[test]
    fn a_single_exit_with_a_long_deceleration_lane_is_never_blocked() {
        // the legacy pointer blocked a route exit whose taper starts >100 m before TBT
        let layout = [(2, 0, -700., 600.), (1, 2, -10., 0.)];
        for offset in [-100., 0., 100.] {
            for xd in [690., 500., 300., 150.] {
                let mut atc = fork(2, 3, points(&layout, xd, &[]));
                (atc.junction_type, atc.junction_side, atc.junction_distance) = (1, 2, 0.);
                assert!(!blocked(&atc, xd + offset, 15), "{xd} {offset}");
            }
        }
    }

    #[test]
    fn an_earlier_exit_on_the_other_side_does_not_block() {
        let layout = [
            (2, 0, -650., 150.),
            (1, 1, -400., 0.),
            (2, 0, -230., 120.),
            (1, 2, 0., 0.),
        ];
        assert!(!blocked(&fork(2, 3, points(&layout, 500., &[])), 500., 25));
    }

    #[test]
    fn without_stock_exits_or_off_a_highway_nothing_is_blocked() {
        assert!(!blocked(&fork(2, 3, Vec::new()), 528., 25));
        let mut atc = fork(2, 3, points(&MANJONG, 528., &[]));
        assert!(!earlier_exit(&atc, "atc right", 528., [10, 25]));
        atc.controlled_access_road = false;
        assert!(!blocked(&atc, 528., 25));
    }

    #[test]
    fn without_stub_or_taper_positions_the_junction_pointer_decides() {
        // a stub far behind and no taper: no zone data
        let far = vec![ExitPoint {
            source: 1,
            side: 2,
            distance: -100.,
            length: 0.,
        }];
        let mut atc = fork(2, 3, far);
        (atc.junction_type, atc.junction_side, atc.junction_distance) = (1, 2, 200.);
        assert!(blocked(&atc, 400., 25));
        assert!(!blocked(&atc, 250., 25), "the route's own junction");
        atc.junction_side = 1;
        assert!(!blocked(&atc, 400., 25), "the other side");
    }

    #[test]
    fn the_front_gap_counts_every_car_ahead_now_and_in_three_seconds() {
        let lead = |d_rel: f64, v_rel: f64| Lead {
            status: true,
            d_rel,
            v_rel: Some(v_rel),
            ..Lead::default()
        };
        assert!(front_clear(false, &[lead(30., 0.), lead(-10., 5.)]));
        assert!(!front_clear(false, &[lead(4., 5.)]), "within 5 m");
        assert!(
            !front_clear(false, &[lead(20., -6.)]),
            "closing to 2 m in 3 s"
        );
        assert!(!front_clear(false, &[lead(f64::NAN, 0.)]));
        assert!(!front_clear(true, &[]), "radar error");
        let gone = Lead {
            status: false,
            ..lead(1., 0.)
        };
        assert!(front_clear(false, &[gone]));
    }

    #[test]
    fn the_dashed_line_is_confirmed_after_five_frames_and_restarts_after_a_gap() {
        let mut confirm = DashedConfirm::default();
        let mut now = 10.;
        let mut ready = Vec::new();
        for _ in 0..6 {
            now += 0.05;
            ready.push(confirm.update(now, true));
        }
        assert_eq!(ready, [false, false, false, false, true, true]);
        now += 1.;
        assert!(!confirm.update(now, true), "a model gap starts over");
        assert_eq!(confirm.count, 1);
        assert!(!confirm.update(now + 0.05, false));
        assert_eq!(confirm.count, 0);
    }
}
