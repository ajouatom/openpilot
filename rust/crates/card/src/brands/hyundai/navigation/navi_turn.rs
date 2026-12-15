//! joongyu01 `navi_turn.py` (carrot-wip 34c677ef6): selected-route ADASIS turns for cars
//! without an explicit TBT stream, never the unguided most-probable path (MPP). These are
//! route hints for the existing ATC (vehicleNaviTurnSource 2), not steering angles.
use crate::brands::hyundai::wire::Values;

const POSITION_TIMEOUT_NS: u64 = 1_000_000_000;
const ROUTE_TIMEOUT_NS: u64 = 600_000_000_000;
const PASSED_HOLD_NS: u64 = 8_000_000_000;
const CONFIRM_NS: u64 = 1_000_000_000;
const MAX_POINTS: usize = 32;

#[derive(Clone, Copy, Debug)]
struct Point {
    target: f64,
    /// 1 left, 2 right, 0 contradictory or compound.
    side: u8,
    angle: f64,
    created: u64,
    passed: Option<u64>,
}

pub struct TurnInput<'a> {
    pub now: u64,
    pub distance: f64,
    pub hda_fresh: bool,
    pub link_class: u8,
    /// The explicit 0x2A3 stream is live this frame.
    pub tbt_present: bool,
    /// (receipt ns, signals) of the POSITION message (0x4B4), for liveness only.
    pub position: Option<(u64, &'a Values)>,
    /// False when a burst cannot be paired with its receipts (a lost reset).
    pub aligned: bool,
    pub segments: &'a [(u64, Values)],
    pub stubs: &'a [(u64, Values)],
}

#[derive(Debug, Default)]
pub struct NaviTurn {
    seen_segment: u64,
    seen_stub: u64,
    path: Option<u8>,
    route_time: u64,
    reset_time: u64,
    points: Vec<Point>,
    last_time: Option<u64>,
    last_distance: Option<f64>,
    explicit_tbt_seen: bool,
}

fn int(values: &Values, key: &str) -> i64 {
    values.get(key).copied().unwrap_or(0.).trunc() as i64
}

impl NaviTurn {
    fn reset(&mut self, now: u64) {
        self.path = None;
        self.points.clear();
        self.reset_time = now;
        self.seen_segment = now;
        self.seen_stub = now;
    }

    /// (side 1 left / 2 right, metres) of the next confirmed selected-route turn.
    pub fn update(&mut self, input: &TurnInput<'_>) -> Option<(u8, f64)> {
        let now = input.now;
        // A disappearing explicit stream is a fault/cancel boundary, not a reason to fall
        // back to less specific horizon geometry.
        self.explicit_tbt_seen |= input.tbt_present;
        let tbt_present = self.explicit_tbt_seen;
        if !input.distance.is_finite() {
            self.path = None;
            self.points.clear();
            return None;
        }
        if self.last_time.is_some_and(|last| now < last)
            || self
                .last_distance
                .is_some_and(|last| input.distance < last - 0.5)
        {
            self.reset(now);
            self.last_distance = Some(input.distance);
        }
        self.last_time = Some(now);
        // Standstill vEgo jitter must not move targets back.
        let distance = input
            .distance
            .max(self.last_distance.unwrap_or(input.distance));
        self.last_distance = Some(distance);

        // POSITION gives stream liveness; its path bits are not SEGMENT's path.
        let live = input.hda_fresh
            && input.position.is_some_and(|(stamp, values)| {
                stamp > 0
                    && now >= stamp
                    && now - stamp <= POSITION_TIMEOUT_NS
                    && values.get("POS_OFFSET").copied().unwrap_or(8191.).trunc() != 8191.
                    && values
                        .get("POS_RANGE_AVG_SPEED")
                        .copied()
                        .unwrap_or(511.)
                        .trunc()
                        < 510.
            });
        if !live || tbt_present {
            self.points.clear();
        }
        if !input.aligned {
            self.reset(now);
            return None;
        }
        let mut packets: Vec<(u64, bool, &Values)> = input
            .segments
            .iter()
            .filter(|(stamp, _)| *stamp > self.seen_segment)
            .map(|(stamp, values)| (*stamp, false, values))
            .chain(
                input
                    .stubs
                    .iter()
                    .filter(|(stamp, _)| *stamp > self.seen_stub)
                    .map(|(stamp, values)| (*stamp, true, values)),
            )
            .collect();
        // A recalculation cannot hide behind a later SEGMENT: SEGMENT first at equal receipts.
        packets.sort_by_key(|(stamp, stub, _)| (*stamp, *stub));
        for (stamp, stub, values) in packets {
            if !stub {
                self.seen_segment = self.seen_segment.max(stamp);
                let data: Vec<u8> = (1..=8)
                    .map(|i| u8::try_from(int(values, &format!("BYTE_{i}"))).unwrap_or(0))
                    .collect();
                if data.iter().all(|byte| *byte == 0xFF) {
                    continue; // Padding neither cancels nor renews the selected route.
                }
                let raw = data
                    .iter()
                    .enumerate()
                    .fold(0u64, |raw, (i, byte)| raw | (u64::from(*byte) << (8 * i)));
                let mut route = (raw >> 22) & 3;
                let path = u8::try_from((raw >> 13) & 63).unwrap_or(63);
                if raw & 8191 == 8191 {
                    route = 3;
                }
                let selected = route == 1 && !matches!(path, 0 | 63);
                if !selected || Some(path) != self.path {
                    self.points.clear();
                    self.reset_time = stamp;
                }
                self.path = selected.then_some(path);
                self.route_time = stamp;
                continue;
            }
            self.seen_stub = self.seen_stub.max(stamp);
            let Some(path) = self.path else { continue };
            if !live || tbt_present || stamp <= self.reset_time {
                continue;
            }
            if int(values, "STUB_BRANCH_TYPE") != 0xA9
                || int(values, "STUB_SUB_PATH_FLAGS") != 0
                || int(values, "STUB_PATH_INDEX") != i64::from(path)
            {
                continue;
            }
            if int(values, "STUB_ROAD_ATTR") & 8 == 0 {
                self.points.clear();
                self.path = None;
                self.reset_time = stamp;
                continue;
            }
            let offset = values.get("STUB_OFFSET").copied().unwrap_or(0.);
            let angle = values.get("STUB_TURN_ANGLE").copied().unwrap_or(0.);
            // Only clear city left/right turns: bends, forks, U-turns and roundabouts need TBT.
            if !(offset > 0. && offset <= 2000. && (45. ..=135.).contains(&angle.abs())) {
                continue;
            }
            let target = distance + offset;
            let side = if angle < 0. { 1 } else { 2 };
            // Repeated horizon frames do not move the turn; a contradiction invalidates it.
            if let Some(near) = self
                .points
                .iter_mut()
                .find(|p| (p.target - target).abs() < 15.)
            {
                if near.side != side {
                    near.side = 0;
                }
                continue;
            }
            let mut point = Point {
                target,
                side,
                angle,
                created: stamp,
                passed: None,
            };
            // Two sharp nearby turns can be a U-turn/compound junction, not two city turns.
            for other in &mut self.points {
                if (other.target - target).abs() < 60. && (other.angle + angle).abs() > 135. {
                    other.side = 0;
                    point.side = 0;
                }
            }
            self.points.push(point);
            self.points.sort_by(|a, b| a.target.total_cmp(&b.target));
            self.points.truncate(MAX_POINTS);
        }
        let route_fresh = now >= self.route_time && now - self.route_time <= ROUTE_TIMEOUT_NS;
        if self.path.is_none() || !route_fresh {
            self.path = None;
            self.points.clear();
        }
        if !live || tbt_present {
            return None;
        }
        self.points.retain_mut(|point| {
            let offset = point.target - distance;
            if offset <= 0. && point.passed.is_none() {
                point.passed = Some(now);
            }
            offset > -35.
                && point
                    .passed
                    .is_none_or(|passed| now.saturating_sub(passed) < PASSED_HOLD_NS)
        });
        // Ordinary-road link classes only (no motorway/IC/JC/roundabout/unknown).
        let point = self
            .points
            .first()
            .filter(|_| matches!(input.link_class, 0 | 5))?;
        // Neighbouring points arrive ~0.5 s apart: let the next one disambiguate first.
        if point.side == 0 || now.saturating_sub(point.created) < CONFIRM_NS {
            return None;
        }
        Some((point.side, point.target - distance))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const S: u64 = 1_000_000_000;

    fn values(pairs: &[(&str, f64)]) -> Values {
        pairs.iter().map(|&(k, v)| (k.into(), v)).collect()
    }

    fn segment(route: u64, path: u64) -> Values {
        let raw = 100 | (path << 13) | (route << 22) | (5 << 24);
        (1..=8)
            .map(|i| {
                (
                    format!("BYTE_{i}").into(),
                    ((raw >> (8 * (i - 1))) & 0xFF) as f64,
                )
            })
            .collect()
    }

    fn turn(offset: f64, angle: f64) -> Values {
        values(&[
            ("STUB_OFFSET", offset),
            ("STUB_PATH_INDEX", 8.),
            ("STUB_SUB_PATH_FLAGS", 0.),
            ("STUB_BRANCH_TYPE", 169.),
            ("STUB_ROAD_ATTR", 8.),
            ("STUB_TURN_ANGLE", angle),
        ])
    }

    fn position() -> Values {
        values(&[("POS_OFFSET", 10.), ("POS_RANGE_AVG_SPEED", 0.)])
    }

    fn step(
        receiver: &mut NaviTurn,
        now: u64,
        distance: f64,
        segments: &[(u64, Values)],
        stubs: &[(u64, Values)],
    ) -> Option<(u8, f64)> {
        let position = position();
        receiver.update(&TurnInput {
            now,
            distance,
            hda_fresh: true,
            link_class: 5,
            tbt_present: false,
            position: Some((now, &position)),
            aligned: true,
            segments,
            stubs,
        })
    }

    #[test]
    fn selected_route_turn_is_published_after_a_second() {
        let mut receiver = NaviTurn::default();
        let route = [(S, segment(1, 8))];
        let left = [(S + 1, turn(300., -90.))];
        assert_eq!(step(&mut receiver, S + 1, 0., &route, &left), None);
        assert_eq!(
            step(&mut receiver, 2 * S + 1, 50., &[], &[]),
            Some((1, 250.))
        );
        // Passed: kept 35 m / 8 s behind, then gone.
        assert_eq!(step(&mut receiver, 3 * S, 320., &[], &[]), Some((1, -20.)));
        assert_eq!(step(&mut receiver, 4 * S, 340., &[], &[]), None);
    }

    #[test]
    fn mpp_without_a_selected_route_and_bends_are_ignored() {
        let mut receiver = NaviTurn::default();
        let mpp = [(S, segment(0, 8))];
        let left = [(S + 1, turn(300., -90.))];
        step(&mut receiver, S + 1, 0., &mpp, &left);
        assert_eq!(step(&mut receiver, 3 * S, 10., &[], &[]), None);
        let mut receiver = NaviTurn::default();
        let route = [(S, segment(1, 8))];
        let bend = [(S + 1, turn(300., -30.))];
        step(&mut receiver, S + 1, 0., &route, &bend);
        assert_eq!(step(&mut receiver, 3 * S, 10., &[], &[]), None);
    }

    #[test]
    fn explicit_tbt_or_a_contradiction_keeps_it_quiet() {
        let mut receiver = NaviTurn::default();
        let route = [(S, segment(1, 8))];
        let both = [(S + 1, turn(300., -90.)), (S + 2, turn(305., 90.))];
        step(&mut receiver, S + 2, 0., &route, &both);
        assert_eq!(step(&mut receiver, 3 * S, 10., &[], &[]), None);
        let mut receiver = NaviTurn::default();
        let left = [(S + 1, turn(300., -90.))];
        step(&mut receiver, S + 1, 0., &route, &left);
        let position = position();
        let explicit = TurnInput {
            now: 3 * S,
            distance: 10.,
            hda_fresh: true,
            link_class: 5,
            tbt_present: true,
            position: Some((3 * S, &position)),
            aligned: true,
            segments: &[],
            stubs: &[],
        };
        assert_eq!(receiver.update(&explicit), None);
        // Once seen, the explicit stream owns turns even after it disappears.
        assert_eq!(step(&mut receiver, 4 * S, 20., &[], &[]), None);
    }

    #[test]
    fn motorway_links_and_route_loss_drop_the_turn() {
        let mut receiver = NaviTurn::default();
        let route = [(S, segment(1, 8))];
        let right = [(S + 1, turn(300., 90.))];
        step(&mut receiver, S + 1, 0., &route, &right);
        let position = position();
        let motorway = TurnInput {
            now: 3 * S,
            distance: 10.,
            hda_fresh: true,
            link_class: 1,
            tbt_present: false,
            position: Some((3 * S, &position)),
            aligned: true,
            segments: &[],
            stubs: &[],
        };
        assert_eq!(receiver.update(&motorway), None);
        assert_eq!(step(&mut receiver, 4 * S, 20., &[], &[]), Some((2, 280.)));
        let recalc = [(5 * S, segment(2, 0))];
        assert_eq!(step(&mut receiver, 5 * S, 30., &recalc, &[]), None);
        assert_eq!(step(&mut receiver, 7 * S, 40., &[], &[]), None);
    }

    #[test]
    fn a_stub_off_the_route_drops_it_until_a_new_segment() {
        let mut receiver = NaviTurn::default();
        let route = [(S, segment(1, 8))];
        let left = [(S + 1, turn(300., -90.))];
        step(&mut receiver, S + 1, 0., &route, &left);
        // STUB_ROAD_ATTR bit 3 clear on the selected path: the route ended.
        let mut off_route = turn(400., 90.);
        off_route.insert("STUB_ROAD_ATTR".into(), 0.);
        step(&mut receiver, S + 2, 0., &[], &[(S + 2, off_route)]);
        let right = [(S + 3, turn(500., 90.))];
        step(&mut receiver, S + 3, 0., &[], &right);
        assert_eq!(step(&mut receiver, 3 * S, 10., &[], &[]), None);
        // A new selected-route SEGMENT arms turns again.
        let route = [(3 * S + 1, segment(1, 8))];
        let right = [(3 * S + 2, turn(500., 90.))];
        step(&mut receiver, 3 * S + 2, 10., &route, &right);
        assert_eq!(step(&mut receiver, 5 * S, 20., &[], &[]), Some((2, 490.)));
    }

    #[test]
    fn an_unpaired_burst_resets_the_turns() {
        let mut receiver = NaviTurn::default();
        let route = [(S, segment(1, 8))];
        let left = [(S + 1, turn(300., -90.))];
        step(&mut receiver, S + 1, 0., &route, &left);
        // A burst that cannot be paired with its receipts may hide a reset.
        let position = position();
        let lost = TurnInput {
            now: 3 * S,
            distance: 10.,
            hda_fresh: true,
            link_class: 5,
            tbt_present: false,
            position: Some((3 * S, &position)),
            aligned: false,
            segments: &route,
            stubs: &left,
        };
        assert_eq!(receiver.update(&lost), None);
        // The same receipts paired again were already consumed: the old turn stays gone.
        assert_eq!(step(&mut receiver, 4 * S, 20., &route, &left), None);
    }
}
