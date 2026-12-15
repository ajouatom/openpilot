//! The status files mapsd writes from the Mapbox road graph for carrot_serv
//! (vehicle_navi_route.py): the junction angle of a stock-navi city turn and
//! the ramp curves along the synthesized route (exits where stock navigation
//! sends no ramp profile, e.g. CarPlay guidance). Absent files change nothing.
use openpilot_mapsd::vehicle_navi_route::{ramp_status_path, turn_side, turn_status_path};
use serde_json::Value;
use std::path::Path;

const READ_INTERVAL_S: f64 = 0.2;
const STATUS_MAX_AGE_S: f64 = 2.;
const TURN_MAX_DIST_ERR_M: f64 = 60.;
/// The last fresh ramp curves are kept through short map gaps (m).
const RAMP_HOLD_M: f64 = 150.;
const RAMP_PASSED_M: f64 = 10.;
/// Radius -> speed, as the stock vNAVI curves (carrot_serv CURVE_LOOKUP_*).
const CURVE_LOOKUP_BP: [f64; 13] = [
    0.,
    1. / 800.,
    1. / 670.,
    1. / 560.,
    1. / 440.,
    1. / 360.,
    1. / 265.,
    1. / 190.,
    1. / 135.,
    1. / 85.,
    1. / 55.,
    1. / 30.,
    1. / 25.,
];
const CURVE_LOOKUP_VALS: [f64; 13] = [
    300., 150., 120., 110., 100., 90., 80., 70., 60., 50., 40., 15., 5.,
];

/// A non-empty JSON object from `path` (read_turn_status / read_ramp_status).
fn read_status(path: &Path) -> Option<Value> {
    let value: Value = serde_json::from_slice(&std::fs::read(path).ok()?).ok()?;
    value
        .as_object()
        .is_some_and(|o| !o.is_empty())
        .then_some(value)
}

/// mapsd's files (`CARROT_NAVI_TURN_STATUS` / `CARROT_NAVI_RAMP_STATUS`
/// override the paths for both sides, as vehicle_navi_route.py).
pub fn read_turn_status() -> Option<Value> {
    read_status(&turn_status_path())
}

pub fn read_ramp_status() -> Option<Value> {
    read_status(&ramp_status_path())
}

pub fn curve_speed_for_radius(radius: f64) -> f64 {
    super::turn::interpolate(1. / radius.max(1.), &CURVE_LOOKUP_BP, &CURVE_LOOKUP_VALS)
}

/// `_atc_city_turn_angle`: the sharpest junction angle mapsd measured for the
/// current stock-navi city turn, latched for the approach.
#[derive(Clone, Debug, Default)]
pub struct TurnAngle {
    status: Option<Value>,
    read_at: f64,
    latch: Option<(i64, f64, Option<f64>)>,
}

impl TurnAngle {
    pub fn update(
        &mut self,
        now: f64,
        turn_info: i64,
        distance: f64,
        read: impl FnOnce() -> Option<Value>,
    ) -> Option<f64> {
        if now - self.read_at >= READ_INTERVAL_S || now < self.read_at {
            self.status = read();
            self.read_at = now;
        }
        let side = if turn_info == 2 { 1 } else { -1 };
        let measured = self.status.as_ref().and_then(|s| {
            let angle = s.get("angle")?.as_f64()?;
            let age = now - s.get("mono")?.as_f64()?;
            let fresh = (0. ..=STATUS_MAX_AGE_S).contains(&age)
                && turn_side(s.get("type")?.as_str()?, s.get("modifier")?.as_str()?) == side
                && (s.get("distance")?.as_f64()? - distance).abs() <= TURN_MAX_DIST_ERR_M;
            (fresh && angle.is_finite()).then_some(angle)
        });
        let latch = match &mut self.latch {
            Some(l) if l.0 == turn_info && distance <= l.1 + 50. => l,
            l => l.insert((turn_info, distance, None)),
        };
        latch.1 = distance;
        if let Some(angle) = measured {
            latch.2 = Some(latch.2.map_or(angle, |a| a.max(angle)));
        }
        latch.2
    }
}

/// `_update_map_ramp_curves`: mapsd's ramp curve apexes tracked on this
/// process's odometer.
#[derive(Clone, Debug, Default)]
pub struct MapRamp {
    odo: f64,
    time: Option<f64>,
    read_at: f64,
    status: Option<Value>,
    apexes: Vec<(f64, f64)>,
    fresh_odo: Option<f64>,
    /// Active curves: (metres ahead, target km/h).
    pub curves: Vec<(f64, f64)>,
}

impl MapRamp {
    /// `paused`: the fork was cancelled (the exit is not taken). `target`:
    /// (AutoCurveSpeedLowerLimit, VehicleNaviCurveSpeedFactor) while the curves
    /// may act, else None.
    pub fn update(
        &mut self,
        now: f64,
        v_ego: f64,
        paused: bool,
        target: Option<(f64, f64)>,
        read: impl FnOnce() -> Option<Value>,
    ) {
        let v_ego = v_ego.max(0.);
        if let Some(time) = self.time {
            self.odo += v_ego * (now - time).clamp(0., 1.);
        }
        self.time = Some(now);
        if now - self.read_at >= READ_INTERVAL_S || now < self.read_at {
            self.status = read();
            self.read_at = now;
        }
        let odo = self.odo;
        let fresh = self.status.as_ref().and_then(|s| {
            let age = now - s.get("mono")?.as_f64()?;
            if !(0. ..=STATUS_MAX_AGE_S).contains(&age) {
                return None;
            }
            s.get("curves")?
                .as_array()?
                .iter()
                .map(|c| Some((odo + c.get(0)?.as_f64()? - v_ego * age, c.get(1)?.as_f64()?)))
                .collect::<Option<Vec<_>>>()
        });
        if let Some(apexes) = fresh {
            self.apexes = apexes;
            self.fresh_odo = Some(odo);
        }
        if paused || self.fresh_odo.is_none_or(|f| odo - f > RAMP_HOLD_M) {
            self.apexes.clear();
        }
        self.apexes.retain(|(o, _)| *o >= odo - RAMP_PASSED_M);
        self.curves = target.map_or_else(Vec::new, |(lower, factor)| {
            self.apexes
                .iter()
                .map(|&(o, r)| {
                    (
                        (o - odo).max(0.),
                        lower.max(curve_speed_for_radius(r) * factor),
                    )
                })
                .collect()
        });
    }

    /// `_map_ramp_curve_speed` (250 = none).
    pub fn speed(&self, control_end: f64, deceleration: f64) -> f64 {
        self.curves
            .iter()
            .map(|&(d, t)| super::speed::current_speed(d, (t, control_end), deceleration))
            .fold(250., f64::min)
    }
}

#[cfg(test)]
mod tests {
    use super::{curve_speed_for_radius, read_status, turn_side, MapRamp, TurnAngle};
    use openpilot_mapsd::vehicle_navi_route::{write_status, RampStatus, TurnStatus};
    use serde_json::json;

    /// What mapsd writes (write_status) carrot_serv reads: the turn angle and
    /// the ramp curves pass, a null angle and `{}` (no status) do not.
    #[test]
    fn mapsd_status_files_reach_carrot_man() {
        let dir = tempfile::tempdir().unwrap();
        let turn_path = dir.path().join("turn.json");
        let ramp_path = dir.path().join("ramp.json");
        let turn = |angle| TurnStatus {
            kind: "turn".into(),
            modifier: "right".into(),
            distance: 120.,
            angle,
            mono: 100.,
        };
        write_status(Some(&turn(Some(85.))), &turn_path);
        let read = || read_status(&turn_path);
        let (mut angle, mut unmeasured) = (TurnAngle::default(), TurnAngle::default());
        assert_eq!(angle.update(100.5, 2, 110., read), Some(85.));
        write_status(Some(&turn(None)), &turn_path);
        assert_eq!(unmeasured.update(100.5, 2, 110., read), None);
        write_status(None::<&TurnStatus>, &turn_path);
        assert_eq!(read_status(&turn_path), None);
        let ramp_status = RampStatus {
            mono: 100.,
            curves: vec![[300., 60.]],
        };
        write_status(Some(&ramp_status), &ramp_path);
        let mut ramp = MapRamp::default();
        let read_ramp = || read_status(&ramp_path);
        ramp.update(100.5, 0., false, Some((30., 1.)), read_ramp);
        assert_eq!(ramp.curves.len(), 1);
        assert!((ramp.curves[0].0 - 300.).abs() < 1e-9);
        assert!((ramp.curves[0].1 - curve_speed_for_radius(60.)).abs() < 1e-9);
    }

    /// test_map_ramp_curves_slow_for_the_loop_without_stock_curve_data
    #[test]
    fn map_ramp_curves_follow_the_odometer_and_the_fork() {
        let mut ramp = MapRamp::default();
        let target = Some((30., 1.));
        let mut status = Some(json!({"mono": 100., "curves": [[300., 60.]]}));
        ramp.update(100., 25., false, target, || status.clone());
        assert_eq!(ramp.curves.len(), 1);
        assert!((ramp.curves[0].0 - 300.).abs() < 1e-9);
        assert!((ramp.curves[0].1 - curve_speed_for_radius(60.)).abs() < 1e-9);
        let expected = crate::serv::speed::current_speed(300., (ramp.curves[0].1, 3.), 1.);
        assert!((ramp.speed(3., 1.) - expected).abs() < 1e-9);
        // the map goes quiet: tracked on odometry up to 150 m
        status = None;
        for t in [101., 102., 103., 104.] {
            ramp.update(t, 25., false, target, || status.clone());
        }
        assert!((ramp.curves[0].0 - 200.).abs() < 1e-9);
        for t in 105..118 {
            ramp.update(f64::from(t), 25., false, target, || status.clone());
        }
        assert!(ramp.curves.is_empty(), "beyond the hold distance");
        // steering away from the fork drops them at once
        ramp.update(120., 25., false, target, || {
            Some(json!({"mono": 120., "curves": [[300., 60.]]}))
        });
        assert!(!ramp.curves.is_empty());
        ramp.update(121., 25., true, target, || None);
        assert!(ramp.curves.is_empty());
    }

    /// test_map_ramp_curves_stay_off_when_stock_curve_data_exists
    #[test]
    fn map_ramp_curves_stay_off_without_a_target_or_when_stale() {
        let mut ramp = MapRamp::default();
        ramp.update(100., 25., false, None, || {
            Some(json!({"mono": 100., "curves": [[300., 60.]]}))
        });
        assert!(ramp.curves.is_empty());
        let mut stale = MapRamp::default();
        stale.update(100., 25., false, Some((30., 1.)), || {
            Some(json!({"mono": 90., "curves": [[300., 60.]]}))
        });
        assert!(stale.curves.is_empty());
        assert_eq!(stale.speed(3., 1.), 250.);
    }

    /// test_stock_city_turn_uses_measured_angle_and_latches_sharpest
    #[test]
    fn the_city_turn_angle_is_latched_at_its_sharpest() {
        let mut angle = TurnAngle::default();
        let status = |modifier: &str, distance: f64, angle: f64, mono: f64| {
            Some(
                json!({"type": "turn", "modifier": modifier, "distance": distance, "angle": angle, "mono": mono}),
            )
        };
        assert_eq!(
            angle.update(100., 2, 500., || status("right", 180., 12., 100.)),
            None,
            "too far"
        );
        assert_eq!(
            angle.update(100.3, 2, 180., || status("right", 180., 12., 100.3)),
            Some(12.)
        );
        // the other side, a stale or a far-off measurement is ignored
        assert_eq!(
            angle.update(101.3, 2, 120., || status("left", 120., 90., 101.3)),
            Some(12.)
        );
        assert_eq!(
            angle.update(102.3, 2, 100., || status("right", 100., 85., 97.3)),
            Some(12.)
        );
        // sharper closer in wins and never relaxes
        assert_eq!(
            angle.update(103.3, 2, 80., || status("right", 80., 85., 103.3)),
            Some(85.)
        );
        assert_eq!(
            angle.update(104.3, 2, 60., || status("right", 60., 10., 104.3)),
            Some(85.)
        );
        // a new turn starts over
        assert_eq!(angle.update(105.3, 1, 300., || None), None);
        assert_eq!(turn_side("turn", "slight left"), -1);
        assert_eq!(turn_side("turn", "uturn"), 0);
        assert_eq!(turn_side("fork", "right"), 0);
    }
}
