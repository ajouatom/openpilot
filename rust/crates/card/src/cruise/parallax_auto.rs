//! carrot-wip car/parallax_auto.py. Select an optional section only. Neither
//! enabling mode 3 nor pressing LFA can engage cruise or release a stop.
use super::{car_state, event, Error, State};
use openpilot_cereal::log_capnp::{longitudinal_plan, model_data_v2};

const SECTION: u8 = 1;
const OFF: u8 = 2;
const CROSSING: u8 = 3;
const CURVE: u8 = 4;
const STOPPED_LEAD: u8 = 5;
const READY: u8 = 6;

fn fresh(sm: &State, key: &str, now: f64, limit: f64) -> bool {
    sm.topic(key).is_ok_and(|t| {
        t.seen
            && t.valid
            && t.alive
            && (0. ..limit).contains(&(now - t.log_mono_time as f64 * 1e-9))
    })
}
macro_rules! read {
    ($sm:expr,$key:literal,$variant:ident) => {
        match $sm.topic($key)?.event()?.which()? {
            event::Which::$variant(v) => v?,
            _ => return Err(Error::Event($key)),
        }
    };
}

fn yaw(sm: &State, now: f64) -> Option<f64> {
    if !fresh(sm, "livePose", now, 0.15) {
        return None;
    }
    let event::Which::LivePose(p) = sm.topic("livePose").ok()?.event().ok()?.which().ok()? else {
        return None;
    };
    let pose = p.ok()?;
    let rate = pose.get_angular_velocity_device().ok()?;
    let value = f64::from(rate.get_z()).to_degrees();
    (pose.get_inputs_o_k()
        && pose.get_sensors_o_k()
        && pose.get_posenet_o_k()
        && rate.get_valid()
        && value.is_finite())
    .then_some(value)
}

#[derive(Default)]
struct Travel {
    start: f64,
    last: f64,
    distance: f64,
    straight: Option<f64>,
    turning: bool,
}
impl Travel {
    fn new(now: f64) -> Self {
        Self {
            start: now,
            last: now,
            ..Default::default()
        }
    }
    fn advance(&mut self, now: f64, v: f64) -> f64 {
        self.distance += v * (now - self.last);
        self.last = now;
        now - self.start
    }
    fn finished(&mut self, now: f64, straight: bool) -> bool {
        if !straight {
            self.straight = None;
            return false;
        }
        now - *self.straight.get_or_insert(now) >= 0.5
    }
    fn continuing(
        &mut self,
        kind: i32,
        cs: car_state::Reader,
        sm: &State,
        now: f64,
    ) -> Result<bool, Error> {
        let v = f64::from(cs.get_v_ego());
        let elapsed = self.advance(now, v);
        if elapsed >= 8. || self.distance >= 65. || cs.get_standstill() || v < 0.3 {
            return Ok(false);
        }
        if matches!(kind, 3 | 4) {
            if !fresh(sm, "modelV2", now, 0.15) {
                return Ok(false);
            }
            let meta = read!(sm, "modelV2", ModelV2).get_meta()?;
            return Ok(meta.get_lane_change_direction()? as i32 == kind - 2
                && matches!(meta.get_lane_change_state()? as u16, 2 | 3));
        }
        let Some(rate) = yaw(sm, now) else {
            return Ok(false);
        };
        let sign = if kind == 1 { 1. } else { -1. };
        let y = -sign * rate;
        let angle = sign * f64::from(cs.get_steering_angle_deg());
        if !angle.is_finite() || y < -5. || angle < -20. {
            return Ok(false);
        }
        self.turning |= y >= 5. && angle >= 15.;
        Ok(if self.turning {
            !self.finished(now, y.abs() <= 3. && angle.abs() <= 12.)
        } else {
            elapsed < 1.5 && self.distance < 12.
        })
    }
}

#[derive(Default)]
struct Section {
    source: i32,
    nearest: Option<f64>,
    exit: Option<Travel>,
    since: f64,
    active: bool,
}
impl Section {
    fn guidance(
        &mut self,
        cs: car_state::Reader,
        sm: &State,
        now: f64,
    ) -> Result<Option<i32>, Error> {
        if !fresh(sm, "carrotMan", now, 0.3) {
            return Ok(None);
        }
        let nav = read!(sm, "carrotMan", CarrotMan);
        if !nav.get_external_route_active() && !nav.get_vehicle_navi_atc_active() {
            return Ok(None);
        }
        let kind = nav.get_x_turn_info();
        let dist = f64::from(nav.get_x_dist_to_turn());
        let atc = nav.get_atc_type()?.to_str()?;
        let previous = self.nearest.filter(|_| self.active && self.source == kind);
        let limit = (f64::from(cs.get_v_ego()) * 6.)
            .clamp(35., 120.)
            .max(previous.unwrap_or_default() + 10.);
        let same_exit = self.exit.is_some() && self.source == kind && dist <= 15.;
        if !same_exit
            && matches!(kind, 1..=4)
            && dist > 0.
            && dist <= limit
            && matches!(
                atc,
                "none"
                    | "turn left"
                    | "turn right"
                    | "fork left"
                    | "fork right"
                    | "atc left"
                    | "atc right"
            )
        {
            self.nearest = Some(previous.unwrap_or(dist).min(dist));
            self.exit = None;
            return Ok(Some(kind));
        }
        if self.active
            && self.nearest.is_some_and(|d| {
                d <= 15.
                    && (self.exit.is_some() || dist <= 0. || kind != self.source || dist > d + 10.)
            })
            && !atc.contains("canceled")
            && self
                .exit
                .get_or_insert_with(|| Travel::new(now))
                .continuing(self.source, cs, sm, now)?
        {
            return Ok(Some(self.source));
        }
        Ok(None)
    }
    fn select(&mut self, source: Option<i32>, now: f64, extra: u8) -> u8 {
        let Some(source) = source else {
            *self = Self::default();
            return extra;
        };
        if self.source != source {
            self.source = source;
            self.since = now;
        }
        self.active |= now - self.since >= 0.2;
        if self.active {
            SECTION
        } else {
            READY
        }
    }
}

fn braking(t: &[f64], x: &[f64], speed: f64) -> bool {
    if t.len() != x.len()
        || t.len() < 3
        || t[0] != 0.
        || t[t.len() - 1] < 5.
        || !t.iter().chain(x).all(|v| v.is_finite())
        || t.windows(2).any(|w| w[0] >= w[1])
        || (x[0] - speed).abs() >= 5. / 3.6
    {
        return false;
    }
    let loss = |s| {
        let i = t.partition_point(|v| *v < s);
        x[0] - (x[i - 1] + (s - t[i - 1]) / (t[i] - t[i - 1]) * (x[i] - x[i - 1]))
    };
    loss(3.) >= 4. / 3.6 && loss(5.) >= 8. / 3.6
}

#[derive(Default)]
struct Approach {
    last: Option<u64>,
    forecast: Option<u64>,
    key: Option<(u8, i32)>,
    since: u64,
}
impl Approach {
    fn update(
        &mut self,
        sm: &State,
        now: f64,
        v: f64,
        curves: bool,
        p: longitudinal_plan::Reader,
        m: model_data_v2::Reader,
    ) -> Result<u8, Error> {
        let frame = sm.topic("modelV2")?.log_mono_time;
        if self.last != Some(frame) {
            if !self
                .last
                .is_some_and(|t| frame > t && frame - t < 150_000_000)
            {
                *self = Self::default();
            }
            self.last = Some(frame);
            let vel = m.get_velocity()?;
            let t: Vec<_> = vel.get_t()?.iter().map(f64::from).collect();
            let x: Vec<_> = vel.get_x()?.iter().map(f64::from).collect();
            if braking(&t, &x, v) {
                self.forecast.get_or_insert(frame);
            } else {
                self.forecast = None;
            }
        }
        let mut key = None;
        if self.forecast.is_some()
            && (25. ..82.).contains(&(v * 3.6))
            && !p.get_should_stop()
            && p.get_signal_assist_action() == 0
            && !red(p)
        {
            let lead = read!(sm, "radarState", RadarState).get_lead_one()?;
            if lead.get_status() {
                let rel = f64::from(lead.get_v_rel());
                if lead.get_radar()
                    && lead.get_radar_track_id() >= 0
                    && lead.get_d_rel() > 4.
                    && lead.get_d_rel() <= 80.
                    && lead.get_v_lead().abs() < 2.
                    && -v - 3. < rel
                    && rel < -2.
                    && (v + rel - f64::from(lead.get_v_lead())).abs() < 3.
                {
                    key = Some((STOPPED_LEAD, lead.get_radar_track_id()));
                }
            } else if curves && !p.get_has_lead() && fresh(sm, "carrotMan", now, 0.3) {
                let limit = f64::from(read!(sm, "carrotMan", CarrotMan).get_v_turn_speed());
                if limit != 0. && limit.abs() <= v * 3.6 + 5. {
                    key = Some((CURVE, i32::from(limit > 0.)));
                }
            }
        }
        if key != self.key {
            self.key = key;
            self.since = frame;
        }
        Ok(key
            .filter(|_| {
                frame - self.since >= 250_000_000
                    && self.forecast.is_some_and(|t| frame - t >= 500_000_000)
            })
            .map_or(READY, |k| k.0))
    }
}
fn red(p: longitudinal_plan::Reader) -> bool {
    p.get_traffic_state() == 1
        || p.get_signal_assist_action() == 1
        || matches!(p.get_signal_observation_color(), 1 | 3)
}

#[derive(Default)]
struct Crossing {
    red: Option<f64>,
    green: Option<f64>,
    travel: Option<Travel>,
}
impl Crossing {
    fn update(
        &mut self,
        cs: car_state::Reader,
        sm: &State,
        now: f64,
        p: longitudinal_plan::Reader,
        lateral: bool,
    ) -> Result<u8, Error> {
        if p.get_signal_detection_suspended()
            || p.get_has_lead()
            || read!(sm, "radarState", RadarState)
                .get_lead_one()?
                .get_status()
        {
            *self = Self::default();
            return Ok(READY);
        }
        let v = f64::from(cs.get_v_ego());
        let stopped = cs.get_standstill();
        if red(p) {
            self.green = None;
            self.travel = None;
            if stopped
                && v.abs() < 0.1
                && p.get_traffic_state() == 1
                && p.get_x_state() == 5
                && p.get_signal_observation_color() == 1
                && p.get_signal_assist_action() == 1
            {
                self.red = Some(now);
            } else if !stopped || p.get_signal_observation_color() == 3 {
                self.red = None;
            }
            return Ok(READY);
        }
        if self.green.is_none() {
            if !self.red.is_some_and(|t| now - t <= 3.)
                || p.get_signal_assist_action() != 3
                || p.get_traffic_state() != 2
                || p.get_signal_observation_color() != 2
                || v >= 5. / 3.6
            {
                return Ok(READY);
            }
            self.red = None;
            self.green = Some(now);
        }
        if self.travel.is_none() {
            if self.green.is_some_and(|t| now - t > 4.)
                || p.get_signal_assist_action() == 2
                || (stopped && p.get_signal_assist_action() != 3)
            {
                *self = Self::default();
                return Ok(READY);
            }
            if stopped || v < 5. / 3.6 || p.get_should_stop() {
                return Ok(READY);
            }
            self.travel = Some(Travel::new(now));
        }
        let travel = self.travel.as_mut().expect("started crossing");
        let elapsed = travel.advance(now, v);
        let y = yaw(sm, now).unwrap_or(f64::INFINITY).abs();
        let angle = cs.get_steering_angle_deg().abs();
        if stopped
            || v < 0.3
            || p.get_should_stop()
            || !lateral
            || y > 8.
            || !angle.is_finite()
            || angle > 25.
            || elapsed >= 9.
            || travel.distance >= 65.
            || travel.finished(now, travel.distance >= 35. && y <= 3. && angle <= 12.)
        {
            *self = Self::default();
            return Ok(READY);
        }
        Ok(if elapsed >= 0.2 { CROSSING } else { READY })
    }
}

#[derive(Default)]
pub(super) struct Auto {
    enabled: bool,
    last: Option<f64>,
    section: Section,
    crossing: Crossing,
    approach: Approach,
}
impl Auto {
    pub fn toggle(&mut self) {
        *self = Self {
            enabled: !self.enabled,
            ..Default::default()
        };
    }
    fn reset(&mut self) {
        *self = Self {
            enabled: self.enabled,
            ..Default::default()
        };
    }
    pub fn state(
        &mut self,
        cs: car_state::Reader,
        sm: &State,
        now: f64,
        curves: bool,
        blocked: bool,
    ) -> u8 {
        if !self.enabled {
            return OFF;
        }
        if self.last.is_some_and(|t| !(0. ..0.15).contains(&(now - t))) {
            self.reset();
        }
        self.last = Some(now);
        // The selector is optional. Loss of a subscription must also retire
        // an active section and must not take the cruise controller down.
        if !blocked {
            if let Ok(Some(value)) = self.update(cs, sm, now, curves) {
                return value;
            }
        }
        self.reset();
        READY
    }
    fn update(
        &mut self,
        cs: car_state::Reader,
        sm: &State,
        now: f64,
        curves: bool,
    ) -> Result<Option<u8>, Error> {
        let v = f64::from(cs.get_v_ego());
        let cc = read!(sm, "carControl", CarControl);
        if !cs.get_can_valid()
            || cs.get_gear_shifter()? != car_state::GearShifter::Drive
            || !v.is_finite()
            || (v < 0. && !(cs.get_standstill() && v >= -0.002 && cs.get_v_ego_raw() == 0.))
            || cs.get_gas_pressed()
            || cs.get_brake_pressed()
            || cs.get_brake_hold_active()
            || cs.get_parking_brake()
            || cs.get_steering_pressed()
            || !cc.get_enabled()
            || !cc.get_long_active()
            || !fresh(sm, "carControl", now, 0.15)
            || !fresh(sm, "longitudinalPlan", now, 0.15)
            || cs
                .get_button_events()?
                .iter()
                .any(|b| b.get_type() == Ok(car_state::button_event::Type::Cancel))
        {
            return Ok(None);
        }
        let p = read!(sm, "longitudinalPlan", LongitudinalPlan);
        let mut source = self.section.guidance(cs, sm, now)?;
        if source.is_none() && p.get_traffic_state() == 1 && matches!(p.get_x_state(), 3 | 5) {
            source = Some(-1);
            self.section.nearest = None;
            self.section.exit = None;
        }
        let mut extra = READY;
        if source.is_some_and(|v| v != -1)
            || p.get_fcw()
            || cs.get_left_blinker()
            || cs.get_right_blinker()
            || !fresh(sm, "modelV2", now, 0.15)
            || !fresh(sm, "radarState", now, 0.15)
            || read!(sm, "modelV2", ModelV2)
                .get_meta()?
                .get_lane_change_state()? as u16
                != 0
        {
            self.crossing = Default::default();
            self.approach = Default::default();
        } else {
            extra = self.crossing.update(cs, sm, now, p, cc.get_lat_active())?;
            if self.crossing.green.is_none() {
                extra =
                    self.approach
                        .update(sm, now, v, curves, p, read!(sm, "modelV2", ModelV2))?;
            } else {
                self.approach = Default::default();
            }
        }
        Ok(Some(self.section.select(source, now, extra)))
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn sustained_section_and_immediate_exit() {
        let mut a = Auto::default();
        assert!(!a.enabled);
        a.toggle();
        assert!(a.enabled);
        assert_eq!(a.section.select(Some(1), 1., READY), READY);
        assert_eq!(a.section.select(Some(1), 1.21, READY), SECTION);
        assert_eq!(a.section.select(None, 1.22, READY), READY);
        a.toggle();
        assert!(!a.enabled && !a.section.active);
    }
    #[test]
    fn braking_requires_consistent_finite_speed_at_both_horizons() {
        let t = [0., 2., 4., 5.];
        assert!(braking(&t, &[12., 12., 9., 8.], 12.));
        assert!(!braking(&t, &[12., 12., 9., 11.], 12.));
        assert!(!braking(&t, &[12., 12., 9., 8.], 14.));
        assert!(!braking(&t, &[12., f64::NAN, 9., 8.], 12.));
    }
}
