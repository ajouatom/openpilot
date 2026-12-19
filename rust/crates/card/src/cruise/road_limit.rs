//! Separate permanent SET changes from short-lived Hyundai navigation limits.
//! speedLimit can already refer to a camera two kilometres away. Only use
//! the fresh map link and the independent cluster sign for stock SET.
const CONFIRM_S: f64 = 2.0;
const MAX_GAP_S: f64 = 0.35;

#[derive(Default)]
pub(super) struct RoadLimits {
    pub(super) seen_link: bool,
    last_sample: Option<f64>,
    pending: Option<(f64, f64)>,
    confirmed: Option<f64>,
    temporary: f64,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Sample {
    pub now: f64,
    pub class: u8,
    pub link: f64,
    pub sign: f64,
    pub event: bool,
    pub valid: bool,
}

fn usable(kph: f64) -> bool {
    (1.0..=250.0).contains(&kph)
}

/// Same downward adjustment for an actual limit change and for a
/// provisional approach. Only the former is ever committed to SET.
pub(super) fn downward(set: f64, limit: f64, fraction: f64) -> f64 {
    limit * fraction + set * (1. - fraction)
}

impl RoadLimits {
    pub(super) fn has_baseline(&self) -> bool {
        self.confirmed.is_some()
    }

    pub(super) fn reset_source(&mut self) {
        self.pending = None;
        self.confirmed = None;
        self.temporary = 0.;
        self.last_sample = None;
    }

    /// Return a confirmed road speed, or zero to leave SET alone. A sign
    /// seen on a ramp must never become the baseline on rejoining the road.
    pub(super) fn update(&mut self, s: Sample) -> f64 {
        self.temporary = 0.;
        self.seen_link |= s.class != 255;
        if !s.valid || !s.now.is_finite() || !matches!(s.class, 0..=3 | 5) {
            self.pending = None;
            self.last_sample = None;
            return 0.;
        }
        if !self
            .last_sample
            .is_some_and(|t| (0.0..=MAX_GAP_S).contains(&(s.now - t)))
        {
            self.pending = None;
        }
        self.last_sample = Some(s.now);

        // IC and JC links are temporary even when the cluster agrees for
        // tens of seconds. Never store a speed to accelerate back to.
        if matches!(s.class, 2 | 3) {
            self.pending = None;
            if usable(s.link) {
                self.temporary = s.link;
            }
            return 0.;
        }
        let sign = usable(s.sign);
        let road = if usable(s.link) {
            if sign && (s.sign - s.link).abs() > 1. {
                self.pending = None;
                return 0.;
            }
            s.link
        } else if sign && !s.event {
            s.sign
        } else {
            self.pending = None;
            return 0.;
        };

        if self.confirmed == Some(road) {
            self.pending = None;
            return road;
        }
        // A brief mainline limit can precede the corresponding JC class
        // (1.17 s in the observed 100 -> 50 -> JC sequence).
        match self.pending {
            Some((value, since)) if value == road => {
                if s.now - since >= CONFIRM_S {
                    self.confirmed = Some(road);
                    self.pending = None;
                    return road;
                }
            }
            _ => self.pending = Some((road, s.now)),
        }
        if self.confirmed.is_some_and(|last| road < last) {
            self.temporary = road;
        }
        0.
    }

    /// Re-evaluate against the current driver selection, not the SET at entry.
    /// CarrotMan arbitrates this with curves, cameras and other navigation caps.
    pub(super) fn target(&self, set: f64, fraction: f64) -> f64 {
        if usable(self.temporary) && self.temporary < set && usable(set) && fraction > 0. {
            downward(set, self.temporary, fraction.min(1.))
        } else {
            0.
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cruise::{number::Number, pedals::tests::cruise};

    fn road(now: f64, class: u8, kph: f64) -> Sample {
        Sample {
            now,
            class,
            link: kph,
            sign: kph,
            event: false,
            valid: true,
        }
    }

    #[test]
    fn a_brief_mainline_drop_then_a_long_junction_never_owns_set() {
        let mut limits = RoadLimits::default();
        for i in 0..=20 {
            limits.update(road(f64::from(i) / 10., 1, 100.));
        }
        for i in 21..=32 {
            assert_eq!(limits.update(road(f64::from(i) / 10., 1, 50.)), 0.);
            assert!((limits.target(79., 0.39) - 67.69).abs() < 1e-6);
        }
        for i in 33..=750 {
            assert_eq!(limits.update(road(f64::from(i) / 10., 3, 40.)), 0.);
            assert!((limits.target(72., 0.39) - 59.52).abs() < 1e-6);
            assert_eq!(limits.target(38., 0.39), 0.);
            assert_eq!(limits.target(72., 0.), 0.);
        }
        assert_eq!(limits.update(road(75.1, 1, 100.)), 100.);
        assert_eq!(limits.target(72., 0.39), 0.);
    }

    #[test]
    fn missing_samples_conflicts_and_camera_only_signs_do_not_confirm() {
        let mut limits = RoadLimits::default();
        for i in 0..=42 {
            let now = f64::from(i) / 10.;
            let mut input = road(now, 1, 80.);
            if i == 11 {
                input.sign = 100.;
            } else if i == 22 {
                input.valid = false;
            } else if i == 33 {
                input.class = 255;
            }
            assert_eq!(limits.update(input), 0.);
        }
        for i in 43..85 {
            let input = Sample {
                link: 0.,
                event: true,
                ..road(f64::from(i) / 10., 1, 40.)
            };
            assert_eq!(limits.update(input), 0.);
        }
        assert_eq!(limits.update(road(10., 2, 40.)), 0.);
        assert_eq!(limits.target(115., 0.39), 85.75);
        assert_eq!(limits.update(road(10.1, 255, 40.)), 0.);
        assert_eq!(limits.target(115., 0.39), 0.);
        assert_eq!(limits.update(road(20., 1, 80.)), 0.);
        assert_eq!(limits.update(road(23., 1, 80.)), 0.);
    }

    #[test]
    fn no_retroactive_adjustment_after_manual_control_or_a_source_change() {
        use openpilot_cereal::car_capnp::car_state;
        let mut c = cruise();
        c.s.auto_road_speed_adjust = 0.39;
        let mut buf = capnp::message::Builder::new_default();
        let mut cs = buf.init_root::<car_state::Builder<'_>>();
        cs.set_can_valid(true);
        cs.set_vehicle_navi_link_class(1);
        for tick in 0..=100 {
            let limit = match tick {
                0..=24 => 100.,
                25..=49 => 80.,
                _ => 60.,
            };
            cs.set_vehicle_navi_link_speed(limit);
            cs.set_cluster_speed_limit(limit);
            cs.set_gas_pressed((50..=75).contains(&tick));
            let engaged = !(25..=48).contains(&tick);
            c.update_set_limit(cs.reborrow_as_reader(), f64::from(tick) / 10., engaged);
            assert_eq!(c.auto_speed_up(Number::int(95.)).value, 95.);
        }
        c.s.road_limit_live = true;
        c.s.n_road_limit_speed = 70.;
        c.update_set_limit(cs.reborrow_as_reader(), 10.1, true);
        assert_eq!(c.live_road_limit(cs.reborrow_as_reader()), 70.);
        assert_eq!(c.s.stock_limits.target(100., 0.39), 0.);
    }

    #[test]
    fn camera_stays_out_of_set_and_confirmed_reduction_happens_once() {
        use openpilot_cereal::car_capnp::car_state;
        let mut c = cruise();
        c.s.auto_road_speed_adjust = 0.39;
        let mut buf = capnp::message::Builder::new_default();
        let mut cs = buf.init_root::<car_state::Builder<'_>>();
        cs.set_can_valid(true);
        cs.set_vehicle_navi_link_class(1);
        cs.set_speed_limit(40.);
        cs.set_speed_limit_distance(1995.);
        cs.set_vehicle_navi_active(true);
        let mut set = Number::float(110.);
        for tick in 0..=70 {
            let actual = if tick < 30 { 100. } else { 80. };
            cs.set_vehicle_navi_link_speed(actual);
            cs.set_cluster_speed_limit(actual);
            c.s.n_road_limit_speed = 40.; // merged speedLimit from the camera
            c.update_set_limit(cs.reborrow_as_reader(), f64::from(tick) * 0.1, true);
            set = c.auto_speed_up(set);
            let expected = if tick < 50 { 110. } else { 98.3 };
            assert!((set.value - expected).abs() < 1e-6, "{tick}");
        }
        assert_eq!(c.live_road_limit(cs.reborrow_as_reader()), 80.);
        cs.set_vehicle_navi_link_class(3);
        c.s.cluster_limit_kph = 40.;
        c.update_set_limit(cs.reborrow_as_reader(), 7.1, true);
        assert_eq!(c.live_road_limit(cs.reborrow_as_reader()), 0.);
        assert_eq!(c.auto_speed_up(set).value, set.value);
        // No saved speed is restored if the driver changed SET in the fork.
        cs.set_vehicle_navi_link_class(1);
        c.update_set_limit(cs.reborrow_as_reader(), 7.2, true);
        assert_eq!(c.auto_speed_up(Number::int(75.)).value, 75.);
    }
}
