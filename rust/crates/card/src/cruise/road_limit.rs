//! Separate permanent SET changes from short-lived Hyundai navigation limits.
//! speedLimit can already refer to a camera two kilometres away. Only use
//! the fresh map link and the independent cluster sign for stock SET.
const CONFIRM_S: f64 = 2.0;
/// The last 9-37 m of a motorway already carry the limit of the JC ahead. In
/// slow traffic they take longer than `CONFIRM_S`. Real limits last 120 m or more.
const CONFIRM_M: f64 = 50.;
const MAX_GAP_S: f64 = 0.35;

/// Time and metres driven, to tell a road from a short link.
type Mark = (f64, f64);

#[derive(Default)]
pub(super) struct RoadLimits {
    pub(super) seen_link: bool,
    last_sample: Option<f64>,
    metres: f64,
    /// Motorway (1), IC/JC or rest area (2), any other (0); where it began.
    road: (u8, Mark),
    pending: Option<(f64, Mark)>,
    pub(super) confirmed: Option<f64>,
    temporary: f64,
    /// Limit of the IC/JC the car is on, or has just left.
    pub(super) ramp: Option<f64>,
    /// SET- there picked the driver's own speed: not capped, not lowered.
    own_speed: bool,
    /// The ramp's limit, once another road has lasted: SET starts there.
    pub(super) exited_ramp: Option<f64>,
    /// Last limit of the navigation app or KISA, and the first sign of the
    /// car that stood in for it during an alert.
    pub(super) app: Option<(f64, f64)>,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Sample {
    pub now: f64,
    pub speed: f64,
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

/// What a lower `limit` makes of SET, or zero to leave SET alone.
pub(super) fn target(set: f64, limit: f64, fraction: f64) -> f64 {
    if usable(limit) && limit < set && usable(set) && fraction > 0. {
        downward(set, limit, fraction.min(1.))
    } else {
        0.
    }
}

impl RoadLimits {
    pub(super) fn has_baseline(&self) -> bool {
        self.confirmed.is_some()
    }

    /// Of the ramp, the road or the navigation app; infinite before any.
    pub(super) fn last_limit(&self) -> f64 {
        let app = self.app.map(|(limit, _)| limit);
        let last = self.ramp.or(self.confirmed).or(app);
        last.unwrap_or(f64::INFINITY)
    }

    pub(super) fn reset_source(&mut self) {
        self.pending = None;
        self.confirmed = None;
        self.temporary = 0.;
        self.last_sample = None;
    }

    fn lasted(&self, s: Sample, (since, from): Mark) -> bool {
        s.now - since >= CONFIRM_S && (s.class != 1 || self.metres - from >= CONFIRM_M)
    }

    /// A motorway lifts the ramp's cap at once. Any other road keeps it, and
    /// SET takes it over after `CONFIRM_S`: an exit can lead to a road that
    /// shows no sign for minutes, where the motorway SET would come back.
    fn track_ramp(&mut self, s: Sample) {
        let road = match s.class {
            1 => 1,
            2..=4 => 2,
            _ => 0,
        };
        if road != self.road.0 {
            self.road = (road, (s.now, self.metres));
        }
        if matches!(s.class, 2 | 3) {
            if usable(s.link) {
                self.ramp = Some(s.link);
            } else if usable(s.sign) {
                // A camera event hides the map limit. The sign can be the
                // motorway's for a moment longer, so it only lowers the last.
                self.ramp = Some(self.ramp.map_or(s.sign, |last| last.min(s.sign)));
            }
        } else if road != 2 && self.lasted(s, self.road.1) {
            let limit = self.ramp.take().filter(|_| road == 0 && !self.own_speed);
            self.own_speed = false;
            if limit.is_some() {
                self.exited_ramp = limit;
                // Signs now compare with the ramp, not with the motorway.
                self.confirmed = limit;
            }
        }
        let capped = road != 1 && !self.own_speed;
        self.temporary = self.ramp.filter(|_| capped).unwrap_or(f64::INFINITY);
    }

    /// SET- picks the driver's own speed. Returns the ramp's limit for the
    /// speeds that RES+ brings back, unless the road may still lead on at the
    /// old SET (motorway, rest area).
    pub(super) fn pick_speed(&mut self, class: u8) -> Option<f64> {
        self.own_speed = self.ramp.is_some() || matches!(class, 2 | 3);
        let limit = self.ramp.filter(|_| !matches!(class, 1 | 4))?;
        self.confirmed = Some(limit);
        Some(limit)
    }

    /// Return a confirmed road speed, or zero to leave SET alone. A sign seen
    /// on a ramp must never become the baseline of the motorway behind it.
    pub(super) fn update(&mut self, s: Sample) -> f64 {
        self.seen_link |= s.class != 255;
        self.track_ramp(s);
        if !s.valid || !s.now.is_finite() || !matches!(s.class, 0..=3 | 5) {
            self.pending = None;
            self.last_sample = None;
            return 0.;
        }
        match self.last_sample.map(|last| s.now - last) {
            Some(gap) if (0.0..=MAX_GAP_S).contains(&gap) => self.metres += s.speed * gap,
            _ => self.pending = None,
        }
        self.last_sample = Some(s.now);

        // IC and JC links are temporary even when the cluster agrees for
        // tens of seconds. Never store a speed to accelerate back to.
        if matches!(s.class, 2 | 3) {
            self.pending = None;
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
            Some((value, mark)) if value == road => {
                if self.lasted(s, mark) {
                    self.confirmed = Some(road);
                    self.pending = None;
                    return road;
                }
            }
            _ => self.pending = Some((road, (s.now, self.metres))),
        }
        if self.confirmed.is_some_and(|last| road < last) {
            self.temporary = self.temporary.min(road);
        }
        0.
    }

    /// Re-evaluate against the current driver selection, not the SET at entry.
    /// CarrotMan arbitrates this with curves, cameras and other navigation caps.
    pub(super) fn target(&self, set: f64, fraction: f64) -> f64 {
        target(set, self.temporary, fraction)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cruise::{number::Number, pedals::tests::cruise, CruiseCarrot};
    use openpilot_cereal::{
        car_capnp::car_state::{self, button_event::Type as Button},
        log_capnp::event,
    };
    use openpilot_messaging::state::State;

    fn road(now: f64, class: u8, kph: f64) -> Sample {
        Sample {
            now,
            speed: 30.,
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
        assert_eq!(limits.target(115., 0.39), 85.75);
        assert_eq!(limits.update(road(20., 1, 80.)), 0.);
        assert_eq!(limits.update(road(23., 1, 80.)), 0.);
    }

    #[test]
    fn no_retroactive_adjustment_after_manual_control_or_a_source_change() {
        let mut c = cruise();
        c.s.auto_road_speed_adjust = 0.39;
        let mut buf = capnp::message::Builder::new_default();
        let mut cs = buf.init_root::<car_state::Builder<'_>>();
        cs.set_can_valid(true);
        cs.set_v_ego(30.);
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
        let mut c = cruise();
        c.s.auto_road_speed_adjust = 0.39;
        let mut buf = capnp::message::Builder::new_default();
        let mut cs = buf.init_root::<car_state::Builder<'_>>();
        cs.set_can_valid(true);
        cs.set_v_ego(30.);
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
        assert_eq!(c.live_road_limit(cs.reborrow_as_reader()), 80.);
        assert_eq!(c.auto_speed_up(set).value, set.value);
        // No saved speed is restored if the driver changed SET in the fork.
        cs.set_vehicle_navi_link_class(1);
        c.update_set_limit(cs.reborrow_as_reader(), 7.2, true);
        assert_eq!(c.auto_speed_up(Number::int(75.)).value, 75.);
    }

    /// The whole card path at 100 Hz (`update_at` and `project`), as in a drive.
    struct Drive {
        c: CruiseCarrot,
        sm: State,
        now: f64,
        enabled: bool,
        /// carrotMan's road limit and source: 1, 2 a live app, 3 its alerts.
        app: (i32, i32),
        _params: tempfile::TempDir,
    }
    /// What the car reports: road class, map limit, cluster sign.
    type Road = (u8, f32, f32);

    impl Drive {
        fn new(set: f64, settings: &[(&str, &str)]) -> Self {
            let root = tempfile::tempdir().unwrap();
            let params = openpilot_params::Params::open(root.path(), "d").unwrap();
            for (key, value) in [
                ("AutoRoadSpeedAdjust", "39"),
                ("AutoRoadSpeedLimitOffset", "-1"),
                ("AutoRoadSpeedOnEngage", "1"),
                ("CruiseSpeedUnit", "10"),
                ("CruiseSpeedUnitBasic", "1"),
                ("CruiseButtonLongDelay", "40"),
            ]
            .iter()
            .chain(settings)
            {
                params.put(key, value.as_bytes()).unwrap();
            }
            let mut drive = Self {
                c: CruiseCarrot { params, ..cruise() },
                sm: State::new(&crate::core::SERVICES, Default::default()).unwrap(),
                now: 10.,
                enabled: true,
                app: (0, 0),
                _params: root,
            };
            drive.run(3., (1, 100., 100.), |_| ());
            drive.c.s.v_cruise_kph = Number::float(set);
            drive.run(0.1, (1, 100., 100.), |_| ());
            drive
        }

        /// SET at the end, and the lowest and highest speed the car was allowed.
        fn run(
            &mut self,
            seconds: f64,
            road: Road,
            more: impl Fn(&mut car_state::Builder<'_>),
        ) -> [f64; 3] {
            let mut allowed = [f64::INFINITY, 0.];
            for _ in 0..(seconds * 100.).round() as usize {
                self.now += 0.01;
                let mut message = capnp::message::Builder::new_default();
                let mut cs = message.init_root::<car_state::Builder<'_>>();
                cs.set_can_valid(true);
                cs.set_gear_shifter(car_state::GearShifter::Drive);
                cs.reborrow().init_cruise_state().set_available(true);
                cs.set_v_ego(20.);
                cs.set_v_ego_cluster(20.);
                cs.set_vehicle_navi_link_class(road.0);
                cs.set_vehicle_navi_link_speed(road.1);
                cs.set_cluster_speed_limit(road.2);
                more(&mut cs);
                let mut control = capnp::message::Builder::new_default();
                let mut event = control.init_root::<event::Builder<'_>>();
                event.set_valid(true);
                let mut cc = event.init_car_control();
                cc.set_enabled(self.enabled);
                cc.set_long_active(self.enabled && !cs.reborrow_as_reader().get_gas_pressed());
                let mut navigation = capnp::message::Builder::new_default();
                let mut event = navigation.init_root::<event::Builder<'_>>();
                event.set_valid(true);
                let mut man = event.init_carrot_man();
                man.set_desired_speed(250);
                man.set_n_road_limit_speed(self.app.0);
                man.set_active_carrot(self.app.1);
                let messages =
                    [&control, &navigation].map(capnp::serialize::write_message_to_words);
                self.sm.update(self.now, &messages).unwrap();
                self.c
                    .update_at(cs.reborrow_as_reader(), &self.sm, true, self.now)
                    .unwrap();
                self.c.project(cs.reborrow()).unwrap();
                let cs = cs.into_reader();
                let set = f64::from(cs.get_v_cruise());
                let target = f64::from(cs.get_vehicle_navi_temporary_target());
                let speed = if target > 0. { target.min(set) } else { set };
                allowed = [allowed[0].min(speed), allowed[1].max(speed)];
            }
            [self.c.s.v_cruise_kph.value, allowed[0], allowed[1]].map(|v| (v * 100.).round() / 100.)
        }

        fn press(&mut self, button: Button, road: Road, kph: f32) {
            self.run(0.01, road, |cs| {
                cs.set_v_ego(kph / 3.6);
                cs.set_v_ego_cluster(kph / 3.6);
                press_and_release(cs, button);
            });
        }

        /// A press with the cruise off, which engages a few frames later.
        fn engage(&mut self, button: Button, road: Road, kph: f32) -> [f64; 3] {
            self.enabled = false;
            self.press(button, road, kph);
            self.run(0.05, road, |cs| {
                cs.set_v_ego(kph / 3.6);
                cs.set_v_ego_cluster(kph / 3.6);
            });
            self.enabled = true;
            self.run(0.5, road, |_| ())
        }
    }

    const MOTORWAY: Road = (1, 100., 100.);
    const RAMP: Road = (2, 40., 40.);
    const NO_SIGN: Road = (0, 0., 0.);

    fn press_and_release(cs: &mut car_state::Builder<'_>, button: Button) {
        let mut events = cs.reborrow().init_button_events(2);
        for (index, pressed) in [(0, true), (1, false)] {
            let mut event = events.reborrow().get(index);
            event.set_type(button);
            event.set_pressed(pressed);
        }
    }

    fn camera(cs: &mut car_state::Builder<'_>) {
        cs.set_vehicle_navi_active(true);
        cs.set_speed_limit_distance(300.);
    }

    #[test]
    fn a_road_without_a_sign_after_the_ramp_does_not_bring_the_motorway_set_back() {
        // An ordinary road, or a road message that dropped out.
        for class in [0, 5, 255] {
            let mut d = Drive::new(100., &[]);
            assert_eq!(d.run(5., RAMP, |_| ()), [100., 76.6, 76.6]);
            // Also while the gas is pressed: carrotMan then lets the car pass.
            assert_eq!(
                d.run(0.5, RAMP, |cs| cs.set_gas_pressed(true)),
                [100., 76.6, 76.6]
            );
            assert_eq!(d.run(1.5, (class, 0., 0.), |_| ()), [100., 76.6, 76.6]);
            // Two seconds off the ramp SET shows it.
            assert_eq!(d.run(1.5, (class, 0., 0.), |_| ()), [76.6; 3], "{class}");
            assert_eq!(d.run(5., (0, 0., 40.), |_| ()), [76.6; 3]);
            // A higher limit is the driver's call, a lower one still counts.
            assert_eq!(d.run(5., (0, 0., 80.), |_| ()), [76.6; 3]);
            assert_eq!(d.run(5., (0, 0., 30.), |_| ())[0], 58.43);
        }
        // A sign right behind the ramp may lower the cap, not lift it.
        for (sign, capped, set) in [(80., 76.6, 76.6), (30., 72.7, 58.43)] {
            let mut d = Drive::new(100., &[]);
            d.run(5., RAMP, |_| ());
            assert_eq!(d.run(1.9, (0, 0., sign), |_| ()), [100., capped, capped]);
            assert_eq!(d.run(5., (0, 0., sign), |_| ())[0], set);
        }
        // Nor does the ramp raise a lower SET.
        let mut d = Drive::new(50., &[]);
        d.run(5., (2, 60., 60.), |_| ());
        assert_eq!(d.run(3., NO_SIGN, |_| ()), [50.; 3]);
    }

    #[test]
    fn back_on_a_motorway_the_drivers_set_is_untouched() {
        let mut d = Drive::new(
            100.,
            &[
                ("AutoSpeedUptoRoadSpeedLimit", "100"),
                ("AutoRoadSpeedOnEngage", "0"),
            ],
        );
        d.run(5., (3, 50., 50.), |_| ());
        assert_eq!(d.run(1.5, NO_SIGN, |_| ()), [100., 80.5, 80.5]);
        assert_eq!(d.run(5., MOTORWAY, |_| ()), [100.; 3]);
        // A short link of another kind in slow traffic is no exit.
        let slow = |cs: &mut car_state::Builder<'_>| cs.set_v_ego(5.);
        d.run(5., (3, 50., 50.), |_| ());
        d.run(6., MOTORWAY, slow);
        d.run(0.2, (0, 0., 100.), slow);
        assert_eq!(d.run(20., MOTORWAY, slow), [100.; 3]);
        // The same after a rest area behind the junction.
        d.run(5., (3, 50., 50.), |_| ());
        assert_eq!(d.run(30., (4, 30., 30.), |_| ()), [100., 80.5, 80.5]);
        assert_eq!(d.run(5., MOTORWAY, |_| ()), [100.; 3]);
        // RES+ on the junction, or a SET- behind it that is refused.
        d.enabled = false;
        d.run(5., (3, 50., 50.), |_| ());
        d.engage(Button::AccelCruise, (3, 50., 50.), 50.);
        assert_eq!(d.run(5., MOTORWAY, |_| ())[0], 100.);
        for road in [(4, 0., 0.), MOTORWAY] {
            d.run(5., (3, 50., 50.), |_| ());
            d.enabled = false;
            d.press(Button::DecelCruise, road, 0.);
            assert_eq!(d.engage(Button::AccelCruise, MOTORWAY, 50.)[0], 100.);
            d.run(5., MOTORWAY, |_| ());
        }
    }

    /// City roads join a ramp over a link marked as motorway for 0.7-2.9 s.
    #[test]
    fn a_moment_of_motorway_between_ramp_and_city_road_changes_nothing() {
        for link in [30., 0.] {
            let mut d = Drive::new(100., &[]);
            d.run(5., (2, 30., 30.), |_| ());
            d.run(1., (1, link, 0.), |_| ());
            assert_eq!(d.run(20., NO_SIGN, |_| ()), [72.7; 3]);
        }
    }

    /// The motorway's last metres carry the next link's limit for seconds.
    #[test]
    fn a_queue_before_the_ramp_lowers_set_once_or_not_at_all() {
        let slow = |cs: &mut car_state::Builder<'_>| cs.set_v_ego(10.);
        let mut d = Drive::new(100., &[]);
        assert_eq!(d.run(3.5, (1, 50., 50.), slow), [100., 80.5, 80.5]);
        d.run(5., (3, 50., 50.), slow);
        assert_eq!(d.run(10., MOTORWAY, slow), [100.; 3]);
        d.run(3.5, (1, 40., 40.), slow);
        d.run(5., RAMP, slow);
        assert_eq!(d.run(5., NO_SIGN, slow), [76.6; 3]);
        // A lower limit that lasts is one.
        let mut d = Drive::new(100., &[]);
        assert_eq!(d.run(6., (1, 80., 80.), slow), [92.2; 3]);
    }

    #[test]
    fn a_camera_on_a_junction_does_not_lift_the_cap() {
        let mut d = Drive::new(100., &[]);
        assert_eq!(d.run(5., (3, 50., 50.), |_| ()), [100., 80.5, 80.5]);
        // The map limit turns into the camera's: MapSource 2, link 0.
        assert_eq!(d.run(1., (3, 0., 100.), camera), [100., 80.5, 80.5]);
        assert_eq!(d.run(18.6, (3, 0., 50.), camera), [100., 80.5, 80.5]);
        assert_eq!(d.run(5., (3, 60., 60.), |_| ()), [100., 84.4, 84.4]);
        // There from the first metre on: the sign, once it has changed.
        let mut d = Drive::new(100., &[]);
        d.run(0.2, (2, 0., 100.), camera);
        assert_eq!(d.run(3., (2, 0., 60.), camera), [100., 84.4, 84.4]);
        assert_eq!(d.run(5., NO_SIGN, |_| ()), [84.4; 3]);
        // The next motorway's sign does not lift a ramp of 30, also when link
        // and sign are both gone for a moment. RES+ keeps to the 30 as well.
        let mut d = Drive::new(100., &[]);
        d.run(5., (2, 30., 0.), |_| ());
        d.run(0.1, (2, 0., 0.), camera);
        assert_eq!(d.run(8., (2, 0., 70.), camera), [100., 72.7, 72.7]);
        assert_eq!(d.engage(Button::AccelCruise, (2, 0., 70.), 25.)[0], 30.);
    }

    #[test]
    fn a_stop_after_the_sign_went_blank_still_engages_at_its_limit() {
        let mut d = Drive::new(60., &[]);
        for class in [0, 5] {
            d.run(5., (class, 0., 60.), |_| ());
            d.run(1., (class, 0., 0.), |cs| cs.set_v_ego(0.));
            assert_eq!(d.engage(Button::AccelCruise, (class, 0., 0.), 0.)[0], 60.);
        }
        // At the light at the end of a ramp as well.
        d.run(1., (2, 40., 0.), |_| ());
        assert_eq!(d.engage(Button::AccelCruise, (2, 40., 0.), 0.)[0], 40.);
        // Behind a ramp or a motorway the last sign says nothing.
        for road in [RAMP, MOTORWAY] {
            d.run(5., road, |_| ());
            d.run(0.1, (0, 0., road.2), |_| ()); // the cluster is a little late
            d.run(1., NO_SIGN, |_| ());
            assert_eq!(d.engage(Button::AccelCruise, NO_SIGN, 0.)[0], 50.);
        }
        // A motorway's own one is known while a camera hides it, and a rest area
        // can still show it.
        d.run(5., MOTORWAY, |_| ());
        d.enabled = false;
        d.run(0.01, (1, 0., 100.), |cs| {
            camera(cs);
            press_and_release(cs, Button::AccelCruise);
        });
        assert_eq!(d.c.s.v_cruise_kph.value, 100.);
        assert_eq!(d.engage(Button::AccelCruise, (4, 0., 100.), 0.)[0], 30.);
    }

    #[test]
    fn a_speed_picked_on_the_ramp_is_the_drivers_own() {
        for road in [RAMP, NO_SIGN] {
            let mut d = Drive::new(100., &[]);
            d.run(5., RAMP, |_| ());
            assert_eq!(d.engage(Button::DecelCruise, road, 70.), [70.; 3]);
            assert_eq!(d.run(5., road, |_| ()), [70.; 3]);
            // Not below the ramp's 40, so SET stays.
            assert_eq!(d.run(5., (0, 0., 60.), |_| ()), [70.; 3]);
            // The next ramp counts again.
            assert_eq!(d.run(5., RAMP, |_| ()), [70., 58.3, 58.3]);
        }
        // A press that was refused leaves the ramp's target to RES+.
        let mut d = Drive::new(100., &[("AutoRoadSpeedOnEngage", "0")]);
        d.run(5., RAMP, |_| ());
        d.enabled = false;
        d.press(Button::DecelCruise, RAMP, 20.);
        d.run(5., NO_SIGN, |_| ());
        assert_eq!(d.engage(Button::AccelCruise, NO_SIGN, 20.), [76.6; 3]);
        // Pressed long before, it says nothing about the next ramp.
        let mut d = Drive::new(100., &[]);
        d.app = (100, 1);
        d.engage(Button::DecelCruise, MOTORWAY, 100.);
        assert_eq!(d.run(5., RAMP, |_| ()), [100., 76.6, 76.6]);
        // Button mode 2: SET- while engaged takes the current speed as well.
        let mut d = Drive::new(100., &[("CruiseButtonMode", "2")]);
        d.run(5., RAMP, |_| ());
        d.press(Button::DecelCruise, RAMP, 76.);
        assert_eq!(d.run(5., RAMP, |_| ()), [76.; 3]);
        assert_eq!(d.run(5., NO_SIGN, |_| ()), [76.; 3]);
        // A step down while engaged is no new engage: 99, then the ramp's target.
        let mut d = Drive::new(100., &[("CruiseButtonMode", "0")]);
        d.run(5., RAMP, |_| ());
        d.press(Button::DecelCruise, NO_SIGN, 70.);
        assert_eq!(d.run(5., NO_SIGN, |_| ()), [75.99; 3]);
    }

    #[test]
    fn braking_at_the_end_of_the_ramp_keeps_its_target_for_the_next_engage() {
        let mut d = Drive::new(100., &[("AutoRoadSpeedOnEngage", "0")]);
        d.run(5., RAMP, |_| ());
        d.enabled = false;
        // No cap with the cruise off: AutoCruiseControl would switch it on.
        assert_eq!(d.run(5., RAMP, |cs| cs.set_brake_pressed(true)), [100.; 3]);
        d.run(30., NO_SIGN, |_| ());
        assert_eq!(d.engage(Button::AccelCruise, NO_SIGN, 30.), [76.6; 3]);
        // The same after a ramp driven by hand.
        let mut d = Drive::new(100., &[("AutoRoadSpeedOnEngage", "0")]);
        d.enabled = false;
        for road in [MOTORWAY, RAMP, NO_SIGN] {
            d.run(5., road, |_| ());
        }
        assert_eq!(d.engage(Button::AccelCruise, NO_SIGN, 0.), [76.6; 3]);
    }

    #[test]
    fn a_paddle_stop_at_the_end_of_the_ramp_does_not_bring_100_back() {
        let mut d = Drive::new(100., &[]);
        d.run(5., RAMP, |_| ());
        d.c.s._paddle_resume_kph = 100.;
        d.c.s._v_cruise_kph_at_brake = Number::int(100.);
        d.c.s.v_cruise_kph = Number::int(30.);
        d.c.s.x_state = 3;
        d.run(3., NO_SIGN, |_| ());
        assert!((d.c.s._v_cruise_kph_at_brake.value - 76.6).abs() < 1e-9);
        assert_eq!(d.run(1., NO_SIGN, |cs| cs.set_v_ego(0.))[0], 76.6);
    }

    #[test]
    fn always_following_the_limit_covers_ramps_both_ways() {
        let follow = [
            ("AutoRoadSpeedAdjust", "-1"),
            ("AutoSpeedUptoRoadSpeedLimit", "100"),
            ("AutoNaviSpeedSafetyFactor", "105"),
        ];
        let mut d = Drive::new(105., &follow);
        assert_eq!(d.run(5., (3, 60., 60.), |_| ())[0], 63.);
        assert_eq!(d.run(5., RAMP, |_| ())[0], 42.);
        assert_eq!(d.run(5., NO_SIGN, |_| ())[0], 42.);
        assert_eq!(d.run(5., MOTORWAY, |_| ())[0], 105.);
        // After an alert SET follows the app again.
        for (source, sign, set) in [
            (1, 50., 52.5),
            (3, 50., 52.5),
            (3, 80., 84.),
            (1, 80., 52.5),
        ] {
            d.app = (50, source);
            assert_eq!(d.run(5., (0, 0., sign), |_| ())[0], set, "{source} {sign}");
        }
        // Without AutoSpeedUptoRoadSpeedLimit -1 does nothing.
        let mut d = Drive::new(100., &follow[..1]);
        assert_eq!(d.run(5., RAMP, |_| ()), [100.; 3]);
    }

    #[test]
    fn a_negative_model_speed_keeps_the_ramps_limit() {
        let mut d = Drive::new(
            100.,
            &[("AutoRoadSpeedAdjust", "0"), ("ApplyModelSpeed", "-100")],
        );
        d.c.s.model_v_kph = 130.;
        assert_eq!(d.run(3., MOTORWAY, |_| ())[0], 110.);
        assert_eq!(d.run(5., (3, 50., 50.), |_| ()), [55.; 3]);
        assert_eq!(d.run(30., NO_SIGN, |_| ()), [55.; 3]);
        for source in [1, 3] {
            d.app = (50, source);
            assert_eq!(d.run(5., NO_SIGN, |_| ()), [55.; 3]);
        }
        // SET- at the light of the next ramp: standing still lifts the pause.
        d.app = (0, 0);
        d.run(5., RAMP, |_| ());
        d.engage(Button::DecelCruise, RAMP, 0.);
        assert_eq!(d.run(1., RAMP, |cs| cs.set_v_ego(0.))[0], 44.);
    }

    /// AutoRoadSpeedOnEngage as the owner wants it: up (RES+) engages at the
    /// road's limit, or at what is usual on this kind of road when nobody
    /// knows it; down (SET-) engages at the current speed.
    #[test]
    fn up_engages_at_the_roads_speed_and_down_at_the_current_one() {
        for (road, app, set) in [
            (MOTORWAY, (0, 0), 100.),
            ((1, 0., 80.), (0, 0), 80.),
            ((0, 0., 30.), (0, 0), 30.),
            ((5, 0., 60.), (0, 0), 60.),
            (RAMP, (0, 0), 40.),
            ((3, 60., 60.), (0, 0), 60.),
            // An app knows the limit, or it does not and the car decides.
            (NO_SIGN, (80, 1), 80.),
            ((0, 0., 30.), (0, 1), 30.),
            (MOTORWAY, (0, 1), 100.),
            // Nobody knows it: the kind of road.
            (NO_SIGN, (0, 0), 50.),
            (NO_SIGN, (0, 1), 50.),
            ((5, 0., 0.), (0, 0), 50.),
            ((4, 0., 0.), (0, 0), 30.),
            ((3, 0., 0.), (0, 0), 50.),
            ((2, 0., 0.), (0, 0), 40.),
            ((1, 0., 0.), (0, 0), 100.),
            ((4, 50., 50.), (0, 0), 50.), // known by the map
            // Not even that: the speed last used.
            ((255, 0., 0.), (0, 0), 76.),
        ] {
            let mut d = Drive::new(76., &[]);
            (d.enabled, d.app) = (false, app);
            d.run(6., road, |_| ());
            for kph in [0., 35., 120.] {
                let [up, ..] = d.engage(Button::AccelCruise, road, kph);
                // Merging: a ramp's limit must not brake a faster car.
                let set = if matches!(road.0, 2 | 3) {
                    f64::from(kph).max(set)
                } else {
                    set
                };
                assert_eq!(up, set, "{road:?} {app:?} {kph}");
            }
            for kph in [0., 35., 120.] {
                let [down, ..] = d.engage(Button::DecelCruise, road, kph);
                assert_eq!(down, f64::from(kph).max(5.), "{road:?} {app:?} {kph}");
            }
        }
        // A new road counts at once, by the map while its sign is blank or late.
        for (before, road, set) in [
            (RAMP, MOTORWAY, 100.),
            (RAMP, (1, 100., 0.), 100.),
            ((3, 50., 50.), (1, 100., 50.), 100.),
            ((3, 50., 50.), (1, 80., 80.), 80.),
            (MOTORWAY, (1, 0., 80.), 80.), // a camera hides the map limit
        ] {
            let mut d = Drive::new(100., &[]);
            d.run(5., (0, 0., 50.), |_| ());
            d.run(5., before, |_| ());
            d.run(0.5, road, |_| ());
            let [result, ..] = d.engage(Button::AccelCruise, road, 80.);
            assert_eq!(result, set, "{before:?} {road:?}");
        }
        // A lever held down is no step from the old SET.
        for (button, option, set) in [
            (Button::AccelCruise, "1", 50.),
            (Button::DecelCruise, "1", 45.),
            (Button::AccelCruise, "0", 110.),
            (Button::DecelCruise, "0", 90.),
        ] {
            let mut d = Drive::new(100., &[("AutoRoadSpeedOnEngage", option)]);
            d.enabled = false;
            d.run(6., NO_SIGN, |_| ());
            for (seconds, pressed) in [(0.01, Some(true)), (0.5, None), (0.01, Some(false))] {
                d.run(seconds, NO_SIGN, |cs| {
                    cs.set_v_ego(12.5);
                    cs.set_v_ego_cluster(12.5);
                    if let Some(pressed) = pressed {
                        let mut event = cs.reborrow().init_button_events(1).get(0);
                        event.set_type(button);
                        event.set_pressed(pressed);
                    }
                });
            }
            d.enabled = true;
            let [result, ..] = d.run(0.5, NO_SIGN, |_| ());
            assert_eq!(result, set, "{button:?} {option}");
        }
        // The ramp caps that SET as always, and the motorway behind frees it.
        let mut d = Drive::new(100., &[]);
        d.run(5., RAMP, |_| ());
        assert_eq!(d.engage(Button::AccelCruise, RAMP, 90.), [90., 70.5, 70.5]);
        assert_eq!(d.run(5., MOTORWAY, |_| ()), [90.; 3]);
        // Just behind a ramp the new road counts, and the ramp lowers nothing.
        let mut d = Drive::new(100., &[]);
        d.run(5., RAMP, |_| ());
        d.run(0.5, NO_SIGN, |_| ());
        assert_eq!(d.engage(Button::AccelCruise, NO_SIGN, 20.), [50.; 3]);
        assert_eq!(d.run(5., NO_SIGN, |_| ()), [50.; 3]);
        // While engaged both stay steps.
        d.run(5., MOTORWAY, |_| ());
        for (button, set) in [(Button::DecelCruise, 49.), (Button::AccelCruise, 50.)] {
            d.press(button, MOTORWAY, 80.);
            assert_eq!(d.c.s.v_cruise_kph.value, set);
        }
    }

    /// Engaging with the foot still on the gas: AutoGasSyncSpeed pulled SET up
    /// to the car's speed 10 ms later.
    #[test]
    fn up_engages_at_the_roads_speed_with_the_gas_still_pressed() {
        let road = (0, 0., 50.);
        let gas = |cs: &mut car_state::Builder<'_>| cs.set_gas_pressed(true);
        let mut d = Drive::new(100., &[("AutoGasSyncSpeed", "1")]);
        d.enabled = false;
        d.run(6., road, gas);
        d.run(0.01, road, |cs| {
            gas(cs);
            press_and_release(cs, Button::AccelCruise);
        });
        d.enabled = true;
        assert_eq!(d.run(3., road, gas)[0], 50.);
        assert_eq!(d.run(1., road, |_| ())[0], 50.);
        // The next time the pedal takes SET along again.
        assert_eq!(d.run(1., road, gas)[0], 72.);
    }

    /// An app that knows no limit leaves the road to the car, and neither
    /// handing over nor coming back lowers SET.
    #[test]
    fn an_app_without_a_limit_leaves_set_to_the_cars_own_limits() {
        let mut d = Drive::new(100., &[]);
        for (app, road, set) in [
            (100, MOTORWAY, 100.),
            (0, MOTORWAY, 100.),
            (0, (1, 80., 80.), 92.2),
            (100, (1, 80., 80.), 92.2),
        ] {
            d.app = (app, 1);
            assert_eq!(d.run(5., road, |_| ())[0], set, "{app} {road:?}");
        }
        // Also when the sign says something else than the app.
        let mut d = Drive::new(70., &[]);
        for app in [60, 0, 60] {
            d.app = (app, 1);
            assert_eq!(d.run(5., (0, 0., 100.), |_| ())[0], 66.1, "{app}");
        }
    }

    /// joongyu01 test_model_speed_up_raises_only_to_a_live_limit (tester route
    /// 505, ApplyModelSpeed 110) on a car without a map link, SET 20.
    #[test]
    fn the_model_speed_rises_only_to_a_limit_that_is_known_now() {
        for (ratio, app, stock, sign, set) in [
            ("110", (30, 3), 0., 0., 20.),   // a boot 30 no longer raises SET to 33
            ("110", (60, 3), 0., 0., 20.),   // nor an old 60 on a 30 road to 66
            ("110", (60, 3), 30., 0., 33.),  // the car's limit fell before carrotMan's
            ("110", (30, 3), 60., 0., 33.),  // and rose before it
            ("110", (40, 1), 30., 60., 44.), // a live app or KISA stays first
            ("110", (30, 3), 0., 50., 55.),  // a bump event kept 30, the sign shows 50
            ("110", (60, 3), 0., 30., 33.),
            // A negative ratio keeps carrotMan's limit, as before.
            ("-110", (60, 3), 0., 0., 66.),
            ("-110", (60, 3), 30., 0., 66.),
            ("-110", (60, 3), 0., 30., 33.),
            ("-110", (0, 3), 30., 50., 55.),
        ] {
            let mut d = Drive::new(20., &[("ApplyModelSpeed", ratio)]);
            d.c.s.stock_limits = Default::default();
            d.c.s.cluster_limit_kph = 0.;
            d.c.s.model_v_kph = 100.;
            d.c.s.v_cruise_kph = Number::float(20.);
            d.app = app;
            let road = (255, 0., sign);
            let [result, ..] = d.run(0.1, road, |cs| cs.set_speed_limit(stock));
            assert_eq!(result, set, "{ratio} {app:?} {stock} {sign}");
        }
    }

    #[test]
    fn a_navigation_app_lowers_set_once_after_a_ramp_and_not_at_every_alert() {
        let mut d = Drive::new(100., &[]);
        d.app = (100, 1);
        d.run(5., MOTORWAY, |_| ());
        d.run(5., RAMP, |_| ());
        // An alert (3) hands over to the car's sign until it ends.
        for (app, source, sign, set) in [
            (50, 1, 0., 76.6), // not below the ramp
            (50, 3, 60., 76.6),
            (50, 1, 60., 76.6),
            (50, 3, 60., 76.6),
            (30, 1, 60., 58.43), // the app's own limit fell
            (30, 3, 30., 58.43),
            (20, 3, 20., 43.44), // both fell during the alert
            (20, 1, 20., 43.44),
            (20, 3, 20., 43.44), // both rose, then the app falls back
            (20, 3, 50., 43.44),
            (30, 1, 50., 38.2),
            (0, 1, 0., 38.2), // the app knows no limit for a while
            (0, 3, 60., 38.2),
            (20, 1, 60., 31.1),
        ] {
            d.app = (app, source);
            assert_eq!(d.run(5., (0, 0., sign), |_| ())[0], set, "{app} {source}");
        }
        // The next road shows the ramp's own limit, and the app agrees.
        let mut d = Drive::new(100., &[]);
        d.app = (100, 1);
        d.run(1., MOTORWAY, |_| ());
        d.run(5., (2, 50., 50.), |_| ());
        d.app = (50, 1);
        assert_eq!(d.run(10., (0, 0., 50.), |_| ()), [80.5; 3]);
    }
}
