//! Final stock-navigation input consumption and section-average policy.
use super::{
    section_average::SectionAverage, speedcam::SpeedcamPolicy, EventType, Navigation, Output,
};
use crate::brands::hyundai::{parameters::setting_int, Error};
use openpilot_cereal::car_capnp::car_state::button_event::Type;
use openpilot_params::Params;

#[derive(serde::Deserialize, serde::Serialize)]
pub struct Config {
    pub mobile_decel: bool,
    pub skip_box: bool,
    pub skip_mobile: bool,
    pub skip_unknown: bool,
    pub cancel_bump: bool,
    pub bump_decel: bool,
    pub bump_speed: f64,
    pub bump_time: f64,
    pub bump_end: f64,
    pub decel_rate: f64,
    pub section_control: bool,
    pub safety_factor: f64,
}
#[derive(Default, serde::Deserialize, serde::Serialize)]
pub struct Policy {
    pub section: SectionAverage,
    pub accel_swallow: bool,
    pub gas_count: u32,
    pub gas_consumed: bool,
    pub input_consumed: bool,
    pub time: f64,
    /// Last plausible vCluRatio (vEgo > 3 m/s, 0.5..1.2) for the section target.
    #[serde(default)]
    pub clu_ratio: f64,
}
#[derive(Clone, Copy, serde::Deserialize, serde::Serialize)]
pub struct Context {
    pub accel_rising: bool,
    pub gas_tap: bool,
    pub engaged: bool,
    pub cruise_kph: f64,
    pub v_ego: f64,
    pub cluster_ratio: f64,
}
impl Config {
    pub fn read(params: &Params, cameras: &mut SpeedcamPolicy) -> Result<Self, Error> {
        let mobile_decel = setting_int(params, "AutoNaviSpeedCtrlMode")? >= 3;
        let cancel = params.get_bool("VehicleNaviDecelCancel")?;
        let skip_box = cancel && params.get_bool("VehicleNaviDecelCancelBox")?;
        let skip_mobile = cancel && params.get_bool("VehicleNaviDecelCancelMobileZone")?;
        let cancel_bump = cancel && params.get_bool("VehicleNaviDecelCancelBump")?;
        let skip_unknown = cancel && params.get_bool("VehicleNaviDecelCancelUnknown")?;
        cameras.early_lead = cancel && params.get_bool("VehicleNaviDecelCancelEarlyWarning")?;
        Ok(Self {
            mobile_decel,
            skip_box,
            skip_mobile,
            skip_unknown,
            cancel_bump,
            bump_decel: setting_int(params, "AutoNaviSpeedCtrlMode")? >= 2,
            bump_speed: f64::from(setting_int(params, "AutoNaviSpeedBumpSpeed")?),
            bump_time: f64::from(setting_int(params, "AutoNaviSpeedBumpTime")?),
            bump_end: f64::from(
                setting_int(params, "AutoNaviSpeedBumpEndDistance")?.clamp(0, 5000),
            ) * 0.01,
            decel_rate: f64::from(setting_int(params, "AutoNaviSpeedDecelRate")?) * 0.01,
            section_control: params.get_bool("VehicleNaviSectionAvgControl")?,
            safety_factor: f64::from(setting_int(params, "AutoNaviSpeedSafetyFactor")?) * 0.01,
        })
    }
}
impl Policy {
    pub fn gas_tap(&mut self, pressed: bool) -> bool {
        if pressed {
            self.gas_count = self.gas_count.saturating_add(1);
            return false;
        }
        let tap = 0 < self.gas_count && self.gas_count < 40;
        self.gas_count = 0;
        tap
    }
    pub fn consume(&mut self, c: Context) {
        self.input_consumed = true;
        self.accel_swallow = c.accel_rising;
        self.gas_consumed = c.gas_tap && !c.accel_rising;
    }
    pub fn camera(
        &mut self,
        nav: &mut Navigation,
        output: &Output,
        camera: bool,
        warning: (bool, f64),
        c: Context,
        config: &Config,
    ) -> Result<bool, Error> {
        self.gas_consumed = false;
        self.input_consumed = false;
        // A retired status cannot consume a gas tap or RES+. A real
        // camera ahead still retains its own route-derived target.
        if nav.wrapped || nav.mode == 0 || nav.section_warning_tail {
            nav.camera_policy.reset_warning();
            return Ok(camera);
        }
        if !warning.1.is_finite() {
            return Err(Error::Numeric);
        }
        let (suppress, consume) = nav.camera_policy.update(
            warning.0,
            warning.1.round_ties_even(),
            nav.total_distance,
            c.engaged && c.v_ego > 5. && (c.accel_rising || c.gas_tap),
            config.mobile_decel,
            config.skip_box,
            config.skip_mobile,
            config.skip_unknown && !output.section_active,
        );
        if consume {
            self.consume(c);
        }
        Ok(!suppress && camera)
    }
    pub fn bump_target(&self, distance: f64, config: &Config) -> f64 {
        let safe = config.bump_speed / 3.6;
        let decel_dist = distance - safe * config.bump_time;
        if decel_dist <= 0. {
            return config.bump_speed;
        }
        config
            .bump_speed
            .max(250_f64.min((safe.powf(2.) + 2. * config.decel_rate * decel_dist).sqrt() * 3.6))
    }
    pub fn bump(&mut self, nav: &mut Navigation, output: &mut Output, c: Context, config: &Config) {
        if nav.wrapped || nav.mode == 0 {
            return;
        }
        let live: Vec<_> = nav
            .events
            .iter()
            .enumerate()
            .filter(|(_, e)| {
                e.kind == EventType::Bump
                    && e.target > nav.total_distance
                    && !e.cancelled
                    && nav.bump_allowed(e, c.v_ego, output.speed_limit)
            })
            .map(|(i, _)| i)
            .collect();
        output.bump_distance = live
            .first()
            .map_or(0., |i| nav.events[*i].target - nav.total_distance);
        if live.is_empty()
            || !config.cancel_bump
            || !config.bump_decel
            || self.input_consumed
            || !(c.accel_rising || c.gas_tap)
            || !c.engaged
            || c.v_ego <= 5.
        {
            return;
        }
        let distance = output.bump_distance;
        if distance <= config.bump_end || self.bump_target(distance, config) >= c.cruise_kph {
            return;
        }
        nav.events[live[0]].cancelled = true;
        output.bump_distance = live
            .get(1)
            .map_or(0., |i| nav.events[*i].target - nav.total_distance);
        self.consume(c);
    }
    /// joongyu01 `_apply_section_average` (VehicleNaviSectionAvgControl 1): the time banked
    /// below limit x safety factor is spent automatically up to the set speed; start,
    /// intermediate and end cameras keep their spot deceleration.
    pub fn section(&mut self, nav: &Navigation, output: &mut Output, c: Context, config: &Config) {
        self.time += 0.01;
        if c.v_ego > 3. && c.cluster_ratio > 0.5 && c.cluster_ratio < 1.2 {
            self.clu_ratio = c.cluster_ratio;
        }
        let ratio = if self.clu_ratio > 0.5 {
            self.clu_ratio
        } else if c.cluster_ratio > 0.5 {
            c.cluster_ratio
        } else {
            1.
        };
        let active =
            config.section_control && nav.mode != 0 && output.section_active && output.speed > 0.;
        let speed = if active {
            output.speed.round_ties_even()
        } else {
            0.
        };
        let safety = config.safety_factor.max(0.5);
        let target = if active { speed * safety * ratio } else { 0. };
        self.section
            .update(active, target, self.time, nav.total_distance, speed);
        if !active {
            return;
        }
        let remaining = nav.ev4_section.remaining(nav.total_distance);
        let allowance = self
            .section
            .allowance_kph(self.time, nav.total_distance, remaining);
        if allowance > 0. {
            let mut desired = allowance / ratio;
            if 0. < c.cruise_kph && c.cruise_kph < 250. {
                desired = desired.min(c.cruise_kph);
            }
            let navi_speed = desired / safety;
            if navi_speed > speed {
                output.speed = navi_speed;
            }
        }
        // A camera of an `alt_head_unit` needs its warning, and stays skipped by the driver.
        if nav.alt.active() && output.speed_limit_distance <= 0. {
            return;
        }
        let other_camera = output.speed_limit > 0.
            && (output.speed_limit - speed).abs() >= 1.
            && output.speed_limit_distance > 0.;
        if !other_camera {
            // The end of an announced EV4 section is its last camera.
            let ahead = nav
                .events
                .iter()
                .filter(|e| {
                    e.kind == EventType::Camera && e.speed == speed && e.target > nav.total_distance
                })
                .map(|e| e.target - nav.total_distance)
                .chain(remaining.filter(|left| *left <= 1000.))
                .reduce(f64::min);
            if !nav.ev4 {
                output.speed_limit_distance = ahead.unwrap_or(0.);
            } else if let Some(ahead) = ahead {
                if output.speed_limit_distance <= 0. || ahead < output.speed_limit_distance {
                    output.speed_limit_distance = ahead;
                }
                if output.speed_limit <= 0. {
                    output.speed_limit = speed;
                }
            }
        }
    }
    /// A + press spent on a camera skip or bump cancel must not also raise the set speed.
    /// Cruise - always passes through (the flexible section no longer intercepts it).
    pub fn filter_buttons(&mut self, events: Vec<(bool, Type)>) -> Vec<(bool, Type)> {
        let mut kept = Vec::new();
        for (pressed, kind) in events {
            if self.accel_swallow && kind == Type::AccelCruise {
                if !pressed {
                    self.accel_swallow = false;
                }
                continue;
            }
            kept.push((pressed, kind));
        }
        kept
    }
}

#[cfg(test)]
mod tests {
    use super::{Config, Context, Policy, Type};
    use crate::brands::hyundai::navigation::{Event, EventType, Navigation, Output};

    fn config() -> Config {
        Config {
            mobile_decel: false,
            skip_box: false,
            skip_mobile: false,
            skip_unknown: false,
            cancel_bump: false,
            bump_decel: false,
            bump_speed: 35.,
            bump_time: 1.,
            bump_end: 2.,
            decel_rate: 1.2,
            section_control: true,
            safety_factor: 1.10,
        }
    }

    fn context(cruise_kph: f64) -> Context {
        Context {
            accel_rising: false,
            gas_tap: false,
            engaged: true,
            cruise_kph,
            v_ego: 16.,
            cluster_ratio: 0.968,
        }
    }

    fn section_output() -> Output {
        Output {
            section_active: true,
            speed: 80.,
            speed_limit: 80.,
            speed_limit_distance: 1.,
            ..Output::default()
        }
    }

    fn camera(id: u64, target: f64) -> Event {
        Event {
            id,
            kind: EventType::Camera,
            speed: 80.,
            subtype: 0,
            target,
            min_offset: 0.,
            reconfirmed: false,
            cancelled: false,
        }
    }

    #[test]
    fn a_retired_section_warning_cannot_consume_a_tap_or_resume_press() {
        let cfg = Config {
            skip_unknown: true,
            ..config()
        };
        for gas_tap in [true, false] {
            let mut nav = Navigation::with(false, false, 6., 1, false);
            let mut policy = Policy::default();
            let c = Context {
                gas_tap,
                accel_rising: !gas_tap,
                ..context(120.)
            };
            let output = Output::default();
            nav.section_warning_tail = true;
            assert!(policy
                .camera(&mut nav, &output, true, (true, 100.), c, &cfg)
                .unwrap());
            assert!(!policy.input_consumed && !policy.gas_consumed && !policy.accel_swallow);
            nav.section_warning_tail = false;
            assert!(!policy
                .camera(&mut nav, &output, true, (true, 100.), c, &cfg)
                .unwrap());
            assert!(policy.input_consumed);
            assert_eq!(policy.gas_consumed, gas_tap);
            assert_eq!(policy.accel_swallow, !gas_tap);
        }
    }

    // joongyu01 test_section_always_auto_unlocks_and_spends_banked_time_up_to_cruise.
    #[test]
    fn section_unlocks_itself_and_spends_the_bank_up_to_the_set_speed() {
        let mut policy = Policy::default();
        let mut nav = Navigation::with(false, false, 3., 1, false);
        nav.total_distance = 1000.;
        nav.events = vec![camera(0, 900.), camera(1, 2500.)];
        let mut output = section_output();
        policy.section(&nav, &mut output, context(105.), &config());
        assert!(policy.section.unlocked);
        assert!(!policy.accel_swallow && !policy.gas_consumed);
        assert_eq!(output.speed, 80.);
        // Only the end camera ahead, no virtual 1 m hold.
        assert!((output.speed_limit_distance - 1500.).abs() < 1e-9);
        policy.time += 60.;
        let mut output = section_output();
        policy.section(&nav, &mut output, context(105.), &config());
        assert!((output.speed * 1.10 - 105.).abs() < 1e-6);
        assert!((output.speed_limit_distance - 1500.).abs() < 1e-9);
    }

    // joongyu01 test_section_never_exceeds_cruise_set_speed_or_intercepts_cruise_buttons.
    #[test]
    fn section_never_exceeds_the_set_speed() {
        let mut policy = Policy::default();
        let nav = Navigation::with(false, false, 3., 1, false);
        policy.section(&nav, &mut section_output(), context(95.), &config());
        policy.time += 120.;
        let mut output = section_output();
        policy.section(&nav, &mut output, context(95.), &config());
        assert!((output.speed * 1.10 - 95.).abs() < 1e-6);
        // A lower set speed lowers the cap at once, never below the limit.
        let mut output = section_output();
        policy.section(&nav, &mut output, context(85.), &config());
        assert_eq!(output.speed, 80.);
    }

    // joongyu01 test_section_allowance_targets_safety_factored_cluster_average.
    #[test]
    fn section_target_is_the_safety_factored_cluster_average() {
        let mut policy = Policy::default();
        let mut nav = Navigation::with(false, false, 3., 1, false);
        policy.section(&nav, &mut section_output(), context(130.), &config());
        // Steady driving right at 88 cluster km/h (88 x 0.968 in vEgo) banks nothing.
        let v_ego = 80. * 1.10 * 0.968 / 3.6;
        policy.time += 60. - 0.01;
        nav.total_distance += v_ego * 60.;
        let mut output = section_output();
        let steady = Context {
            v_ego,
            ..context(130.)
        };
        policy.section(&nav, &mut output, steady, &config());
        assert_eq!(output.speed, 80.);
    }

    /// One 0.1 s step at `v_cluster` km/h on the cluster: the published section speed and the
    /// allowance (vEgo km/h) it came from.
    fn drive(policy: &mut Policy, nav: &mut Navigation, v_cluster: f64) -> (f64, f64) {
        let v_ego = v_cluster * 0.968 / 3.6;
        let mut output = Output {
            speed_limit: 0.,
            speed_limit_distance: 0.,
            ..section_output()
        };
        let c = Context {
            v_ego,
            ..context(120.)
        };
        policy.time += 0.1 - 0.01;
        policy.section(nav, &mut output, c, &config());
        let allowance = policy
            .section
            .allowance_kph(policy.time, nav.total_distance, None);
        nav.total_distance += v_ego * 0.1;
        (output.speed, allowance)
    }

    // joongyu01 test_section_cluster_average_stays_at_or_below_safety_factored_limit_end_to_end.
    #[test]
    fn section_cluster_average_never_exceeds_the_safety_factored_limit() {
        let mut policy = Policy::default();
        let mut nav = Navigation::with(false, false, 3., 1, false);
        let mut cluster = 0.;
        // Two minutes of congestion at half the 88 km/h target.
        for _ in 0..1200 {
            drive(&mut policy, &mut nav, 44.);
            cluster += 44. / 3.6 * 0.1;
        }
        assert!(policy.section.unlocked);
        let (mut steps, mut peak) = (0_u32, 0_f64);
        loop {
            let allowance = policy
                .section
                .allowance_kph(policy.time, nav.total_distance, None);
            if allowance == 0. {
                break;
            }
            let v_cluster = (allowance / 0.968).min(120.);
            let (speed, used) = drive(&mut policy, &mut nav, v_cluster);
            cluster += v_cluster / 3.6 * 0.1;
            // The vEgo allowance goes back to the cluster, capped by the set speed, over the factor.
            if used > 0. {
                let expected = ((used / 0.968).min(120.) / 1.10).max(80.);
                assert!((speed - expected).abs() < 1e-9, "{speed} {expected}");
            }
            peak = peak.max(speed * 1.10);
            let elapsed = policy.time - policy.section.start_time;
            assert!(cluster / elapsed * 3.6 <= 88. + 0.15);
            steps += 1;
            assert!(steps < 12_000);
        }
        assert!((peak - 120.).abs() < 1e-6);
        assert!(f64::from(steps) * 0.1 > 100.);
        let elapsed = policy.time - policy.section.start_time;
        assert!(cluster / elapsed * 3.6 <= 88. + 0.15);
    }

    // joongyu01 test_section_minus_buttons_always_pass_through_to_cruise.
    #[test]
    fn cruise_minus_always_passes_and_a_spent_plus_is_swallowed() {
        let mut policy = Policy::default();
        let nav = Navigation::with(false, false, 3., 1, false);
        policy.section(&nav, &mut section_output(), context(105.), &config());
        assert!(policy.section.unlocked);
        for pressed in [true, false] {
            let minus = vec![(pressed, Type::DecelCruise)];
            assert_eq!(policy.filter_buttons(minus.clone()), minus);
        }
        policy.accel_swallow = true;
        assert!(policy
            .filter_buttons(vec![(true, Type::AccelCruise)])
            .is_empty());
        assert!(policy
            .filter_buttons(vec![(false, Type::AccelCruise)])
            .is_empty());
        assert!(!policy.accel_swallow);
        assert_eq!(
            policy.filter_buttons(vec![(true, Type::AccelCruise)]),
            [(true, Type::AccelCruise)]
        );
    }
}
