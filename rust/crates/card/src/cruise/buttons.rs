use super::pedals::CancelTimer;
use super::{CruiseCarrot, Number};
use crate::{brands::tesla::speed_sync::Press, core::Error};
use openpilot_cereal::car_capnp::car_state::{self, button_event::Type as Button};

const REMOTE_BUTTONS: [&str; 5] = [
    "accelCruise",
    "decelCruise",
    "gapAdjustCruise",
    "lfaButton",
    "cancel",
];
fn remote_button(remote: &str) -> Option<Button> {
    match remote {
        "accelCruise" => Some(Button::AccelCruise),
        "decelCruise" => Some(Button::DecelCruise),
        "gapAdjustCruise" => Some(Button::GapAdjustCruise),
        "lfaButton" => Some(Button::LfaButton),
        "cancel" => Some(Button::Cancel),
        _ => None,
    }
}
fn name(button: Button) -> &'static str {
    match button {
        Button::Unknown => "unknown",
        Button::LeftBlinker => "leftBlinker",
        Button::RightBlinker => "rightBlinker",
        Button::AccelCruise => "accelCruise",
        Button::DecelCruise => "decelCruise",
        Button::Cancel => "cancel",
        Button::Lkas => "lkas",
        Button::AltButton2 => "altButton2",
        Button::MainCruise => "mainCruise",
        Button::SetCruise => "setCruise",
        Button::ResumeCruise => "resumeCruise",
        Button::GapAdjustCruise => "gapAdjustCruise",
        Button::LfaButton => "lfaButton",
        Button::PaddleLeft => "paddleLeft",
        Button::PaddleRight => "paddleRight",
    }
}
/// carrot 80844a266: the stored speed stays km/h; a long press snaps to tens
/// in the driver's selected unit. A computed speed can be a hair off a ten
/// (100 * 1.1): that is still the ten, or SET- would stay on it.
fn long_speed(speed: Number, button: Button, is_metric: bool) -> Number {
    let unit = if is_metric { 1. } else { 1.609344 };
    let selected = (speed.value / unit * 1e6).round() / 1e6;
    let tens = if button == Button::AccelCruise {
        (selected / 10.).floor() + 1.
    } else {
        (selected / 10.).ceil() - 1.
    };
    let snapped = tens * 10. * unit;
    if is_metric {
        speed.with_value(snapped)
    } else {
        Number::float(snapped)
    }
}
/// joongyu01 bc8ab1bf6 `_road_limit_live`: the navigation app (1, 2 with
/// SDI) or KISA (2) keeps carrot's limit fresh, and so does an external
/// route. 3-6 are stock-navi events (decel, section, bump, limit) that
/// leave carrot's last value in place: tester route 505 held boot 30 under
/// a bump event while the sign showed 50, and an old 60 on a 30 road.
pub(super) fn road_limit_live(active_carrot: i32, external_route_active: bool) -> bool {
    matches!(active_carrot, 1 | 2) || external_route_active
}
impl CruiseCarrot {
    /// joongyu01/carrot-wip-dev `_live_road_limit`: the road limit only
    /// while a source is live (the car reports one this cycle, or the
    /// navigation app / KISA does). A stale value once engaged SET- at 30
    /// from 100 km/h. Otherwise the sign the cluster shows: on LinkClass
    /// 0/5 roads the car reports no road limit at all (0 without a sign).
    pub(super) fn live_road_limit(&self, cs: car_state::Reader<'_>) -> f64 {
        let limits = &self.s.stock_limits;
        let (road, stock) = (self.s.n_road_limit_speed, f64::from(cs.get_speed_limit()));
        if road > 0. && (stock > 0. || self.s.road_limit_live) {
            // joongyu01 8ab916ca7: the car's limit can fall before carrotMan's.
            // With a map link the road's is the car's own already, and this one
            // can be a camera's that is still two kilometres away.
            return if self.s.road_limit_live || limits.seen_link {
                road
            } else {
                road.min(stock)
            };
        }
        // An app that knows no limit leaves it to the car. With a map link
        // update_set_limit has done that already.
        if self.s.road_limit_live && stock > 0. {
            return stock;
        }
        let map = f64::from(cs.get_vehicle_navi_link_speed());
        let sign = self.s.cluster_limit_kph;
        match cs.get_vehicle_navi_link_class() {
            2 | 3 => limits.ramp.unwrap_or(sign),
            _ if map > 0. => map, // the sign can be blank or late on a new road
            4 => 0.,              // a rest area can still show the motorway's
            _ => sign,
        }
    }

    /// AutoRoadSpeedOnEngage: the speed RES+ engages at. Without a known limit
    /// an ordinary road counts as 50 (the owner's choice) and the others as the
    /// most common limit there in 1,427 min of his drives. 0: not known either.
    fn road_speed(&self, cs: car_state::Reader<'_>) -> f64 {
        let class = cs.get_vehicle_navi_link_class();
        let speed = match (self.live_road_limit(cs), class) {
            (limit, _) if limit > 0. => limit,
            (_, 1) => 100.,        // motorway
            (_, 2) => 40.,         // IC ramp
            (_, 0 | 3 | 5) => 50., // junction, ordinary road
            (_, 4) => 30.,         // rest area
            _ => 0.,
        };
        // In 6 of his 9 engages on a ramp the car was 25-52 km/h above its limit.
        // SET must not brake it while merging; the ramp's cap applies as always.
        if matches!(class, 2 | 3) {
            speed.max(self.s.v_ego_kph_set)
        } else {
            speed
        }
    }

    /// The driver picks a speed, SET- the current one and RES+ the new road's:
    /// the ramp behind neither caps nor lowers it. The remembered speeds get the
    /// ramp's target, also when this press does not engage.
    fn pick_speed(&mut self, cs: car_state::Reader<'_>) {
        let class = cs.get_vehicle_navi_link_class();
        if let Some(limit) = self.s.stock_limits.pick_speed(class) {
            self.leave_ramp(limit);
        }
    }

    /// `_update_cluster_limit`, every 10 ms. The cluster blanks its limit
    /// sign at pull-outs and junctions while the road is the same, so the
    /// last sign is kept for 150 m of travel; a stop never expires it.
    pub(super) fn update_cluster_limit(&mut self, sign: f64, v_ego: f64) {
        if sign > 0. {
            self.s.cluster_limit_kph = sign.round_ties_even();
            self.s.cluster_limit_hold_m = 150.;
        } else if self.s.cluster_limit_hold_m > 0. {
            self.s.cluster_limit_hold_m -= v_ego.max(0.) * 0.01;
            if self.s.cluster_limit_hold_m <= 0. {
                self.s.cluster_limit_kph = 0.;
            }
        }
    }

    fn prepare_buttons(
        &mut self,
        cs: car_state::Reader<'_>,
        speed: Number,
        remote: Option<&str>,
    ) -> Result<(Number, Button, bool), Error> {
        let mut speed = speed;
        let mut button = Button::Unknown;
        if let Some(base) = remote.and_then(|r| r.strip_suffix("Long")) {
            if REMOTE_BUTTONS.contains(&base) {
                let bt = remote_button(base).ok_or(Error::Numeric)?;
                if [Button::AccelCruise, Button::DecelCruise].contains(&bt) {
                    speed = long_speed(speed, bt, self.s.is_metric);
                }
                return Ok((speed, bt, true));
            }
        }
        let events: Vec<(Button, bool)> = if let Some(bt) = remote.and_then(remote_button) {
            vec![(bt, true), (bt, false)]
        } else {
            cs.get_button_events()?
                .iter()
                .map(|b| Ok((b.get_type()?, b.get_pressed())))
                .collect::<Result<_, Error>>()?
        };
        if self.s.button_cnt > 0 {
            self.s.button_cnt += 1;
            if [
                u16::from(Button::AccelCruise),
                u16::from(Button::DecelCruise),
            ]
            .contains(&self.s.button_prev)
                && cs.get_cruise_speed_big_step()
            {
                self.s.button_big_step = true;
            }
        }
        for &(bt, pressed) in &events {
            if bt == Button::Cancel && pressed {
                self.s._cancel_button_count = self.s._cancel_button_count.wrapping_add(1);
            }
            if [Button::PaddleLeft, Button::PaddleRight].contains(&bt) && pressed {
                button = bt;
                self.s.long_pressed = false;
                self.s.button_cnt = 0;
                continue;
            }
            if pressed
                && self.s.button_cnt == 0
                && [
                    Button::AccelCruise,
                    Button::DecelCruise,
                    Button::GapAdjustCruise,
                    Button::Cancel,
                    Button::LfaButton,
                ]
                .contains(&bt)
            {
                self.s.button_cnt = 1;
                self.s.button_prev = u16::from(bt);
                self.s.button_big_step = remote.is_none()
                    && [Button::AccelCruise, Button::DecelCruise].contains(&bt)
                    && cs.get_cruise_speed_big_step();
                self.s.button_long_time = i64::from(self.s._cruise_button_long_delay)
                    + if [Button::AccelCruise, Button::DecelCruise].contains(&bt) {
                        0
                    } else {
                        30
                    };
            } else if !pressed && self.s.button_cnt > 0 && u16::from(bt) == self.s.button_prev {
                if bt == Button::Cancel {
                    button = bt;
                } else if self.s.button_big_step
                    && !self.s.long_pressed
                    && [Button::AccelCruise, Button::DecelCruise].contains(&bt)
                {
                    speed = long_speed(speed, bt, self.s.is_metric);
                    button = bt;
                } else if !self.s.long_pressed {
                    if bt == Button::AccelCruise {
                        let unit = f64::from(self.s._cruise_speed_unit_basic)
                            * if self.s.is_metric { 1. } else { 1.609344 };
                        if unit == 0. {
                            return Err(Error::Numeric);
                        }
                        speed = if self.s.is_metric {
                            Number::int(((speed.value + 0.01) / unit).ceil() * unit)
                        } else {
                            Number::float(((speed.value + 0.01) / unit).ceil() * unit)
                        };
                    } else if bt == Button::DecelCruise {
                        let raw = if [1, 2, 3].contains(&self.s._cruise_button_mode) {
                            self.s._cruise_speed_unit
                        } else {
                            self.s._cruise_speed_unit_basic
                        };
                        let unit = f64::from(raw) * if self.s.is_metric { 1. } else { 1.609344 };
                        if unit == 0. {
                            return Err(Error::Numeric);
                        }
                        speed = if self.s.is_metric {
                            Number::int(((speed.value - 0.01) / unit).floor() * unit)
                        } else {
                            Number::float(((speed.value - 0.01) / unit).floor() * unit)
                        };
                    }
                    button = bt;
                }
                self.s.long_pressed = false;
                self.s.button_cnt = 0;
                self.s.button_big_step = false;
            }
        }
        if self.s.button_cnt > self.s.button_long_time {
            self.s.long_pressed = true;
            let bt = Button::try_from(self.s.button_prev)?;
            if [Button::AccelCruise, Button::DecelCruise].contains(&bt) {
                speed = long_speed(speed, bt, self.s.is_metric);
                button = bt;
                if self.s.button_long_time == 0 {
                    return Err(Error::Numeric);
                }
                self.s.button_cnt = self.s.button_cnt.rem_euclid(self.s.button_long_time);
            } else if self.s.button_cnt < self.s.button_long_time + 2 {
                button = bt;
            }
        }
        if button != Button::Cancel {
            for &(bt, pressed) in &events {
                if !pressed && [Button::SetCruise, Button::ResumeCruise].contains(&bt) {
                    return Ok((speed, bt, false));
                }
            }
        }
        Ok((speed, button, self.s.long_pressed))
    }
    fn carrot_command(
        &mut self,
        mut speed: Number,
        mut button: Button,
        mut long: bool,
    ) -> Result<(Number, Button, bool), Error> {
        if self.s.carrot_cmd_index_last != self.s.carrot_cmd_index {
            self.s.carrot_cmd_index_last = self.s.carrot_cmd_index;
            self.prints.push(format!(
                "Carrot command(cruise.py): {} {}",
                self.s.carrot_cmd, self.s.carrot_arg
            ));
            match (self.s.carrot_cmd.as_str(), self.s.carrot_arg.as_str()) {
                ("CRUISE", "OFF") => self.control(
                    -2,
                    CancelTimer::Bypass,
                    "Cruise off (carrot command)",
                    false,
                    false,
                ),
                ("CRUISE", "ON") => self.control(
                    1,
                    CancelTimer::Bypass,
                    "Cruise on (carrot command)",
                    false,
                    false,
                ),
                ("CRUISE", "GO") => {
                    if button == Button::Unknown {
                        button = Button::AccelCruise;
                        long = false;
                        self.add_log("Cruise accelCruise (carrot command)");
                    }
                }
                ("CRUISE", "STOP") => {
                    speed = Number::int(5.);
                    self.s._cruise_speed_initialized = false;
                    self.add_log("Cruise stop (carrot command)");
                }
                ("SPEED", "UP") => {
                    speed = self.auto_speed_up(speed);
                    self.add_log("Cruise speed up (carrot command)");
                }
                ("SPEED", "DOWN") => {
                    if speed.value > 20. {
                        speed = speed.sub_int(10.);
                        self.add_log("Cruise speed downup (carrot command)");
                    }
                }
                ("SPEED", arg) => {
                    // carrot's `int(self.carrot_arg)` raised on a non-numeric
                    // argument and took card (and vehicle control) down; a
                    // malformed remote command is ignored instead.
                    if let Some(value) = super::integer::command_speed(arg).ok().flatten() {
                        speed = Number::int(value);
                        self.add_log(&format!("Cruise speed set to {speed} (carrot command)"));
                    }
                }
                _ => (),
            }
        }
        Ok((speed, button, long))
    }

    /// This cycle's command of the Bluetooth remote, and the set speed that a
    /// voice request asks for.
    fn read_commands(
        &mut self,
        cs: car_state::Reader<'_>,
        enabled: bool,
        current: f64,
        now: f64,
    ) -> Result<(Option<String>, Option<f64>), Error> {
        let idle = cs.get_can_valid()
            && cs.get_cruise_state()?.get_available()
            && cs.get_gear_shifter()? == car_state::GearShifter::Drive
            && cs.get_button_events()?.is_empty()
            && self.s.button_cnt == 0;
        let mut remote = self.commands.read(idle, now);
        if self.commands.is_repeat && !enabled {
            remote = None;
        }
        if let Some(command) = self.vehicle_remote.take() {
            remote.get_or_insert_with(|| command.to_owned());
        }
        if self.speed_sync {
            let ticks = match remote.as_deref() {
                Some("accelCruise") => 1,
                Some("decelCruise") => -1,
                Some("accelCruiseLong") => 5,
                Some("decelCruiseLong") => -5,
                _ => 0,
            };
            if ticks != 0 {
                remote = None;
                self.speed_press = Some(Press {
                    ticks,
                    active: enabled
                        && self.long_active
                        && self.assistant_speed_valid
                        && cs.get_cruise_state()?.get_enabled(),
                    metric: self.s.is_metric,
                    minimum: self.s._cruise_speed_min.max(30.),
                    maximum: self.s._cruise_speed_max,
                });
            }
        }
        // The lowest set speed, as at the end of update_at.
        let floor = if self.pcm_cruise { 30. } else { 0. };
        let allowed = idle
            && remote.is_none()
            && enabled
            && self.assistant_speed_valid
            && self.long_active
            && self.openpilot_longitudinal
            && !(cs.get_brake_pressed()
                || cs.get_gas_pressed()
                || self.s._hold_interlock_active
                || self.car_owns_set_speed())
            && self.s._soft_hold_active == 0
            && self.s.carrot_cmd_index_last == self.s.carrot_cmd_index;
        let gap = match (self.int("LongitudinalPersonality"), self.gap_levels()) {
            (Ok(p), Ok(levels)) => Some((p + 1, levels)),
            _ => None,
        };
        let Some(voice) = self.assistant_speed.read(
            now,
            allowed,
            current,
            self.s._cruise_speed_min.max(floor),
            self.s._cruise_speed_max,
            gap,
        ) else {
            return Ok((remote, None));
        };
        if let Some(gap) = voice.gap_target {
            // carrot 5a745f058: a voice gap level, verified by finish().
            self.put("LongitudinalPersonality", (gap - 1).to_string());
        }
        if voice.action == "speed_up" {
            // Same RES/+ handling, without driver-attention input.
            remote = Some("accelCruise".to_owned());
        }
        Ok((remote, voice.target))
    }

    /// RES+ pressed shortly: the set speed to go on or engage with.
    fn press_accel(
        &mut self,
        cs: car_state::Reader<'_>,
        enabled: bool,
        mut speed: Number,
        button_speed: Number,
    ) -> Result<Number, Error> {
        let keep_carrot = self.keep_carrot(enabled);
        self.s._lat_enabled = true;
        self.s._pause_auto_speed_up = false;
        // The owner's rule: up engages at the road's speed, down at the current
        // one. Afterwards the limit is not followed.
        let road_speed = if self.s.auto_road_speed_on_engage && !enabled {
            self.road_speed(cs)
        } else {
            0.
        };
        if self.s._soft_hold_active > 0 {
            self.s._soft_hold_active = 0;
        } else if self.s.carrot_cruise_active
            && (!keep_carrot || self.s._cruise_ready || cs.get_cruise_state()?.get_standstill())
        {
            self.s._v_cruise_kph_at_brake = Number::int(0.);
        } else if road_speed > 0. {
            // Behind a ramp SET is this road's and not lowered for it.
            if !matches!(cs.get_vehicle_navi_link_class(), 2 | 3) {
                self.pick_speed(cs);
            }
            speed = Number::int(road_speed);
            self.s._v_cruise_kph_at_brake = Number::int(0.);
            self.s.gas_sync_hold = self.s._gas_pressed_count > 0;
        } else if !enabled && self.s.last_engaged_kph.value > 0. {
            // joongyu01 `_last_engaged_kph`: a RES+ engage returns to the set
            // speed last used while engaged, not to a road limit.
            speed = self.s.last_engaged_kph;
            self.s._v_cruise_kph_at_brake = Number::int(0.);
        } else if self.s._cruise_ready || !enabled || cs.get_cruise_state()?.get_standstill() {
            if self.s._v_cruise_kph_at_brake.value > 0. {
                speed = speed.max(self.s._v_cruise_kph_at_brake);
                self.s._v_cruise_kph_at_brake = Number::int(0.);
            } else if !self.s._cruise_speed_initialized {
                speed = Number::int(self.s.v_ego_kph_set.max(self.s._cruise_speed_min));
                self.add_log(&format!("{speed} Cruise resume from current speed"));
            }
        } else {
            self.s._v_cruise_kph_at_brake = Number::int(0.);
            speed = if self.s._cruise_button_mode == 0 {
                button_speed
            } else {
                self.desired(speed)?
            };
        }
        self.s._cruise_speed_initialized = true;
        self.s.carrot_cruise_active = keep_carrot;
        Ok(speed)
    }

    /// SET- pressed shortly: the present speed, a step down, or Carrot Cruise.
    fn press_decel(
        &mut self,
        cs: car_state::Reader<'_>,
        enabled: bool,
        mut speed: Number,
        button_speed: Number,
    ) -> Number {
        let keep_carrot = self.keep_carrot(enabled);
        self.s._lat_enabled = true;
        self.s._pause_auto_speed_up = true;
        if self.s._soft_hold_active > 0 {
            self.control(
                -1,
                CancelTimer::Bypass,
                "Cruise off,softhold mode (decelCruise)",
                false,
                false,
            );
        } else if self.s._cruise_ready {
            self.s._paddle_decel_active = true;
        } else if enabled && (keep_carrot || self.s.parallax.mode == 3) {
            speed = button_speed;
        } else if !enabled
            || (self.s.v_ego_kph_set > speed.value + 2.
                && [2, 3].contains(&self.s._cruise_button_mode))
        {
            self.pick_speed(cs);
            speed = Number::int(self.s.v_ego_kph_set.max(self.s._cruise_speed_min));
        } else if [0, 1].contains(&self.s._cruise_button_mode) {
            speed = button_speed;
        } else if self.s.v_ego_kph_set > self.s._cruise_speed_min
            && speed.value > self.s.v_ego_kph_set
        {
            self.pick_speed(cs);
            speed = Number::int(self.s.v_ego_kph_set);
        } else {
            self.s.carrot_cruise_active = true;
        }
        self.s._v_cruise_kph_at_brake = Number::int(0.);
        self.s._cruise_speed_initialized = true;
        speed
    }

    /// The gap button: the next gap. Held, the next driving mode.
    fn press_gap(
        &mut self,
        cs: car_state::Reader<'_>,
        remote: Option<&str>,
        long: bool,
    ) -> Result<(), Error> {
        if long && self.s.engine_mode {
            // The virtual gears are on: held, the button changes the revs that
            // their D uses, and leaves carrot's driving mode alone.
            let value = (self.int("VirtualShiftRange")? + 1).rem_euclid(3);
            self.put("VirtualShiftRange", value.to_string());
            return Ok(());
        }
        if long {
            let value = self.int("MyDrivingMode")?.rem_euclid(4) + 1;
            self.put("MyDrivingMode", value.to_string());
            return Ok(());
        }
        let maximum = self.gap_maximum()?;
        let mut levels = self.gap_levels()?;
        if !self.openpilot_longitudinal {
            levels = maximum;
        }
        // joongyu01 12-12: openpilot long cycles its own gap. The camera changes
        // its gap 64-90 ms after the button release, so the release frame read
        // the old one and the press was lost. Stock ACC still follows the car's
        // gap.
        let personality = if self.openpilot_longitudinal
            || remote == Some("gapAdjustCruise")
            || cs.get_pcm_cruise_gap() == 0
        {
            let current = self.int("LongitudinalPersonality")?;
            if 0 < current && current < levels {
                current - 1
            } else {
                levels - 1
            }
        } else {
            (i32::from(cs.get_pcm_cruise_gap()) - 1).clamp(0, maximum - 1)
        };
        self.put("LongitudinalPersonality", personality.to_string());
        Ok(())
    }

    fn gap_maximum(&self) -> Result<i32, Error> {
        Ok(match self.int("LongitudinalPersonalityMax")? {
            4 => 4,
            _ => 3,
        })
    }

    /// carrot `cruise_gap_levels`: the configured number of gap levels.
    fn gap_levels(&self) -> Result<i32, Error> {
        let maximum = self.gap_maximum()?;
        let requested = self.int("CruiseGapLevels")?;
        Ok(if requested > 0 {
            requested.max(2).min(maximum)
        } else {
            maximum
        })
    }

    pub(super) fn update_buttons(
        &mut self,
        cs: car_state::Reader<'_>,
        enabled: bool,
        speed: Number,
        now: f64,
    ) -> Result<Number, Error> {
        let (remote, voice_speed) = self.read_commands(cs, enabled, speed.value, now)?;
        let (button_speed, button, long) = self.prepare_buttons(cs, speed, remote.as_deref())?;
        let remote_enable = remote.as_deref().is_some_and(|r| {
            [
                "accelCruise",
                "decelCruise",
                "accelCruiseLong",
                "decelCruiseLong",
            ]
            .contains(&r)
        }) && !enabled
            && !(remote.as_deref() == Some("decelCruise") && self.s._soft_hold_active > 0);
        let (mut speed, button, long) = self.carrot_command(speed, button, long)?;
        // With the cruise off a lever held down engages like a short press.
        let long = long
            && (enabled
                || !self.s.auto_road_speed_on_engage
                || ![Button::AccelCruise, Button::DecelCruise].contains(&button));
        if let Some(target) = voice_speed {
            speed = Number::float(target);
            self.s._pause_auto_speed_up = true;
            self.s._v_cruise_kph_at_brake = Number::int(0.);
        }
        if [
            Button::AccelCruise,
            Button::DecelCruise,
            Button::SetCruise,
            Button::ResumeCruise,
        ]
        .contains(&button)
        {
            self.clear_paddle_stop();
            if self.s.auto_cruise_control_cancel_timer > 0 {
                self.add_log(&format!(
                    "AutoCruiseControl cancel timer RESET {}",
                    name(button)
                ));
                self.s.auto_cruise_control_cancel_timer = 0;
            }
            if self.s._cruise_cancel_state {
                self.add_log(&format!("Cruise Cancel state RESET {}", name(button)));
                self.s._cruise_cancel_state = false;
            }
        }
        match button {
            Button::SetCruise | Button::ResumeCruise => {
                self.s._lat_enabled = true;
                self.s._soft_hold_active = 0;
                self.s._cruise_ready = false;
                self.s.carrot_cruise_active = self.keep_carrot(enabled);
                self.s._pause_auto_speed_up = button == Button::SetCruise;
                if button == Button::ResumeCruise && self.s._v_cruise_kph_at_brake.value > 0. {
                    speed = self.s._v_cruise_kph_at_brake;
                } else if button == Button::SetCruise || !self.s._cruise_speed_initialized {
                    speed = Number::int(self.s.v_ego_kph_set.max(self.s._cruise_speed_min));
                }
                self.s._v_cruise_kph_at_brake = Number::int(0.);
                self.s._cruise_speed_initialized = true;
            }
            Button::AccelCruise if !long => {
                speed = self.press_accel(cs, enabled, speed, button_speed)?;
            }
            Button::DecelCruise if !long => {
                speed = self.press_decel(cs, enabled, speed, button_speed);
            }
            Button::AccelCruise | Button::DecelCruise => {
                self.s._pause_auto_speed_up |= button == Button::DecelCruise;
                speed = button_speed;
                self.s._v_cruise_kph_at_brake = Number::int(0.);
            }
            Button::GapAdjustCruise => self.press_gap(cs, remote.as_deref(), long)?,
            Button::LfaButton if long => {
                let lane = self.s.use_lane_line_speed.max(1.);
                self.s.use_lane_line_speed_apply = if self.s.use_lane_line_speed_apply == 0. {
                    lane
                } else {
                    0.
                };
            }
            Button::LfaButton => {
                match self.s._lfa_button_mode {
                    0 => {
                        self.s._lat_enabled = !self.s._lat_enabled;
                        // carrot's `"Lateral " + "enabled" if ... else "disabled"`
                        // drops the prefix by precedence; my branch shows that.
                        self.add_log(if self.s._lat_enabled {
                            "Lateral enabled"
                        } else {
                            "disabled"
                        });
                    }
                    2 => self.lfa_carrot(),
                    _ => self.s._paddle_decel_active = true,
                };
                self.prints.push("lfaButton".to_owned());
            }
            Button::Cancel => {
                self.s._paddle_decel_active = false;
                if long || self.s._cancel_button_mode == 1 {
                    self.s._lat_enabled = false;
                    self.add_log("disabled");
                }
                self.s._cruise_cancel_state = true;
            }
            Button::Unknown
            | Button::LeftBlinker
            | Button::RightBlinker
            | Button::Lkas
            | Button::AltButton2
            | Button::MainCruise
            | Button::PaddleLeft
            | Button::PaddleRight => (),
        }
        speed = self.press_paddle(remote.as_deref(), button, enabled, speed);
        if self.s.parallax.mode == 3 {
            // The legacy flag also selects fixed deceleration on some cars.
            self.s.carrot_cruise_active = false;
        }
        let updated = self.update_cruise_state(cs, enabled, speed)?;
        if ![Button::SetCruise, Button::ResumeCruise].contains(&button) {
            speed = updated;
        }
        if remote
            .as_deref()
            .is_some_and(|r| ["cancel", "cancelLong"].contains(&r))
        {
            self.control(
                -3,
                CancelTimer::Bypass,
                "Cruise off (Bluetooth cancel)",
                true,
                true,
            );
        } else if remote_enable
            && !cs.get_brake_pressed()
            && !cs.get_gas_pressed()
            && self.s._activate_cruise >= 0
        {
            self.control(
                1,
                CancelTimer::Bypass,
                "Cruise on (Bluetooth button)",
                false,
                true,
            );
            if self.s._activate_cruise > 0 {
                self.s._lat_enabled = true;
            }
        }
        Ok(speed)
    }
}

#[cfg(test)]
mod tests {
    use super::{Button, Number};

    #[test]
    fn a_long_press_leaves_the_ten_it_is_on() {
        for (speed, down, up) in [
            (100. * 1.1, 100., 120.),
            (110., 100., 120.),
            (109.999_999_9, 100., 120.),
            (109.9, 100., 110.),
            (110.1, 110., 120.),
        ] {
            let press = |button| super::long_speed(Number::float(speed), button, true).value;
            assert_eq!(press(Button::DecelCruise), down, "{speed}");
            assert_eq!(press(Button::AccelCruise), up, "{speed}");
        }
    }

    #[test]
    fn a_malformed_speed_command_is_ignored_instead_of_failing_the_frame() {
        let mut c = super::super::pedals::tests::cruise();
        for (arg, expected) in [("RESET", 80.), ("", 80.), ("120", 120.), ("250", 80.)] {
            c.s.carrot_cmd = "SPEED".into();
            c.s.carrot_arg = arg.into();
            c.s.carrot_cmd_index += 1;
            let (speed, _, _) = c
                .carrot_command(Number::int(80.), Button::Unknown, false)
                .unwrap_or_else(|e| panic!("{arg:?}: {e:?}"));
            assert_eq!(speed.value, expected, "{arg:?}");
        }
    }

    /// One short press (pressed and released in one frame) while engaged;
    /// returns the log line it left.
    fn press(c: &mut super::CruiseCarrot, button: Button) -> String {
        let mut message = capnp::message::Builder::new_default();
        let mut events = message
            .init_root::<super::car_state::Builder<'_>>()
            .init_button_events(2);
        for (index, pressed) in [(0, true), (1, false)] {
            let mut event = events.reborrow().get(index);
            event.set_type(button);
            event.set_pressed(pressed);
        }
        let cs = message
            .get_root_as_reader::<super::car_state::Reader<'_>>()
            .unwrap();
        c.update_buttons(cs, true, Number::int(80.), 1.).unwrap();
        c.s.log.clone()
    }

    /// carrot test_tesla_ring.py: the car's own set speed answers, and cruise never starts.
    #[test]
    fn with_the_speed_sync_a_ring_press_goes_to_the_car() {
        for (enabled, command, ticks) in [
            (true, "accelCruise", Some(1)),
            (true, "decelCruiseLong", Some(-5)),
            (false, "accelCruise", Some(1)),
            (true, "carrotCruise", None),
        ] {
            let mut c = super::super::pedals::tests::cruise();
            (c.speed_sync, c.pcm_cruise) = (true, true);
            (c.long_active, c.assistant_speed_valid) = (true, true);
            c.vehicle_remote = Some(command);
            let mut message = capnp::message::Builder::new_default();
            let mut cs = message.init_root::<super::car_state::Builder<'_>>();
            cs.reborrow().init_cruise_state().set_enabled(true);
            let cs = cs.into_reader();
            let speed = c.update_buttons(cs, enabled, Number::int(80.), 1.).unwrap();
            assert_eq!((speed.value, c.s._activate_cruise), (80., 0), "{command}");
            let press = c.speed_press.take();
            assert_eq!(press.map(|p| p.ticks), ticks, "{command}");
            assert!(press.is_none_or(|p| p.active == enabled && p.minimum == 30.));
            assert!(c.vehicle_remote.is_none());
            assert!(c.car_owns_set_speed());
        }
    }

    #[test]
    fn a_speed_step_outside_the_menu_is_the_installed_one() {
        let root = tempfile::tempdir().unwrap();
        let mut c = super::super::pedals::tests::cruise();
        c.params = openpilot_params::Params::open(root.path(), "d").unwrap();
        for (stored, steps) in [
            (None, (1, 10)),
            (Some("0"), (1, 10)),
            (Some("-5"), (1, 10)),
            (Some("101"), (1, 10)),
            (Some("5"), (5, 5)),
        ] {
            if let Some(stored) = stored {
                for key in ["CruiseSpeedUnitBasic", "CruiseSpeedUnit"] {
                    c.params.put(key, stored.as_bytes()).unwrap();
                }
            }
            c.update_params(true).unwrap();
            let read = (c.s._cruise_speed_unit_basic, c.s._cruise_speed_unit);
            assert_eq!(read, steps, "{stored:?}");
            press(&mut c, Button::AccelCruise);
            press(&mut c, Button::DecelCruise);
        }
    }

    /// joongyu01 cruise.py `"Lateral " + "enabled" if ... else "disabled"`:
    /// by precedence a switch-off logs "disabled" alone.
    #[test]
    fn a_lateral_switch_off_logs_disabled_as_on_my_branch() {
        let mut c = super::super::pedals::tests::cruise();
        c.s._lat_enabled = true;
        assert_eq!(press(&mut c, Button::LfaButton), "disabled");
        assert_eq!(press(&mut c, Button::LfaButton), "Lateral enabled");
        c.s._cancel_button_mode = 1;
        assert_eq!(press(&mut c, Button::Cancel), "disabled");
        assert!(!c.s._lat_enabled);
    }

    #[test]
    fn every_cancel_press_counts_also_when_the_cruise_is_cancelled() {
        let mut c = super::super::pedals::tests::cruise();
        c.s._cancel_button_count = 254;
        for (button, count) in [
            (Button::Cancel, 255),
            (Button::Cancel, 0),
            (Button::LfaButton, 0),
        ] {
            press(&mut c, button);
            assert_eq!(c.s._cancel_button_count, count);
            assert!(c.s._cruise_cancel_state);
        }
    }

    #[test]
    fn the_road_limit_counts_only_while_a_source_is_live() {
        // joongyu01/carrot-wip-dev `_live_road_limit` (AutoRoadSpeedOnEngage).
        let mut c = super::super::pedals::tests::cruise();
        let mut message = capnp::message::Builder::new_default();
        let mut cs = message.init_root::<super::car_state::Builder<'_>>();
        c.s.n_road_limit_speed = 80.;
        assert_eq!(
            c.live_road_limit(cs.reborrow_as_reader()),
            0.,
            "stale: the boot value or the last motorway limit"
        );
        c.s.road_limit_live = true;
        assert_eq!(c.live_road_limit(cs.reborrow_as_reader()), 80.);
        c.s.road_limit_live = false;
        cs.set_speed_limit(50.);
        assert_eq!(
            c.live_road_limit(cs.reborrow_as_reader()),
            50.,
            "the car's own limit fell before carrotMan's"
        );
        cs.set_speed_limit(100.);
        assert_eq!(
            c.live_road_limit(cs.reborrow_as_reader()),
            80.,
            "and it may not rise before carrotMan's"
        );
        cs.set_speed_limit(50.);
        // With a map link the limit is the car's own, and speedLimit can be a
        // camera's that is still two kilometres away.
        c.s.stock_limits.seen_link = true;
        assert_eq!(c.live_road_limit(cs.reborrow_as_reader()), 80.);
        // On a road without one the sign counts at once, not the confirmed one.
        cs.set_speed_limit(0.);
        c.s.cluster_limit_kph = 50.;
        assert_eq!(c.live_road_limit(cs.reborrow_as_reader()), 50.);
        c.s.cluster_limit_kph = 0.;
        c.s.stock_limits.seen_link = false;
        cs.set_speed_limit(50.);
        c.s.n_road_limit_speed = 0.;
        assert_eq!(c.live_road_limit(cs.reborrow_as_reader()), 0.);
        // No live source: the sign the cluster shows; live sources stay first.
        c.s.cluster_limit_kph = 50.;
        assert_eq!(c.live_road_limit(cs.reborrow_as_reader()), 50.);
        c.s.n_road_limit_speed = 40.;
        assert_eq!(c.live_road_limit(cs.reborrow_as_reader()), 40.);
        cs.set_speed_limit(0.);
        assert_eq!(
            c.live_road_limit(cs.reborrow_as_reader()),
            50.,
            "the road limit went stale"
        );
    }

    /// joongyu01 test_only_navigation_or_kisa_make_carrot_road_limit_live.
    #[test]
    fn only_navigation_or_kisa_make_the_carrot_road_limit_live() {
        for (active, external, live) in [
            (0, false, false),
            (1, false, true), // navigation app (1, 2 with SDI) / KISA (2)
            (2, false, true),
            (3, false, false), // stock-navi events keep an old value
            (4, false, false),
            (5, false, false),
            (6, false, false),
            (5, true, true), // an external route owns the limit during a bump event
        ] {
            assert_eq!(
                super::road_limit_live(active, external),
                live,
                "{active} {external}"
            );
        }
    }

    #[test]
    fn the_cluster_sign_is_held_150_m_after_it_blanks_and_not_by_time() {
        let mut c = super::super::pedals::tests::cruise();
        c.update_cluster_limit(50., 10.);
        assert_eq!(c.s.cluster_limit_kph, 50.);
        for _ in 0..1000 {
            c.update_cluster_limit(0., 0.); // a stop never expires the sign
        }
        assert_eq!(c.s.cluster_limit_kph, 50.);
        for _ in 0..1490 {
            c.update_cluster_limit(0., 10.); // 149 m at 10 m/s, 100 Hz
        }
        assert_eq!(c.s.cluster_limit_kph, 50.);
        for _ in 0..20 {
            c.update_cluster_limit(0., 10.); // past 150 m
        }
        assert_eq!(c.s.cluster_limit_kph, 0.);
        c.update_cluster_limit(40., 10.); // a new sign replaces it at once
        assert_eq!(c.s.cluster_limit_kph, 40.);
    }

    /// joongyu01 test_gap_button_reduction_and_oem_gap.
    #[test]
    fn the_gap_button_cycles_openpilot_longs_own_gap() {
        // (openpilot long, CruiseGapLevels, pcmCruiseGap, current, expected)
        for (long, requested, pcm_gap, current, expected) in [
            (true, 2, 4, 3, 1),  // reducing from TF4 enters TF2 on the next press
            (true, 4, 3, 0, 3),  // the camera's gap is still old on the release frame
            (true, 4, 4, 3, 2),  // at TF4 with the camera still at 4: one step down
            (false, 2, 4, 0, 3), // stock ACC owns its gap cycle
            (false, 2, 0, 0, 3),
            (true, 4, 9, 0, 3), // invalid OEM values cannot create an invalid enum
        ] {
            let root = tempfile::tempdir().unwrap();
            let params = openpilot_params::Params::open(root.path(), "d").unwrap();
            for (key, value) in [
                ("LongitudinalPersonalityMax", 4),
                ("CruiseGapLevels", requested),
                ("LongitudinalPersonality", current),
            ] {
                params.put(key, value.to_string().as_bytes()).unwrap();
            }
            let mut c = super::CruiseCarrot {
                params,
                openpilot_longitudinal: long,
                ..super::super::pedals::tests::cruise()
            };
            let mut message = capnp::message::Builder::new_default();
            let mut cs = message.init_root::<super::car_state::Builder<'_>>();
            cs.set_pcm_cruise_gap(pcm_gap);
            let mut events = cs.init_button_events(2);
            for (index, pressed) in [(0, true), (1, false)] {
                let mut event = events.reborrow().get(index);
                event.set_type(Button::GapAdjustCruise);
                event.set_pressed(pressed);
            }
            let cs = message
                .get_root_as_reader::<super::car_state::Reader<'_>>()
                .unwrap();
            c.update_buttons(cs, true, Number::int(80.), 1.).unwrap();
            assert_eq!(
                c.take_param_writes(),
                [(
                    "LongitudinalPersonality".to_owned(),
                    expected.to_string().into_bytes()
                )],
                "{long} {requested} {pcm_gap} {current}"
            );
        }
    }

    #[test]
    fn the_held_gap_button_changes_the_mode_that_is_in_use() {
        for (engine_mode, key, values) in [
            (false, "MyDrivingMode", ["3", "4", "1"]),
            (true, "VirtualShiftRange", ["1", "2", "0"]),
        ] {
            let root = tempfile::tempdir().unwrap();
            let params = openpilot_params::Params::open(root.path(), "d").unwrap();
            params.put(key, values[0].as_bytes()).unwrap();
            let mut c = super::CruiseCarrot {
                params,
                openpilot_longitudinal: true,
                ..super::super::pedals::tests::cruise()
            };
            c.s.engine_mode = engine_mode;
            for next in &values[1..] {
                for (cycle, pressed) in (0..200).map(|cycle| (cycle, cycle < 150)) {
                    let mut message = capnp::message::Builder::new_default();
                    let mut cs = message.init_root::<super::car_state::Builder<'_>>();
                    if cycle == 0 || cycle == 150 {
                        let mut event = cs.reborrow().init_button_events(1).get(0);
                        event.set_type(Button::GapAdjustCruise);
                        event.set_pressed(pressed);
                    }
                    let cs = message
                        .get_root_as_reader::<super::car_state::Reader<'_>>()
                        .unwrap();
                    c.update_buttons(cs, true, Number::int(80.), 1.).unwrap();
                }
                let written = c.take_param_writes();
                assert_eq!(written, [(key.to_owned(), next.as_bytes().to_vec())]);
                c.params.put(key, next.as_bytes()).unwrap();
            }
        }
    }
}
