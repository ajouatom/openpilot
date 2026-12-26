//! Active compact HUD composition from mici/onroad/hud_renderer.py (MIT).
mod engine;
mod obd_side;
mod panel;
mod side;
mod side_fit;
mod speed_calib;
mod usage_bars;
mod wheel;
use super::turn_intent::TurnIntent;
use crate::{
    context::Context,
    onroad::hud::{can_badge, common},
    paint,
    state::messages,
};
use openpilot_cereal::car_capnp::car_state::GearShifter;
use openpilot_ui_framework::{
    animation::Filter,
    assets::Texture,
    canvas::Canvas,
    draw::Draw,
    geometry::Rect,
    widget::{Frame, RenderResult, Widget, WidgetState},
    Error,
};

#[derive(serde::Serialize)]
pub struct Snapshot {
    pub cruise_set: bool,
    pub cruise_available: bool,
    pub set_speed: f64,
    pub changed: f64,
    pub speed: f64,
    pub cluster_seen: bool,
    pub engaged: bool,
    pub torque: f64,
    pub wheel_alpha: f64,
    pub animation_text: String,
    pub animation_time: f64,
    pub turn: super::turn_intent::Snapshot,
}
type TrafficInfo = (String, String, Option<f64>);
type OverlayKey = (
    Option<crate::overlay_state::Key>,
    Option<TrafficInfo>,
    bool,
    bool,
    bool,
    Option<openpilot_mapsd::noo::State>,
    Option<bool>,
);

/// Hardwared reports the active default route. Never poll Wi-Fi, ping a host,
/// or keep a green icon from a stale deviceState.
fn wifi_status(context: &Context) -> Option<bool> {
    use openpilot_cereal::log_capnp::device_state::NetworkType;
    let messages = context.messages.borrow();
    let topic = messages.state.topic("deviceState").ok()?;
    if !topic.alive || !topic.valid || !topic.seen {
        return None;
    }
    let device = messages::device_state(&messages.state).ok()?;
    Some(device.get_network_type().ok()? == NetworkType::Wifi)
}

/// Reserve the actual link marks before fitting the usage graph. The final
/// slot is always kept clear for cabin recording, independently of DM.
fn wifi_slot(rect: Rect, badges: usize, wifi: Option<bool>) -> (Rect, f64) {
    let (left, pad) = match badges {
        0 => (439., 4.),
        1 => (421., 6.),
        _ => (408., 2.),
    };
    let shrink = if wifi == Some(false) { 4. } else { 0. };
    let size = 18. - shrink;
    let slot = Rect {
        x: rect.x + left + shrink,
        y: rect.y + (crate::mici::onroad::layout::HEADER - size) * 0.5,
        width: size,
        height: size,
    };
    (slot, f64::from(slot.x - pad))
}

pub struct Hud {
    noo: crate::onroad::hud::noo::NooHud,
    overlay: openpilot_ui_framework::overlay::PaintLayer<OverlayKey>,
    overlay_state: Option<crate::overlay_state::Shared>,
    traffic: Option<TrafficInfo>,
    state: WidgetState,
    context: Context,
    cruise_set: bool,
    cruise_available: bool,
    set_speed: f64,
    changed: f64,
    speed: f64,
    cluster_seen: bool,
    engaged: bool,
    top_icons: bool,
    lane_notice: bool,
    turn_area: Option<Rect>,
    critical: bool,
    debug_speed: bool,
    debug_traffic: bool,
    /// Right edge available to the current frame's diagnostic strip.
    badges_left: f64,
    /// Monotonic s until the names of the side column's numbers show
    /// (obd_side.rs).
    side_labels_until: f64,
    side_entry: obd_side::Entry,
    engine: engine::Engine,
    torque: Filter,
    wheel_alpha: Filter,
    wheel_y: Filter,
    set_alpha: Filter,
    turn: TurnIntent,
    wheel: Texture,
    wheel_critical: Texture,
    wheel_lane: Texture,
    wheel_cap: Texture,
    exclamation: Texture,
    cruise_text_last: String,
    animation_text: String,
    animation_time: f64,
    animation_started: f64,
}
impl Hud {
    pub fn new(context: Context, canvas: &mut Canvas, fps: f64) -> Result<Self, Error> {
        Ok(Self {
            noo: Default::default(),
            overlay: openpilot_ui_framework::overlay::PaintLayer::new(1),
            overlay_state: None,
            traffic: None,
            state: WidgetState::default(),
            turn: TurnIntent::new(context.clone(), canvas, fps)?,
            context,
            cruise_set: false,
            cruise_available: true,
            set_speed: 255.0,
            changed: 0.0,
            speed: 0.0,
            cluster_seen: false,
            engaged: false,
            top_icons: true,
            lane_notice: false,
            turn_area: None,
            critical: false,
            debug_speed: false,
            debug_traffic: false,
            badges_left: f64::INFINITY,
            side_labels_until: 0.0,
            side_entry: obd_side::Entry::default(),
            engine: engine::Engine::new(canvas, fps)?,
            torque: Filter::new(0.0, 0.1, fps),
            wheel_alpha: Filter::new(0.0, 0.05, fps),
            wheel_y: Filter::new(0.0, 0.1, fps),
            set_alpha: Filter::new(0.0, 0.1, fps),
            wheel: paint::texture(canvas, "icons_mici/carrot_wheel.png", (50, 50))?,
            wheel_critical: paint::texture(
                canvas,
                "icons_mici/carrot_wheel_critical.png",
                (50, 50),
            )?,
            wheel_lane: paint::texture(canvas, "icons_mici/carrot_wheel_lane.png", (100, 50))?,
            wheel_cap: paint::texture(canvas, "icons_mici/carrot_wheel_cap.png", (50, 50))?,
            exclamation: paint::texture(canvas, "icons_mici/exclamation_point.png", (44, 44))?,
            cruise_text_last: String::new(),
            animation_text: String::new(),
            animation_time: -1.,
            animation_started: 0.,
        })
    }
    pub fn set_overlay_state(&mut self, state: crate::overlay_state::Shared) {
        self.overlay_state = Some(state);
    }
    pub fn set_wheel_critical_icon(&mut self, critical: bool) {
        self.critical = critical;
    }
    pub(crate) fn set_lane_notice(&mut self, active: bool) {
        self.lane_notice = active;
    }
    pub fn set_can_draw_top_icons(&mut self, enabled: bool) {
        self.top_icons = enabled;
    }
    pub fn drawing_top_icons(&self) -> bool {
        self.set_alpha.x > 1e-2
    }
    pub fn set_debug(&mut self, speed: bool, traffic: bool) {
        self.debug_speed = speed;
        self.debug_traffic = traffic;
    }
    pub fn snapshot(&self) -> Snapshot {
        Snapshot {
            cruise_set: self.cruise_set,
            cruise_available: self.cruise_available,
            set_speed: self.set_speed,
            changed: self.changed,
            speed: self.speed,
            cluster_seen: self.cluster_seen,
            engaged: self.engaged,
            torque: self.torque.x,
            wheel_alpha: self.wheel_alpha.x,
            animation_text: self.animation_text.clone(),
            animation_time: self.animation_time,
            turn: self.turn.snapshot(),
        }
    }
    pub(crate) fn engine_screen(&self) -> Result<bool, Error> {
        Ok(self.engine_mode()?.is_some())
    }
    /// The next turn is written there; the lamp notice ends before it.
    pub(crate) fn set_turn(&mut self, turn: Option<Rect>) {
        self.turn_area = turn;
    }
    /// The running engine mode (VirtualShiftTest). None without a live carState,
    /// so that its screen never outlives the car.
    fn engine_mode(&self) -> Result<Option<engine::Reading>, Error> {
        let messages = self.context.messages.borrow();
        let topic = messages
            .state
            .topic("carState")
            .map_err(crate::Error::from)?;
        if !topic.alive || topic.receive_frame < self.context.ui.borrow().started_frame {
            return Ok(None);
        }
        let car = messages::car_state(&messages.state)?;
        let gear = car.get_virtual_gear();
        // Out of D the lever stands in for the gears: in P and N the pedal only
        // revs the engine, and the driver has to see which of the two it does.
        let lever = match car.get_gear_shifter() {
            Ok(GearShifter::Park) => "P",
            Ok(GearShifter::Reverse) => "R",
            Ok(GearShifter::Neutral) => "N",
            _ => "",
        };
        Ok((gear > 0).then(|| engine::Reading {
            gear,
            lever,
            auto: car.get_virtual_shift_auto(),
            range: car.get_virtual_shift_range(),
            rpm: car.get_virtual_rpm(),
            trial: car.get_virtual_shift_trial(),
        }))
    }
    /// The automatic request, its reason and the actual lamps are separate
    /// from navigation instructions. Reserve the left corner for VISION.
    fn indicator(&self, draw: &mut dyn Draw, right: f64) -> Result<(), Error> {
        let rect = self.state.rect;
        let now = (self.context.now_monotonic)();
        crate::indicator_display::draw_road_link(draw, now, rect)?;
        let left = if self.context.ui.borrow().slow.share_data {
            216.
        } else {
            127.
        };
        crate::indicator_display::draw(
            draw,
            now,
            f64::from(rect.x) + left,
            f64::from(rect.y + rect.height) - 42.,
            right - left,
            14.,
        )
    }
    fn animate(&mut self, draw: &mut dyn Draw) -> Result<(), Error> {
        use openpilot_ui_framework::geometry::Point;
        if self.animation_time <= 0. || self.animation_text.is_empty() {
            return Ok(());
        }
        let elapsed = (self.context.now_monotonic)() - self.animation_started;
        self.animation_time = (120. - 12. * (1. + elapsed * 20.)).max(0.);
        if !self.engaged || !self.cruise_set || self.animation_time <= 0. {
            return Ok(());
        }
        // Emphasize the change without drawing a second, oversized SET number.
        let [x, y] =
            panel::set_label(self.state.rect).map(crate::onroad::model_renderer::math::float);
        for side in [-1., 1.] {
            draw.line(
                Point {
                    x: x + 25. * side,
                    y,
                },
                Point {
                    x: x + 42. * side,
                    y,
                },
                2.,
                common::GREEN,
            )?;
        }
        Ok(())
    }
}
impl Widget for Hud {
    fn state(&self) -> &WidgetState {
        &self.state
    }
    fn state_mut(&mut self) -> &mut WidgetState {
        &mut self.state
    }
    fn update(&mut self, frame: &Frame<'_>, _: &mut dyn Draw) -> Result<(), Error> {
        self.traffic = self.traffic_info()?;
        self.wheel_alpha.update(255.0 * 0.95);
        self.wheel_y.update(0.0);
        let messages = self.context.messages.borrow();
        if messages
            .state
            .topic("carState")
            .map_err(crate::Error::from)?
            .receive_frame
            < self.context.ui.borrow().started_frame
        {
            self.cruise_set = false;
            self.set_speed = 255.0;
            self.speed = 0.0;
            return Ok(());
        }
        let car = messages::car_state(&messages.state)?;
        let controls = messages::controls_state(&messages.state)?;
        let cruise_cluster = f64::from(car.get_v_cruise_cluster());
        let set_speed = if cruise_cluster == 0.0 {
            f64::from(controls.get_deprecated().get_v_cruise())
        } else {
            cruise_cluster
        };
        let engaged = messages::selfdrive_state(&messages.state)?.get_enabled();
        if engaged && (set_speed != self.set_speed || !self.engaged) {
            self.changed = frame.now;
        }
        self.engaged = engaged;
        self.set_speed = set_speed;
        self.cruise_set = set_speed > 0.0 && set_speed < 255.0;
        self.cruise_available = set_speed != -1.0;
        let metric = self.context.ui.borrow().realtime.value.is_metric;
        let text = if self.engaged && self.cruise_set {
            format!(
                "{:.0}",
                self.set_speed * if metric { 1.0 } else { 0.621371 }
            )
        } else {
            "--".into()
        };
        if text != self.cruise_text_last {
            self.cruise_text_last = text.clone();
            if text != "--" {
                self.animation_text = text;
                self.animation_time = 120.;
                self.animation_started = (self.context.now_monotonic)();
            }
        }
        let cluster = f64::from(car.get_v_ego_cluster());
        self.cluster_seen |= cluster != 0.0;
        let speed = if self.cluster_seen {
            cluster
        } else {
            f64::from(car.get_v_ego())
        };
        self.speed = (speed * if metric { 3.6 } else { 3.6 * (1.0 / 1.609344) }).max(0.0);
        drop(messages);
        self.torque.update(common::torque(&self.context)?);
        Ok(())
    }
    fn paint(&mut self, frame: &Frame<'_>, draw: &mut dyn Draw) -> Result<RenderResult, Error> {
        if let Some(reading) = self.engine_mode()? {
            let speed = (
                self.speed,
                self.context.ui.borrow().realtime.value.is_metric,
            );
            self.engine
                .paint(draw, self.state.rect, frame.monotonic, speed, reading)?;
            // Clear of the gears.
            self.indicator(draw, 300.)?;
            return Ok(RenderResult::None);
        }
        self.engine.reset();
        self.noo.refresh(&self.context);
        let state = self
            .overlay_state
            .as_ref()
            .map(|s| s.borrow().clone())
            .unwrap_or_default();
        let wifi = wifi_status(&self.context);
        let key = (
            state.key.clone(),
            self.traffic.clone(),
            self.top_icons,
            self.lane_notice,
            self.critical,
            self.noo.state,
            wifi,
        );
        let mut overlay = std::mem::replace(
            &mut self.overlay,
            openpilot_ui_framework::overlay::PaintLayer::new(1),
        );
        let clock = self.context.now_monotonic.clone();
        let result = overlay.paint(
            draw,
            self.state.rect,
            key,
            state.control(frame.index),
            || clock(),
            |draw| {
                let rect = self.state.rect;
                draw.line(
                    openpilot_ui_framework::geometry::Point {
                        x: rect.x + crate::mici::onroad::layout::SPEED,
                        y: rect.y + crate::mici::onroad::layout::HEADER - 0.5,
                    },
                    openpilot_ui_framework::geometry::Point {
                        x: rect.x + rect.width,
                        y: rect.y + crate::mici::onroad::layout::HEADER - 0.5,
                    },
                    1.,
                    crate::paint::color(56, 80, 92, 255),
                )?;
                self.panel(draw)?;
                self.draw_wheel(frame, draw)?;
                let model = common::badge(&self.context, draw, rect)?;
                can_badge::paint(&self.context, draw, rect, model)?;
                let phone = if let Some(icon) =
                    model.filter(|b| b.y < rect.y + crate::mici::onroad::layout::HEADER)
                {
                    Some(icon)
                } else if self.noo.state.is_none() && model.is_none() {
                    // Absent phone: no inference about the internal model or
                    // navigation provider. The grey slash is purely a status mark.
                    let icon = common::status_box(rect, None);
                    common::status_mark(
                        draw,
                        icon,
                        common::StatusMark::PhoneOff,
                        paint::color(182, 197, 207, 230),
                    )?;
                    Some(icon)
                } else {
                    None
                };
                let icons = usize::from(phone.is_some()) + usize::from(self.noo.state.is_some());
                let (wifi_box, right) = wifi_slot(rect, icons, wifi);
                self.badges_left = right;
                self.side(draw)?;
                let tint = match wifi {
                    Some(true) => crate::paint::color(70, 229, 155, 255),
                    Some(false) => crate::paint::color(183, 193, 210, 230),
                    None => crate::paint::color(130, 140, 155, 175),
                };
                common::status_mark(
                    draw,
                    wifi_box,
                    common::StatusMark::Wifi {
                        disconnected: wifi == Some(false),
                    },
                    tint,
                )?;
                self.noo.paint(draw, rect, phone, false)
            },
        );
        self.overlay = overlay;
        result?;
        self.animate(draw)?;
        // Session state changes independently of the cached HUD and lamp activity.
        wheel::cancel_arrows(
            &self.context.messages.borrow().state,
            self.state.rect,
            frame.monotonic,
            |from, to, thick, ink| draw.line(from, to, thick, ink),
        )?;
        let right = self
            .turn_area
            .map_or(397., |turn| f64::from(turn.x - self.state.rect.x) - 4.);
        self.indicator(draw, right.min(397.))?;
        Ok(RenderResult::None)
    }
}

#[cfg(test)]
mod layout_tests {
    use super::*;
    #[test]
    fn usage_stops_before_link_marks_and_recording() {
        let rect = Rect {
            x: 36.,
            y: 7.,
            width: 476.,
            height: 240.,
        };
        let phone = common::status_box(rect, None);
        let route = common::status_box(rect, Some(phone));
        assert!(phone.x + phone.width < rect.x + 467. - 5.);
        for (count, next, online) in [
            (2, route.x, 406.),
            (1, phone.x, 415.),
            (0, rect.x + 462., 435.),
        ] {
            for (net, extra) in [(Some(true), 0.), (None, 0.), (Some(false), 4.)] {
                let (slot, end) = wifi_slot(rect, count, net);
                assert_eq!(end - f64::from(rect.x), online + extra);
                assert_eq!(slot.y + slot.height / 2., phone.y + phone.height / 2.);
                assert!(end < f64::from(slot.x));
                assert!(slot.x + slot.width < next);
            }
        }
    }
}
