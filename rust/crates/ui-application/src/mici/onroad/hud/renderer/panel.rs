use super::*;
use crate::onroad::model_renderer::math;
use crate::{
    onroad::hud::{
        common::{GREEN, WHITE},
        presentation::{self, SetSpeed},
        slots,
        style::{self, Anchor, Text},
    },
    paint::{color, Image},
    params::Read,
};
use openpilot_ui_framework::{
    draw::RoundedOutline,
    geometry::{Point, Rect},
    text::Font,
    text_layout,
};
impl Hud {
    pub(super) fn panel(&self, draw: &mut dyn Draw) -> Result<(), Error> {
        let rect = self.state.rect;
        let width = f64::from(self.speed_bg.width);
        let height = f64::from(self.speed_bg.height);
        let x = (f64::from(rect.x) + 10.0).trunc();
        let y = (f64::from(rect.y) + f64::from(rect.height) - height - 10.0).trunc();
        paint::image(
            draw,
            Image {
                texture: self.speed_bg,
                rect: Rect {
                    x: math::float(x),
                    y: math::float(y),
                    width: self.speed_bg.width,
                    height: self.speed_bg.height,
                },
                origin: Point::default(),
                rotation: 0.0,
                tint: WHITE,
            },
        )?;
        let speed = if self.debug_speed {
            "123".into()
        } else {
            format!("{:.0}", self.speed)
        };
        let measured = text_layout::measure(draw, Font::Display, &speed, 80.0, 0.0);
        let speed_y = (y + height * 0.48 - f64::from(measured.y) * 0.5).trunc() - 2.0;
        let true_speed = {
            let ui = self.context.ui.borrow();
            let metric = ui.realtime.value.is_metric;
            speed_calib::true_speed_text(self.v_ego, ui.slow.gps_speed_ratio, metric)
        };
        // GpsSpeedCalib: while the true speed shows under it, the big number
        // is smaller and 16 px higher (so is the drive mode).
        let (speed_size, lift) = if true_speed.is_empty() {
            (80.0, 0.0)
        } else {
            (72.0, 16.0)
        };
        style::text(
            draw,
            Text {
                value: &speed,
                position: [x + 18.0, speed_y - lift],
                size: speed_size,
                font: Font::Display,
                color: WHITE,
                anchor: Anchor::LeftTop,
                border: 2.0,
                shadow: 3.0,
                y_offset: 0.0,
            },
        )?;
        if !true_speed.is_empty() {
            let big = text_layout::measure(draw, Font::Display, &speed, speed_size, 0.0);
            let small = text_layout::measure(draw, Font::Display, &true_speed, 36.0, 0.0);
            // Centred under the big number, 8 px above its unlifted place.
            let centred = x + 18.0 + (f64::from(big.x) - f64::from(small.x)) * 0.5;
            style::text(
                draw,
                Text {
                    value: &true_speed,
                    position: [
                        (x + 4.0).max(centred.trunc()),
                        (speed_y - 8.0 + f64::from(big.y) - 14.0).trunc(),
                    ],
                    size: 36.0,
                    font: Font::Display,
                    color: color(210, 210, 210, 235),
                    anchor: Anchor::LeftTop,
                    border: 1.0,
                    shadow: 2.0,
                    y_offset: 0.0,
                },
            )?;
        }
        let (mode, tint) = if self.debug_speed {
            ("safe".into(), GREEN)
        } else {
            common::driving_mode(&self.context)?
        };
        if !mode.is_empty() {
            let measured = text_layout::measure(draw, Font::SemiBold, &mode, 25.0, 0.0);
            common::styled(
                draw,
                &mode,
                [
                    x + 5.0,
                    (y + height * 0.05 - f64::from(measured.y) * 0.5 - 15.0).trunc() - lift,
                ],
                25.0,
                tint,
                Anchor::LeftTop,
            )?;
        }
        let metric = self.context.ui.borrow().realtime.value.is_metric;
        let speed_scale = if metric { 1.0 } else { 0.621371 };
        let set = if self.debug_speed {
            "123".into()
        } else if self.engaged && self.cruise_set {
            format!("{:.0}", self.set_speed * speed_scale)
        } else {
            "--".into()
        };
        let messages = self.context.messages.borrow();
        let man = messages::carrot_man(&messages.state)?;
        let source = man
            .get_desired_source()
            .map_err(crate::Error::from)?
            .to_str()
            .map_err(crate::Error::from)?;
        let speeds = SetSpeed {
            cruise_target: Some(f64::from(
                messages::longitudinal_plan(&messages.state)?.get_cruise_target(),
            )),
            desired_speed: Some(f64::from(man.get_desired_speed())),
            source,
            // carrot labels the reason alone ("cam", not "HDA cam").
            provider: "",
            set_speed_kph: self.set_speed,
            max_label: &self.context.tr("MAX"),
            vehicle_navi_active: false,
        };
        let plan = messages
            .state
            .topic("longitudinalPlan")
            .map_err(crate::Error::from)?;
        let target =
            speeds.plan_target(self.engaged && self.cruise_set && plan.alive && plan.valid);
        let reason = speeds.compute();
        let reason_matches =
            reason.active && target.is_some_and(|v| (v - reason.speed_kph).abs() < 0.5);
        let tint = if reason_matches {
            match reason.speed_color_mode {
                2 => color(255, 165, 0, 230),
                3 => color(199, 125, 255, 230),
                4 => color(244, 172, 54, 230),
                _ => GREEN,
            }
        } else {
            WHITE
        };
        let target_text = if self.debug_speed {
            Some("111".to_owned())
        } else {
            target.map(|v| format!("{:.0}", v * speed_scale))
        };
        let right = x + width * 0.90 + 50.0;
        for (value, label, cx, ink) in [
            (Some(set.as_str()), "SET", x + width * 0.76, GREEN),
            (target_text.as_deref(), "TGT", right, tint),
        ] {
            let Some(value) = value else { continue };
            for (text, size, cy) in [(value, 40.0, y + height * 0.25), (label, 22.0, y - 6.0)] {
                let measured = text_layout::measure(draw, Font::Display, text, size, 0.0);
                common::styled(
                    draw,
                    text,
                    [
                        (cx - f64::from(measured.x) * 0.5).trunc(),
                        (cy - f64::from(measured.y) * 0.5).trunc(),
                    ],
                    size,
                    ink,
                    Anchor::LeftTop,
                )?;
            }
        }
        // Reserve the third column for a distinct curve preview or the reason.
        let curve = slots::navi_curve(
            man.get_vehicle_navi_curve_current_speed(),
            man.get_vehicle_navi_curve_is_ramp(),
            speed_scale,
        )
        .filter(|slot| {
            !reason_matches
                || !slots::curve_family(&reason.label)
                || Some(&slot.value) != target_text.as_ref()
        });
        if reason_matches {
            common::styled(
                draw,
                &reason.label,
                [right + 83.0, y + if curve.is_some() { 66.0 } else { 27.0 }],
                20.0,
                tint,
                Anchor::Center,
            )?;
        }
        if let Some(slot) = curve {
            for (text, size, ratio, shift) in [
                (&slot.value, 34.0, 0.25, 0.0),
                (&slot.label, 24.0, 0.10, -20.0),
            ] {
                let measured = text_layout::measure(draw, Font::Display, text, size, 0.0);
                common::styled(
                    draw,
                    text,
                    [
                        (x + width * 0.90 - f64::from(measured.x) * 0.5 + 125.0).trunc(),
                        (y + height * ratio - f64::from(measured.y) * 0.5 + shift).trunc(),
                    ],
                    size,
                    slot.color,
                    Anchor::LeftTop,
                )?;
            }
        }
        // Stock-navi fork/merge ("<- FORK 300m"), above the reason slot.
        let junction = presentation::vehicle_navi_junction(
            u64::from(man.get_vehicle_navi_junction_type()),
            u64::from(man.get_vehicle_navi_junction_side()),
            f64::from(man.get_vehicle_navi_junction_distance()),
        );
        if !junction.is_empty() {
            let measured = text_layout::measure(draw, Font::Display, &junction, 22.0, 0.0);
            common::styled(
                draw,
                &junction,
                [
                    (x + width * 0.90 - f64::from(measured.x) * 0.5 + 50.0).trunc(),
                    y - 38.0,
                ],
                22.0,
                slots::LAVENDER,
                Anchor::LeftTop,
            )?;
        }
        let gap = match self.context.params.integer("LongitudinalPersonality") {
            Ok(value) => i64::from(value) + 1,
            Err(_) => 8,
        };
        common::styled(
            draw,
            &gap.to_string(),
            [(x + width * 0.90).trunc(), (y + height * 0.82).trunc()],
            28.0,
            WHITE,
            Anchor::Center,
        )?;
        let topic = messages
            .state
            .topic("carrotNavi")
            .map_err(crate::Error::from)?;
        let connected =
            topic.alive && topic.valid && messages::carrot_navi(&messages.state)?.get_connected();
        let remote = man
            .get_remote()
            .map_err(crate::Error::from)?
            .to_str()
            .map_err(crate::Error::from)?;
        // navigation_status_presentation: any external navigation connection
        // shows NAVI, else available stock navigation vNAVI (no guidance state).
        let status = if presentation::external_connected(remote, connected) {
            Some(("NAVI", color(244, 172, 54, 230)))
        } else {
            man.get_vehicle_navi_available()
                .then_some(("vNAVI", slots::LAVENDER))
        };
        if let Some((text, tint)) = status {
            style::text(
                draw,
                Text {
                    value: text,
                    position: [
                        (x + width * 0.60 - 26.0).trunc(),
                        (y + height * 0.82).trunc(),
                    ],
                    size: 26.0,
                    font: Font::Display,
                    color: tint,
                    anchor: Anchor::LeftTop,
                    border: 1.0,
                    shadow: 8.0,
                    y_offset: 0.0,
                },
            )?;
        }
        drop(messages);
        let gear = common::gear(&self.context)?;
        let box_ = Rect {
            x: math::float((x + width - 44.0 - 14.0 + 70.0).trunc()),
            y: math::float((y + height * 0.50).trunc()),
            width: 44.0,
            height: 54.0,
        };
        draw.rounded_segments(box_, 0.2, 8, color(0, 0, 0, 120), false)?;
        draw.rounded_outline(
            box_,
            RoundedOutline {
                roundness: 0.2,
                segments: 8,
                thickness: 3.0,
                color: GREEN,
            },
        )?;
        let measured = text_layout::measure(draw, Font::Display, &gear, 44.0, 0.0);
        paint::text(
            draw,
            Point {
                x: box_.x + (box_.width - measured.x) * 0.5,
                y: box_.y + (box_.height - measured.y) * 0.5,
            },
            paint::Text {
                value: &gear,
                font: Font::Display,
                size: 44.0,
                color: WHITE,
                spacing: 0.0,
            },
        )
    }
}
