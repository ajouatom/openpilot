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
// The compact HUD has 476 px beside the 60 px OBD strip. Keep this column
// fixed even when the third digit, a slowdown or a junction appears.
pub(super) fn set_label(rect: Rect) -> [f64; 2] {
    [
        f64::from(rect.x) + 226.,
        f64::from(rect.y + rect.height) - 140.,
    ]
}

fn distinct_target(speeds: &SetSpeed<'_>, active: bool, scale: f64) -> Option<f64> {
    speeds.plan_target(active).filter(|target| {
        (target * scale).round_ties_even() != (speeds.set_speed_kph * scale).round_ties_even()
    })
}

fn fitted_size(draw: &dyn Draw, text: &str, size: f64, width: f64) -> f64 {
    let measured = f64::from(text_layout::measure(draw, Font::Display, text, size, 0.).x);
    size * (width / measured.max(width))
}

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
        style::text(
            draw,
            Text {
                value: &speed,
                position: [x + 78., y + 49.],
                size: 64.,
                font: Font::Display,
                color: WHITE,
                anchor: Anchor::Center,
                border: 2.0,
                shadow: 3.0,
                y_offset: 0.0,
            },
        )?;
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
                    (y + height * 0.05 - f64::from(measured.y) * 0.5 - 15.0).trunc(),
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
        let [cx, top] = set_label(rect);
        common::styled(draw, "SET", [cx, top], 18., GREEN, Anchor::Center)?;
        common::styled(draw, &set, [cx, top + 36.], 40., GREEN, Anchor::Center)?;

        let target = if self.debug_speed {
            Some(111.)
        } else {
            distinct_target(
                &speeds,
                self.engaged && self.cruise_set && plan.alive && plan.valid,
                speed_scale,
            )
        };
        if let Some(target) = target {
            // The plan already includes temporary caps. Never substitute the preview speed.
            let reason = speeds.compute();
            let matches = reason.active && (target - reason.speed_kph).abs() < 0.5;
            let tint = if matches {
                match reason.speed_color_mode {
                    2 => color(255, 165, 0, 230),
                    3 => slots::LAVENDER,
                    4 => color(244, 172, 54, 230),
                    _ => GREEN,
                }
            } else {
                WHITE
            };
            let row = top + 78.;
            common::styled(draw, "TGT", [cx - 31., row], 16., tint, Anchor::RightCenter)?;
            common::styled(
                draw,
                &format!("{:.0}", target * speed_scale),
                [cx, row],
                24.,
                tint,
                Anchor::Center,
            )?;
            if matches {
                let size = fitted_size(draw, &reason.label, 17., 62.);
                common::styled(
                    draw,
                    &reason.label,
                    [cx + 31., row],
                    size,
                    tint,
                    Anchor::LeftCenter,
                )?;
            }
        }
        // The junction is independent of SET and TGT. Keep both lines clear
        // of the status marks above, the recording dot to the right and the gear below.
        let junction = presentation::vehicle_navi_junction(
            u64::from(man.get_vehicle_navi_junction_type()),
            u64::from(man.get_vehicle_navi_junction_side()),
            f64::from(man.get_vehicle_navi_junction_distance()),
        );
        if let Some((kind, distance)) = junction.rsplit_once(' ') {
            for (text, cy) in [(kind, top + 15.), (distance, top + 40.)] {
                let size = fitted_size(draw, text, 19., 84.);
                common::styled(
                    draw,
                    text,
                    [cx + 89., cy],
                    size,
                    slots::LAVENDER,
                    Anchor::Center,
                )?;
            }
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_distinct_live_targets_use_the_second_row() {
        let mut speeds = SetSpeed {
            cruise_target: Some(115.),
            desired_speed: Some(40.),
            source: "hda_ramp",
            provider: "",
            set_speed_kph: 115.,
            max_label: "",
            vehicle_navi_active: false,
        };
        for same in [114.6, 115., 115.4] {
            speeds.cruise_target = Some(same);
            assert_eq!(distinct_target(&speeds, true, 1.), None);
        }
        for target in [0., 30., 40., 100., 120.] {
            speeds.cruise_target = Some(target);
            assert_eq!(distinct_target(&speeds, true, 1.), Some(target));
            assert_eq!(distinct_target(&speeds, false, 1.), None);
        }
        // 100 and 99.4 km/h round to 62 mph, but remain distinct in metric.
        speeds.set_speed_kph = 100.;
        speeds.cruise_target = Some(99.4);
        assert_eq!(distinct_target(&speeds, true, 0.621371), None);
        assert_eq!(distinct_target(&speeds, true, 1.), Some(99.4));
        for missing in [None, Some(255.), Some(f64::NAN)] {
            speeds.cruise_target = missing;
            assert_eq!(distinct_target(&speeds, true, 1.), None);
        }
    }
}
