use super::*;
use crate::onroad::model_renderer::math;
use crate::{
    onroad::hud::{
        common::{GREEN, WHITE},
        compact,
        presentation::{ColorMode, Navigation},
        slots::{fit, Slot, Slots, LAVENDER},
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

const SPEED_FONT: f64 = 40.;
const SPEED_HEIGHT: f64 = 44.;
const LABEL_HEIGHT: f64 = 19.;
const CELL_WIDTH: f64 = 54.;

pub(super) struct SpeedRow {
    cruise_x: f64,
    centers: [Option<f64>; 2],
    gear_y: f64,
}

impl SpeedRow {
    pub(super) fn new(rect: Rect, width: f64, height: f64) -> Self {
        let original = (f64::from(rect.x) + 10.).trunc() + width * 0.76;
        let gear_y = (f64::from(rect.y) + f64::from(rect.height) - height * 0.5 - 5.).trunc();
        // Widen towards the left. Keep the existing narrow-screen guards, 6 px
        // between hints and 7 px to the DM/NOO column, including when one is empty.
        let extra = CELL_WIDTH - compact::SLOT_WIDTH;
        let [reason, curve] = compact::speed_cells(rect, original, gear_y);
        Self {
            cruise_x: original - 2. * extra,
            centers: [
                reason.map(|[x, _]| x - 1.5 * extra),
                curve.map(|[x, _]| x - 0.5 * extra),
            ],
            gear_y,
        }
    }

    fn center_y(&self) -> f64 {
        // Allow for the text shadow (3), the gear outline (3) and 2 clear pixels.
        self.gear_y - 8. - SPEED_HEIGHT / 2.
    }

    pub(super) fn label_top(&self) -> f64 {
        self.center_y() - SPEED_HEIGHT / 2. - 6. - LABEL_HEIGHT
    }

    fn current_width(&self, left: f64) -> f64 {
        self.cruise_x - compact::CRUISE_WIDTH / 2. - 8. - left
    }

    fn draw_hint(&self, draw: &mut dyn Draw, center: f64, slot: &Slot) -> Result<(), Error> {
        let tint = match slot.color_mode {
            2 => color(255, 165, 0, 230),
            3 => LAVENDER,
            4 => color(244, 172, 54, 230),
            _ => GREEN,
        };
        for (text, size, center_y, max_height) in [
            (
                &slot.label,
                18.,
                self.label_top() + LABEL_HEIGHT / 2.,
                LABEL_HEIGHT,
            ),
            (&slot.value, SPEED_FONT, self.center_y(), SPEED_HEIGHT),
        ] {
            let size = fit(draw, text, size, CELL_WIDTH, max_height);
            common::styled(draw, text, [center, center_y], size, tint, Anchor::Center)?;
        }
        Ok(())
    }

    fn draw_set(&self, draw: &mut dyn Draw, set: &str, pulse: f64) -> Result<(), Error> {
        let size = fit(
            draw,
            set,
            SPEED_FONT + 8. * pulse,
            compact::CRUISE_WIDTH,
            SPEED_HEIGHT + 8. * pulse,
        );
        style::text(
            draw,
            Text {
                value: set,
                position: [self.cruise_x, self.center_y() + 3. * pulse],
                size,
                font: Font::Display,
                color: GREEN,
                anchor: Anchor::Center,
                border: 1. + 2. * pulse,
                shadow: 3.,
                y_offset: 0.,
            },
        )
    }
}

impl Hud {
    // Draw the changing set speed once, outside the cached layer. The pulse stays
    // in its column even at its largest, clear of the junction and both hints.
    pub(super) fn draw_cruise(&mut self, draw: &mut dyn Draw, row: &SpeedRow) -> Result<(), Error> {
        if self.animation_time > 0. {
            let elapsed = (self.context.now_monotonic)() - self.animation_started;
            self.animation_time = (120. - 12. * (1. + elapsed * 20.)).max(0.);
        }
        let set = if self.debug_speed {
            "123"
        } else if self.engaged && self.cruise_set {
            self.cruise_text_last.as_str()
        } else {
            "--"
        };
        let pulse = if set == self.animation_text.as_str() {
            (self.animation_time / 100.).clamp(0., 1.)
        } else {
            0.
        };
        row.draw_set(draw, set, pulse)
    }

    pub(super) fn panel(&self, draw: &mut dyn Draw, row: &SpeedRow) -> Result<(), Error> {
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
        let speed_x = x + 18.;
        let speed_size = fit(draw, &speed, 80., row.current_width(speed_x), 93.);
        let measured = text_layout::measure(draw, Font::Display, &speed, speed_size, 0.0);
        style::text(
            draw,
            Text {
                value: &speed,
                position: [
                    speed_x,
                    (y + height * 0.48 - f64::from(measured.y) * 0.5).trunc(),
                ],
                size: speed_size,
                font: Font::Display,
                color: WHITE,
                anchor: Anchor::LeftTop,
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
        let mut mode_width = 0.;
        if !mode.is_empty() {
            let mode_size = fit(draw, &mode, 25., compact::MODE_WIDTH, 25.);
            let measured = text_layout::measure(draw, Font::Display, &mode, mode_size, 0.0);
            mode_width = f64::from(measured.x);
            common::styled(
                draw,
                &mode,
                [
                    x + 5.0,
                    (y + height * 0.05 - f64::from(measured.y) * 0.5 - 15.0).trunc(),
                ],
                mode_size,
                tint,
                Anchor::LeftTop,
            )?;
        }
        let metric = self.context.ui.borrow().realtime.value.is_metric;
        let speed_scale = if metric { 1.0 } else { 0.621371 };
        let messages = self.context.messages.borrow();
        let man = messages::carrot_man(&messages.state)?;
        let slots = Slots::from_messages(
            &messages.state,
            man,
            self.set_speed,
            speed_scale,
            (self.context.now_monotonic)(),
            self.debug_speed,
        )?;
        for (slot, cell) in [slots.reason, slots.curve].into_iter().zip(row.centers) {
            let (Some(slot), Some(center)) = (slot, cell) else {
                continue;
            };
            row.draw_hint(draw, center, &slot)?;
        }
        if !slots.junction.is_empty() {
            let (center, span) = compact::junction_cell(x, mode_width);
            let size = fit(draw, &slots.junction, 19., span, 20.);
            common::styled(
                draw,
                &slots.junction,
                [center, y + 1.],
                size,
                LAVENDER,
                Anchor::CenterBottom,
            )?;
        }
        let gap = if self.context.ui.borrow().slow.car.is_some_and(|car| car.ka4_stock) {
            let topic = messages.state.topic("carState").map_err(crate::Error::from)?;
            let car = messages::car_state(&messages.state)?;
            let bars = car.get_pcm_cruise_gap();
            if topic.alive && topic.valid && car.get_can_valid() && (1..=4).contains(&bars) {
                bars.to_string()
            } else {
                "–".to_owned()
            }
        } else {
            match self.context.params.integer("LongitudinalPersonality") {
                Ok(value) => (i64::from(value) + 1).to_string(),
                Err(_) => "8".to_owned(),
            }
        };
        let gap_center = [(x + width * 0.90).trunc(), (y + height * 0.82).trunc()];
        let gap_size = fit(draw, &gap, 28., 22., 35.);
        common::styled(draw, &gap, gap_center, gap_size, WHITE, Anchor::Center)?;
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
        let navigation = Navigation {
            vehicle_available: man.get_vehicle_navi_available(),
            external_active: crate::onroad::hud::presentation::external_connected(
                remote, connected,
            ),
            owner: man
                .get_navi_owner()
                .map_err(crate::Error::from)?
                .to_str()
                .map_err(crate::Error::from)?,
            lifecycle: man
                .get_navi_lifecycle()
                .map_err(crate::Error::from)?
                .to_str()
                .map_err(crate::Error::from)?,
        };
        if let Some((text, mode)) = navigation.status() {
            let left = (x + width * 0.60 - 26.)
                .trunc()
                .max(speed_x + f64::from(measured.x) + 7.);
            let size = fit(draw, text, 26., gap_center[0] - 20. - left, 28.);
            style::text(
                draw,
                Text {
                    value: text,
                    position: [left, gap_center[1] - 3.],
                    size,
                    font: Font::Display,
                    color: if mode == ColorMode::Vehicle {
                        color(199, 125, 255, 230)
                    } else {
                        color(244, 172, 54, 230)
                    },
                    anchor: Anchor::LeftTop,
                    border: 1.0,
                    shadow: 3.0,
                    y_offset: 0.0,
                },
            )?;
        }
        drop(messages);
        let gear = common::gear(&self.context)?;
        let box_ = Rect {
            x: math::float((x + width - 44.0 - 14.0 + 70.0).trunc()),
            y: math::float(row.gear_y),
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
        let gear_size = fit(draw, &gear, 44., 40., 52.);
        let measured = text_layout::measure(draw, Font::Display, &gear, gear_size, 0.0);
        paint::text(
            draw,
            Point {
                x: box_.x + (box_.width - measured.x) * 0.5,
                y: box_.y + (box_.height - measured.y) * 0.5,
            },
            paint::Text {
                value: &gear,
                font: Font::Display,
                size: gear_size,
                color: WHITE,
                spacing: 0.0,
            },
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_ui_framework::{draw::TextDraw, text::Measure};
    use std::collections::HashMap;

    // Record every pass of style::text, including the 8 outline offsets and shadow.
    #[derive(Default)]
    struct Recorder {
        scale: f64,
        ink: HashMap<String, [f32; 5]>,
    }

    impl Measure for Recorder {
        fn measure(&self, _: Font, text: &str, size: f32, _: f32) -> Point {
            // KaiGenGothicKR-Bold, 48 px atlas. The digits are tabular.
            let units: f32 = text
                .chars()
                .map(|c| match c {
                    '0'..='9' | 'a' => 28_f32,
                    'm' => 46.,
                    'r' => 20.,
                    'p' | 'u' => 30.,
                    'c' => 25.,
                    'e' | 'v' => 27.,
                    _ if c.is_ascii() => 32.,
                    _ => 48.,
                })
                .sum();
            Point {
                x: units * size / 48.,
                y: size,
            }
        }
    }

    impl Draw for Recorder {
        fn font_scale(&self) -> f64 {
            self.scale
        }
        fn text(&mut self, text: TextDraw<'_>) -> Result<(), Error> {
            let size = self.measure(text.font, text.text, text.size, text.spacing);
            let Point { x, y } = text.position;
            let b = self
                .ink
                .entry(text.text.to_owned())
                .or_insert([x, y, x, y, size.y]);
            b[0] = b[0].min(x);
            b[1] = b[1].min(y);
            b[2] = b[2].max(x + size.x);
            b[3] = b[3].max(y + size.y);
            Ok(())
        }
        fn rounded(&mut self, _: Rect, _: f32, _: u32) -> Result<(), Error> {
            unreachable!()
        }
        fn border(&mut self, _: Rect, _: f32, _: u32) -> Result<(), Error> {
            unreachable!()
        }
        fn texture(&mut self, _: bool, _: Rect, _: Point, _: f32) -> Result<(), Error> {
            unreachable!()
        }
        fn scissor(&mut self, _: Option<Rect>) -> Result<(), Error> {
            unreachable!()
        }
    }

    #[test]
    fn long_road_stays_between_jetson_noo_and_speed_labels() -> Result<(), Error> {
        let rect = Rect {
            width: 536. - compact::RIGHT_GUTTER,
            height: 240.,
            ..Rect::default()
        };
        let row = SpeedRow::new(rect, 307., 115.);
        let road = "예시고속도로 중앙분기점 북쪽방향 진출로";
        let ratio = "SR: 13.8";
        for scale in [1.16, 1.242] {
            let mut draw = Recorder {
                scale,
                ..Default::default()
            };
            let badge = Rect {
                x: 248.,
                y: 8.,
                width: 216.,
                height: math::float(49. * scale + 14.),
            };
            let bottom = super::super::side::draw_jetson_diagnostics(
                &mut draw,
                rect,
                badge,
                235.,
                row.label_top(),
                ratio,
                road,
            )?;
            let (right, top) = compact::noo_corner(rect, bottom + 6., 22. * scale + 10.);
            let sr = draw.ink[ratio];
            let name = draw.ink[road];
            assert!(sr[0] > 233. + 3. && sr[2] < name[0]);
            assert!(f64::from(name[2]) < right);
            assert!(sr[1].min(name[1]) > badge.y + badge.height + 1.);
            assert!(f64::from(sr[3].max(name[3])) < (top - 2.).min(row.label_top() - 1.));
        }
        Ok(())
    }

    #[test]
    fn full_size_hints_clear_cruise_junction_dm_and_gear_including_outlines() -> Result<(), Error> {
        for (x, y, scale) in [(0., 0., 1.16), (12., 9., 1.242)] {
            let rect = Rect {
                x,
                y,
                width: 536. - compact::RIGHT_GUTTER,
                height: 240.,
            };
            let row = SpeedRow::new(rect, 307., 115.);
            let centers = row.centers.map(Option::unwrap);
            let [dm_left, _, _, _] = compact::driver_inset(rect);
            let (noo_right, _) = compact::noo_corner(rect, 120., 38.);
            for (set, labels, values, pulse) in [
                ("90", ["cam", "ramp"], ["70", "62"], 0.),
                ("90", ["cam", "curve"], ["70", "62"], 1.),
                ("123", ["HDA section", "vturn"], ["118", "139"], 0.),
                ("188", ["N school", "curve"], ["108", "145"], 1.),
            ] {
                let mut draw = Recorder {
                    scale,
                    ..Default::default()
                };
                row.draw_set(&mut draw, set, pulse)?;
                let cruise = draw.ink[set];
                let current_left = f64::from(x) + 28.;
                assert!(current_left + row.current_width(current_left) + 3. < f64::from(cruise[0]));
                assert!(cruise[1] > y + 116. + 3.);
                let mut right = cruise[2];
                for (i, center) in centers.into_iter().enumerate() {
                    let slot = Slot {
                        label: labels[i].into(),
                        value: values[i].into(),
                        color_mode: 3,
                    };
                    row.draw_hint(&mut draw, center, &slot)?;
                    let label = draw.ink[labels[i]];
                    let value = draw.ink[values[i]];
                    assert!(right < label[0].min(value[0]));
                    assert!(label[3] < value[1]);
                    assert!(f64::from(value[3]) < row.gear_y - 3.);
                    assert!(value[3] < y + 209. - 35. / 2. - 1.);
                    right = label[2].max(value[2]);
                    if values[i].len() == 2 {
                        assert!((value[4] - 44.).abs() < 0.01);
                        assert!(label[4] > 15.);
                        if pulse == 0. {
                            assert!((cruise[4] - value[4]).abs() < 0.01);
                        }
                    }
                }
                assert!(f64::from(right) < (dm_left - 2.).min(noo_right - 80. - 2.));
            }
        }
        Ok(())
    }
}
