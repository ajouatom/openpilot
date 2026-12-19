use super::style::{self, Anchor, Text};
use crate::{context::Context, onroad::model_renderer::math, paint::color, state::messages};
use openpilot_ui_framework::{draw::Draw, geometry::Rect, text::Font, text_layout, Error};

pub const WHITE: u32 = color(255, 255, 255, 255);
pub const GREEN: u32 = color(0, 255, 0, 230);

pub fn torque(context: &Context) -> Result<f64, crate::Error> {
    let messages = context.messages.borrow();
    let controls = messages::controls_state(&messages.state)?;
    if matches!(
        controls.get_lateral_control_state().which()?,
        openpilot_cereal::log_capnp::controls_state::lateral_control_state::Which::AngleState(_)
    ) {
        let speed = f64::from(messages::car_state(&messages.state)?.get_v_ego());
        let actual = f64::from(controls.get_curvature()) * speed.powi(2);
        let desired = f64::from(controls.get_desired_curvature()) * speed.powi(2);
        let difference = desired - actual;
        let compensation = f64::from(messages::live_parameters(&messages.state)?.get_roll())
            * 9.81
            * math::interp(speed, &[5.0, 15.0], &[0.0, 1.0])?;
        let maximum = context
            .ui
            .borrow()
            .slow
            .car
            .map_or(3.0, |car| car.max_lateral_accel);
        Ok(
            if messages::car_control(&messages.state)?.get_lat_active() {
                math::clip((actual - compensation + difference) / maximum, -1.0, 1.0)
            } else {
                0.0
            },
        )
    } else {
        Ok(-f64::from(
            messages::car_output(&messages.state)?
                .get_actuators_output()?
                .get_torque(),
        ))
    }
}

pub fn gear(context: &Context) -> Result<String, crate::Error> {
    use openpilot_cereal::car_capnp::car_state::GearShifter;
    let messages = context.messages.borrow();
    let car = messages::car_state(&messages.state)?;
    Ok(match car.get_gear_shifter() {
        Ok(GearShifter::Drive) => {
            if car.get_gear_step() > 0 {
                car.get_gear_step().to_string()
            } else {
                "D".into()
            }
        }
        Ok(GearShifter::Park) => "P".into(),
        Ok(GearShifter::Reverse) => "R".into(),
        Ok(GearShifter::Neutral) => "N".into(),
        Ok(GearShifter::Sport) => "S".into(),
        Ok(GearShifter::Low) => "L".into(),
        Ok(GearShifter::Brake) => "B".into(),
        Ok(GearShifter::Eco) => "E".into(),
        Ok(GearShifter::Unknown) => "U".into(),
        Ok(GearShifter::Manumatic) | Err(_) => "M".into(),
    })
}

pub fn driving_mode(context: &Context) -> Result<(String, u32), crate::Error> {
    let messages = context.messages.borrow();
    let car = messages::car_state(&messages.state)?;
    let (text, tint) = if car.get_brake_hold_active() {
        ("brake hold", color(255, 0, 0, 230))
    } else if car.get_soft_hold_active() != 0 {
        ("soft hold", color(255, 165, 0, 230))
    } else if car.get_carrot_cruise() != 0 {
        ("carrot", GREEN)
    } else {
        match messages::longitudinal_plan(&messages.state)?.get_my_driving_mode() {
            1 => ("eco", color(0, 255, 0, 200)),
            2 => ("safe", color(255, 165, 0, 200)),
            3 => ("norm", color(255, 255, 255, 200)),
            4 => ("high", color(255, 0, 0, 200)),
            _ => ("", color(255, 255, 255, 200)),
        }
    };
    Ok((context.tr(text), tint))
}

pub fn styled(
    draw: &mut dyn Draw,
    text: &str,
    position: [f64; 2],
    size: f64,
    tint: u32,
    anchor: Anchor,
) -> Result<(), Error> {
    style::text(
        draw,
        Text {
            value: text,
            position,
            size,
            font: Font::Display,
            color: tint,
            anchor,
            border: 1.0,
            shadow: 3.0,
            y_offset: 0.0,
        },
    )
}

/// Small C4 status marks. The OBD strip and edge warnings keep their own space.
pub(crate) fn status_box(hud: Rect, next: Option<Rect>) -> Rect {
    // Centres on C4: x=445 (phone), 421 (NOO), 397 (Wi-Fi).
    // No placeholder for absent badges. Leave the last 20px for recording.
    let right = next.map_or(hud.x + hud.width - 22., |r| r.x - 6.);
    Rect {
        x: right - 18.,
        y: hud.y + 7.,
        width: 18.,
        height: 18.,
    }
}

pub(crate) enum StatusMark {
    Phone,
    PhoneOff,
    Route,
    Wifi { disconnected: bool },
}

pub(crate) fn status_mark(
    draw: &mut dyn Draw,
    rect: Rect,
    mark: StatusMark,
    tint: u32,
) -> Result<(), Error> {
    use openpilot_ui_framework::geometry::Point;
    let scale = rect.width / 24.;
    let point = |x, y| Point {
        x: rect.x + x * scale,
        y: rect.y + y * scale,
    };
    match mark {
        StatusMark::Phone | StatusMark::PhoneOff => {
            draw.rounded_outline(
                Rect {
                    x: rect.x + 6.5 * scale,
                    y: rect.y + 3. * scale,
                    width: 11. * scale,
                    height: 18. * scale,
                },
                openpilot_ui_framework::draw::RoundedOutline {
                    roundness: 0.42,
                    segments: 6,
                    thickness: 1.5,
                    color: tint,
                },
            )?;
            draw.line(point(10., 18.), point(14., 18.), 1.5, tint)?;
            if matches!(mark, StatusMark::PhoneOff) {
                let (a, b) = (point(4., 3.), point(20., 21.));
                draw.line(a, b, 3.5, color(9, 18, 25, 255))?;
                draw.line(a, b, 1.5, tint)?;
            }
        }
        StatusMark::Wifi { disconnected } => {
            // Three arcs and a dot, without font or network-manager dependencies.
            let top = [
                (2., 9.),
                (5., 7.),
                (8., 5.8),
                (12., 5.3),
                (16., 5.8),
                (19., 7.),
                (22., 9.),
            ];
            for scale in [1., 0.71, 0.42] {
                let arc = top.map(|(x, y)| point(12. + (x - 12.) * scale, 19. + (y - 19.) * scale));
                for pair in arc.windows(2) {
                    draw.line(pair[0], pair[1], 1.8, tint)?;
                }
            }
            draw.circle(point(12., 18.5), 1.8, tint)?;
            if disconnected {
                let a = point(4., 3.);
                let b = point(20., 21.);
                draw.line(a, b, 4., color(10, 12, 16, 255))?;
                draw.line(a, b, 1.8, tint)?;
            }
        }
        StatusMark::Route => {
            let a = point(6., 18.);
            let b = point(18., 6.);
            let bend = point(6., 12.);
            let turn = point(18., 12.);
            draw.line(a, bend, 2., tint)?;
            draw.line(bend, turn, 2., tint)?;
            draw.line(turn, b, 2., tint)?;
            draw.circle(a, 2.25, tint)?;
            draw.circle(b, 2.25, tint)?;
        }
    }
    Ok(())
}

fn phone_mark(text: &str, style: &str, big: bool) -> bool {
    !big && (text == "Android" || text.starts_with("Android "))
        && matches!(style, "active" | "ready" | "loading")
        && !text.ends_with(" HOT")
}

/// The driving model's badge; returns where it was drawn (None when there is
/// none), for what sits beside it.
pub(crate) fn badge(
    context: &Context,
    draw: &mut dyn Draw,
    rect: Rect,
) -> Result<Option<Rect>, Error> {
    let ui = context.ui.borrow();
    let status = &ui.slow;
    // carrot's C3 and C4 HUDs both draw jetlink_status.badge() as one badge.
    let jetlink = status
        .jetlink_badge
        .as_ref()
        .map(|b| (b.text.as_str(), b.style.as_str()));
    if !(jetlink.is_some()
        || status.recovery_badge.is_some()
        || status.delivery_badge.is_some()
        || status.usbgpu_present
        || status.usbgpu_active
        || status.usbgpu_loading
        || status.usbgpu_startup_failed
        || status.internal_model_badge.is_some())
    {
        return Ok(None);
    }
    let mut style = if status.usbgpu_startup_failed {
        "error"
    } else if status.usbgpu_loading {
        "loading"
    } else if status.usbgpu_compile_pending {
        "compile_pending"
    } else if status.usbgpu_active {
        "active"
    } else if !status.usbgpu_compiled {
        "not_compiled"
    } else {
        "ready"
    };
    let mut text = if style == "compile_pending" {
        "eGPU REBOOT"
    } else if style == "error" {
        "eGPU ERROR"
    } else {
        "eGPU"
    };
    // The internal model's badge has the lowest priority: any eGPU state,
    // delivery or Jetlink badge replaces it.
    if !(status.usbgpu_present
        || status.usbgpu_active
        || status.usbgpu_loading
        || status.usbgpu_startup_failed)
    {
        if let Some(badge) = &status.internal_model_badge {
            text = &badge.text;
            style = &badge.style;
        }
    }
    if !(status.usbgpu_active || status.usbgpu_loading || status.usbgpu_startup_failed) {
        if let Some(badge) = &status.delivery_badge {
            text = &badge.text;
            style = &badge.style;
        }
    }
    if !status.usbgpu_active {
        if let Some((label, tone)) = jetlink {
            text = label;
            style = tone;
        }
        if let Some(badge) = &status.recovery_badge {
            text = &badge.text;
            style = &badge.style;
        }
    }
    let big = context.big;
    let tint = match style {
        "active" => color(0, 255, 0, if big { 210 } else { 230 }),
        "loading" => color(255, 255, 0, if big { 210 } else { 230 }),
        "error" => color(255, 0, 0, if big { 210 } else { 230 }),
        "compile_pending" | "not_compiled" => color(255, 165, 0, 230),
        _ => color(255, 255, 255, 210),
    };
    if phone_mark(text, style, big) {
        let icon = status_box(rect, None);
        status_mark(draw, icon, StatusMark::Phone, tint)?;
        return Ok(Some(icon));
    }
    let font = if text.is_ascii() {
        Font::SemiBold
    } else {
        Font::Display
    };
    if !big {
        // Never condense HOT, error, model delivery or recovery text into a phone glyph.
        // Keep the text between the optional VISION card and the CAN badge.
        let left = if status.share_data { 216. } else { 127. };
        let available = 350. - left;
        let measured = text_layout::measure(draw, font, text, 14., 0.);
        let size = 14. * (available - 10.) / f64::from(measured.x).max(available - 10.);
        let extent = text_layout::measure(draw, font, text, size, 0.);
        let badge = Rect {
            x: rect.x + math::float(left),
            y: rect.y + 154.,
            width: extent.x + 10.,
            height: 21.,
        };
        draw.rounded(badge, 0.3, color(9, 18, 25, 234))?;
        text_layout::draw_text(
            draw,
            font,
            text,
            openpilot_ui_framework::geometry::Point {
                x: badge.x + 5.,
                y: badge.y + (badge.height - extent.y) * 0.5,
            },
            size,
            0.,
            tint,
        )?;
        return Ok(Some(badge));
    }
    let font_size = if text.is_ascii() { 38. } else { 30. };
    let (pad_x, pad_y) = (18., 8.);
    let size = text_layout::measure(draw, font, text, font_size, 0.0);
    let width = f64::from(size.x) + pad_x * 2.0;
    let badge = Rect {
        x: math::float(f64::from(rect.x) + f64::from(rect.width) - (30.0 + 192.0) - width - 24.0),
        y: math::float(f64::from(rect.y) + 24.0),
        width: math::float(width),
        height: math::float(f64::from(size.y) + pad_y * 2.0),
    };
    draw.rounded_segments(badge, 0.35, 8, color(0, 0, 0, 150), false)?;
    draw.rounded_outline(
        badge,
        openpilot_ui_framework::draw::RoundedOutline {
            roundness: 0.35,
            segments: 8,
            thickness: 3.0,
            color: tint,
        },
    )?;
    crate::paint::text(
        draw,
        openpilot_ui_framework::geometry::Point {
            x: math::float(f64::from(badge.x) + pad_x),
            y: math::float(f64::from(badge.y) + pad_y),
        },
        crate::paint::Text {
            value: text,
            font,
            size: font_size,
            spacing: 0.0,
            color: tint,
        },
    )?;
    Ok(Some(badge))
}

/// The rect around the badges painted so far (None: none was), so the NOO
/// badge sits beside all of them instead of on the CAN badge.
pub(crate) fn around(badges: &[Option<Rect>]) -> Option<Rect> {
    badges.iter().flatten().copied().reduce(|a, b| {
        let (x, y) = (a.x.min(b.x), a.y.min(b.y));
        Rect {
            x,
            y,
            width: (a.x + a.width).max(b.x + b.width) - x,
            height: (a.y + a.height).max(b.y + b.height) - y,
        }
    })
}

#[cfg(test)]
mod tests {
    use super::around;
    use openpilot_ui_framework::geometry::Rect;

    #[test]
    fn compact_phone_and_route_share_a_row_without_shrinking_warnings() {
        let hud = Rect {
            x: 0.,
            y: 0.,
            width: 476.,
            height: 240.,
        };
        let phone = super::status_box(hud, None);
        let route = super::status_box(hud, Some(phone));
        let wifi = super::status_box(hud, Some(route));
        assert_eq!(phone.y, route.y);
        assert_eq!(wifi.y, route.y);
        assert!(wifi.x + wifi.width < route.x && wifi.x > 330.);
        assert!(route.x + route.width < phone.x && phone.x + phone.width <= 454.);
        assert!(super::phone_mark("Android", "active", false));
        assert!(super::phone_mark("Android READY", "ready", false));
        assert!(!super::phone_mark("Android HOT", "loading", false));
        assert!(!super::phone_mark("Android ERROR", "error", false));
        assert!(!super::phone_mark("Android", "active", true));
    }

    #[test]
    fn around_spans_every_painted_badge() {
        let rect = |x, y, width, height| {
            Some(Rect {
                x,
                y,
                width,
                height,
            })
        };
        assert!(around(&[None, None]).is_none());
        // C4: eGPU at the top, CAN under it, no calibration badge.
        let column = around(&[
            rect(444.0, 12.0, 68.0, 36.0),
            rect(459.0, 54.0, 53.0, 29.0),
            None,
        ])
        .unwrap();
        assert_eq!(
            [column.x, column.y, column.width, column.height],
            [444.0, 12.0, 68.0, 71.0]
        );
    }
}
