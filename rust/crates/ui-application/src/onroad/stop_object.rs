//! The outgoing synthetic signal-stop object, drawn as a cone and never as a
//! real car (carrot selfdrive/ui/stop_object.py), on C3 and C4.
use crate::{
    onroad::model_renderer::{common::Common, math::index, points::SamplePoint},
    paint::color,
    state::messages,
    Error,
};
use num_traits::ToPrimitive;
use openpilot_messaging::state::State;
use openpilot_ui_framework::{
    draw::Draw,
    geometry::{Point, Rect},
    text_layout::float,
};

/// opendbc hyundai `stop_object.STOP_OBJECT_DISTANCE`, metres ahead.
const DISTANCE: f64 = 3.0;
/// Receive and publish age limit of every input, s.
const MAX_AGE: f64 = 0.2;

/// `stop_object_visible`: card is sending the object, openpilot controls the
/// speed, no lead is tracked and the driver is off the pedals.
pub fn visible(sm: &State, now: f64, started_frame: i64) -> Result<bool, Error> {
    for name in ["carOutput", "carControl", "carState", "radarState"] {
        let topic = sm.topic(name)?;
        let published = topic.log_mono_time.to_f64().unwrap_or(f64::NAN) * 1e-9;
        if !topic.fresh(now, MAX_AGE)
            || topic.receive_frame < started_frame
            || !(0.0..=MAX_AGE).contains(&(now - published))
        {
            return Ok(false);
        }
    }
    let control = messages::car_control(sm)?;
    let car = messages::car_state(sm)?;
    let radar = messages::radar_state(sm)?;
    Ok(messages::car_output(sm)?
        .get_actuators_output()?
        .get_stop_object_active()
        && control.get_hud_control()?.get_signal_stop_object()
        && control.get_enabled()
        && control.get_long_active()
        && car.get_can_valid()
        && !car.get_can_timeout()
        && !(car.get_gas_pressed() || car.get_brake_pressed())
        && !radar.get_lead_one()?.get_status()
        && !radar.get_lead_two()?.get_status())
}

/// `draw_stop_object`: an orange cone on the path at the fixed 3 m point.
pub fn draw(draw: &mut dyn Draw, common: &Common, rect: Rect) -> Result<(), Error> {
    let path = &common.path.raw;
    let Some(last) = path.len().checked_sub(1) else {
        return Ok(());
    };
    let z = f64::from(path[index(path, DISTANCE).min(last)].0[2]) + common.path_height;
    let point = SamplePoint([DISTANCE, 0.0, z]);
    let screen = match common.projection.point(point) {
        Some(screen) => screen.0,
        None => {
            // The lead projector clips far outside the view; this near ground
            // point can fall below that margin on a tall camera. Keep it for
            // the edge marker, but never one behind the camera.
            let [x, y, w] = common.projection.batch_double(point);
            if !(x.is_finite() && y.is_finite() && w.is_finite()) || w <= 1e-6 {
                return Ok(());
            }
            [x / w, y / w]
        }
    };
    if !screen.iter().all(|value| value.is_finite()) {
        return Ok(());
    }
    let [x, y, width, height] = cone(screen, rect);
    let at = |x: f64, y: f64| Point {
        x: float(x),
        y: float(y),
    };
    let (orange, white) = (color(255, 135, 20, 240), color(250, 250, 250, 240));
    draw.rounded(
        Rect {
            x: float((x - width * 0.65).trunc()),
            y: float((y - height * 0.08).trunc()),
            width: float((width * 1.3).trunc()),
            height: float((height * 0.12).trunc()),
        },
        0.0,
        color(35, 35, 35, 240),
    )?;
    // Counter-clockwise on screen, as raylib draws only front faces.
    draw.triangle_strip(
        &[
            at(x, y - height),
            at(x - width * 0.5, y),
            at(x + width * 0.5, y),
        ],
        orange,
    )?;
    for (top, bottom) in [(0.38, 0.52), (0.69, 0.81)] {
        let (a, b) = (width * 0.5 * top, width * 0.5 * bottom);
        let (upper, lower) = (y - height + height * top, y - height + height * bottom);
        let (top_left, bottom_left) = (at(x - a, upper), at(x - b, lower));
        let (top_right, bottom_right) = (at(x + a, upper), at(x + b, lower));
        draw.triangle_strip(&[top_left, bottom_left, bottom_right], white)?;
        draw.triangle_strip(&[top_left, bottom_right, top_right], white)?;
    }
    Ok(())
}

/// `[x, y, width, height]` of the cone: its base point clamped inside the view
/// so a road point below the camera crop still shows at the lower edge.
fn cone([x, y]: [f64; 2], rect: Rect) -> [f64; 4] {
    let (left, top) = (f64::from(rect.x), f64::from(rect.y));
    let (view_width, view_height) = (f64::from(rect.width), f64::from(rect.height));
    let height = (view_height * 0.20).min(110.0);
    let width = height * 0.7;
    [
        (left + width).max(x).min(left + view_width - width),
        (top + height + 12.0).max(y).min(top + view_height - 12.0),
        width,
        height,
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_cereal::log_capnp::event;
    use openpilot_messaging::state::Options;

    fn message(stamp: u64, fill: impl FnOnce(event::Builder<'_>)) -> Vec<u8> {
        let mut message = capnp::message::Builder::new_default();
        let mut root = message.init_root::<event::Builder>();
        root.set_valid(true);
        root.set_log_mono_time(stamp);
        fill(root);
        capnp::serialize::write_message_to_words(&message)
    }

    fn inputs(seconds: u64, gas: bool, lead: bool) -> Vec<Vec<u8>> {
        let stamp = seconds * 1_000_000_000;
        vec![
            message(stamp, |event| {
                event
                    .init_car_output()
                    .init_actuators_output()
                    .set_stop_object_active(true);
            }),
            message(stamp, |event| {
                let mut control = event.init_car_control();
                control.set_enabled(true);
                control.set_long_active(true);
                control.init_hud_control().set_signal_stop_object(true);
            }),
            message(stamp, |event| {
                let mut car = event.init_car_state();
                car.set_can_valid(true);
                car.set_gas_pressed(gas);
            }),
            message(stamp, |event| {
                event.init_radar_state().init_lead_one().set_status(lead);
            }),
        ]
    }

    #[test]
    fn visible_only_while_sent_fresh_and_clear() -> Result<(), Error> {
        let names = ["carOutput", "carControl", "carState", "radarState"];
        let mut sm = State::new(&names, Options::default())?;
        sm.update(10.0, &inputs(10, false, false))?;
        assert!(visible(&sm, 10.1, 0)?);
        assert!(!visible(&sm, 10.3, 0)?, "older than 0.2 s");
        assert!(!visible(&sm, 10.1, 2)?, "from before this drive");
        sm.update(11.0, &inputs(11, true, false))?;
        assert!(!visible(&sm, 11.0, 0)?, "gas pressed");
        sm.update(12.0, &inputs(12, false, true))?;
        assert!(!visible(&sm, 12.0, 0)?, "a real lead");
        Ok(())
    }

    #[test]
    fn cone_stays_inside_the_view() {
        let rect = Rect {
            x: 0.0,
            y: 0.0,
            width: 476.0,
            height: 240.0,
        };
        // 20 % of 240 px tall, 70 % of that wide.
        let [x, y, width, height] = cone([200.0, 150.0], rect);
        assert_eq!((x, y, height), (200.0, 150.0, 48.0));
        assert!((width - 33.6).abs() < 1e-9);
        // Below the crop: on the lower edge; left of it: one width in.
        let [x, y, ..] = cone([-50.0, 900.0], rect);
        assert!((x - 33.6).abs() < 1e-9 && (y - 228.0).abs() < 1e-9);
        // A tall view caps the cone at 110 px.
        let tall = Rect {
            height: 1000.0,
            ..rect
        };
        assert_eq!(cone([200.0, 500.0], tall)[3], 110.0);
    }
}
