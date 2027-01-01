//! `carrot/cluster/usb_dm.EyeSource` over `ui/dm_preview.py`: the driver eyes
//! the Jetson panel draws in D. Display only.
use openpilot_cereal::log_capnp::{
    driver_monitoring_state::MonitoringPolicy, driver_state_v2, event,
};
use openpilot_messaging::{runtime::SubMaster, state::Options};
use serde_json::{json, Value};
use std::time::Duration;

const MAX_AGE: f64 = 0.5;

#[derive(Clone, Copy, Debug, PartialEq)]
struct Expression {
    x: f64,
    y: f64,
    left: f64,
    right: f64,
    left_known: bool,
    right_known: bool,
}

/// Head pose mirrored into cartoon pupils (`eye_expression`): `orientation` and
/// its deviation, then per eye (confidence, blink), and sunglasses.
fn expression(pose: &[f64], deviation: &[f64], eyes: [(f64, f64); 2], glasses: f64) -> Expression {
    let known = pose.len() == 3
        && deviation.len() == 3
        && pose.iter().chain(deviation).all(|value| value.is_finite())
        && deviation[..2]
            .iter()
            .all(|value| (0.0..0.3).contains(value));
    let (x, y) = if known {
        (
            (-pose[1] / 0.6).clamp(-1., 1.),
            (pose[0] / 0.5).clamp(-1., 1.),
        )
    } else {
        (0., 0.)
    };
    let [(left, left_known), (right, right_known)] = eyes.map(|(confidence, blink)| {
        if (0.0..0.9).contains(&glasses)
            && confidence > 0.65
            && confidence <= 1.
            && (0.0..=1.0).contains(&blink)
        {
            ((1. - blink).max(0.08), true)
        } else {
            (1., false)
        }
    });
    Expression {
        x,
        y,
        left,
        right,
        left_known,
        right_known,
    }
}

fn smooth(previous: Option<Expression>, target: Expression, dt: f64) -> Expression {
    let Some(previous) = previous else {
        return target;
    };
    let dt = dt.clamp(0., 0.1);
    let alpha = 1. - (-dt / 0.08).exp();
    // Closing follows a blink quickly; opening softens over about 60 ms.
    let eyelid = |old: f64, new: f64, was_known: bool, known: bool| {
        if !known || !was_known {
            return new;
        }
        old + (1. - (-dt / if new < old { 0.018 } else { 0.06 }).exp()) * (new - old)
    };
    Expression {
        x: previous.x + alpha * (target.x - previous.x),
        y: previous.y + alpha * (target.y - previous.y),
        left: eyelid(
            previous.left,
            target.left,
            previous.left_known,
            target.left_known,
        ),
        right: eyelid(
            previous.right,
            target.right,
            previous.right_known,
            target.right_known,
        ),
        ..target
    }
}

fn fresh(now: f64, timestamp: f64) -> bool {
    timestamp > 0. && (0.0..MAX_AGE).contains(&(now - timestamp))
}

/// `preview_state`.
fn label(
    monitoring: bool,
    lockout: bool,
    camera_unavailable: bool,
    driver: bool,
    face: bool,
    distracted: bool,
    wheel: bool,
) -> &'static str {
    if !monitoring {
        "DM CHECK"
    } else if lockout {
        "DM LIMIT"
    } else if camera_unavailable {
        "DM HANDS"
    } else if !driver {
        "DM CHECK"
    } else if !face {
        "DM FACE?"
    } else if distracted {
        "DM ALERT"
    } else if wheel {
        "DM HANDS"
    } else {
        "DM FACE"
    }
}

/// (ttl, label, x, y, left, right), as `EyeSource.sample` returns it.
fn record(ttl: f64, label: &str, eyes: Option<Expression>) -> Value {
    let round = |value: f64| (value * 100.).round_ties_even() / 100.;
    match eyes {
        Some(e) => json!([
            ttl,
            label,
            round(e.x),
            round(e.y),
            e.left_known.then(|| round(e.left)),
            e.right_known.then(|| round(e.right)),
        ]),
        None => json!([ttl, label, 0, 0, null, null]),
    }
}

fn side(
    driver: driver_state_v2::driver_data::Reader<'_>,
    dt: f64,
    previous: Option<Expression>,
) -> capnp::Result<Expression> {
    let list = |values: capnp::primitive_list::Reader<'_, f32>| -> Vec<f64> {
        values.iter().map(f64::from).collect()
    };
    Ok(smooth(
        previous,
        expression(
            &list(driver.get_face_orientation()?),
            &list(driver.get_face_orientation_std()?),
            [
                (
                    driver.get_left_eye_prob().into(),
                    driver.get_left_blink_prob().into(),
                ),
                (
                    driver.get_right_eye_prob().into(),
                    driver.get_right_blink_prob().into(),
                ),
            ],
            driver.get_sunglasses_prob().into(),
        ),
        dt,
    ))
}

const SERVICES: [&str; 3] = ["selfdriveState", "driverMonitoringState", "driverStateV2"];

pub struct EyeSource {
    sub: SubMaster,
    params: Option<openpilot_params::Params>,
    started: f64,
    updated: f64,
    progress: f64,
    next_read: f64,
    frame: Option<u32>,
    expression: Option<Expression>,
    rhd: Option<bool>,
    always: bool,
}

impl EyeSource {
    pub fn new() -> Result<Self, String> {
        Ok(Self {
            sub: SubMaster::for_runtime(&SERVICES, Options::default())
                .map_err(|e| e.to_string())?,
            params: openpilot_params::Params::for_runtime().ok(),
            started: 0.,
            updated: 0.,
            progress: 0.,
            next_read: 0.,
            frame: None,
            expression: None,
            rhd: None,
            always: false,
        })
    }

    pub fn sample(&mut self, now: f64) -> Result<Option<Value>, String> {
        self.sub.update(Duration::ZERO).map_err(|e| e.to_string())?;
        if now >= self.next_read {
            self.always = self
                .params
                .as_ref()
                .and_then(|params| params.get_bool("AlwaysOnDM").ok())
                .unwrap_or(false);
            self.next_read = now + 1.;
        }
        if now - self.updated >= MAX_AGE {
            self.expression = None;
            self.frame = None;
            self.started = now;
        }
        let dt = now - self.updated;
        self.updated = now;
        let started = self.started;
        // (stamp of a current message, its event)
        let read = |name: &str| {
            let topic = self.sub.state.topic(name).ok()?;
            let stamp = topic.log_mono_time as f64 * 1e-9;
            (topic.valid && topic.alive && stamp > started && fresh(now, stamp))
                .then(|| Some((stamp, topic.event().ok()?)))?
        };
        let monitor = read("driverMonitoringState").and_then(|(stamp, e)| match e.which() {
            Ok(event::Which::DriverMonitoringState(Ok(m))) => Some((stamp, m)),
            _ => None,
        });
        let camera = read("driverStateV2").and_then(|(stamp, e)| match e.which() {
            Ok(event::Which::DriverStateV2(Ok(m))) => Some((stamp, m)),
            _ => None,
        });
        let engaged = read("selfdriveState").is_some_and(|(_, e)| {
            matches!(e.which(), Ok(event::Which::SelfdriveState(Ok(s))) if s.get_enabled())
        });
        if !(self.always || engaged) || monitor.is_some_and(|(_, m)| m.get_dm2_disabled()) {
            self.expression = None;
            self.frame = None;
            return Ok(None);
        }
        if let Some((_, model)) = camera {
            if self.frame != Some(model.get_frame_id()) {
                (self.frame, self.progress) = (Some(model.get_frame_id()), now);
            }
        }
        let moving = camera.is_some() && fresh(now, self.progress);
        let mut text = label(false, false, false, false, false, false, false);
        if let Some((monitor_stamp, dm)) = monitor {
            let vision = dm.get_vision_policy_state().map_err(|e| e.to_string())?;
            let (face, unavailable) = (vision.get_face_detected(), dm.get_camera_unavailable());
            let lockout = dm.get_lockout() || dm.get_always_on_lockout();
            text = label(
                true,
                lockout,
                unavailable,
                moving,
                face,
                vision.get_is_distracted(),
                dm.get_active_policy() == Ok(MonitoringPolicy::Wheeltouch),
            );
            if let (true, true, false, Some((camera_stamp, model))) =
                (moving, face, unavailable, camera)
            {
                let rhd = dm.get_is_r_h_d();
                let driver = if rhd {
                    model.get_right_driver_data()
                } else {
                    model.get_left_driver_data()
                }
                .map_err(|e| e.to_string())?;
                let previous = self.expression.filter(|_| self.rhd == Some(rhd));
                self.rhd = Some(rhd);
                let eyes = side(driver, dt, previous).map_err(|e| e.to_string())?;
                self.expression = Some(eyes);
                // `preview_state` is "tracking" or "warning" for these labels.
                if matches!(text, "DM FACE" | "DM ALERT" | "DM LIMIT") {
                    if text == "DM FACE" && !(eyes.left_known || eyes.right_known) {
                        text = "DM EYES?";
                    }
                    // A delayed packet cannot extend the camera lifetime.
                    let oldest = monitor_stamp.min(camera_stamp).min(self.progress);
                    let ttl =
                        ((MAX_AGE - (now - oldest)).max(0.) * 1000.).round_ties_even() / 1000.;
                    return Ok(Some(record(ttl, text, Some(eyes))));
                }
            }
        }
        self.expression = None;
        Ok(Some(record(MAX_AGE, text, None)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Expected values from carrot-wip's `dm_preview.py`.
    #[test]
    fn expression_and_smoothing_match_the_original() {
        let deviation = [0.1, 0.1, 0.1];
        let a = expression(
            &[0.1, -0.12, 0.],
            &deviation,
            [(0.9, 0.25), (0.5, 0.1)],
            0.1,
        );
        let b = expression(&[0.2, 0.3, 0.], &deviation, [(0.9, 0.75), (0.9, 0.)], 0.1);
        assert_eq!(
            record(0.5, "DM FACE", Some(a)),
            json!([0.5, "DM FACE", 0.2, 0.2, 0.75, null])
        );
        assert_eq!(
            record(0.5, "DM FACE", Some(b)),
            json!([0.5, "DM FACE", -0.5, 0.4, 0.25, 1.0])
        );
        let c = smooth(Some(a), b, 0.05);
        for (got, want) in [
            (c.x, -0.12531700003670676),
            (c.y, 0.292947714296202),
            (c.left, 0.28108826201105813),
            (c.right, 1.),
        ] {
            assert!((got - want).abs() < 1e-12, "{got} {want}");
        }
        assert_eq!(
            record(0.5, "DM CHECK", None),
            json!([0.5, "DM CHECK", 0, 0, null, null])
        );
    }
}
