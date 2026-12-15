use super::super::{
    parameters::{self, Writes},
    upload::Upload,
};
use super::queue_exception;
use crate::Error;
use openpilot_cereal::log_capnp::event;
use openpilot_messaging::runtime::SubMaster;
use openpilot_params::Params;
use std::time::Duration;

pub(super) struct State {
    start: Option<f64>,
    captured: bool,
    next_onroad: f64,
    next_pending: f64,
    next_manual: f64,
    can_at: Option<f64>,
    can_requested: bool,
    car_seen: bool,
    radar_seen: bool,
}
impl Default for State {
    fn default() -> Self {
        Self {
            start: None,
            captured: false,
            next_onroad: 0.,
            next_pending: 0.,
            next_manual: 0.,
            can_at: None,
            can_requested: false,
            car_seen: false,
            radar_seen: false,
        }
    }
}
impl State {
    fn manual_upload_due(&self, params: &Params, now: f64, network: bool) -> Result<bool, Error> {
        Ok(network && now >= self.next_manual && params.get_bool("CarrotManualTmuxSend")?)
    }
}
fn can_error(sub: &SubMaster, params: &Params, state: &State) -> Result<bool, Error> {
    let name = parameters::text(params, "CarName");
    if name.is_empty() || name.to_uppercase() == "MOCK" {
        return Ok(false);
    }
    let car = sub.state.topic("carState")?;
    let radar = sub.state.topic("radarState")?;
    let car_error = if state.car_seen && car.alive {
        let event::CarState(reader) = car.event()?.which()? else {
            return Err(Error::Contract("carState union"));
        };
        let reader = reader?;
        reader.get_can_timeout() || !reader.get_can_valid()
    } else {
        false
    };
    let radar_error = if state.radar_seen && radar.alive {
        let event::RadarState(reader) = radar.event()?.which()? else {
            return Err(Error::Contract("radarState union"));
        };
        reader?.get_radar_errors()?.get_can_error()
    } else {
        false
    };
    Ok(car_error || radar_error)
}
pub(super) struct Policy {
    pub automatic: bool,
    pub onroad_delay: f64,
    pub can_delay: f64,
}

pub(super) fn idle(
    state: &mut State,
    sub: &mut SubMaster,
    upload: &Upload<'_>,
    writes: &Writes,
    now: f64,
    network: bool,
    policy: &Policy,
) -> Result<(), Error> {
    sub.update(Duration::ZERO)?;
    let onroad = upload.params.get_bool("IsOnroad")?;
    if onroad {
        if state.start.is_none() {
            let next_pending = state.next_pending;
            let next_manual = state.next_manual;
            *state = State::default();
            state.next_pending = next_pending;
            state.next_manual = next_manual;
            state.start = Some(now);
        } else {
            state.car_seen |= sub.state.topic("carState")?.updated;
            state.radar_seen |= sub.state.topic("radarState")?.updated;
        }
    } else {
        state.start = None;
        state.captured = false;
        state.next_onroad = 0.;
        state.can_at = None;
        state.can_requested = false;
        state.car_seen = false;
        state.radar_seen = false;
    }
    if onroad && !state.can_requested {
        if state.can_at.is_none() && can_error(sub, upload.params, state)? {
            state.can_at = Some(now);
        }
        if state.can_at.is_some_and(|at| now - at >= policy.can_delay) {
            state.can_requested = queue_exception(upload.params, writes, "can_error");
        }
    }
    if policy.automatic && !state.captured {
        if let Some(start) = state.start {
            if now - start >= policy.onroad_delay && now >= state.next_onroad {
                if upload.capture() {
                    state.captured = true;
                    state.next_onroad = 0.;
                } else {
                    state.next_onroad = now + 60.;
                }
            }
        }
    }
    let exception = parameters::text(upload.params, "CarrotException");
    if !onroad && exception == "can_error" {
        upload.params.put("CarrotException", b"")?;
        state.next_pending = 0.;
    } else if captures_locally(&exception) && now >= state.next_pending {
        if upload.capture() {
            if exception == "exception" {
                upload.params.put_bool("CarrotExceptionCaptured", true)?;
            }
            upload.params.put("CarrotException", b"")?;
            state.next_pending = 0.;
        } else {
            state.next_pending = now + 60.;
        }
    }
    if state.manual_upload_due(upload.params, now, network)? {
        upload.params.put_bool("CarrotManualTmuxSend", false)?;
        let (web_ok, logs_ok, discord_ok) = upload.send_tmux();
        if web_ok || logs_ok || discord_ok {
            state.next_manual = 0.;
        } else {
            upload.params.put_bool("CarrotManualTmuxSend", true)?;
            state.next_manual = now + 60.;
        }
    }
    Ok(())
}

fn captures_locally(reason: &str) -> bool {
    matches!(
        reason,
        "exception" | "log" | "tmux_send" | "can_error" | "spi_error" | "egpu_error"
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn legacy_exception_queue_never_authorizes_upload() {
        let root = tempfile::tempdir().unwrap();
        let params = Params::open(root.path(), "d").unwrap();
        let state = State::default();
        params.put("CarrotException", b"tmux_send").unwrap();
        assert!(captures_locally("tmux_send"));
        assert!(!state.manual_upload_due(&params, 0., true).unwrap());

        params.put_bool("CarrotManualTmuxSend", true).unwrap();
        assert!(!state.manual_upload_due(&params, 0., false).unwrap());
        assert!(state.manual_upload_due(&params, 0., true).unwrap());
    }
}
