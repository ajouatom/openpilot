//! Fresh carState speeds for CarrotAssist: `read_speeds` in carrot
//! `server/features/assistant_drive.py`.
use openpilot_cereal::log_capnp::event;
use openpilot_messaging::{runtime::SubMaster, state::Options};
use serde_json::{json, Value};
use std::{sync::mpsc, time::Duration};

pub type Ask = tokio::sync::oneshot::Sender<Option<Sample>>;

#[derive(Debug)]
pub struct Sample {
    /// `sm.valid` and `sm.alive`.
    pub alive: bool,
    /// Seconds since `logMonoTime`.
    pub age: f64,
    pub can_valid: bool,
    pub v_ego: f32,
    pub v_cruise: f32,
}

/// Python `round(value, 1)`.
fn round1(value: f64) -> f64 {
    format!("{value:.1}").parse().unwrap_or(value)
}

pub fn reply(sample: Option<Sample>) -> Value {
    let unavailable = json!({"status": "unavailable", "reason": "no_fresh_data"});
    let Some(sample) = sample.filter(|s| s.alive && (0. ..=1.).contains(&s.age) && s.can_valid)
    else {
        return unavailable;
    };
    let (v_ego, v_cruise) = (f64::from(sample.v_ego), f64::from(sample.v_cruise));
    let actual = v_ego.is_finite().then(|| round1(v_ego * 3.6));
    // 0: no target; 255: V_CRUISE_UNSET.
    let target = (0. < v_cruise && v_cruise < 255.).then(|| round1(v_cruise));
    if actual.is_none() && target.is_none() {
        return unavailable;
    }
    json!({"status": "ok", "vehicle_speed_kph": actual, "set_speed_kph": target,
        "sample_age_ms": (sample.age * 1000.).ceil() as i64})
}

/// One long-lived conflated reader, made on first use: a subscriber per
/// request would use up msgq reader slots (the 41st evicts every reader).
pub fn start() -> mpsc::Sender<Ask> {
    let (sender, asks) = mpsc::channel::<Ask>();
    let spawned = std::thread::Builder::new()
        .name("assistant-speeds".into())
        .spawn(move || {
            let mut sm = SubMaster::for_runtime(&["carState"], Options::default())
                .map_err(|error| eprintln!("CarrotAssist speeds: {error}"))
                .ok();
            for ask in asks {
                let _sent = ask.send(sm.as_mut().and_then(sample));
            }
        });
    if let Err(error) = spawned {
        eprintln!("CarrotAssist speeds: {error}");
    }
    sender
}

fn sample(sm: &mut SubMaster) -> Option<Sample> {
    sm.update(Duration::ZERO).ok()?;
    // A reader lapped while idle restarts at the newest write: take the next 100 Hz sample.
    if !sm.state.topic("carState").ok()?.updated {
        sm.update(Duration::from_millis(100)).ok()?;
    }
    let topic = sm.state.topic("carState").ok()?;
    if !topic.seen {
        return None;
    }
    let event = topic.event().ok()?;
    let event::CarState(Ok(car)) = event.which().ok()? else {
        return None;
    };
    Some(Sample {
        alive: topic.valid && topic.alive,
        age: super::services::monotonic() - topic.log_mono_time as f64 / 1e9,
        can_valid: car.get_can_valid(),
        v_ego: car.get_v_ego(),
        v_cruise: car.get_v_cruise(),
    })
}

#[cfg(test)]
mod tests {
    //! test_assistant_drive_http.py `test_speeds_fresh_can_only_and_unset_target`.
    use super::{reply, Sample};

    fn read(v_ego: f32, v_cruise: f32, change: impl FnOnce(&mut Sample)) -> (String, f64, f64) {
        let mut sample = Sample {
            alive: true,
            age: 0.,
            can_valid: true,
            v_ego,
            v_cruise,
        };
        change(&mut sample);
        let value = reply(Some(sample));
        let speed = |key: &str| value[key].as_f64().unwrap_or(-1.);
        (
            value["status"].as_str().unwrap_or_default().to_owned(),
            speed("vehicle_speed_kph"),
            speed("set_speed_kph"),
        )
    }

    #[test]
    fn fresh_can_valid_only_and_unset_target() {
        assert_eq!(read(18., 60., |_| ()), ("ok".into(), 64.8, 60.));
        assert_eq!(read(0., 255., |_| ()), ("ok".into(), 0., -1.));
        assert_eq!(read(f32::NAN, 60., |_| ()), ("ok".into(), -1., 60.));
        assert_eq!(read(18., f32::INFINITY, |_| ()), ("ok".into(), 64.8, -1.));
        for change in [
            (|s: &mut Sample| s.can_valid = false) as fn(&mut Sample),
            |s| s.age = 2.,
            |s| s.age = -2.,
            |s| s.alive = false,
            |s| s.v_ego = f32::NAN,
        ] {
            assert_eq!(read(18., f32::INFINITY, change).0, "unavailable");
        }
        assert_eq!(reply(None)["reason"], "no_fresh_data");
        let value = reply(Some(Sample {
            alive: true,
            age: 0.0123,
            can_valid: true,
            v_ego: 1.,
            v_cruise: 0.,
        }));
        assert_eq!(value["sample_age_ms"], 13);
    }
}
