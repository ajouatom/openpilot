use crate::{context::Context, state::messages, Error};
use serde::{Deserialize, Serialize};
#[derive(Default, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Alert {
    pub text1: String,
    pub text2: String,
    pub size: u16,
    pub status: u16,
    #[serde(default)]
    pub visual_alert: u16,
    #[serde(default)]
    pub alert_type: String,
}
impl Alert {
    pub(crate) fn steering_notice(&self) -> bool {
        self.status < 2
            && self.visual_alert == 0
            && self.size <= 1
            && matches!(
                self.alert_type.as_str(),
                "steeringLimitExpected/warning"
                    | "steeringLimitReached/warning"
                    | "steeringAssistNeeded/warning"
            )
    }
}

const NOTICE_MAX_AGE: f64 = 0.2;

#[derive(Serialize, Deserialize)]
pub struct Input {
    pub current: Alert,
    pub enabled: bool,
    pub updated: bool,
    pub receive_frame: i64,
    pub receive_time: f64,
    pub started_frame: i64,
    pub started_time: f64,
    pub now: f64,
    pub tici: bool,
}
impl Input {
    pub fn read(context: &Context) -> Result<Self, Error> {
        let messages = context.messages.borrow();
        let state = &messages.state;
        let topic = state.topic("selfdriveState")?;
        let ss = messages::selfdrive_state(state)?;
        let ui = context.ui.borrow();
        let text = |value: capnp::text::Reader<'_>| -> Result<String, Error> {
            Ok(value
                .to_str()
                .map_err(|_| Error::Contract("invalid alert text"))?
                .to_owned())
        };
        let mut input = Self {
            current: Alert {
                text1: text(ss.get_alert_text1()?)?,
                text2: text(ss.get_alert_text2()?)?,
                size: ss.get_alert_size()?.into(),
                status: ss.get_alert_status()?.into(),
                visual_alert: ss.get_alert_hud_visual()?.into(),
                alert_type: text(ss.get_alert_type()?)?,
            },
            enabled: ss.get_enabled(),
            updated: topic.updated,
            receive_frame: topic.receive_frame,
            receive_time: topic.receive_time,
            started_frame: ui.started_frame,
            started_time: ui.started_time,
            now: (context.now_monotonic)(),
            tici: !context.pc,
        };
        // A buffered packet can arrive now but have been produced before this drive.
        if input.current.steering_notice() {
            let sent = topic.log_mono_time as f64 / 1e9;
            if !ui.started
                || !topic.valid
                || !topic.alive
                || sent < ui.started_time
                || !(0.0..=NOTICE_MAX_AGE).contains(&(input.now - sent))
            {
                input.current = Alert::default();
            }
        }
        Ok(input)
    }
}
pub struct Policy {
    pub compact: bool,
    startup: Alert,
    timeout: Alert,
    reboot: Alert,
}
pub enum Selection {
    None,
    Current(Alert),
    Fallback(Alert),
}
impl Policy {
    pub fn new(compact: bool, tr: impl Fn(&str) -> String) -> Self {
        let translate = |s: &str| if compact { s.to_owned() } else { tr(s) };
        Self {
            compact,
            startup: Alert {
                text1: translate("openpilot Unavailable"),
                text2: translate("Waiting to start"),
                size: 2,
                ..Default::default()
            },
            timeout: Alert {
                text1: translate("TAKE CONTROL IMMEDIATELY"),
                text2: translate("System Unresponsive"),
                size: 3,
                status: 2,
                ..Default::default()
            },
            reboot: Alert {
                text1: translate("System Unresponsive"),
                text2: translate("Reboot Device"),
                size: if compact { 3 } else { 2 },
                status: if compact { 2 } else { 0 },
                ..Default::default()
            },
        }
    }
    pub fn get(&self, input: &Input) -> Option<Alert> {
        match self.select(input) {
            Selection::None => None,
            Selection::Current(alert) | Selection::Fallback(alert) => Some(alert),
        }
    }
    pub fn select(&self, input: &Input) -> Selection {
        if !input.updated {
            let waiting = input.receive_frame < input.started_frame;
            if waiting && input.now - input.started_time > 5.0 {
                return Selection::Fallback(self.startup.clone());
            }
            if input.tici && !waiting {
                let missing = input.now - input.receive_time;
                if missing > 5.0 {
                    return Selection::Fallback(if input.enabled && missing - 5.0 < 10.0 {
                        self.timeout.clone()
                    } else {
                        self.reboot.clone()
                    });
                }
            }
        }
        if input.current.steering_notice()
            && (input.receive_frame <= input.started_frame
                || !(0.0..=NOTICE_MAX_AGE).contains(&(input.now - input.receive_time)))
        {
            return Selection::None;
        }
        if input.current.size == 0 || (!self.compact && input.receive_frame < input.started_frame) {
            Selection::None
        } else {
            Selection::Current(input.current.clone())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn steering_notice_expires_before_the_normal_timeout_on_both_displays() {
        for compact in [false, true] {
            let policy = Policy::new(compact, str::to_owned);
            let mut input = Input {
                current: Alert {
                    alert_type: "steeringAssistNeeded/warning".into(),
                    size: 1,
                    status: 1,
                    ..Default::default()
                },
                enabled: true,
                updated: false,
                receive_frame: 11,
                receive_time: 1.,
                started_frame: 10,
                started_time: 0.9,
                now: 1.05,
                tici: true,
            };
            assert!(matches!(policy.select(&input), Selection::Current(_)));
            for frame in [9, 10] {
                input.receive_frame = frame;
                assert!(matches!(policy.select(&input), Selection::None));
            }
            input.receive_frame = 11;
            for now in [0.99, 1.201, 4.9] {
                input.now = now;
                assert!(matches!(policy.select(&input), Selection::None));
            }
            input.current.alert_type = "steerSaturated/warning".into();
            assert!(matches!(policy.select(&input), Selection::Current(_)));
            input.current.alert_type = "steeringAssistNeeded/warning".into();
            input.now = 6.1;
            assert!(matches!(policy.select(&input), Selection::Fallback(a) if a.status == 2));
            input.receive_frame = 9;
            assert!(
                matches!(policy.select(&input), Selection::Fallback(a) if a.text2 == "Waiting to start")
            );
        }
    }
}
