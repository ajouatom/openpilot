mod blinker;
mod card;
mod case;
use crate::{
    context::Context,
    onroad::alert::{policy::Selection, Alert, Input, Policy},
    state::messages,
};
use openpilot_ui_framework::{
    assets::Texture,
    canvas::Canvas,
    draw::Draw,
    widget::{Frame, RenderResult, Widget, WidgetState},
    Error,
};
/// Lane notices and the IONIQ 5 PE steering advisory come and go in normal
/// driving: a small card, no glow, and the junction badge stays beside it.
pub(crate) fn lane_notice(alert: &Alert) -> bool {
    alert.steering_notice()
        || (alert.status < 2
            && alert.visual_alert == 0
            && matches!(
                alert.alert_type.split('/').next(),
                Some(
                    "preLaneChangeLeft"
                        | "preLaneChangeRight"
                        | "laneChange"
                        | "laneChangeBlocked"
                        | "laneChangeDenied"
                        | "parallaxBlinkerLeft"
                        | "parallaxBlinkerRight"
                )
            ))
}

// Steering guidance and the signal notice (`seen`) must disappear as soon as
// withdrawn, including from will_render.
fn remember(
    selection: Selection,
    seen: Option<Alert>,
    previous: &mut Option<Alert>,
) -> Option<Alert> {
    match selection {
        Selection::Current(alert) => {
            *previous = (!alert.steering_notice()).then(|| alert.clone());
            Some(alert)
        }
        Selection::Fallback(alert) => Some(alert),
        Selection::None => {
            if seen.is_some() {
                *previous = None;
            }
            seen
        }
    }
}

/// selfdrived translates its own alerts; these are made here. The language can change
/// while this program runs.
fn translated(mut selection: Selection, tr: impl Fn(&str) -> String) -> Selection {
    if let Selection::Fallback(alert) = &mut selection {
        alert.text1 = tr(&alert.text1);
        alert.text2 = tr(&alert.text2);
    }
    selection
}

/// The side a lane notice points to.
#[derive(Clone, Copy, PartialEq)]
enum Side {
    Left,
    Right,
}

pub struct Alerts {
    state: WidgetState,
    context: Context,
    policy: Policy,
    previous: Option<Alert>,
    /// The alert of this frame; the last one while it fades.
    shown: Option<Alert>,
    /// Opacity of the card and the glow.
    level: f64,
    side: Option<Side>,
    beside_junction: bool,
    /// The card of that alert, measured once.
    laid: Option<((Alert, bool), card::Card)>,
    glow: Texture,
    figures: Texture,
}
impl Alerts {
    pub fn new(context: Context, canvas: &mut Canvas) -> Result<Self, Error> {
        Ok(Self {
            state: WidgetState::default(),
            context,
            policy: Policy::new(true, str::to_owned),
            previous: None,
            shown: None,
            level: 0.,
            side: None,
            beside_junction: false,
            laid: None,
            glow: canvas.texture("icons_mici/onroad/alert_glow.png", Default::default())?,
            figures: canvas.texture("icons_mici/onroad/alert_figures.png", Default::default())?,
        })
    }
    /// Leave the right part of the camera picture to the junction badge.
    pub fn set_beside_junction(&mut self, beside: bool) {
        self.beside_junction = beside;
    }
    pub fn current(&mut self) -> Result<Option<Alert>, Error> {
        let input = Input::read(&self.context)?;
        let seen = blinker::seen(&self.context.messages.borrow().state, input.now)?;
        Ok(remember(
            translated(self.policy.select(&input), |text| self.context.tr(text)),
            seen,
            &mut self.previous,
        ))
    }
    /// Choose the alert of this frame, once and before anything is drawn.
    pub fn will_render(&mut self) -> Result<(Option<Alert>, bool), Error> {
        let current = self.current()?;
        let absent = current.is_none();
        self.level = fade(self.level, !absent);
        if absent && self.level == 0. {
            self.previous = None;
        }
        self.shown = current.or_else(|| self.previous.clone());
        self.side = self.lane_side()?;
        Ok((self.shown.clone(), absent))
    }
    /// A lane change names no side itself: read the lamps, and keep the side
    /// while they are dark.
    fn lane_side(&self) -> Result<Option<Side>, Error> {
        let Some(alert) = &self.shown else {
            return Ok(None);
        };
        Ok(
            match alert.alert_type.split('/').next().unwrap_or_default() {
                "preLaneChangeLeft" | "parallaxBlinkerLeft" => Some(Side::Left),
                "preLaneChangeRight" | "parallaxBlinkerRight" => Some(Side::Right),
                "laneChange" => {
                    let messages = self.context.messages.borrow();
                    let car = messages::car_state(&messages.state)?;
                    if car.get_left_blinker() {
                        Some(Side::Left)
                    } else if car.get_right_blinker() {
                        Some(Side::Right)
                    } else {
                        self.side
                    }
                }
                _ => None,
            },
        )
    }
}

/// A quarter of the way out per frame of the 20 fps screen; in, most of it at once.
fn fade(level: f64, on: bool) -> f64 {
    if on {
        (level + 0.1).clamp(0.7, 1.)
    } else {
        (level - 0.25).max(0.)
    }
}

impl Widget for Alerts {
    fn state(&self) -> &WidgetState {
        &self.state
    }
    fn state_mut(&mut self) -> &mut WidgetState {
        &mut self.state
    }
    fn paint(&mut self, _: &Frame<'_>, draw: &mut dyn Draw) -> Result<RenderResult, Error> {
        let shown = self.shown.clone();
        if let Some(alert) = &shown {
            self.card(draw, alert)?;
        }
        Ok(RenderResult::Bool(shown.is_some()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn a_warning_is_plain_from_its_first_frame_and_leaves_in_a_fifth_of_a_second() {
        let (mut level, mut seen) = (0., Vec::new());
        for on in [true, true, true, true, false, false, false, false] {
            level = fade(level, on);
            seen.push((level * 100.).round());
        }
        assert_eq!(seen, [70., 80., 90., 100., 75., 50., 25., 0.]);
    }

    #[test]
    fn the_call_to_take_over_is_in_the_language_of_the_screen() {
        let root = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../../openpilot/selfdrive/ui/translations"
        );
        let words =
            openpilot_ui_framework::multilang::Multilang::new(root.as_ref(), Some("ko")).unwrap();
        let policy = Policy::new(true, str::to_owned);
        let mut shown = |started: i64, now: f64| {
            let input = Input {
                current: Alert::default(),
                enabled: true,
                updated: false,
                receive_frame: 11,
                receive_time: 1.,
                started_frame: started,
                started_time: 1.,
                now,
                tici: true,
            };
            match translated(policy.select(&input), |text| words.tr(text).to_owned()) {
                Selection::Fallback(alert) => (alert.text1, alert.text2),
                _ => panic!("no fallback"),
            }
        };
        for (started, now, texts) in [
            (12, 7., ["openpilot 사용 불가", "시작 대기 중"]),
            (10, 7., ["즉시 수동 조작하세요", "시스템 응답 없음"]),
            (10, 17., ["시스템 응답 없음", "장치 재시작"]),
        ] {
            assert_eq!(shown(started, now), (texts[0].into(), texts[1].into()));
        }
    }

    #[test]
    fn steering_notices_never_reappear_during_a_fade() {
        let mut previous = None;
        for kind in [
            "steeringLimitExpected",
            "steeringLimitReached",
            "steeringAssistNeeded",
        ] {
            let lane = Alert {
                alert_type: "laneChange/warning".into(),
                ..Default::default()
            };
            remember(Selection::Current(lane.clone()), None, &mut previous);
            assert_eq!(previous.as_ref(), Some(&lane));
            let notice = Alert {
                alert_type: format!("{kind}/warning"),
                size: 1,
                status: 1,
                ..Default::default()
            };
            assert_eq!(
                remember(Selection::Current(notice.clone()), None, &mut previous),
                Some(notice)
            );
            assert!(remember(Selection::None, None, &mut previous)
                .or_else(|| previous.clone())
                .is_none());
        }
    }

    #[test]
    fn the_signal_notice_never_replaces_an_alert_and_leaves_without_a_fade() {
        let named = |kind: &str| Alert {
            alert_type: kind.into(),
            size: 1,
            ..Default::default()
        };
        let (alert, seen) = (
            named("steerSaturated/warning"),
            named("parallaxBlinkerLeft/warning"),
        );
        assert!(lane_notice(&seen));
        let mut previous = None;
        for selection in [
            Selection::Current(alert.clone()),
            Selection::Fallback(alert.clone()),
        ] {
            let shown = remember(selection, Some(seen.clone()), &mut previous);
            assert_eq!(shown.as_ref(), Some(&alert));
        }
        assert_eq!(previous.as_ref(), Some(&alert));
        let shown = remember(Selection::None, Some(seen.clone()), &mut previous);
        assert_eq!((shown.as_ref(), previous.as_ref()), (Some(&seen), None));
        assert_eq!(remember(Selection::None, None, &mut previous), None);
    }

    #[test]
    fn routine_notices_leave_the_header_visible() {
        let mut alert = Alert {
            alert_type: "laneChangeBlocked/warning".into(),
            status: 1,
            ..Default::default()
        };
        assert!(lane_notice(&alert));
        alert.status = 2;
        assert!(!lane_notice(&alert));
        alert.status = 0;
        alert.visual_alert = 2;
        assert!(!lane_notice(&alert));
        alert.visual_alert = 0;
        for name in [
            "steeringLimitExpected",
            "steeringLimitReached",
            "steeringAssistNeeded",
        ] {
            alert.alert_type = format!("{name}/warning");
            alert.status = 1;
            assert!(lane_notice(&alert));
            alert.status = 2;
            assert!(!lane_notice(&alert));
        }
        alert.status = 0;
        alert.alert_type = "laneChangeDenied/warning".into();
        assert!(lane_notice(&alert));
        alert.alert_type = "steerSaturated/warning".into();
        assert!(!lane_notice(&alert));
    }
}
