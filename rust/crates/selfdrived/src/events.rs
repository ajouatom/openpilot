use crate::alerts::{enum_wire, Alert};
use crate::state::EventType;
use openpilot_cereal::log_capnp::onroad_event::EventName;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(tag = "name", rename_all = "snake_case")]
pub enum Callback {
    AudioFeedbackAlert,
    BelowEngageSpeedAlert,
    BelowSteerSpeedAlert,
    CalibrationIncompleteAlert,
    CalibrationInvalidAlert,
    CameraMalfunctionAlert,
    CarParserResult,
    CommIssueAlert,
    InvalidLkasSettingAlert,
    JoystickAlert,
    LongitudinalManeuverAlert,
    LowMemoryAlert,
    ModeldLaggingAlert,
    OutOfSpaceAlert,
    OverheatAlert,
    ParamsdInvalidAlert,
    PersonalityChangedAlert,
    PosenetInvalidAlert,
    ProcessNotRunningAlert,
    SoftDisableAlert { text: String },
    StartupMasterAlert,
    TorqueNnLoadAlert,
    UserSoftDisableAlert { text: String },
    WrongCarModeAlert,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Definition {
    Static { alert: Alert },
    Callback { callback: Callback },
}

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Category {
    pub category: EventType,
    pub definition: Definition,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct EventDefinition {
    #[serde(with = "enum_wire")]
    pub event: EventName,
    pub name: String,
    pub definitions: Vec<Category>,
}

#[derive(Deserialize)]
struct CatalogData {
    tici: Vec<EventDefinition>,
    mici: Vec<EventDefinition>,
}

pub struct Catalog {
    definitions: BTreeMap<u16, EventDefinition>,
}

impl Catalog {
    pub fn load(mici: bool) -> Result<Self, serde_json::Error> {
        let data: CatalogData = serde_json::from_str(include_str!("../data/alerts.json"))?;
        let definitions = if mici { data.mici } else { data.tici };
        Ok(Self {
            definitions: definitions
                .into_iter()
                .map(|entry| (entry.event.into(), entry))
                .collect(),
        })
    }

    pub fn get(&self, event: EventName) -> Option<&EventDefinition> {
        self.definitions.get(&event.into())
    }

    pub fn definitions(&self) -> impl Iterator<Item = &EventDefinition> {
        self.definitions.values()
    }
}

#[derive(Debug, thiserror::Error)]
pub enum CreateAlertError<E> {
    #[error("event {0:?} has no alert definition")]
    UndefinedEvent(EventName),
    #[error("alert callback failed: {0}")]
    Callback(E),
}

pub struct Events {
    catalog: Catalog,
    events: Vec<EventName>,
    static_events: Vec<EventName>,
    counters: BTreeMap<u16, u64>,
    steer_warning_fault_frames: u32,
    steer_warning_clear_frames: u32,
}

impl Events {
    pub fn new(catalog: Catalog) -> Self {
        Self {
            counters: catalog.definitions.keys().map(|key| (*key, 0)).collect(),
            catalog,
            events: Vec::new(),
            static_events: Vec::new(),
            steer_warning_fault_frames: 0,
            steer_warning_clear_frames: 0,
        }
    }

    pub fn catalog(&self) -> &Catalog {
        &self.catalog
    }

    pub fn names(&self) -> &[EventName] {
        &self.events
    }
    pub fn static_names(&self) -> &[EventName] {
        &self.static_events
    }

    pub fn counters(&self) -> &BTreeMap<u16, u64> {
        &self.counters
    }

    pub fn add(&mut self, event: EventName, static_event: bool) {
        let insert = |events: &mut Vec<EventName>| {
            let index = events.partition_point(|existing| u16::from(*existing) <= u16::from(event));
            events.insert(index, event);
        };
        if static_event {
            insert(&mut self.static_events);
        }
        insert(&mut self.events);
    }

    pub fn clear(&mut self) {
        if self.events.iter().any(|e| {
            matches!(
                e,
                EventName::SteerTempUnavailable | EventName::SteerTempUnavailableSilent
            )
        }) {
            self.steer_warning_fault_frames = (self.steer_warning_fault_frames + 1).min(12);
            self.steer_warning_clear_frames = 0;
        } else {
            self.steer_warning_clear_frames = (self.steer_warning_clear_frames + 1).min(100);
            if self.steer_warning_clear_frames >= 100 {
                self.steer_warning_fault_frames = 0;
            }
        }
        for (event, counter) in &mut self.counters {
            *counter = if self.events.iter().any(|item| u16::from(*item) == *event) {
                *counter + 1
            } else {
                0
            };
        }
        self.events.clone_from(&self.static_events);
    }

    pub fn contains(&self, category: EventType) -> bool {
        self.events.iter().any(|event| {
            self.categories(*event)
                .any(|item| item.category == category)
        })
    }

    pub fn categories(&self, event: EventName) -> impl Iterator<Item = &Category> {
        self.catalog
            .get(event)
            .into_iter()
            .flat_map(|entry| entry.definitions.iter())
    }

    pub fn create_alerts<E>(
        &self,
        categories: &[EventType],
        mut callback: impl FnMut(&Callback) -> Result<Alert, E>,
        mut translate: impl FnMut(&str) -> String,
    ) -> Result<Vec<Alert>, CreateAlertError<E>> {
        let mut alerts = Vec::new();
        for event in &self.events {
            let definition = self
                .catalog
                .get(*event)
                .ok_or(CreateAlertError::UndefinedEvent(*event))?;
            for category in categories {
                let Some(entry) = definition
                    .definitions
                    .iter()
                    .find(|entry| entry.category == *category)
                else {
                    continue;
                };
                let mut alert = match &entry.definition {
                    Definition::Static { alert } => alert.clone(),
                    Definition::Callback {
                        callback: definition,
                    } => callback(definition).map_err(CreateAlertError::Callback)?,
                };
                if matches!(
                    event,
                    EventName::SteerTempUnavailable | EventName::SteerTempUnavailableSilent
                ) && matches!(category, EventType::SoftDisable | EventType::Warning)
                    && alert.alert_status
                        != openpilot_cereal::log_capnp::selfdrive_state::AlertStatus::Critical
                    && self.steer_warning_fault_frames < 12
                {
                    continue;
                }
                alert.alert_text_1 = translate(&alert.alert_text_1);
                alert.alert_text_2 = alert.alert_text_2.as_deref().map(&mut translate);
                if 0.01 * (self.counters[&u16::from(*event)] + 1) as f64 >= alert.creation_delay {
                    alert.alert_type = format!("{}/{}", definition.name, category.as_str());
                    alert.event_type = Some(*category);
                    alerts.push(alert);
                }
            }
        }
        Ok(alerts)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn words(language: &str) -> openpilot_ui_framework::multilang::Multilang {
        let root = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../../openpilot/selfdrive/ui/translations"
        );
        openpilot_ui_framework::multilang::Multilang::new(root.as_ref(), Some(language)).unwrap()
    }

    /// Every text that is not made by a callback, as the screen gets it.
    fn texts(language: &str) -> Vec<(String, String)> {
        let words = words(language);
        let mut texts = Vec::new();
        for mici in [false, true] {
            for entry in Catalog::load(mici).unwrap().definitions() {
                for category in &entry.definitions {
                    if let Definition::Static { alert } = &category.definition {
                        for text in [&alert.alert_text_1, alert.wire_text_2().unwrap()] {
                            texts.push((entry.name.clone(), words.tr(text).to_owned()));
                        }
                    }
                }
            }
        }
        texts
    }

    #[test]
    fn no_korean_alert_text_reaches_another_language() {
        let hangul = |c: char| ('가'..='힣').contains(&c);
        for language in ["en", "zh-CHS", "zh-CHT"] {
            for (event, text) in texts(language) {
                assert!(!text.contains(hangul), "{language} {event}: {text}");
            }
            // The notices that this branch adds (`steering_notice`, `lane_notice`).
            let words = words(language);
            for text in [
                "Steer manually",
                "Steering assist near limit",
                "Steering assist at limit",
                "No lane on that side",
                "This line is not to be crossed",
            ] {
                assert!(
                    language == "en" || words.tr(text) != text,
                    "{language}: {text}"
                );
            }
        }
    }

    #[test]
    fn korean_alerts_say_what_happened_and_what_to_do() {
        let texts = texts("ko");
        for (event, text) in [
            ("startup", "언제든 직접 운전할 준비를 하세요"),
            ("manualRestart", "직접 출발하세요"),
            ("speedTooLow", "오픈파일럿이 해제되었습니다"),
            ("speedTooLow", "속도가 너무 낮습니다"),
            ("pedalPressed", "페달을 밟고 있습니다"),
            ("brakeHold", "오토홀드 작동 중"),
            ("trafficSignChanged", "신호가 바뀌었습니다"),
        ] {
            let found = texts
                .iter()
                .any(|(name, shown)| name == event && shown == text);
            assert!(found, "{event}: {text}");
        }
    }

    /// Steering stays on at this stage, so the text asks and does not announce.
    #[test]
    fn the_last_attention_stage_asks_the_driver_to_drive() {
        let words = words("ko");
        for mici in [false, true] {
            let mut events = Events::new(Catalog::load(mici).unwrap());
            for event in [EventName::DriverDistracted3, EventName::DriverUnresponsive3] {
                events.clear();
                events.add(event, false);
                let alerts = events
                    .create_alerts(
                        &[EventType::Permanent],
                        |_| Err(()),
                        |text| words.tr(text).to_owned(),
                    )
                    .unwrap();
                assert_eq!(alerts[0].alert_text_1, "즉시 직접 운전하세요");
            }
        }
    }

    /// events.py: the Tesla CAN red-light warning alerts, and its takeover
    /// soft-disables and blocks entry. Empty definitions ignored both.
    #[test]
    fn tesla_traffic_stop_events_carry_their_alerts() {
        for mici in [false, true] {
            let catalog = Catalog::load(mici).unwrap();
            let categories = |event: EventName| -> Vec<EventType> {
                catalog
                    .get(event)
                    .unwrap()
                    .definitions
                    .iter()
                    .map(|entry| entry.category)
                    .collect()
            };
            assert_eq!(
                categories(EventName::TeslaTrafficStopWarning),
                [EventType::Warning]
            );
            assert_eq!(
                categories(EventName::TeslaTrafficStopTakeover),
                [EventType::SoftDisable, EventType::NoEntry]
            );
        }
    }

    /// Steering assist without cruise shows only `Permanent` alerts. drivingd
    /// waits for a lane change only while it steers, so the blind spot needs
    /// no other gate; the other lane notices stay with cruise.
    #[test]
    fn a_car_in_the_blind_spot_is_shown_with_steering_assist_alone() {
        use EventName as E;
        use EventType::{Permanent, Warning};
        for mici in [false, true] {
            let shown = |event, categories: &[EventType]| {
                let mut events = Events::new(Catalog::load(mici).unwrap());
                events.add(event, false);
                events
                    .create_alerts(categories, |_| Err(()), str::to_owned)
                    .unwrap()
                    .len()
            };
            assert_eq!(shown(E::LaneChangeBlocked, &[Permanent]), 1);
            assert_eq!(shown(E::LaneChangeBlocked, &[Permanent, Warning]), 1);
            for event in [E::PreLaneChangeLeft, E::PreLaneChangeRight, E::LaneChange] {
                assert_eq!(shown(event, &[Permanent]), 0);
                assert_eq!(shown(event, &[Permanent, Warning]), 1);
            }
        }
    }
}
