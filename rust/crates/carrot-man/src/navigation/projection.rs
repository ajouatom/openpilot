use crate::sources::{Instruction, SafetyItem, Selection, Source};
use serde::Serialize;

#[derive(Clone, Debug, PartialEq)]
enum Key {
    Speed(Option<SafetyItem>, Option<SafetyItem>, Option<i64>, bool),
    Guidance(Instruction),
    Receipt(bool, Option<f64>),
    Route(bool, Option<u64>, Vec<(f64, f64)>),
}
#[derive(Default)]
pub(super) struct Projector {
    session: Option<(Source, String)>,
    keys: [Option<Key>; 6],
    sequences: [u64; 6],
}
#[derive(Clone, Debug, Serialize)]
pub struct Projected {
    #[serde(skip)]
    pub external_route_active: bool,
    pub selection: Selection,
    pub session_id: String,
    pub sequences: [u64; 6],
}

impl Projector {
    pub fn project(&mut self, selection: Selection) -> Projected {
        let Some(snapshot) = &selection.snapshot else {
            return Projected {
                external_route_active: false,
                selection,
                session_id: String::new(),
                sequences: [0; 6],
            };
        };
        let session = (snapshot.source, snapshot.session_id.clone());
        if self.session.as_ref() != Some(&session) {
            self.session = Some(session);
            self.keys = std::array::from_fn(|_| None);
        }
        let c = &snapshot.control;
        let (primary, secondary) = if c.off_route {
            (None, None)
        } else {
            (c.safety.clone(), c.secondary_safety.clone())
        };
        let category = if [&primary, &secondary]
            .iter()
            .any(|s| s.as_ref().is_some_and(|s| s.kind == 22))
        {
            c.road_category
        } else {
            None
        };
        // A route can change without a revision bump. Compare its borrowed
        // points as before, and copy them only when recording a new key.
        if !matches!(
            &self.keys[4],
            Some(Key::Route(present, revision, points))
                if *present == c.route_present
                    && *revision == c.route_revision
                    && points == &c.route_points
        ) {
            self.keys[4] = Some(Key::Route(
                c.route_present,
                c.route_revision,
                c.route_points.clone(),
            ));
            self.sequences[4] += 1;
        }
        let keys = [
            (0, Key::Speed(primary, secondary, category, c.off_route)),
            (1, Key::Guidance(c.current.clone())),
            (2, Key::Guidance(c.next.clone())),
            (
                3,
                Key::Receipt(c.position_present, c.position_received_mono_s),
            ),
            (
                5,
                Key::Receipt(c.traffic_present, c.traffic_received_mono_s),
            ),
        ];
        for (index, key) in keys {
            if self.keys[index].as_ref() != Some(&key) {
                self.keys[index] = Some(key);
                self.sequences[index] += 1;
            }
        }
        Projected {
            external_route_active: c.current.present
                || c.next.present
                || c.route_present
                || c.off_route
                || c.destination_present,
            session_id: format!("{}:{}", snapshot.source.name(), snapshot.session_id),
            selection,
            sequences: self.sequences,
        }
    }
}
