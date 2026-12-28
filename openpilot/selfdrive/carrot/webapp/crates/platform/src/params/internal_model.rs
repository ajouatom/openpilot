//! The comma's own driving model. drivingd reads `InternalDrivingModel`, an index into this
//! list, when it starts, and reports what it loaded in `InternalDrivingModelStatus`.
use super::{
    Params, ReadError,
    storage::{lock, replace},
};
use crate::models::{Choice, Group, ModelError};
use serde::Deserialize;

const KEY: &str = "InternalDrivingModel";
const STATUS_KEY: &str = "InternalDrivingModelStatus";
// The order is that of drivingd's internal_model::MODELS and carrot-server's INTERNAL_MODELS.
const MODELS: [(&str, &str); 5] = [
    ("cd210", "CD210"),
    ("cheddar", "Cheddar"),
    ("popv2", "POPv2"),
    ("nd", "North Dakota"),
    ("dtr6", "DTR6"),
];

#[derive(Default, Deserialize)]
struct Loaded {
    running: Option<String>,
    error: Option<String>,
}

impl Params {
    fn loaded(&self) -> Loaded {
        let bytes = self.value(STATUS_KEY, 64 * 1024).unwrap_or_default();
        serde_json::from_slice(&bytes).unwrap_or_default()
    }

    /// drivingd runs the first model when the index is missing or out of range.
    fn next(&self) -> (&'static str, &'static str) {
        let index = self.setting_int(KEY).ok();
        let model = index.and_then(|index| MODELS.get(usize::try_from(index).ok()?));
        *model.unwrap_or(&MODELS[0])
    }

    /// The model of the last drive since the comma started, the choice for the next one,
    /// and whether that drive could not load its choice.
    pub fn internal_model(&self) -> (Group, bool) {
        let loaded = self.loaded();
        let options = MODELS
            .iter()
            .map(|&(id, name)| Choice {
                id: id.into(),
                name: name.into(),
                noo: false,
                jetson_only: false,
                size: None,
                downloaded: false,
                partial_bytes: 0,
                jetson_bytes: None,
            })
            .collect();
        let group = Group {
            current: loaded.running,
            pending: self.next().0.into(),
            options,
        };
        (group, loaded.error.is_some())
    }

    pub fn internal_model_name(&self) -> String {
        let running = self.loaded().running;
        let known = MODELS
            .iter()
            .find(|(id, _)| Some(*id) == running.as_deref());
        known.map_or(self.next().1, |(_, name)| name).to_owned()
    }

    pub fn select_internal_model(&self, id: &str, expected: &str) -> Result<(), ModelError> {
        let index = MODELS
            .iter()
            .position(|(known, _)| *known == id)
            .ok_or(ModelError::Invalid)?;
        let _guard = lock(&self.1)?;
        if self.next().0 != expected {
            return Err(ModelError::Conflict);
        }
        replace(&self.1, &self.0, KEY, &index.to_string())?;
        if self.next().0 != id {
            return Err(ModelError::Read(ReadError::Io));
        }
        Ok(())
    }
}

#[test]
fn the_choice_is_the_index_that_drivingd_reads() {
    use std::fs;
    let root = std::env::temp_dir().join(format!(
        "carrot-internal-{:016x}",
        getrandom::u64().unwrap()
    ));
    let values = root.join("d");
    fs::create_dir_all(&values).unwrap();
    let params = Params::open(&root, "d").unwrap();
    let read = || {
        let (group, failed) = params.internal_model();
        (group.current, group.pending, failed)
    };
    assert_eq!(read(), (None, "cd210".into(), false));
    let mut expected = "cd210";
    for (index, id) in ["cd210", "cheddar", "popv2", "nd", "dtr6"]
        .iter()
        .enumerate()
    {
        params.select_internal_model(id, expected).unwrap();
        assert_eq!(
            fs::read_to_string(values.join(KEY)).unwrap(),
            index.to_string()
        );
        expected = id;
    }
    let refused = |id, expected| params.select_internal_model(id, expected).unwrap_err();
    assert_eq!(refused("scarab", "dtr6"), ModelError::Invalid);
    assert_eq!(refused("nd", "cd210"), ModelError::Conflict);
    assert_eq!(params.internal_model_name(), "DTR6");
    // What the last drive really ran wins over the choice for the next one.
    let status = r#"{"selected":"popv2","running":"cd210","error":"missing"}"#;
    fs::write(values.join(STATUS_KEY), status).unwrap();
    assert_eq!(read(), (Some("cd210".into()), "dtr6".into(), true));
    assert_eq!(params.internal_model_name(), "CD210");
    for bad in ["9", "-1", "x"] {
        fs::write(values.join(KEY), bad).unwrap();
        assert_eq!(params.internal_model().0.pending, "cd210", "{bad}");
    }
    fs::remove_dir_all(root).unwrap();
}
