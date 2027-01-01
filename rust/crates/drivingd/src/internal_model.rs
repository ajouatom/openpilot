//! The selectable internal driving models (`InternalDrivingModel`).
//!
//! CD210 ships in the runtime bundle (`driving-models`); every other model is
//! a separate native catalog next to it. A model that fails to load keeps the
//! drive on CD210, and InternalDrivingModelStatus reports both ids.
use openpilot_model_runtime::catalog::Bundle;

#[derive(Debug, PartialEq, Eq)]
pub struct Model {
    /// Stable id written to InternalDrivingModelStatus and used by the web.
    pub id: &'static str,
    pub name: &'static str,
    /// Catalog directory next to `driving-models`.
    pub directory: &'static str,
}

pub const CD210: Model = Model {
    id: "cd210",
    name: "CD210",
    directory: "driving-models",
};

/// Param value -> model. Values not listed select CD210.
pub const MODELS: [Model; 5] = [
    CD210,
    // carrot-wip 1a307a02e, ONNX 350a47ea…: recurrent state inside the graph.
    Model {
        id: "cheddar",
        name: "Cheddar",
        directory: "driving-models-cheddar",
    },
    // commaai 62bf6fb07 (sunnypilot "Pop Model v2"): CD210's vision with
    // policy 05a58a51, combined with CD210's recipe (combine_split_model.py).
    Model {
        id: "popv2",
        name: "POPv2",
        directory: "driving-models-popv2",
    },
    // commaai b9994c7c9 "North Dakota Model" (2024-04): the 2024 supercombo
    // wrapped in the recurrent contract (wrap_legacy_supercombo.py).
    Model {
        id: "nd",
        name: "North Dakota",
        directory: "driving-models-nd",
    },
    // commaai a6cf39c07 "Down To Ride" (2025-08, sunnypilot "DTR6"): split
    // vision/policy wrapped in the recurrent contract (wrap_legacy_supercombo.py
    // --kind split2025); steers from the plan, as 2025 modeld did.
    Model {
        id: "dtr6",
        name: "DTR6",
        directory: "driving-models-dtr6",
    },
];

/// POPv2's policy checkpoint, as it appears in the combined model metadata.
const POPV2_POLICY: &str = "05a58a51-e0e3-4e9b-8e27-e644685f2c50";
/// North Dakota's policy checkpoint, in the wrapped model's metadata.
const NORTH_DAKOTA_POLICY: &str = "86d23b15-5c26-464d-9fb5-e857f025462c";
/// DTR6's policy checkpoint, in the wrapped model's metadata.
const DTR6_POLICY: &str = "a423dec7-7dcc-4523-aaae-a4012d56b9b5";

#[must_use]
pub fn selected(value: i32) -> &'static Model {
    usize::try_from(value)
        .ok()
        .and_then(|index| MODELS.get(index))
        .unwrap_or(&MODELS[0])
}

/// The model of this drive, and why it does not run if it already failed. The manager clears
/// InternalDrivingModelStatus when a drive starts, so one that is there comes from a modeld
/// that ended in this drive: a choice made since then waits for the next drive, and what did
/// not load is not tried again.
#[must_use]
pub fn of_this_drive(choice: i32, status: Option<&[u8]>) -> (&'static Model, Option<String>) {
    let status: serde_json::Value = status
        .and_then(|bytes| serde_json::from_slice(bytes).ok())
        .unwrap_or_default();
    match MODELS.iter().find(|model| status["selected"] == model.id) {
        Some(model) => (model, status["error"].as_str().map(str::to_owned)),
        None => (selected(choice), None),
    }
}

/// The model a loaded bundle actually runs, from its contract and checkpoint.
#[must_use]
pub fn identify(bundle: &Bundle) -> &'static Model {
    let checkpoint = &bundle.descriptor.metadata.model_checkpoint;
    // Checked first: North Dakota and DTR6 also have Cheddar's recurrent
    // state inputs.
    if checkpoint.contains(NORTH_DAKOTA_POLICY) {
        &MODELS[3]
    } else if checkpoint.contains(DTR6_POLICY) {
        &MODELS[4]
    } else if bundle
        .descriptor
        .inputs
        .iter()
        .any(|input| input.name == "state_img_q")
    {
        &MODELS[1]
    } else if checkpoint.contains(POPV2_POLICY) {
        &MODELS[2]
    } else {
        &MODELS[0]
    }
}

#[cfg(test)]
mod tests {
    use super::{of_this_drive, selected, MODELS};

    #[test]
    fn a_choice_made_while_driving_waits_for_the_next_drive() {
        let root = tempfile::tempdir().unwrap();
        let params = openpilot_params::Params::open(root.path(), "d").unwrap();
        let model = |choice| {
            let status = params.get("InternalDrivingModelStatus").unwrap();
            let (model, error) = of_this_drive(choice, status.as_deref());
            (model.id, error)
        };
        for (choice, status, again) in [
            (
                0,
                r#"{"selected":"cd210","running":"cd210","error":null}"#,
                None,
            ),
            (
                4,
                r#"{"selected":"dtr6","running":"dtr6","error":null}"#,
                None,
            ),
            (
                4,
                r#"{"selected":"dtr6","running":"cd210","error":"load: x"}"#,
                Some("load: x".to_owned()),
            ),
        ] {
            let first = model(choice);
            assert_eq!(first, (MODELS[choice as usize].id, None));
            params
                .put("InternalDrivingModelStatus", status.as_bytes())
                .unwrap();
            assert_eq!(model(1), (first.0, again));
            // The manager, when the next drive starts.
            params
                .clear(openpilot_params::CLEAR_ON_ONROAD_TRANSITION)
                .unwrap();
            assert_eq!(model(1), ("cheddar", None));
        }
        params.put("InternalDrivingModelStatus", b"[").unwrap();
        assert_eq!(model(2), ("popv2", None));
    }

    #[test]
    fn param_values_map_to_models_and_unknown_values_to_cd210() {
        assert_eq!(selected(0).id, "cd210");
        assert_eq!(selected(1).id, "cheddar");
        assert_eq!(selected(2).id, "popv2");
        assert_eq!(selected(3).id, "nd");
        assert_eq!(selected(4).id, "dtr6");
        assert_eq!(selected(7).id, "cd210");
        assert_eq!(selected(-1).id, "cd210");
        assert_eq!(MODELS[0].directory, "driving-models");
    }
}
