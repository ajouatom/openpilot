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
pub const MODELS: [Model; 7] = [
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
    // commaai 64dce15d2 "Scarab" (openpilot 1.0's on-device model; carrot-wip
    // 9a12ad73f), ONNX 586696c9… unmodified: Cheddar's recurrent contract and
    // output layout, steers and accelerates from its own action head.
    Model {
        id: "scarab",
        name: "Scarab",
        directory: "driving-models-scarab",
    },
    // commaai k-model 5ee4d510 (carrot-wip 683732e11), ONNX 12d1f814…
    // unmodified: Scarab's contract plus the route map and the next maneuver,
    // so it follows navigation without an external GPU.
    Model {
        id: "k-model",
        name: "K-model Nav",
        directory: "driving-models-k-model",
    },
];

/// The longest a frame of K-model Nav may take on the comma: 20 Hz leaves
/// 50 ms, and the driver monitoring model and the screen share the GPU. It has
/// six times CD210's arithmetic and was never timed there, so the daemon times
/// it before driving on it.
pub const FRAME_LIMIT: std::time::Duration = std::time::Duration::from_millis(45);

/// POPv2's policy checkpoint, as it appears in the combined model metadata.
const POPV2_POLICY: &str = "05a58a51-e0e3-4e9b-8e27-e644685f2c50";
/// North Dakota's policy checkpoint, in the wrapped model's metadata.
const NORTH_DAKOTA_POLICY: &str = "86d23b15-5c26-464d-9fb5-e857f025462c";
/// DTR6's policy checkpoint, in the wrapped model's metadata.
const DTR6_POLICY: &str = "a423dec7-7dcc-4523-aaae-a4012d56b9b5";
/// Scarab's policy checkpoint (vision 22843c35-…/40960, policy …/1).
const SCARAB_POLICY: &str = "b387361f-2abe-4fd3-b341-2f920dcd4aea";
/// K-model Nav's whole checkpoint name.
const K_MODEL: &str = "intact_10c_s4f_diff_boost";

#[must_use]
pub fn selected(value: i32) -> &'static Model {
    usize::try_from(value)
        .ok()
        .and_then(|index| MODELS.get(index))
        .unwrap_or(&MODELS[0])
}

/// The model a loaded bundle actually runs, from its contract and checkpoint.
#[must_use]
pub fn identify(bundle: &Bundle) -> &'static Model {
    let checkpoint = &bundle.descriptor.metadata.model_checkpoint;
    // Checked first: North Dakota, DTR6, Scarab and K-model also have
    // Cheddar's recurrent state inputs.
    if checkpoint.contains(NORTH_DAKOTA_POLICY) {
        &MODELS[3]
    } else if checkpoint.contains(DTR6_POLICY) {
        &MODELS[4]
    } else if checkpoint.contains(SCARAB_POLICY) {
        &MODELS[5]
    } else if checkpoint == K_MODEL {
        &MODELS[6]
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
    use super::{selected, MODELS};

    #[test]
    fn param_values_map_to_models_and_unknown_values_to_cd210() {
        assert_eq!(selected(0).id, "cd210");
        assert_eq!(selected(1).id, "cheddar");
        assert_eq!(selected(2).id, "popv2");
        assert_eq!(selected(3).id, "nd");
        assert_eq!(selected(4).id, "dtr6");
        assert_eq!(selected(5).id, "scarab");
        assert_eq!(selected(6).id, "k-model");
        assert_eq!(selected(7).id, "cd210");
        assert_eq!(selected(-1).id, "cd210");
        assert_eq!(MODELS[0].directory, "driving-models");
    }
}
