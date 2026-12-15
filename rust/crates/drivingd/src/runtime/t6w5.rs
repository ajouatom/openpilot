use crate::Error;
use openpilot_model_runtime::{
    catalog::{Bundle, Dtype, Kind, TensorSpec},
    qcom::QcomBundle,
};
use openpilot_modeld::{
    inputs::PolicyInputs, navigation::NAVIGATION_LEN, parse::RawOutputs,
    prediction::DrivingPrediction,
};

pub(super) const ID: &str = "n16-kr-t6w5";
const CHECKPOINT: &str =
    "2931d3d9-7c90-4988-a6af-654ed71e0af5/56320/96244b1f-6c4e-4adc-848d-eccd0b44b182";
const ONNX_SHA256: &str = "2cfe2d7873b56a2b7b53b594a9d14fe51afffccdedf6a63dc566c6a25c7f219a";
const POLICY_SCALARS: usize = 12;
const PACKED_SCALARS: usize = POLICY_SCALARS + NAVIGATION_LEN;
const MAP_SIDE: usize = 256;
const MAP_PIXELS: usize = MAP_SIDE * MAP_SIDE;
const MAP_SHAPE: [usize; 4] = [1, 1, MAP_SIDE, MAP_SIDE];
const WARP_SHAPE: [usize; 4] = [2, 6, 128, 256];
const MODEL_SHAPE: [usize; 2] = [1, 18597];
const STATE_TENSORS: [(&str, &[usize], Dtype); 5] = [
    ("state_img_q", &[2, 5, 6, 128, 256], Dtype::Uint8),
    ("state_desire_q", &[132, 1, 8], Dtype::Float32),
    ("state_feat_q", &[128, 1, 16384], Dtype::Float32),
    ("state_map_features_q", &[128, 1, 64], Dtype::Float32),
    ("state_navigation_features_q", &[128, 1, 64], Dtype::Float32),
];
const MODEL_SLICES: [(&str, [usize; 2]); 18] = [
    ("lane_lines", [0, 528]),
    ("lane_lines_prob", [528, 536]),
    ("road_edges", [536, 800]),
    ("meta", [800, 855]),
    ("desire_pred", [855, 887]),
    ("pose", [887, 899]),
    ("wide_from_device_euler", [899, 905]),
    ("road_transform", [905, 917]),
    ("plan", [917, 1907]),
    ("lead", [1907, 2051]),
    ("lead_prob", [2051, 2054]),
    ("desire_state", [2054, 2062]),
    ("action", [2062, 2066]),
    ("hidden_state", [2066, 18450]),
    ("map_features", [18450, 18514]),
    ("navigation_features", [18514, 18578]),
    ("pad", [18578, 18580]),
    ("noo_aux", [18580, 18597]),
];

pub(super) fn has_pinned_identity(bundle: &Bundle) -> bool {
    bundle.descriptor.metadata.model_checkpoint == CHECKPOINT
        && bundle.descriptor.sources.get("onnx").map(String::as_str) == Some(ONNX_SHA256)
}

pub(super) fn has_navigation_contract(bundle: &Bundle) -> bool {
    let descriptor = &bundle.descriptor;
    descriptor.metadata.model_checkpoint == CHECKPOINT
        || descriptor.sources.get("onnx").map(String::as_str) == Some(ONNX_SHA256)
        || descriptor.inputs.iter().any(|input| {
            matches!(
                input.name.as_str(),
                "nav_map" | "state_map_features_q" | "state_navigation_features_q"
            )
        })
        || descriptor
            .outputs
            .iter()
            .any(|output| output.name == "model" && output.shape.as_slice() == MODEL_SHAPE)
}

fn tensor_matches(specs: &[TensorSpec], name: &str, shape: &[usize], dtype: Dtype) -> bool {
    specs.iter().any(|spec| {
        spec.name == name
            && spec.shape == shape
            && std::mem::discriminant(&spec.dtype) == std::mem::discriminant(&dtype)
    })
}

pub(super) fn validate(bundle: &Bundle) -> Result<(), Error> {
    let descriptor = &bundle.descriptor;
    if bundle.backend != "qcom-cl" || descriptor.kind != Kind::Driving {
        return Err(Error::Contract("T6w5 requires a QCOM driving bundle"));
    }
    if !has_pinned_identity(bundle) {
        return Err(Error::Contract("T6w5 ONNX provenance mismatch"));
    }

    let frame_shape = [descriptor.nv12.bytes];
    let inputs: [(&str, &[usize], Dtype); 6] = [
        ("frame", &frame_shape, Dtype::Uint8),
        ("big_frame", &frame_shape, Dtype::Uint8),
        ("tfm", &[3, 3], Dtype::Float32),
        ("big_tfm", &[3, 3], Dtype::Float32),
        ("packed_npy_inputs", &[PACKED_SCALARS], Dtype::Float32),
        ("nav_map", &MAP_SHAPE, Dtype::Float32),
    ];
    let outputs: [(&str, &[usize], Dtype); 2] = [
        ("warped", &WARP_SHAPE, Dtype::Uint8),
        ("model", &MODEL_SHAPE, Dtype::Float32),
    ];
    if descriptor.inputs.len() != inputs.len() + STATE_TENSORS.len()
        || inputs
            .into_iter()
            .any(|(name, shape, dtype)| !tensor_matches(&descriptor.inputs, name, shape, dtype))
    {
        return Err(Error::Contract("invalid T6w5 QCOM policy inputs"));
    }
    if descriptor.outputs.len() != outputs.len() + STATE_TENSORS.len()
        || outputs
            .into_iter()
            .any(|(name, shape, dtype)| !tensor_matches(&descriptor.outputs, name, shape, dtype))
    {
        return Err(Error::Contract("invalid T6w5 QCOM policy outputs"));
    }

    // Exported next_state_* tensors are assigned to the corresponding resident
    // input before policy returns, so native bindings use the state_* name twice.
    if STATE_TENSORS.into_iter().any(|(name, shape, dtype)| {
        !tensor_matches(&descriptor.inputs, name, shape, dtype)
            || !tensor_matches(&descriptor.outputs, name, shape, dtype)
    }) {
        return Err(Error::Contract("invalid T6w5 QCOM state tensors"));
    }

    let metadata = &descriptor.metadata;
    let onnx_inputs: [(&str, &[usize]); 6] = [
        ("new_img", &WARP_SHAPE),
        ("desire", &[8]),
        ("traffic_convention", &[1, 2]),
        ("action_t", &[1, 2]),
        ("navigation", &[1, NAVIGATION_LEN]),
        ("nav_map", &MAP_SHAPE),
    ];
    let has_input =
        |name, shape: &[usize]| metadata.input_shapes.get(name).map(Vec::as_slice) == Some(shape);
    if metadata.input_shapes.len() != onnx_inputs.len() + STATE_TENSORS.len()
        || !onnx_inputs
            .into_iter()
            .all(|(name, shape)| has_input(name, shape))
        || !STATE_TENSORS
            .into_iter()
            .all(|(name, shape, _)| has_input(name, shape))
        || metadata.output_shapes.len() != 1
        || metadata.output_shapes.get("outputs").map(Vec::as_slice) != Some(&MODEL_SHAPE)
        || metadata.output_slices.len() != MODEL_SLICES.len()
        || MODEL_SLICES
            .iter()
            .any(|(name, range)| metadata.output_slices.get(*name) != Some(range))
    {
        return Err(Error::Contract("invalid T6w5 ONNX metadata"));
    }
    Ok(())
}

pub(super) fn validate_qcom_graph(bundle: &QcomBundle) -> Result<(), Error> {
    if !bundle.entrypoints().eq(["prepare", "policy"]) {
        return Err(Error::Contract("invalid T6w5 QCOM entrypoints"));
    }
    bundle.validate_zeroed_states(
        &STATE_TENSORS.map(|(name, shape, dtype)| {
            (name, shape.iter().product::<usize>() * dtype.item_size())
        }),
    )?;
    Ok(())
}

pub(super) struct Navigation {
    scalars: [f32; NAVIGATION_LEN],
    pub(super) map_bytes: Vec<u8>,
    pub(super) map_needs_upload: bool,
}

impl Navigation {
    pub(super) fn new() -> Self {
        Self {
            scalars: [0.; NAVIGATION_LEN],
            map_bytes: vec![0; MAP_PIXELS * size_of::<f32>()],
            map_needs_upload: true,
        }
    }

    pub(super) fn update(
        &mut self,
        navigation: &[f32; NAVIGATION_LEN],
        mode: i64,
        changed_map: Option<&[u8]>,
    ) -> Result<(), Error> {
        if changed_map.is_some_and(|map| map.len() != MAP_PIXELS) {
            return Err(Error::Contract("invalid T6w5 navigation map size"));
        }
        // NavModelCommand 2 sends NOO v0, which is not a T6w5 input encoding.
        let scalars = if mode == 2 {
            &[0.; NAVIGATION_LEN]
        } else {
            navigation
        };
        if scalars.iter().any(|value| !value.is_finite()) {
            return Err(Error::Contract("invalid T6w5 navigation scalars"));
        }
        self.scalars = *scalars;
        if let Some(map) = changed_map {
            for (target, &pixel) in self.map_bytes.chunks_exact_mut(size_of::<f32>()).zip(map) {
                target.copy_from_slice(&f32::from(pixel).to_ne_bytes());
            }
            self.map_needs_upload = true;
        }
        Ok(())
    }

    pub(super) fn pack(&self, inputs: &PolicyInputs, bytes: &mut [u8]) {
        for (target, value) in bytes.chunks_exact_mut(size_of::<f32>()).zip(
            inputs.packed()[..POLICY_SCALARS]
                .iter()
                .chain(&self.scalars),
        ) {
            target.copy_from_slice(&value.to_ne_bytes());
        }
    }
}

pub(super) fn parse_prediction(outputs: &RawOutputs<'_>) -> Result<DrivingPrediction, Error> {
    let mut prediction = DrivingPrediction::parse(outputs)?;
    // Keep the raw head in model output for diagnostics, without publishing nooAux.
    prediction.noo_aux = None;
    Ok(prediction)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::runtime::DrivingRuntime;
    use openpilot_model_runtime::catalog::Descriptor;
    use serde_json::{json, Value};

    fn descriptor() -> Value {
        let spec: Value = serde_json::from_str(include_str!(
            "../../../../../tools/jetlink/n16_kr_t6w5/spec.json"
        ))
        .unwrap();
        let mut inputs = vec![
            json!({"name": "frame", "dtype": "uint8", "shape": [4804608]}),
            json!({"name": "big_frame", "dtype": "uint8", "shape": [4804608]}),
            json!({"name": "tfm", "dtype": "float32", "shape": [3, 3]}),
            json!({"name": "big_tfm", "dtype": "float32", "shape": [3, 3]}),
            json!({"name": "packed_npy_inputs", "dtype": "float32", "shape": [59]}),
            json!({"name": "nav_map", "dtype": "float32", "shape": spec["input_shapes"]["nav_map"]}),
        ];
        let mut outputs = vec![
            json!({"name": "warped", "dtype": "uint8", "shape": spec["input_shapes"]["new_img"]}),
            json!({"name": "model", "dtype": "float32", "shape": spec["output_shapes"]["outputs"]}),
        ];
        for (name, shape) in spec["input_shapes"].as_object().unwrap() {
            if name.starts_with("state_") {
                let dtype = if name == "state_img_q" {
                    "uint8"
                } else {
                    "float32"
                };
                inputs.push(json!({"name": name, "dtype": dtype, "shape": shape}));
                let next = &spec["output_shapes"][format!("next_{name}")];
                outputs.push(json!({"name": name, "dtype": dtype, "shape": next}));
            }
        }
        json!({
            "version": 1, "kind": "driving", "camera": [1928, 1208],
            "nv12": {"stride": 2048, "y_height": 1216, "uv_height": 608, "bytes": 4804608},
            "sources": {"onnx": spec["sha256"]}, "inputs": inputs, "outputs": outputs,
            "metadata": {
                "model_checkpoint": spec["checkpoint"], "input_shapes": spec["input_shapes"],
                "output_shapes": {"outputs": spec["output_shapes"]["outputs"]},
                "output_slices": spec["output_slices"]
            }
        })
    }

    fn bundle(descriptor: Value, backend: &str) -> Bundle {
        Bundle {
            directory: "unavailable-t6w5-test-bundle".into(),
            descriptor: serde_json::from_value::<Descriptor>(descriptor).unwrap(),
            backend: backend.into(),
        }
    }

    #[test]
    fn pinned_spec_is_rejected_by_the_internal_loader_and_keeps_exact_offline_bindings() {
        let expected = bundle(descriptor(), "qcom-cl");
        validate(&expected).unwrap();
        // The default loader rejects it before touching a bundle or opening QCOM.
        assert!(matches!(
            unsafe { DrivingRuntime::load(&expected, 8) },
            Err(Error::Contract("T6w5 is reserved for Jetson USB"))
        ));
        assert_ne!(crate::internal_model::identify(&expected).id, ID);
        let cpu = bundle(descriptor(), "cpu-clang");
        assert!(validate(&cpu).is_err());

        let mut bad = descriptor();
        bad["sources"]["onnx"] = json!("0".repeat(64));
        let bad = bundle(bad, "qcom-cl");
        assert!(has_navigation_contract(&bad));
        assert!(validate(&bad).is_err());

        for (direction, name, field, replacement) in [
            ("inputs", "packed_npy_inputs", "shape", json!([1, 59])),
            ("inputs", "nav_map", "dtype", json!("float16")),
            ("outputs", "model", "shape", json!([18597])),
            (
                "outputs",
                "state_navigation_features_q",
                "name",
                json!("next_state_navigation_features_q"),
            ),
        ] {
            let mut bad = descriptor();
            let tensor = bad[direction]
                .as_array_mut()
                .unwrap()
                .iter_mut()
                .find(|binding| binding["name"] == name)
                .unwrap();
            tensor[field] = replacement;
            assert!(validate(&bundle(bad, "qcom-cl")).is_err(), "{name}");
        }

        let mut bad = descriptor();
        bad["metadata"]["output_slices"]["noo_aux"] = json!([18579, 18596]);
        assert!(validate(&bundle(bad, "qcom-cl")).is_err());
    }

    fn floats(bytes: &[u8]) -> impl Iterator<Item = f32> + '_ {
        bytes
            .chunks_exact(size_of::<f32>())
            .map(|word| f32::from_ne_bytes(word.try_into().unwrap()))
    }

    #[test]
    fn packs_policy_and_navigation_scalars_with_a_separate_fp32_map() {
        let mut policy = PolicyInputs::new(64).unwrap();
        policy.update(3, true, 0.25, 0.5);
        policy.set_features(&[33.; 64]).unwrap();
        policy.set_speed(42.);
        let scalars = std::array::from_fn(|i| 10. + i as f32);
        let map = vec![255; MAP_PIXELS];
        let mut navigation = Navigation::new();
        assert!(navigation.map_needs_upload);
        assert!(navigation.map_bytes.iter().all(|&byte| byte == 0));

        navigation.update(&scalars, 1, Some(&map)).unwrap();
        let mut packed = [0; 59 * size_of::<f32>()];
        navigation.pack(&policy, &mut packed);
        let packed_values: Vec<_> = floats(&packed).collect();
        assert_eq!(&packed_values[..12], &policy.packed()[..12]);
        assert_eq!(&packed_values[12..], &scalars);
        assert_eq!(navigation.map_bytes.len(), 256 * 256 * size_of::<f32>());
        assert!(floats(&navigation.map_bytes).all(|value| value == 255.));

        navigation.map_needs_upload = false;
        navigation.update(&scalars, 2, None).unwrap();
        navigation.pack(&policy, &mut packed);
        assert_eq!(
            floats(&packed[..48]).collect::<Vec<_>>(),
            &policy.packed()[..12]
        );
        assert!(floats(&packed[48..]).all(|value| value == 0.));
        assert!(!navigation.map_needs_upload);
        assert!(floats(&navigation.map_bytes).all(|value| value == 255.));

        assert!(navigation.update(&scalars, 1, Some(&[0])).is_err());
        assert!(navigation
            .update(&[f32::NAN; NAVIGATION_LEN], 1, None)
            .is_err());
        assert_eq!(navigation.scalars, [0.; NAVIGATION_LEN]);
        navigation
            .update(&scalars, 1, Some(&vec![0; MAP_PIXELS]))
            .unwrap();
        assert!(navigation.map_needs_upload);
        assert!(navigation.map_bytes.iter().all(|&byte| byte == 0));
    }

    #[test]
    fn reads_flat_prediction_and_keeps_noo_aux_out_of_control_publication() {
        let bundle = bundle(descriptor(), "qcom-cl");
        let mut values = vec![0.; 18597];
        values[917] = 17.5;
        values[2062..2066].copy_from_slice(&[0.25, -0.5, 2., 3.]);
        values[18580..].fill(4.);
        let outputs = RawOutputs::new(&values, &bundle.descriptor.metadata.output_slices).unwrap();
        let prediction = parse_prediction(&outputs).unwrap();
        assert_eq!(prediction.plan[0][0], 17.5);
        assert_eq!(prediction.direct_action, Some([0.25, -0.5]));
        assert_eq!(outputs.get("noo_aux").unwrap(), &[4.; 17]);
        assert_eq!(prediction.noo_aux, None);
    }
}
