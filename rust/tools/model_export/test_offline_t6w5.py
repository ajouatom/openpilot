from __future__ import annotations

import base64
import hashlib
import pickle
import struct
from dataclasses import replace
from pathlib import Path

import onnx
import pytest
from onnx import TensorProto, helper
from tinygrad import Tensor, dtypes
from tinygrad.uop.ops import Ops, UOp

from model_export import offline_t6w5
from model_export.offline_constants import prepare_constants
from model_export.offline_model import InitializedBuffer, OfflineModel
from model_export.offline_onnx import load_runner
from model_export.offline_pipeline import OfflinePipelineSpec, build_pipeline
from model_export.offline_publish import publish
from model_export.offline_schedule import schedule_outputs
from model_export.schema import Bindings, ExportError


DTYPES = {dtypes.uint8: TensorProto.UINT8, dtypes.float32: TensorProto.FLOAT}


def save_profile_fixture(path: Path, *, map_dtype: int = TensorProto.FLOAT) -> str:
    inputs = [helper.make_tensor_value_info(name, map_dtype if name == "nav_map" else DTYPES[value.dtype], value.shape)
              for name, value in offline_t6w5.INPUTS.items()]
    outputs = [helper.make_tensor_value_info(name, DTYPES[value.dtype], value.shape)
               for name, value in offline_t6w5.OUTPUTS.items()]
    constants = [
        helper.make_tensor("output_shape", TensorProto.INT64, [2], [1, 18597]),
        helper.make_tensor("one_u8", TensorProto.UINT8, [], [1]),
        helper.make_tensor("one_float", TensorProto.FLOAT, [], [1]),
    ]
    nodes = [
        helper.make_node("ReduceSum", ["nav_map"], ["map_sum"], keepdims=0),
        helper.make_node("ReduceSum", ["navigation"], ["nav_sum"], keepdims=0),
        helper.make_node("Add", ["map_sum", "nav_sum"], ["sum"]),
        helper.make_node("Expand", ["sum", "output_shape"], ["outputs"]),
        *(helper.make_node("Add", [name, "one_u8" if value.dtype == dtypes.uint8 else "one_float"], [f"next_{name}"])
          for name, value in offline_t6w5.STATES.items()),
    ]
    model = helper.make_model(helper.make_graph(nodes, "fixture", inputs, outputs, constants),
                              opset_imports=[helper.make_opsetid("", 20)])
    helper.set_model_props(model, {
        "model_checkpoint": offline_t6w5.CHECKPOINT,
        "output_slices": base64.b64encode(pickle.dumps({"hidden_state": slice(2066, 18450)})).decode(),
    })
    onnx.save(model, path)
    return hashlib.sha256(path.read_bytes()).hexdigest()


def test_t6w5_capture_binds_navigation_and_five_resident_states(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    path = tmp_path / "profile.onnx"
    digest = save_profile_fixture(path)
    monkeypatch.setattr(offline_t6w5, "SHA256", digest)
    monkeypatch.setattr(offline_t6w5, "SIZE", path.stat().st_size)
    pipeline = build_pipeline(OfflinePipelineSpec("driving", path, digest, (1928, 1208)))
    prepare, policy = pipeline.stages
    assert (prepare.name, policy.name) == ("prepare", "policy")
    inputs = pipeline.model.bindings.inputs
    outputs = pipeline.model.bindings.outputs
    assert inputs["packed_npy_inputs"].shape == (59,)
    assert inputs["nav_map"].shape == (1, 1, 256, 256) and inputs["nav_map"].dtype == dtypes.float32
    assert pipeline.metadata.output_shapes == {"outputs": (1, 18597)}
    assert outputs["model"].shape == (1, 18597)
    policy_arguments = {arg.buf_uop for call in policy.linear.src for arg in call.src[1:]}
    assert inputs["nav_map"].uop.buf_uop in policy_arguments
    assert inputs["packed_npy_inputs"].uop.buf_uop in policy_arguments
    initializers = {item.buffer: item.data for item in pipeline.model.initialized}
    for name, value in offline_t6w5.STATES.items():
        state = inputs[name]
        assert (state.shape, state.dtype) == (value.shape, value.dtype)
        assert outputs[name] is state
        assert state.uop.buf_uop in policy_arguments
        data = initializers[state.uop.buf_uop]
        assert len(data) == state.numel() * state.dtype.itemsize
        assert data.count(0) == len(data)


def test_t6w5_signature_rejects_a_quantized_map(tmp_path: Path) -> None:
    path = tmp_path / "wrong-map.onnx"
    digest = save_profile_fixture(path, map_dtype=TensorProto.UINT8)
    with pytest.raises(ExportError, match="input signature mismatch: nav_map"):
        offline_t6w5.read_metadata(OfflinePipelineSpec("driving", path, digest, (1928, 1208)))


@pytest.mark.parametrize("tinygrad_version", [1, 2])
def test_contiguous_requires_the_explicit_t6w5_opset(tmp_path: Path, tinygrad_version: int) -> None:
    transpose = helper.make_node("Transpose", ["input"], ["transposed"], perm=[1, 0])
    node = helper.make_node("Contiguous", ["transposed"], ["tile"], domain="org.tinygrad")
    invert = helper.make_node("Not", ["tile"], ["output"])
    graph = helper.make_graph([transpose, node, invert], "operators",
                              [helper.make_tensor_value_info("input", TensorProto.BOOL, [2, 3])],
                              [helper.make_tensor_value_info("output", TensorProto.BOOL, [3, 2])])
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 20), helper.make_opsetid("org.tinygrad", tinygrad_version)])
    path = tmp_path / "operators.onnx"
    onnx.save(model, path)
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    with pytest.raises(ExportError, match="org.tinygrad::Contiguous"):
        load_runner(path, digest)
    if tinygrad_version == 1:
        loaded = load_runner(path, digest, additional_operators=offline_t6w5.ADDITIONAL_OPERATORS)
        out = loaded.runner({"input": Tensor([[True, False, True], [False, False, True]], device="CPU")})["output"]
        assert out.tolist() == [[False, True], [True, True], [False, False]]
    else:
        with pytest.raises(ExportError, match="org.tinygrad::Contiguous"):
            load_runner(path, digest, additional_operators=offline_t6w5.ADDITIONAL_OPERATORS)


def test_t6w5_keeps_floating_constant_arithmetic_on_qcom() -> None:
    weight = Tensor.empty(4, device="QCOM")
    current = Tensor.empty(4, device="QCOM")
    weighted = (weight * 2.0).contiguous()
    constant_schedule = schedule_outputs((weighted,))
    output = current + weighted
    policy_schedule = schedule_outputs((output,))
    linear = UOp(Ops.LINEAR, src=(*constant_schedule.src, *policy_schedule.src))
    initialized = InitializedBuffer(weight.uop.base, struct.pack("<4f", 1, 2, 3, 4))
    model = OfflineModel(Bindings({"current": current}, {"model": output}), (initialized,))

    with pytest.raises(ExportError, match="unaudited floating arithmetic"):
        prepare_constants(model, linear)
    prepared = prepare_constants(model, linear, native_floating=True)
    assert len(linear.src) == 2 and prepared.linear.src == linear.src
    assert prepared.onetime_calls == 0 and prepared.initialized == (initialized,)


def test_t6w5_cannot_share_or_replace_an_existing_model_catalog(tmp_path: Path) -> None:
    spec = OfflinePipelineSpec("driving", tmp_path / "unopened.onnx", offline_t6w5.SHA256, (1928, 1208))
    unrelated = replace(spec, sha256="0" * 64, camera=(1344, 760))
    current = tmp_path / "driving-models" / "current.json"
    current.parent.mkdir()
    current.write_bytes(b"existing catalog")
    with pytest.raises(ExportError, match="requires an isolated"):
        publish(current.parent, [spec], None)
    assert current.read_bytes() == b"existing catalog"
    dedicated = tmp_path / offline_t6w5.CATALOG
    with pytest.raises(ExportError, match="only the pinned ONNX"):
        publish(dedicated, [spec, unrelated], None)
    assert not dedicated.exists()
