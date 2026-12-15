from __future__ import annotations

import base64
import io
import pickle
from typing import TYPE_CHECKING, Any

from tinygrad import Context, dtypes
from tinygrad.nn.onnx import Domain, OnnxValue, OpSetId

from openpilot.selfdrive.modeld.get_model_metadata import MetadataOnnxPBParser, get_metadata_value_by_name

from .offline_onnx import load_runner
from .original import OriginalMetadata
from .schema import ExportError

if TYPE_CHECKING:
    from openpilot.selfdrive.modeld.compile_modeld import NV12Frame

    from .offline_pipeline import OfflinePipeline, OfflinePipelineSpec


CATALOG = "driving-models-n16-kr-t6w5"
SHA256 = "2cfe2d7873b56a2b7b53b594a9d14fe51afffccdedf6a63dc566c6a25c7f219a"
SIZE = 817_151_022
CHECKPOINT = "2931d3d9-7c90-4988-a6af-654ed71e0af5/56320/96244b1f-6c4e-4adc-848d-eccd0b44b182"
PACKED_FLOATS = 59
STATES = {
    "state_img_q": OnnxValue((2, 5, 6, 128, 256), dtypes.uint8, False, False),
    "state_desire_q": OnnxValue((132, 1, 8), dtypes.float32, False, False),
    "state_feat_q": OnnxValue((128, 1, 16384), dtypes.float32, False, False),
    "state_map_features_q": OnnxValue((128, 1, 64), dtypes.float32, False, False),
    "state_navigation_features_q": OnnxValue((128, 1, 64), dtypes.float32, False, False),
}
INPUTS = {
    "new_img": OnnxValue((2, 6, 128, 256), dtypes.uint8, False, False),
    "desire": OnnxValue((8,), dtypes.float32, False, False),
    "traffic_convention": OnnxValue((1, 2), dtypes.float32, False, False),
    "action_t": OnnxValue((1, 2), dtypes.float32, False, False),
    "nav_map": OnnxValue((1, 1, 256, 256), dtypes.float32, False, False),
    "navigation": OnnxValue((1, 47), dtypes.float32, False, False),
    **STATES,
}
OUTPUTS = {
    "outputs": OnnxValue((1, 18597), dtypes.float32, False, False),
    **{f"next_{name}": value for name, value in STATES.items()},
}
# Both operations use tinygrad's existing ONNX implementations. Contiguous
# materializes its input as declared, and Not inverts a boolean attention mask.
ADDITIONAL_OPERATORS = {"Contiguous": OpSetId(Domain.TINYGRAD, 1), "Not": OpSetId(Domain.ONNX, 20)}


class SignatureParser(MetadataOnnxPBParser):
    """Read the graph signature and metadata without deserializing its weights."""

    def _parse_GraphProto(self) -> dict[str, Any]:
        graph: dict[str, Any] = {"input": [], "output": []}
        for field, wire in self._parse_message(self._decode_end_pos()):
            match field:
                case 11:
                    graph["input"].append(self._parse_ValueInfoProto())
                case 12:
                    graph["output"].append(self._parse_ValueInfoProto())
                case _:
                    self.reader.skip_field(wire)
        return graph


class SliceUnpickler(pickle.Unpickler):
    def find_class(self, module: str, name: str) -> type:
        if (module, name) in {("builtins", "slice"), ("__builtin__", "slice")}:
            return slice
        raise ExportError(f"T6w5 output metadata refers to unexpected class {module}.{name}")


def read_metadata(spec: OfflinePipelineSpec) -> OriginalMetadata:
    with Context(DEV="CPU:LLVM"):
        parser = SignatureParser(spec.model)
        with parser.reader:
            model = parser.parse()
    graph = model["graph"]
    for direction, expected in (("input", INPUTS), ("output", OUTPUTS)):
        fields = graph[direction]
        actual = {field["name"]: field["parsed_type"] for field in fields}
        if len(fields) != len(actual) or actual != expected:
            mismatches = sorted(name for name in actual.keys() | expected.keys() if actual.get(name) != expected.get(name))
            raise ExportError(f"T6w5 ONNX {direction} signature mismatch: {', '.join(mismatches) or 'duplicate name'}")
    checkpoint = get_metadata_value_by_name(model, "model_checkpoint")
    output_slices = get_metadata_value_by_name(model, "output_slices")
    if checkpoint != CHECKPOINT or not isinstance(output_slices, str):
        raise ExportError("T6w5 ONNX checkpoint or output slices missing or different")
    slices = SliceUnpickler(io.BytesIO(base64.b64decode(output_slices))).load()
    if not isinstance(slices, dict):
        raise ExportError("T6w5 ONNX output slices must be a mapping")
    return {
        "model_checkpoint": checkpoint,
        "input_shapes": {name: value.shape for name, value in INPUTS.items()},
        "output_shapes": {name: value.shape for name, value in OUTPUTS.items()},
        "output_slices": slices,
    }


def build_t6w5(spec: OfflinePipelineSpec, nv12: NV12Frame) -> OfflinePipeline:
    from .offline_pipeline import recurrent_driving_pipeline

    if spec.kind != "driving" or spec.sha256 != SHA256 or spec.model.stat().st_size != SIZE:
        raise ExportError("T6w5 offline export requires the pinned driving ONNX")
    loaded = load_runner(spec.model, SHA256, additional_operators=ADDITIONAL_OPERATORS)
    raw = read_metadata(spec)
    return recurrent_driving_pipeline(loaded, spec, nv12, raw, navigation=True)
