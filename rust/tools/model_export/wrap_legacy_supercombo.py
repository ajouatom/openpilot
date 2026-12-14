"""Wrap a 2024 comma supercombo (e.g. North Dakota) in the recurrent contract.

The 2024 supercombo (commaai/openpilot b9994c7c9 "North Dakota Model") keeps
every history at 20 Hz on the host: two consecutive frames, 100 desire pulses,
99 past hidden states and its own last 100 desired curvatures. drivingd's
recurrent path (Cheddar's contract) keeps history inside the graph instead, so
this wrapper moves the 2024 modeld.py bookkeeping into the ONNX:

  inputs   new_img [2,6,128,256] uint8 (road, wide: current frame)
           desire [8] (rising-edge pulse), traffic_convention [1,2],
           action_t [1,2] (lateral time is the 2024 steer_delay),
           v_ego [1,1]
  state    state_img_q [2,6,128,256] uint8   previous frame
           state_desire_q [100,9] float32     desire pulses + past curvature
           state_feat_q [99,512] float32      past hidden states
  output   outputs [1,N] fp16 in the current layout, next_state_* as above

Output conversion so the Rust parser stays unchanged:
  plan   5-hypothesis MHP (5 x 991) -> the most likely hypothesis (990),
         as parse_model_outputs.parse_mdn picks it in 2024
  meta   2024 layout (48) -> current layout (55); BRAKE_PRESS and the 0 s
         GAS_PRESS did not exist and read as logit -20 (probability ~0)
  desired_curvature  kept: drivingd steers with it, as 2024 controlsd did
lead (2-hypothesis MHP, 102) is already read by parse.rs.

A 2025 split model (commaai a6cf39c07 "Down To Ride", sunnypilot "DTR6";
--kind split2025, VISION.onnx POLICY.onnx) keeps a 20 Hz history too but feeds
the policy every fourth entry (TEMPORAL_SKIP 4, 25 entries) and the vision
frames t-4 and t; the same contract then holds
  state_img_q [2,4,6,128,256] uint8   frames t-4..t-1
  state_desire_q [99,8] float32        desire pulses t-99..t-1
  state_feat_q [99,512] float32        hidden states t-99..t-1
prev_desired_curv is fed zeros (2025 modeld.py multiplied it by 0) and
lateral_control_params = [v_ego, action_t - DRIVINGD_ACTION_OFFSET] (2025:
lateral delay + LAT_SMOOTH_SECONDS). 2025 modeld steered from the plan, so the
desired_curvature head is left out and drivingd steers from the plan.

Usage: wrap_legacy_supercombo.py SUPERCOMBO.onnx OUT.onnx --name NAME
       wrap_legacy_supercombo.py --kind split2025 VISION.onnx POLICY.onnx OUT.onnx --name NAME
"""
from __future__ import annotations

import argparse
import codecs
import pickle

import numpy as np
import onnx
from onnx import TensorProto, helper, numpy_helper

PLAN_MHP = 5
MISSING_LOGIT = -20.0
# drivingd's lateral action time is lateral delay (+ LatSmoothSec) + 0.05 + 0.025.
DRIVINGD_ACTION_OFFSET = 0.075
TEMPORAL_SKIP = 4
# Only these output heads are carried over (sim_pose is not read by drivingd
# but kept so the layout stays recognisable next to the 2024 one).
HEADS = ("lane_lines", "lane_lines_prob", "road_edges", "lead", "lead_prob", "desire_state", "desire_pred", "pose",
         "wide_from_device_euler", "sim_pose", "road_transform", "desired_curvature", "hidden_state")


def metadata(model: onnx.ModelProto) -> dict[str, str]:
    return {prop.key: prop.value for prop in model.metadata_props}


def dims(value: onnx.ValueInfoProto) -> list[int]:
    return [d.dim_value for d in value.type.tensor_type.shape.dim]


def fold_constants(model: onnx.ModelProto) -> int:
    """Constant nodes -> initializers of the same name and value.

    The offline exporter reads reshape/split/axes arguments only from source
    tensors (initializers); the 2024 graph carries them as Constant nodes.
    """
    keep, folded = [], 0
    for n in model.graph.node:
        if n.op_type != "Constant":
            keep.append(n)
            continue
        if [a.name for a in n.attribute] != ["value"]:
            raise ValueError(f"unsupported Constant form in {n.name}")
        tensor = onnx.TensorProto()
        tensor.CopyFrom(n.attribute[0].t)
        tensor.name = n.output[0]
        model.graph.initializer.append(tensor)
        folded += 1
    del model.graph.node[:]
    model.graph.node.extend(keep)
    return folded


def meta_index() -> np.ndarray:
    """Current meta position -> 2024 meta position (48 = missing)."""
    index = np.full(55, 48, np.int64)
    index[0] = 0  # engaged
    for t in range(5):  # 2, 4, 6, 8, 10 s: gas/brake disengage, steer override, hard brake 3/4/5
        for j in range(6):
            index[1 + 6 * t + j] = 1 + 7 * t + j
    for k in range(6):  # 0, 2, ..., 10 s
        if k:
            index[31 + 4 * k] = 7 + 7 * (k - 1)  # gas press (2024 has 2..10 s only)
        index[33 + 4 * k] = 36 + 2 * k  # left blinker
        index[34 + 4 * k] = 37 + 2 * k  # right blinker
    return index


def wrap(model: onnx.ModelProto, name: str) -> onnx.ModelProto:
    shapes = {value.name: dims(value) for value in model.graph.input}
    desire_n = shapes["desire"][1]
    history, feature = shapes["features_buffer"][1:]
    expected = {"input_imgs": [1, 12, 128, 256], "big_input_imgs": [1, 12, 128, 256], "desire": [1, desire_n, 8],
                "traffic_convention": [1, 2], "lateral_control_params": [1, 2],
                "prev_desired_curv": [1, desire_n, 1], "features_buffer": [1, history, feature]}
    if shapes != expected or desire_n != history + 1:
        raise ValueError(f"not a 2024 supercombo contract: {shapes}")
    meta = metadata(model)
    old = pickle.loads(codecs.decode(meta["output_slices"].encode(), "base64"))
    total = dims(model.graph.output[0])[1]
    old = {key: value.indices(total)[:2] for key, value in old.items()}
    plan_start, plan_stop = old["plan"]
    plan_width = (plan_stop - plan_start) // PLAN_MHP
    if plan_start != 0 or plan_width * PLAN_MHP != plan_stop - plan_start or old["meta"][1] - old["meta"][0] != 48:
        raise ValueError("unexpected 2024 plan/meta layout")
    hidden_start, hidden_stop = old["hidden_state"]
    if hidden_stop - hidden_start != feature or old["desired_curvature"][1] - old["desired_curvature"][0] != 2:
        raise ValueError("unexpected hidden state / desired curvature width")

    nd = onnx.compose.add_prefix(model, "nd/")
    folded = fold_constants(nd)
    fp16, f32, u8 = TensorProto.FLOAT16, TensorProto.FLOAT, TensorProto.UINT8
    init: list[onnx.TensorProto] = []

    def const(value, dtype=np.int64) -> str:
        tensor_name = f"c{len(init)}"
        init.append(numpy_helper.from_array(np.asarray(value, dtype), tensor_name))
        return tensor_name

    # Nodes feeding the 2024 graph come before it, nodes reading its output after.
    before: list[onnx.NodeProto] = []
    after: list[onnx.NodeProto] = []
    nodes = before

    def node(op: str, inputs: list[str], **attrs) -> str:
        out = f"n{len(before) + len(after)}_{op.lower()}"
        nodes.append(helper.make_node(op, inputs, [out], name=out, **attrs))
        return out

    def take(source: str, start: int, stop: int, axis: int) -> str:
        return node("Slice", [source, const([start]), const([stop]), const([axis])])

    def bind(source: str, target: str) -> None:
        nodes.append(helper.make_node("Identity", [source], [target], name=f"bind_{target.replace('/', '_')}"))

    # Images: previous then current frame, 0..255 as fp16 (2024 loadyuv).
    for camera, target in ((0, "nd/input_imgs"), (1, "nd/big_input_imgs")):
        pair = node("Concat", [node("Gather", ["state_img_q", const(camera)], axis=0),
                               node("Gather", ["new_img", const(camera)], axis=0)], axis=0)
        bind(node("Cast", [node("Reshape", [pair, const([1, 12, 128, 256])])], to=fp16), target)
    bind("new_img", "next_state_img_q")

    # Desire pulses: shift by one frame, newest last (modeld.py 2024).
    desire_hist = node("Concat", [take(take("state_desire_q", 1, desire_n, 0), 0, 8, 1),
                                  node("Reshape", ["desire", const([1, 8])])], axis=0)
    bind(node("Cast", [node("Reshape", [desire_hist, const([1, desire_n, 8])])], to=fp16), "nd/desire")
    past_curv = take("state_desire_q", 8, 9, 1)
    bind(node("Cast", [node("Reshape", [past_curv, const([1, desire_n, 1])])], to=fp16), "nd/prev_desired_curv")
    bind(node("Cast", [node("Reshape", ["state_feat_q", const([1, history, feature])])], to=fp16),
         "nd/features_buffer")
    bind(node("Cast", ["traffic_convention"], to=fp16), "nd/traffic_convention")
    lateral = node("Concat", ["v_ego", take("action_t", 0, 1, 1)], axis=1)
    bind(node("Cast", [lateral], to=fp16), "nd/lateral_control_params")

    out = "nd/outputs"
    nodes = after
    # Next states.
    hidden = node("Cast", [take(out, hidden_start, hidden_stop, 1)], to=f32)
    nodes.append(helper.make_node("Concat", [take("state_feat_q", 1, history, 0), hidden], ["next_state_feat_q"],
                                  axis=0, name="next_feat"))
    curv_start = old["desired_curvature"][0]
    curv = node("Cast", [take(out, curv_start, curv_start + 1, 1)], to=f32)
    next_curv = node("Concat", [take(past_curv, 1, desire_n, 0), curv], axis=0)
    nodes.append(helper.make_node("Concat", [desire_hist, next_curv], ["next_state_desire_q"], axis=1,
                                  name="next_desire"))

    # Plan: most likely of the five hypotheses (weight logit is the last value).
    hypotheses = node("Reshape", [take(out, plan_start, plan_stop, 1), const([PLAN_MHP, plan_width])])
    weights = node("Reshape", [take(hypotheses, plan_width - 1, plan_width, 1), const([PLAN_MHP])])
    best = node("ArgMax", [weights], axis=0, keepdims=1)
    chosen = take(node("Gather", [hypotheses, best], axis=0), 0, plan_width - 1, 1)
    heads = {"plan": chosen}
    # Meta: 2024 layout -> current layout.
    meta_old = node("Concat", [take(out, *old["meta"], 1), const([[MISSING_LOGIT]], np.float16)], axis=1)
    heads["meta"] = node("Gather", [meta_old, const(meta_index())], axis=1)
    for key in HEADS:
        heads[key] = take(out, *old[key], 1)

    order = ["plan", "lane_lines", "lane_lines_prob", "road_edges", "lead", "lead_prob", "desire_state", "meta",
             "desire_pred", "pose", "wide_from_device_euler", "sim_pose", "road_transform", "desired_curvature",
             "hidden_state"]
    widths = {"plan": plan_width - 1, "meta": 55, **{key: old[key][1] - old[key][0] for key in HEADS}}
    slices, position = {}, 0
    for key in order:
        slices[key] = slice(position, position + widths[key])
        position += widths[key]
    nodes.append(helper.make_node("Concat", [heads[key] for key in order], ["outputs"], axis=1, name="outputs"))

    inputs = [
        helper.make_tensor_value_info("new_img", u8, [2, 6, 128, 256]),
        helper.make_tensor_value_info("desire", f32, [8]),
        helper.make_tensor_value_info("traffic_convention", f32, [1, 2]),
        helper.make_tensor_value_info("action_t", f32, [1, 2]),
        helper.make_tensor_value_info("v_ego", f32, [1, 1]),
        helper.make_tensor_value_info("state_img_q", u8, [2, 6, 128, 256]),
        helper.make_tensor_value_info("state_desire_q", f32, [desire_n, 9]),
        helper.make_tensor_value_info("state_feat_q", f32, [history, feature]),
    ]
    outputs = [
        helper.make_tensor_value_info("outputs", fp16, [1, position]),
        helper.make_tensor_value_info("next_state_img_q", u8, [2, 6, 128, 256]),
        helper.make_tensor_value_info("next_state_desire_q", f32, [desire_n, 9]),
        helper.make_tensor_value_info("next_state_feat_q", f32, [history, feature]),
    ]
    graph = helper.make_graph(before + list(nd.graph.node) + after, name, inputs, outputs,
                              initializer=init + list(nd.graph.initializer))
    wrapped = helper.make_model(graph, producer_name="carrot-legacy-supercombo-wrapper",
                                opset_imports=list(model.opset_import))
    wrapped.ir_version = model.ir_version
    checkpoint = f"{name}:{meta.get('vision_model', '?')}+{meta.get('policy_model', '?')}"
    helper.set_model_props(wrapped, {
        "model_checkpoint": checkpoint,
        "output_slices": codecs.encode(pickle.dumps(slices), "base64").decode(),
    })
    onnx.checker.check_model(wrapped)
    print(f"wrapped {name}: outputs {total} -> {position}, history {history}, {folded} constants folded, "
          f"checkpoint {checkpoint}")
    return wrapped


class Builder:
    """Wrapper nodes and constants. New nodes go to `nodes`, which wrap_split
    points at the list placed before, between or after the wrapped graphs."""

    def __init__(self) -> None:
        self.init: list[onnx.TensorProto] = []
        self.count = 0
        self.nodes: list[onnx.NodeProto] = []

    def const(self, value, dtype=np.int64) -> str:
        name = f"c{len(self.init)}"
        self.init.append(numpy_helper.from_array(np.asarray(value, dtype), name))
        return name

    def node(self, op: str, inputs: list[str], out: str | None = None, **attrs) -> str:
        if out is None:
            out = f"n{self.count}_{op.lower()}"
        self.count += 1
        self.nodes.append(helper.make_node(op, inputs, [out], name=f"w{self.count}_{op.lower()}", **attrs))
        return out

    def take(self, source: str, start: int, stop: int, axis: int, step: int = 1) -> str:
        args = [source, self.const([start]), self.const([stop]), self.const([axis])]
        if step != 1:
            args.append(self.const([step]))
        return self.node("Slice", args)


def output_slices(model: onnx.ModelProto) -> dict[str, tuple[int, int]]:
    total = dims(model.graph.output[0])[1]
    raw = pickle.loads(codecs.decode(metadata(model)["output_slices"].encode(), "base64"))
    return {key: value.indices(total)[:2] for key, value in raw.items()}


SPLIT_HEADS = ("lane_lines", "lane_lines_prob", "road_edges", "lead", "lead_prob", "meta", "desire_pred", "pose",
               "wide_from_device_euler", "road_transform", "hidden_state")


def wrap_split(vision: onnx.ModelProto, policy: onnx.ModelProto, name: str) -> onnx.ModelProto:
    """2025 split vision/policy model (Down To Ride) -> recurrent contract."""
    v_shapes = {value.name: dims(value) for value in vision.graph.input}
    p_shapes = {value.name: dims(value) for value in policy.graph.input}
    steps = p_shapes["desire"][1]
    feature = p_shapes["features_buffer"][2]
    full = TEMPORAL_SKIP * steps  # 20 Hz history, 100
    if v_shapes != {"img": [1, 12, 128, 256], "big_img": [1, 12, 128, 256]} or p_shapes != {
            "desire": [1, steps, 8], "traffic_convention": [1, 2], "lateral_control_params": [1, 2],
            "prev_desired_curv": [1, steps, 1], "features_buffer": [1, steps, feature]}:
        raise ValueError(f"not a 2025 split contract: {v_shapes} {p_shapes}")
    v_slices, p_slices = output_slices(vision), output_slices(policy)
    plan_start, plan_stop = p_slices["plan"]
    plan_width = (plan_stop - plan_start) // PLAN_MHP
    if plan_width * PLAN_MHP != plan_stop - plan_start or v_slices["meta"][1] - v_slices["meta"][0] != 55:
        raise ValueError("unexpected 2025 plan/meta layout")
    hidden_start, hidden_stop = v_slices["hidden_state"]
    if hidden_stop - hidden_start != feature:
        raise ValueError("unexpected hidden state width")
    checkpoint = f"{name}:{metadata(vision)['model_checkpoint']}+{metadata(policy)['model_checkpoint']}"

    vision = onnx.compose.add_prefix(vision, "vision/")
    policy = onnx.compose.add_prefix(policy, "policy/")
    folded = fold_constants(vision) + fold_constants(policy)
    fp16, f32, u8 = TensorProto.FLOAT16, TensorProto.FLOAT, TensorProto.UINT8
    b = Builder()
    before, middle, after = b.nodes, [], []

    # Vision: frames t-4 and t (DrivingModelFrame with temporal_skip 4), uint8.
    for camera, target in ((0, "vision/img"), (1, "vision/big_img")):
        oldest = b.node("Gather", [b.node("Gather", ["state_img_q", b.const(camera)], axis=0), b.const(0)], axis=0)
        pair = b.node("Concat", [oldest, b.node("Gather", ["new_img", b.const(camera)], axis=0)], axis=0)
        b.node("Reshape", [pair, b.const([1, 12, 128, 256])], out=target)
    b.node("Concat", [b.take("state_img_q", 1, TEMPORAL_SKIP, 1),
                      b.node("Unsqueeze", ["new_img", b.const([1])])], out="next_state_img_q", axis=1)

    # Policy inputs from the 20 Hz history (modeld.py a6cf39c07 run()).
    b.nodes = middle
    desire_full = b.node("Concat", ["state_desire_q", b.node("Reshape", ["desire", b.const([1, 8])])], axis=0)
    grouped = b.node("Reshape", [desire_full, b.const([steps, TEMPORAL_SKIP, 8])])
    desire = b.node("ReduceMax", [grouped], axes=[1], keepdims=0)
    b.node("Cast", [b.node("Reshape", [desire, b.const([1, steps, 8])])], out="policy/desire", to=fp16)
    b.node("Identity", [b.take(desire_full, 1, full, 0)], out="next_state_desire_q")
    hidden = b.node("Cast", [b.take("vision/outputs", hidden_start, hidden_stop, 1)], to=f32)
    feat_full = b.node("Concat", ["state_feat_q", hidden], axis=0)
    sampled = b.take(feat_full, TEMPORAL_SKIP - 1, full, 0, TEMPORAL_SKIP)
    b.node("Cast", [b.node("Reshape", [sampled, b.const([1, steps, feature])])], out="policy/features_buffer", to=fp16)
    b.node("Identity", [b.take(feat_full, 1, full, 0)], out="next_state_feat_q")
    b.node("Identity", [b.const(np.zeros((1, steps, 1)), np.float16)], out="policy/prev_desired_curv")
    b.node("Cast", ["traffic_convention"], out="policy/traffic_convention", to=fp16)
    delay = b.node("Sub", [b.take("action_t", 0, 1, 1), b.const([[DRIVINGD_ACTION_OFFSET]], np.float32)])
    b.node("Cast", [b.node("Concat", ["v_ego", delay], axis=1)], out="policy/lateral_control_params", to=fp16)

    # Outputs in the current layout; plan: most likely of five hypotheses.
    b.nodes = after
    hypotheses = b.node("Reshape", [b.take("policy/outputs", plan_start, plan_stop, 1),
                                    b.const([PLAN_MHP, plan_width])])
    weights = b.node("Reshape", [b.take(hypotheses, plan_width - 1, plan_width, 1), b.const([PLAN_MHP])])
    best = b.node("ArgMax", [weights], axis=0, keepdims=1)
    heads = {"plan": b.take(b.node("Gather", [hypotheses, best], axis=0), 0, plan_width - 1, 1),
             "desire_state": b.take("policy/outputs", *p_slices["desire_state"], 1)}
    for key in SPLIT_HEADS:
        heads[key] = b.take("vision/outputs", *v_slices[key], 1)
    order = ["plan", "lane_lines", "lane_lines_prob", "road_edges", "lead", "lead_prob", "desire_state", "meta",
             "desire_pred", "pose", "wide_from_device_euler", "road_transform", "hidden_state"]
    widths = {"plan": plan_width - 1, "desire_state": 8,
              **{key: v_slices[key][1] - v_slices[key][0] for key in SPLIT_HEADS}}
    slices, position = {}, 0
    for key in order:
        slices[key] = slice(position, position + widths[key])
        position += widths[key]
    b.node("Concat", [heads[key] for key in order], out="outputs", axis=1)

    inputs = [
        helper.make_tensor_value_info("new_img", u8, [2, 6, 128, 256]),
        helper.make_tensor_value_info("desire", f32, [8]),
        helper.make_tensor_value_info("traffic_convention", f32, [1, 2]),
        helper.make_tensor_value_info("action_t", f32, [1, 2]),
        helper.make_tensor_value_info("v_ego", f32, [1, 1]),
        helper.make_tensor_value_info("state_img_q", u8, [2, TEMPORAL_SKIP, 6, 128, 256]),
        helper.make_tensor_value_info("state_desire_q", f32, [full - 1, 8]),
        helper.make_tensor_value_info("state_feat_q", f32, [full - 1, feature]),
    ]
    outputs = [
        helper.make_tensor_value_info("outputs", fp16, [1, position]),
        helper.make_tensor_value_info("next_state_img_q", u8, [2, TEMPORAL_SKIP, 6, 128, 256]),
        helper.make_tensor_value_info("next_state_desire_q", f32, [full - 1, 8]),
        helper.make_tensor_value_info("next_state_feat_q", f32, [full - 1, feature]),
    ]
    graph = helper.make_graph(before + list(vision.graph.node) + middle + list(policy.graph.node) + after, name,
                              inputs, outputs,
                              initializer=b.init + list(vision.graph.initializer) + list(policy.graph.initializer))
    wrapped = helper.make_model(graph, producer_name="carrot-split2025-wrapper", opset_imports=list(policy.opset_import))
    wrapped.ir_version = policy.ir_version
    helper.set_model_props(wrapped, {
        "model_checkpoint": checkpoint,
        "output_slices": codecs.encode(pickle.dumps(slices), "base64").decode(),
    })
    onnx.checker.check_model(wrapped)
    print(f"wrapped {name}: outputs {position}, history {full} @20 Hz -> {steps}, {folded} constants folded, "
          f"checkpoint {checkpoint}")
    return wrapped


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--kind", choices=("supercombo2024", "split2025"), default="supercombo2024")
    parser.add_argument("models", nargs="+", help="SUPERCOMBO.onnx, or VISION.onnx POLICY.onnx")
    parser.add_argument("output")
    parser.add_argument("--name", required=True)
    args = parser.parse_args()
    if args.kind == "split2025":
        if len(args.models) != 2:
            parser.error("split2025 takes VISION.onnx POLICY.onnx")
        wrapped = wrap_split(onnx.load(args.models[0]), onnx.load(args.models[1]), args.name)
    else:
        if len(args.models) != 1:
            parser.error("supercombo2024 takes one SUPERCOMBO.onnx")
        wrapped = wrap(onnx.load(args.models[0]), args.name)
    onnx.save(wrapped, args.output)


if __name__ == "__main__":
    main()
