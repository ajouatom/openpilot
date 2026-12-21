"""Build the Jetlink phone model from the author's Springbock NOO v8 files.

Usage: python merge_noo.py stock.onnx Springbock-NOO-v8-addons.zip out.onnx
Only the pinned graphs are accepted. The host still owns route validity,
the history-dependent curb and steering corrections, and Parallax.
"""
import base64
import hashlib
import pickle
import sys
import zipfile
from pathlib import Path

import numpy as np
import onnx
from onnx import TensorProto as T, helper, numpy_helper

SHA = {
    "stock.onnx": "74830595ed4276e9b897b3a38bb214f93fa58e684e1d1ccd3ee47241813e8be9",
    "turn.onnx": "5bd7d82cb117764154323ed111d8693357a379ebcb73233cdd707ba415388104",
    "curb.onnx": "55fcd7064dc77a35cdd87d51f2cc82154b93f60b1c33e467b4478df999bdb294",
}


def load(name, stream):
    data = stream.read()
    if hashlib.sha256(data).hexdigest() != SHA[name]:
        raise ValueError(f"Unexpected {name}")
    return onnx.load_from_string(data)


def build(stock, turn, curb):
    graph = stock.graph
    graph.node[-1].output[0] = "v8/stock"
    source = {v.name for v in graph.input}

    def const(name, values):
        graph.initializer.append(numpy_helper.from_array(np.asarray(values, np.int64), name))
        return name

    def op(kind, inputs, name, **kwargs):
        graph.node.append(helper.make_node(kind, inputs, [name], name=name, **kwargs))
        return name

    # Like noo_host.py, sample the pre-update recurrent queues and the
    # current hidden row. Neither input comes from the previous turn pass.
    axis = const("v8/axis", [1])
    hidden = op("Slice", ["v8/stock", const("v8/start", [2066]), const("v8/end", [18450]), axis], "v8/hidden")
    hidden = op("Reshape", [hidden, const("v8/shape", [1, 32, 512])], "v8/view")
    hidden = op("Cast", [hidden], "v8/half", to=T.FLOAT16)
    bindings = {"view_39": hidden, "stock_outputs": "v8/stock"}
    for value in turn.graph.input:
        if value.name not in source and value.name not in bindings:
            graph.input.append(value)
    for value in turn.graph.output:
        if value.name.startswith("next_state_"):
            graph.output.append(value)

    def attach(model, prefix, inputs):
        def wire(name):
            return inputs.get(name, prefix + name) if name else ""
        for weight in model.graph.initializer:
            weight.name = wire(weight.name)
            graph.initializer.append(weight)
        for i, node in enumerate(model.graph.node):
            if node.name in ("noo/op/tail0", "noo/op/tail1"):
                node.input.append(const("v8/" + node.name + "/axis", [0]))
                inputs[node.input[-1]] = node.input[-1]
            node.name = prefix + (node.name or str(i))
            node.input[:] = [wire(x) for x in node.input]
            node.output[:] = [wire(x) for x in node.output]
            graph.node.append(node)

    bindings.update({v.name: v.name for v in graph.input})
    bindings.update({v.name: v.name for v in turn.graph.output if v.name.startswith("next_state_")})
    attach(turn, "v8/turn/", bindings)
    # curb.onnx takes the first 1412 elements AFTER the lateral merge.
    lateral = "v8/turn/lateral_values"
    pair = op("Concat", ["v8/stock", lateral], "v8/pair", axis=1)
    indices = np.arange(1412)
    for block, col in enumerate((1, 4, 7, 11, 14)):
        indices[917 + col::15] = 22040 + 33 * block + np.arange(33)
    plan = op("Gather", [pair, const("v8/indices", indices)], "v8/plan", axis=1)
    attach(curb, "v8/curb/", {"plan_row": plan, "navigation": "navigation"})
    op("Concat", [pair, "v8/turn/steering_candidate", "v8/curb/delta_y"], "outputs", axis=1)
    graph.output[0].type.tensor_type.shape.dim[1].dim_value = 22240
    meta = next(p for p in stock.metadata_props if p.key == "output_slices")
    # The entire stock file, including this metadata, is pinned above.
    slices = pickle.loads(base64.b64decode(meta.value))
    slices.update(parallax_vision=slice(18452, 22040), noo_lateral=slice(22040, 22206),
                  noo_steer=slice(22206, 22207), noo_curb=slice(22207, 22240))
    meta.value = base64.b64encode(pickle.dumps(slices, protocol=4)).decode()
    stock.metadata_props.add(key="noo_v8_schema", value="springbock-noo-v8-addons-1")
    return stock


if __name__ == "__main__":
    base, addons, dest = map(Path, sys.argv[1:])
    with base.open("rb") as f, zipfile.ZipFile(addons) as z:
        result = build(load("stock.onnx", f), *(load(n, z.open(n)) for n in ("turn.onnx", "curb.onnx")))
    onnx.save(result, dest)
    del result
    onnx.checker.check_model(str(dest))
