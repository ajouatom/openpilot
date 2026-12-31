from __future__ import annotations

import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import shutil
import sys
import tarfile

import pytest

MODEL_EXPORT = Path(__file__).parents[1] / "model_export"
FIXTURES = Path(__file__).parent / "fixtures/work_groups"  # kernels of the shipped 1344x760 bundles
needs_clang = pytest.mark.skipif(shutil.which("clang") is None or sys.platform != "linux", reason="clang with OpenCL C needed")


def load(name: str):
    # By file: the comma runs work_groups.py without tinygrad, so it must not need its package.
    spec = importlib.util.spec_from_file_location(name, MODEL_EXPORT / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


work_groups, proof = load("work_groups"), load("work_group_proof")
SOURCE = "__kernel void run(__global float* out) { out[get_global_id(0)] = 1.0f; }"
OTHER = SOURCE.replace("1.0f", "2.0f")
BINARY = hashlib.sha256(b"machine code").hexdigest()


def shipped_bundle(kind: str) -> tuple[bytes, list[str]]:
    """graph.json and the kernel sources of a shipped 1344x760 bundle."""
    with tarfile.open(FIXTURES / f"{kind}.tar.xz") as archive:
        files = {name: archive.extractfile(name).read() for name in archive.getnames()}
    return files["graph.json"], [files[f"kernel-{i}.cl"].decode() for i in range(len(files) - 1)]


def digest(data: bytes | str) -> str:
    return hashlib.sha256(data.encode() if isinstance(data, str) else data).hexdigest()


def graph(groups=(8, 1, 1), local=(64, 1, 1), calls=1) -> dict:
    return {"version": 2, "views": [{"allocation": 0, "offset": 0, "bytes": 2048}], "allocations": [{"bytes": 2048, "weight_offset": None}],
            "kernels": [{"name": "run", "binary_sha256": BINARY, "binary_bytes": 12, "arguments": [[{"kind": "buffer"}]]}],
            "calls": [{"op": "kernel", "kernel": 0, "views": [0], "scalars": [], "global": list(groups), "local": list(local)} for _ in range(calls)],
            "entrypoints": [{"name": "prepare", "start": 0, "end": 1}, {"name": "policy", "start": 1, "end": calls}]}


def encode(value: dict) -> bytes:
    return (json.dumps(value, indent=2) + "\n").encode()


@pytest.fixture
def table(monkeypatch):
    sizes = {digest(SOURCE): {"binary_sha256": BINARY, "local": {"512x1x1": [128, 1, 1]}}}
    monkeypatch.setattr(work_groups, "SIZES", sizes)
    return sizes


def test_shipped_table_holds_exact_divisors():
    assert len(work_groups.SIZES) == 63
    for source, entry in work_groups.SIZES.items():
        assert len(source) == len(entry["binary_sha256"]) == 64
        for total, local in entry["local"].items():
            assert all(int(items) % size == 0 for items, size in zip(total.split("x"), local, strict=True)) and 1 <= math.prod(local) <= 1024


def test_kernel_known_to_give_other_bits_is_not_in_the_table():
    assert digest((FIXTURES / "driver-49.cl").read_text()) not in work_groups.SIZES


def test_measured_size_replaces_only_the_grouping(table):
    tuned, files = work_groups.tune(encode(graph()), [SOURCE])
    assert json.loads(tuned) == graph((4, 1, 1), (128, 1, 1)) and not files


@pytest.mark.parametrize("value,source", [
    (graph(), OTHER),                               # another kernel
    (graph((9, 1, 1)), SOURCE),                     # the same kernel over another number of items
    (graph((3.5, 1, 1), (64, 1, 1)), SOURCE),       # a partial last group
    (graph() | {"kernels": [graph()["kernels"][0] | {"binary_sha256": digest("rebuilt")}]}, SOURCE),
])
def test_anything_not_measured_keeps_its_exact_graph(table, value, source):
    assert work_groups.tune(encode(value), [source]) == (encode(value), {})


def test_merged_kernel_needs_the_exact_graph_and_moves_the_entrypoints(monkeypatch):
    value = graph(calls=6)
    merged = {"name": "cd210_shift_sample", "call": 4, "redundant": [1, 2, 5], "views": [0] * 5, "global": [3072, 2, 1], "local": [64, 1, 1]}
    monkeypatch.setattr(work_groups, "MERGED", {digest(encode(value)): merged})
    tuned, files = work_groups.tune(encode(value), [SOURCE])
    result = json.loads(tuned)
    assert [call["kernel"] for call in result["calls"]] == [0, 0, 1]
    assert [(e["start"], e["end"]) for e in result["entrypoints"]] == [(0, 1), (1, 3)]  # frame skip still runs `prepare` alone
    assert result["kernels"][1]["binary_sha256"] == digest(files["kernel-1.bin"]) and set(files) == {"kernel-1.bin", "kernel-1.cl"}
    other = encode(graph(calls=7))
    assert work_groups.tune(other, [SOURCE]) == (other, {})


def test_shipped_bundles_become_the_graphs_measured_on_the_comma(monkeypatch):
    driver, driving = shipped_bundle("driver"), shipped_bundle("driving")
    tuned, files = work_groups.tune(*driver)
    assert digest(tuned) == "aa5208a49d0df86218407e27b414e1705f248342585724d69747debaaba3d2ed"
    kernels = json.loads(tuned)["kernels"]
    assert all(kernels[i]["binary_sha256"] == digest(files[f"kernel-{i}.bin"]) for i in (1, 29, 31, 49, 50)) and len(files) == 10
    # Taking the replaced kernels back gives the graph before them, and the driving model never had any.
    monkeypatch.setattr(work_groups, "REPLACED", {})
    assert digest(work_groups.tune(*driver)[0]) == "492f870ff0d5a8f9c0687aab86e3800c5a1f28fb67796d404dfb6489256b4473"
    assert digest(work_groups.tune(*driving)[0]) == "0c2342adc1708a1da8e4b6a9219481888d07a0222966fe6988f30761c76fc780"


def catalog(root: Path) -> str:
    stage, entries = root / "stage", []
    for camera in ([1928, 1208], [1344, 760]):
        directory = stage / f"driving-{camera[0]}x{camera[1]}"
        directory.mkdir(parents=True)
        for name, data in {"graph.json": encode(graph()), "kernel-0.cl": SOURCE.encode(), "kernel-0.bin": b"machine code",
                           "weights.bin": b"w", "pipeline.json": b"{}"}.items():
            (directory / name).write_bytes(data)
        entries.append({"kind": "driving", "camera": camera, "directory": directory.name, "graph_sha256": digest(encode(graph())),
                        "pipeline_sha256": digest("{}")})
    index = encode({"version": 1, "bundles": entries})
    (stage / "index.json").write_bytes(index)
    stage.rename(root / digest(index))
    (root / "current.json").write_text(json.dumps({"version": 1, "generation": digest(index)}))
    return digest(index)


def installed(root: Path) -> tuple[str, dict]:
    """Follow the hashes as the runtime does."""
    generation = json.loads((root / "current.json").read_text())["generation"]
    data = (root / generation / "index.json").read_bytes()
    assert digest(data) == generation
    graphs = {}
    for entry in json.loads(data)["bundles"]:
        manifest = (root / generation / entry["directory"] / "graph.json").read_bytes()
        assert digest(manifest) == entry["graph_sha256"]
        graphs[entry["directory"]] = json.loads(manifest)["calls"][0]["local"]
    return generation, graphs


def test_install_publishes_a_new_bundle_hash_for_this_camera_only(tmp_path, table):
    shipped = catalog(tmp_path)
    assert work_groups.install(tmp_path)
    generation, graphs = installed(tmp_path)
    assert generation != shipped and graphs == {"driving-1928x1208": [64, 1, 1], "driving-1344x760": [128, 1, 1]}
    assert json.loads((tmp_path / shipped / "driving-1344x760/graph.json").read_text()) == graph()  # hard links: the shipped copy stays
    assert os.path.samefile(tmp_path / shipped / "driving-1344x760/weights.bin", tmp_path / generation / "driving-1344x760/weights.bin")
    assert not work_groups.install(tmp_path) and installed(tmp_path)[0] == generation
    assert {p.name for p in tmp_path.iterdir()} == {shipped, generation, "current.json", "tuned.json"}


def test_a_later_table_starts_from_the_shipped_bundle(tmp_path, table):
    shipped = catalog(tmp_path)
    work_groups.install(tmp_path)
    record = json.loads((tmp_path / "tuned.json").read_text())
    (tmp_path / "tuned.json").write_text(json.dumps({"from": record["from"], "to": record["to"]}))  # as the first version wrote it
    table[digest(SOURCE)]["local"]["512x1x1"] = [32, 1, 1]
    assert work_groups.install(tmp_path) and installed(tmp_path)[1]["driving-1344x760"] == [32, 1, 1]
    table.clear()
    assert work_groups.install(tmp_path) and installed(tmp_path)[0] == shipped


@pytest.mark.parametrize("step", range(3))  # the new generation, tuned.json and current.json move into place
@pytest.mark.parametrize("when", ["before", "after"])
def test_a_power_cut_in_the_second_tuning_keeps_the_shipped_bundle(tmp_path, table, monkeypatch, step, when):
    shipped = catalog(tmp_path)
    work_groups.install(tmp_path)
    first = installed(tmp_path)
    sizes, moves = table[digest(SOURCE)]["local"], []

    def cut(move):
        def run(*args):
            moves.append(args)
            if when == "after" or len(moves) != step + 1:
                move(*args)
            if len(moves) == step + 1:
                raise KeyboardInterrupt
        return run
    with monkeypatch.context() as patch, pytest.raises(KeyboardInterrupt):
        patch.setattr(os, "replace", cut(os.replace))
        patch.setattr(Path, "rename", cut(Path.rename))
        sizes["512x1x1"] = [32, 1, 1]
        work_groups.install(tmp_path)
    assert (installed(tmp_path) == first) != ((step, when) == (2, "after"))  # a whole bundle either way
    sizes["512x1x1"] = [16, 1, 1]
    assert work_groups.install(tmp_path) and installed(tmp_path)[1]["driving-1344x760"] == [16, 1, 1]
    assert json.loads((tmp_path / "tuned.json").read_text())["from"] == shipped
    table.clear()
    assert work_groups.install(tmp_path) and installed(tmp_path)[0] == shipped


def test_damaged_bundle_is_left_alone(tmp_path, table):
    shipped = catalog(tmp_path)
    (tmp_path / shipped / "driving-1344x760/graph.json").write_text("{}")
    with pytest.raises(ValueError):
        work_groups.install(tmp_path)
    assert {p.name for p in tmp_path.iterdir()} == {shipped, "current.json"}


def test_machine_code_check_flags_the_kernel_that_gave_other_bits():
    # Call 96 of driver monitoring: 79 items a group changed its answer on the comma, one item a group did not.
    code = proof.machine_code((FIXTURES / "driver-49.bin").read_bytes())
    assert code == {"foreign": [], "branch_stack_need": 6, "branch_stack": 4}
    for path in (MODEL_EXPORT / "merged").glob("*.bin"):
        code, rows = proof.machine_code(path.read_bytes()), path.stem.startswith("gm_")
        # The four-row kernels wait at a barrier (two instructions) and use local memory, as their originals do.
        assert [x for x in code["foreign"] if not rows or not x.startswith(("memory 1 ", "memory 4 "))] == code["foreign"][1:3] * rows, path
        assert code["branch_stack_need"] <= code["branch_stack"]


@needs_clang
@pytest.mark.parametrize("body,reason", [
    ("out[get_global_id(0)] = 1.0f;", None),
    ("out[get_global_id(0) / 2] = 1.0f;", "shared_writes"),
    ("out[get_global_id(0)] = out[(get_global_id(0) + 1) % 512];", "foreign_reads"),
    ("out[get_global_id(0) + 1] = 1.0f;", "outside_view"),
    ("out[get_global_id(0)] = get_local_id(0);", "unsupported"),
])
def test_running_the_source_finds_items_that_depend_on_each_other(body, reason):
    result = proof.run_call(graph(), graph()["calls"][0], f"__kernel void run(__global float* out) {{ {body} }}")
    assert bool(result.get(reason)) if reason else (result["items"], result["written"]) == (512, 2048)
    assert reason or not any(result[k] for k in ("shared_writes", "foreign_reads", "outside_view", "order_changes_result"))


@needs_clang
@pytest.mark.parametrize("name,kernels,wrong", [
    ("cd210_shift_sample", {4: "driving-4", 5: "driving-5", 9: "driving-9", 13: "driving-13"}, ("q[x+3u*size] = d", "q[x+3u*size] = c")),
    ("dm_fixed_y", {0: "driver-0"}, ("(n+1u+((n>>2)&1u))>>2", "(n+2u)>>2")),  # half up instead of half to even
    ("warp16", {0: "driver-0"}, ("c.y,c.z,c.z,c.w", "c.y,c.y,c.z,c.w")),
])
def test_merged_kernels_move_the_same_bytes_as_the_originals(name, kernels, wrong):
    sources = {k: (FIXTURES / f"{file}.cl").read_text() for k, file in kernels.items()}
    names = {"kernels": {k: {"name": text.split("(")[0].split()[-1]} for k, text in sources.items()}}
    merged = (MODEL_EXPORT / "merged" / f"{name}.cl").read_text()
    assert proof.prove_merged(names, sources, name, merged) == []
    assert wrong[0] in merged and proof.prove_merged(names, sources, name, merged.replace(*wrong)) != []


@needs_clang
@pytest.mark.parametrize("index,right,wrong", [
    (1, "block*96", "block*95"),
    (2, "row*90+col", "row*90+col/2"),
    (48, "(get_local_id(0)/16)*64+(Ridx107<<2)", "(Ridx107<<2)"),  # every row adds up the first one
    (50, "(get_local_id(0)/16)*64+(Ridx105<<2)", "(Ridx105<<2)"),
    (96, None, None),
])
def test_replaced_kernels_leave_the_same_bytes_as_the_originals(index, right, wrong):
    manifest, sources = shipped_bundle("driver")
    tuned, files = work_groups.tune(manifest, sources)
    # The warp had another merged kernel in between. Both shipped graphs have the same calls in the same places.
    old, new = json.loads(manifest), json.loads(tuned)
    call, k = new["calls"][index], new["calls"][index]["kernel"]
    source = files[f"kernel-{k}.cl"].decode()
    original = old["calls"][index] | {"views": call["views"]}
    assert old["calls"][index]["views"] == call["views"]
    assert proof.same_answer(old, original, sources[original["kernel"]], new, call, source)
    if index in (1, 2, 96):  # no barrier: also right for every group size
        assert proof.prove(new, index, source, files[f"kernel-{k}.bin"]) == []
    if right:
        assert right in source and not proof.same_answer(old, original, sources[original["kernel"]], new, call, source.replace(right, wrong))


@needs_clang
@pytest.mark.parametrize("body,key,count", [
    ("o[i] = s[i];", "written", 64),
    ("o[0] = s[i];", "shared_writes", 32),
    ("o[i] = o[1 - i];", "foreign_reads", 64),
    ("o[i + 1] = s[i];", "outside_view", 2),
])
def test_accesses_of_32_bytes_are_seen(body, key, count):
    value = graph((2, 1, 1), (1, 1, 1)) | {"views": [{"allocation": i, "offset": 0, "bytes": 64} for i in range(2)],
                                           "allocations": [{"bytes": 64}] * 2}
    value["kernels"][0]["arguments"] *= 2
    call = value["calls"][0] | {"views": [0, 1]}
    result = proof.run_call(value, call, f"__kernel void run(__global float8* o, __global float8* s) {{ int i = get_global_id(0); {body} }}")
    assert result[key] == count
    assert key != "written" or not any(result[k] for k in ("shared_writes", "foreign_reads", "outside_view", "order_changes_result"))


@needs_clang
@pytest.mark.parametrize("element", [2, 4])
def test_the_four_components_of_an_image_are_read_apart(element):
    value = graph((1, 1, 1), (1, 1, 1)) | {"views": [{"allocation": i, "offset": 0, "bytes": 16} for i in range(2)],
                                           "allocations": [{"bytes": 16}] * 2}
    value["kernels"][0]["arguments"] += [[{"kind": "image", "width": 1, "height": 1, "pitch": 16, "element_bytes": element}]]
    result = proof.run_call(value, value["calls"][0] | {"views": [0, 1]}, """__kernel void run(__global int* o, read_only image2d_t image) {
        const sampler_t s = CLK_NORMALIZED_COORDS_FALSE | CLK_ADDRESS_CLAMP | CLK_FILTER_NEAREST;
        float4 t = read_imagef(image, s, (int2)(0, 0));
        if (t.x != t.y && t.y != t.z && t.z != t.w) *o = 1; }""")
    assert (result["written"], result["read"]) == (4, 8 * element)
