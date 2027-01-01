"""Work group sizes and merged kernels that were measured on a comma four and proven not to change one output bit.

tune() edits a graph just before it is written or installed. A size applies only to the exact kernel it was
measured on (OpenCL source, compiled binary, total work items); any other kernel keeps the size it has. A merged
or replaced kernel applies only to the exact graph it was proven on. work_group_proof.py holds the proof.
Standard library only: device_build.sh runs this file on the comma to tune the unpacked model bundles.
"""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile

HERE = Path(__file__).resolve().parent
SIZES = json.loads((HERE / "work_groups.json").read_text())
CAMERA = [1344, 760]
# sha256 of graph.json -> merged kernel, the call it replaces, the calls it makes redundant, its views and launch size
MERGED = {
    "1bba96f3c3661ea65885b6431646e20dea27a29deada19e869a72a4b834c4ddd": {  # CD210, 1344x760
        "name": "cd210_shift_sample", "call": 20, "redundant": [10, 11, 15, 16, 21], "views": [30, 31, 4, 5, 10],
        "global": [3072, 2, 1], "local": [64, 1, 1]},
    "02c6d2484446e39237bd007ab62d96b12d1bd1c9e65a46f36b324f28ca91bf5a": {  # driver monitoring, 1344x760
        "name": "dm_fixed_y", "call": 1, "redundant": [], "views": [4, 5, 0], "global": [45, 480, 1], "local": [32, 2, 1]},
}
# sha256 of the graph.json that the steps above give -> kernel number, the kernel that takes its place in all its calls
REPLACED = {
    "492f870ff0d5a8f9c0687aab86e3800c5a1f28fb67796d404dfb6489256b4473": {  # driver monitoring, 1344x760
        1: {"name": "pack16", "global": [3, 480, 1], "local": [30, 2, 1]},  # 16 pixels an item
        29: {"name": "gm_driver_29", "global": [60, 1, 1], "local": [64, 1, 1]},  # four rows a group
        31: {"name": "gm_driver_31", "global": [32, 1, 1], "local": [64, 1, 1]},
        # same machine code; it declares the branch stack of 6 it needs, not 4, so items may share a group
        49: {"name": "r_553_8_4_8_8_8_4_8_8_4_4_4_4_4_4_4_4_4_4", "global": [7, 1, 1], "local": [79, 1, 1]},
        50: {"name": "warp16", "global": [3, 480, 1], "local": [32, 2, 1]}},  # instead of dm_fixed_y
}


def sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def tune(manifest: bytes, sources: list[str]) -> tuple[bytes, dict[str, bytes]]:
    """Return the tuned graph.json and the files it needs besides the ones it already has."""
    graph = json.loads(manifest)
    keys = [sha256(source.encode()) for source in sources]
    changed = False
    for call in graph["calls"]:
        if call["op"] != "kernel":
            continue
        entry = SIZES.get(keys[call["kernel"]])
        if entry is None or entry["binary_sha256"] != graph["kernels"][call["kernel"]]["binary_sha256"]:
            continue
        total = [count * size for count, size in zip(call["global"], call["local"], strict=True)]
        local = entry["local"].get("x".join(map(str, total)))
        if local is not None and local != call["local"]:
            call["global"] = [items // size for items, size in zip(total, local, strict=True)]
            call["local"] = local
            changed = True
    files = {}
    merged = MERGED.get(sha256(manifest))
    if merged:
        binary, index = (HERE / "merged" / f"{merged['name']}.bin").read_bytes(), len(graph["kernels"])
        files = {f"kernel-{index}.bin": binary, f"kernel-{index}.cl": (HERE / "merged" / f"{merged['name']}.cl").read_bytes()}
        graph["kernels"].append({"name": merged["name"], "binary_sha256": sha256(binary), "binary_bytes": len(binary),
                                 "arguments": [[{"kind": "buffer"}] for _ in merged["views"]]})
        graph["calls"][merged["call"]] = {"kernel": index, "views": merged["views"], "scalars": [], "local": merged["local"],
                                          "op": "kernel", "global": merged["global"]}
        for entry in graph["entrypoints"]:
            entry["start"] -= sum(i < entry["start"] for i in merged["redundant"])
            entry["end"] -= sum(i < entry["end"] for i in merged["redundant"])
        graph["calls"] = [call for i, call in enumerate(graph["calls"]) if i not in merged["redundant"]]
        changed = True
    result = (json.dumps(graph, indent=2) + "\n").encode() if changed else manifest
    replaced = REPLACED.get(sha256(result))
    if replaced:
        for index, new in replaced.items():
            binary = (HERE / "merged" / f"{new['name']}.bin").read_bytes()
            files |= {f"kernel-{index}.bin": binary, f"kernel-{index}.cl": (HERE / "merged" / f"{new['name']}.cl").read_bytes()}
            graph["kernels"][index].update(name=new["name"], binary_sha256=sha256(binary), binary_bytes=len(binary))
            for call in graph["calls"]:
                if call.get("kernel") == index:
                    call.update({"global": new["global"], "local": new["local"]})
        result = (json.dumps(graph, indent=2) + "\n").encode()
    return result, files


def save(path: Path, data: bytes) -> None:
    with path.open("wb") as output:
        output.write(data)
        output.flush()
        os.fsync(output.fileno())


def sync(directory: Path) -> None:
    handle = os.open(directory, os.O_RDONLY)
    try:
        os.fsync(handle)
    finally:
        os.close(handle)


def install(root: Path) -> bool:
    """Publish a tuned copy of the 1344x760 bundles of one catalog; True if the catalog changed.

    The runtime trusts current.json -> index.json -> graph.json by hash, so the copy is complete on disk before
    current.json moves to it. A failure leaves the catalog on the bundles it had. tuned.json remembers the shipped
    generation, so a later version of the tables starts from that one and can also take a change back. It moves
    before current.json and holds for the generation on both sides of that, so a power cut between them loses nothing.
    """
    def verified(path: Path, digest: str) -> bytes:
        data = path.read_bytes()
        if sha256(data) != digest:
            raise ValueError(f"{path} does not match its hash")
        return data

    current = before = json.loads((root / "current.json").read_bytes())["generation"]
    record = root / "tuned.json"
    if record.exists() and current in ((last := json.loads(record.read_bytes()))["to"], last.get("was")):
        before = last["from"]
    source = root / before
    index = json.loads(verified(source / "index.json", before))
    tuned = {}
    for bundle in index["bundles"]:
        if bundle["camera"] != CAMERA:
            continue
        directory = source / bundle["directory"]
        manifest = verified(directory / "graph.json", bundle["graph_sha256"])
        sources = [(directory / f"kernel-{i}.cl").read_text() for i in range(len(json.loads(manifest)["kernels"]))]
        result, files = tune(manifest, sources)
        if result != manifest:
            tuned[bundle["directory"]] = {"graph.json": result, **files}
            bundle["graph_sha256"] = sha256(result)
    data = (json.dumps(index, sort_keys=True, indent=2) + "\n").encode()
    after = sha256(data) if tuned else before
    if after == current:
        return False
    with tempfile.TemporaryDirectory(prefix=".tune-", dir=root) as temporary:
        if tuned:
            stage = Path(temporary) / "generation"
            shutil.copytree(source, stage, copy_function=os.link)  # weights and kernels are shared, not copied
            for directory, files in ({".": {"index.json": data}} | tuned).items():
                for name, content in files.items():
                    (stage / directory / name).unlink(missing_ok=True)
                    save(stage / directory / name, content)
                sync(stage / directory)
            if (root / after).exists():
                (root / after).rename(Path(temporary) / "old")
            stage.rename(root / after)
            save(Path(temporary) / "tuned.json", (json.dumps({"from": before, "to": after, "was": current}, sort_keys=True) + "\n").encode())
            os.replace(Path(temporary) / "tuned.json", record)
            sync(root)
        save(Path(temporary) / "current.json", (json.dumps({"version": 1, "generation": after}, sort_keys=True) + "\n").encode())
        os.replace(Path(temporary) / "current.json", root / "current.json")
        sync(root)
    return True


if __name__ == "__main__":
    for catalog in sys.argv[1:]:
        print(catalog, "tuned" if install(Path(catalog)) else "unchanged", (Path(catalog) / "current.json").read_text().strip())
