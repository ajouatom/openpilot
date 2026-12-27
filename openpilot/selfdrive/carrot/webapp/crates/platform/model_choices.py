"""Prebuild only. Read the choices of this branch from the Rust sources that own them."""
import json
import os
from pathlib import Path
import re
import sys


def string(value):
    if not value or not value.isprintable():
        raise ValueError("invalid model identifier or label")
    return json.dumps(value, ensure_ascii=False)


def one(pattern, text):
    found = re.findall(pattern, text, re.S)
    if len(found) != 1:
        raise ValueError(f"expected one match of {pattern}")
    return found[0]


server, picks, library = [Path(p).read_text(encoding="utf-8") for p in sys.argv[1:]]

# (id, label, directory under rust/bin), in the order of the InternalDrivingModel index.
count, table = one(r"const INTERNAL_MODELS: \[\(&str, &str, &str\); (\d+)\] = \[(.*?)\];", server)
internal = re.findall(r'\("([^"]+)", "([^"]+)", "([^"]+)"\)', table)
if len(internal) != int(count) or internal[0][0] != "cd210":
    raise ValueError("inconsistent internal model choices")

models = one(r"const MODELS: &\[OrinModel\] = &\[(.*?)\n\];", picks)
jetson = re.findall(r'\n        key: "([^"]+)",.*?\n        name: "([^"]+)",', models, re.S)
if len(jetson) != models.count("OrinModel {") or not jetson:
    raise ValueError("inconsistent Jetson model choices")

default = one(r'pub const DEFAULT: &str = "([^"]+)";', library)

(Path(os.environ["OUT_DIR"]) / "model_choices.rs").write_text(
    "const INTERNAL: &[(&str, &str, &str)] = &["
    + ", ".join(f"({string(a)}, {string(b)}, {string(c)})" for a, b, c in internal) + "];\n"
    "const JETSON: &[(&str, &str)] = &["
    + ", ".join(f"({string(a)}, {string(b)})" for a, b in jetson) + "];\n"
    f"const DEFAULT_EXTERNAL: &str = {string(default)};\n",
    encoding="utf-8",
)
