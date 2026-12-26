"""Prebuild only. Read literals without importing the device's launch or model code."""
import ast
import json
import os
from pathlib import Path
import sys


def function(tree, name):
    return next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == name)


def string(value):
    if not isinstance(value, str) or not value.isprintable() or not value:
        raise ValueError("invalid model identifier or label")
    return json.dumps(value, ensure_ascii=False)


def strings(values):
    return "&[" + ", ".join(map(string, values)) + "]"


catalog, library = [ast.parse(Path(p).read_text(encoding="utf-8"), p) for p in sys.argv[1:]]
values = {node.targets[0].id: ast.literal_eval(node.value) for node in catalog.body
          if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name)
          and node.targets[0].id in ("INTERNAL", "DEFAULT")}
internal = values["INTERNAL"]
fallback = ast.literal_eval(function(catalog, "internal_id").body[-1].value.orelse)
status = function(library, "status").body[-1].value
noo = ast.literal_eval(next(v for k, v in zip(status.keys, status.values) if k.value == "internal_noo"))
if fallback not in internal or not set(noo).issubset(internal):
    raise ValueError("inconsistent internal model choices")

# Only boot selections explicitly requesting the Jetson NOO profile need its warning.
def requests_noo(call):
    return (isinstance(call, ast.Call) and isinstance(call.func, ast.Name) and call.func.id == "signed_parallax"
            and any(k.arg == "noo" and ast.literal_eval(k.value) is True for k in call.keywords))


jetson = []
for branch in ast.walk(function(catalog, "freeze_boot")):
    if not isinstance(branch, ast.If):
        continue
    # The request may stand behind a choice between two packages.
    assigned = [statement.value for statement in branch.body if isinstance(statement, ast.Assign)]
    if not any(requests_noo(node) for value in assigned for node in ast.walk(value)):
        continue
    if not isinstance(branch.test, ast.Compare) or not isinstance(branch.test.ops[0], ast.Eq):
        raise ValueError("unknown Jetson selection rule")
    jetson.append(ast.literal_eval(branch.test.comparators[0]))
if not jetson:
    raise ValueError("no Jetson selection rule")

pairs = ", ".join(f"({string(key)}, {string(label)})" for key, label in internal.items())
(Path(os.environ["OUT_DIR"]) / "model_choices.rs").write_text(
    f"const INTERNAL: &[(&str, &str)] = &[{pairs}];\n"
    f"const DEFAULT_EXTERNAL: &str = {string(values['DEFAULT'])};\n"
    f"const DEFAULT_INTERNAL: &str = {string(fallback)};\n"
    f"const INTERNAL_NOO: &[&str] = {strings(noo)};\n"
    f"const JETSON_ONLY: &[&str] = {strings(jetson)};\n",
    encoding="utf-8",
)
