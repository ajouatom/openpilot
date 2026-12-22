"""Prebuild only. Extract the branch's Params defaults for the legacy QR name table."""
import json
import math
import os
from pathlib import Path
import re
import sys


KINDS = {"BOOL": "Bool", "INT": "Int", "FLOAT": "Float", "STRING": "Text"}
ENTRY = re.compile(
    r'\{\s*"([A-Za-z0-9_]{1,255})"\s*,\s*\{\s*[A-Z_ |]+,\s*([A-Z]+)'
    r'(?:\s*,\s*(.+?))?\s*\}\s*\},?\s*(?://.*)?'
)


def default_value(kind, expr, schema):
    if expr == "std::to_string(static_cast<int>(cereal::LongitudinalPersonality::STANDARD))":
        enum = re.search(r"(?m)^enum LongitudinalPersonality\s*\{([^}]*)\}", schema)
        return re.search(r"(?m)^\s*standard\s+@(\d+);", enum[1])[1]

    value = json.loads(expr)
    if not isinstance(value, str) or not value.isprintable():
        raise ValueError("expected a printable Params string literal")
    if kind == "INT":
        number = int(value)
        if not -(2**63) <= number < 2**63:
            raise ValueError("Params integer outside i64")
        return str(number)
    if kind == "FLOAT":
        number = float(value)
        if not math.isfinite(number):
            raise ValueError("nonfinite Params float")
        return str(number)
    if kind == "BOOL" and value not in ("0", "1"):
        raise ValueError("invalid Params boolean")
    return value


def fields(header, schema):
    # Fail on unfamiliar initializers: silently skipping one changes QR codes and collisions.
    body = header.split(" keys = {", 1)[1].split("\n};", 1)[0]
    result = {}
    seen = set()
    for line in body.splitlines():
        line = line.strip()
        if not line or line.startswith("//"):
            continue
        match = ENTRY.fullmatch(line)
        if not match:
            raise ValueError(f"unknown Params initializer: {line}")
        name, kind, expr = match.groups()
        if name in seen:
            raise ValueError(f"duplicate Params key: {name}")
        seen.add(name)
        if expr is None or kind in ("BYTES", "JSON"):
            continue
        value = json.dumps(default_value(kind, expr, schema), ensure_ascii=False)
        result[name] = f'    BackupField {{ name: "{name}", kind: BackupKind::{KINDS[kind]}, default: {value} }},\n'
    if not result:
        raise ValueError("empty backup key table")
    return "".join(result[name] for name in sorted(result))


header, schema = [Path(path).read_text(encoding="utf-8") for path in sys.argv[1:]]
(Path(os.environ["OUT_DIR"]) / "backup_keys.rs").write_text(
    "pub static BACKUP_FIELDS: &[BackupField] = &[\n" + fields(header, schema) + "];\n",
    encoding="utf-8",
)
