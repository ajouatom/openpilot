"""HMI 디자인 시스템 토큰을 Rust 상수로 옮긴다.

  tokens.py import <디자인 시스템 폴더>   원본을 읽어 crates/components/tokens.json 을 쓴다
  tokens.py generate                     tokens.json 으로 crates/components/src/tokens.rs 를 쓴다
  tokens.py check                        tokens.rs 가 tokens.json 과 맞지 않으면 1 로 끝난다
"""
import argparse
import json
import re
import subprocess
import sys
from decimal import Decimal
from pathlib import Path

COMPONENTS = Path(__file__).resolve().parents[1] / "crates" / "components"
TOKENS_JSON = COMPONENTS / "tokens.json"
TOKENS_RS = COMPONENTS / "src" / "tokens.rs"
SOURCE_DIR = "packages/tokens/src"

TYPES = {"color", "number", "dimension", "duration", "fontFamily", "fontWeight", "string"}
DEVICES = ("c3", "c4")
# 기기 그룹만 보면 한 기기 전용으로 보이지만 디자인 시스템 meta 의 devices 는 둘 다인 컴포넌트
DEVICE_EXCEPTIONS = {"camera": DEVICES}
# 반복 횟수로 쓰는 값. 나머지 숫자는 모두 f32 다
COUNT_NAMES = {"count", "steps", "edgeSteps"}

MAX_WIDTH = 110  # rustfmt.toml 의 max_width
INDENT = "    "
RUST_KEYWORDS = set("""
  abstract as async await become box break const continue crate do dyn else enum extern false final fn for gen if impl in let loop
  macro match mod move mut override priv pub ref return self static struct super trait true try type typeof unsafe unsized use
  virtual where while yield
""".split())

HEADER = """\
//! tools/tokens.py 가 만든 파일. 고치지 말고 디자인 시스템을 고친 뒤 다시 만든다.

use model::Device;
use scene::Rgba;
"""


class TokenError(Exception):
  pass


# 원본 읽기

def walk(node, trail=()):
  """DTCG 나무에서 ('경로', 토큰) 을 꺼낸다."""
  if "$value" in node:
    yield ".".join(trail), node
    return
  for key, child in node.items():
    if not key.startswith("$"):
      yield from walk(child, (*trail, key))


def load_source(source: Path) -> dict:
  """경로 → {tier, type, raw, description}. 별칭은 아직 풀지 않는다."""
  files = [("primitive", source / "primitive.tokens.json"), ("semantic", source / "semantic.tokens.json")]
  files += [("component", path) for path in sorted((source / "components").glob("*.tokens.json"))]
  found: dict = {}
  for tier, file in files:
    for path, node in walk(json.loads(file.read_text(encoding="utf-8"))):
      if path in found:
        raise TokenError(f"토큰 이름이 겹칩니다: {path}")
      if node.get("$type") not in TYPES:
        raise TokenError(f"{file.name}: {path} — 알 수 없는 $type {node.get('$type')}")
      found[path] = {"tier": tier, "type": node["$type"], "raw": node["$value"], "description": node.get("$description", "")}
  return found


def resolve(found: dict, path: str, seen=()):
  if path in seen:
    raise TokenError(f"별칭이 서로를 가리킵니다: {' → '.join((*seen, path))}")
  token = found[path]
  raw = token["raw"]
  alias = re.fullmatch(r"\{([^}]+)\}", raw) if isinstance(raw, str) else None
  if alias is None:
    return raw
  target = alias[1]
  if target not in found:
    raise TokenError(f"{path} 가 없는 토큰 {target} 을 가리킵니다")
  if token["tier"] == "component" and found[target]["tier"] == "primitive":
    raise TokenError(f"{path}: 컴포넌트는 primitive 를 직접 쓰지 않습니다 ({target})")
  return resolve(found, target, (*seen, path))


def collect(source: Path) -> dict:
  """tier → 경로 → {type, value, description}. primitive 는 별칭을 푸는 데만 쓰고 남기지 않는다."""
  found = load_source(source)
  tiers: dict = {"semantic": {}, "component": {}}
  for path, token in found.items():
    value = resolve(found, path)
    if token["tier"] in tiers:
      tiers[token["tier"]][path] = {"type": token["type"], "value": value, "description": token["description"]}
  return tiers


def git(repo: Path, *args: str) -> str:
  return subprocess.run(["git", "-C", str(repo), *args], check=True, capture_output=True, encoding="utf-8").stdout.strip()


def source_commit(repo: Path) -> str:
  # 커밋되지 않은 값을 그 커밋의 값이라고 적지 않는다
  if git(repo, "status", "--porcelain", "--", SOURCE_DIR):
    raise TokenError(f"{SOURCE_DIR} 에 커밋하지 않은 변경이 있습니다")
  return git(repo, "rev-parse", "HEAD")


def dump(commit: str, tiers: dict) -> str:
  return json.dumps({"commit": commit, **tiers}, ensure_ascii=False, indent=2, sort_keys=True) + "\n"


# Rust 로 바꾸기

def snake(name: str) -> str:
  name = re.sub(r"([a-z0-9])([A-Z])", r"\1_\2", name).replace("-", "_").lower()
  return f"{name}_" if name in RUST_KEYWORDS else name


def constant(name: str) -> str:
  return snake(name).rstrip("_").upper()


def float_literal(value: Decimal) -> str:
  text = format(value, "f")
  if "." not in text:
    return f"{text}.0"
  text = text.rstrip("0")
  return f"{text}0" if text.endswith(".") else text


def rust_value(name: str, token: dict) -> tuple[str, str]:
  """(Rust 타입, 리터럴)"""
  kind, value = token["type"], token["value"]
  if kind == "color":
    if not re.fullmatch(r"#[0-9A-Fa-f]{6}", value):
      raise TokenError(f"{name}: 색은 #RRGGBB 여야 합니다 ({value})")
    return "Rgba", f"Rgba::hex(0x{value[1:].upper()})"
  if isinstance(value, bool) or not isinstance(value, int | float):
    raise TokenError(f"{name}: {kind} 값이 숫자가 아닙니다 ({value})")
  if kind == "fontWeight" or (kind == "number" and name in COUNT_NAMES):
    if value != int(value) or value < 0:
      raise TokenError(f"{name}: 0 이상의 정수여야 합니다 ({value})")
    return ("u16" if kind == "fontWeight" else "usize"), str(int(value))
  if kind in ("number", "dimension", "duration"):
    number = Decimal(str(value))
    return "f32", float_literal(number / 1000 if kind == "duration" else number)
  raise TokenError(f"{name}: Rust 로 옮길 수 없는 타입입니다 ({kind})")


def doc(token: dict) -> list[str]:
  text = " ".join(token["description"].split())
  if token["type"] == "duration":
    text = f"{text} (초)" if text else "초"
  return [f"/// {text}"] if text else []


def indent(lines: list[str]) -> list[str]:
  return [f"{INDENT}{line}" if line else line for line in lines]


def module(name: str, body: list[str]) -> list[str]:
  return [f"pub mod {name} {{", *indent(body), "}"]


def check_names(where: str, names: list[str]) -> None:
  if len(set(names)) != len(names):
    raise TokenError(f"{where}: Rust 로 바꾸면 이름이 겹칩니다")


def constants(tokens: dict) -> list[str]:
  check_names("상수", [constant(name) for name in tokens])
  lines = []
  for name, token in tokens.items():
    rust_type, literal = rust_value(name, token)
    lines += [*doc(token), f"pub const {constant(name)}: {rust_type} = {literal};"]
  return lines


def nest(tokens: dict) -> dict:
  root: dict = {}
  for path, token in tokens.items():
    *groups, name = path.split(".")
    at = root
    for group in groups:
      at = at.setdefault(group, {})
    at[name] = token
  return root


def is_token(node: dict) -> bool:
  return isinstance(node.get("type"), str)


def has_color(node: dict) -> bool:
  return node["type"] == "color" if is_token(node) else any(has_color(child) for child in node.values())


def semantic_module(name: str, group: dict) -> list[str]:
  """그룹 = 모듈, 값 = 상수."""
  # 글꼴 가족 이름은 CSS 문자열이라 기기에서 쓰지 않는다
  values = {key: node for key, node in group.items() if is_token(node) and node["type"] != "fontFamily"}
  groups = {key: node for key, node in group.items() if not is_token(node)}
  blocks = [["use super::Rgba;"]] if has_color(group) else []
  if values:
    blocks.append(constants(values))
  blocks += [semantic_module(key, node) for key, node in groups.items()]
  return module(snake(name), join_blocks(blocks))


def join_blocks(blocks: list[list[str]]) -> list[str]:
  lines: list[str] = []
  for block in blocks:
    lines += ["", *block] if lines else block
  return lines


def tokens_struct(sets: list[dict]) -> list[str]:
  """모든 기기가 같은 필드를 가진다. 설명은 먼저 나온 것을 쓴다."""
  first = sets[0]
  check_names("필드", [snake(name) for name in first])
  lines = ["#[derive(Clone, Copy, Debug, PartialEq)]", "pub struct Tokens {"]
  for name in first:
    same = [tokens[name] for tokens in sets]
    rust_types = {rust_value(name, token)[0] for token in same}
    if len(rust_types) != 1:
      raise TokenError(f"{name}: 기기마다 타입이 다릅니다 ({', '.join(sorted(rust_types))})")
    described = next((token for token in same if token["description"]), same[0])
    lines += indent([*doc(described), f"pub {snake(name)}: {rust_types.pop()},"])
  return [*lines, "}"]


def tokens_const(name: str, tokens: dict) -> list[str]:
  """rustfmt 와 같은 순서로 줄을 나눈다: 한 줄 → = 뒤에서 줄바꿈 → 필드마다 한 줄."""
  fields = [f"{snake(key)}: {rust_value(key, token)[1]}" for key, token in tokens.items()]
  head, value = f"pub const {name}: Tokens =", f"Tokens {{ {', '.join(fields)} }};"
  # 상수는 늘 컴포넌트 모듈 안에 있어 한 단 들어가 있다
  if len(f"{INDENT}{head} {value}") <= MAX_WIDTH:
    return [f"{head} {value}"]
  if len(f"{INDENT}{INDENT}{value}") <= MAX_WIDTH:
    return [head, *indent([value])]
  return [f"{head} Tokens {{", *indent([f"{field}," for field in fields]), "};"]


GET = [
  "pub const fn get(device: Device) -> &'static Tokens {",
  "    match device {",
  "        Device::C3 => &C3,",
  "        Device::C4 => &C4,",
  "    }",
  "}",
]


def component_module(name: str, group: dict) -> list[str]:
  unknown = set(group) - {"common", *DEVICES}
  if unknown:
    raise TokenError(f"{name}: 모르는 그룹 {', '.join(sorted(unknown))}")
  common = group.get("common", {})
  devices = DEVICE_EXCEPTIONS.get(name) or [device for device in DEVICES if device in group]
  own = {device: group.get(device, {}) for device in devices}
  # 모든 기기에 있는 값만 Tokens 에 들어간다. 기기가 하나면 그 기기 값 전부다
  shared = set(common).union(set.intersection(*(set(values) for values in own.values())) if own else ())
  sets = {device.upper(): dict(sorted((common | values).items())) for device, values in own.items()} or {"COMMON": common}
  sets = {key: {field: token for field, token in values.items() if field in shared} for key, values in sets.items()}

  blocks = [["use super::*;"], tokens_struct(list(sets.values()))]
  blocks += [tokens_const(key, values) for key, values in sets.items()]
  if len(devices) == len(DEVICES):
    blocks.append(GET)
  for device, values in own.items():
    only = {field: token for field, token in values.items() if field not in shared}
    if only:
      imports = [["use super::Rgba;"]] if has_color(only) else []
      body = join_blocks([*imports, constants(only)])
      blocks.append([f"/// {device.upper()} 에만 있는 값", *module(device, body)])
  return module(snake(name), join_blocks(blocks))


def generate(data: dict) -> str:
  semantic, component = nest(data["semantic"]), nest(data["component"])
  check_names("모듈", [snake(name) for name in (*semantic, *component)])
  blocks = [semantic_module(name, group) for name, group in semantic.items()]
  blocks += [component_module(name, group) for name, group in component.items()]
  return HEADER + "\n" + "\n".join(join_blocks(blocks)) + "\n"


# 명령

def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  commands = parser.add_subparsers(dest="command", required=True)
  commands.add_parser("import").add_argument("design_system", type=Path)
  commands.add_parser("generate")
  commands.add_parser("check")
  args = parser.parse_args(argv)

  try:
    if args.command == "import":
      commit = source_commit(args.design_system)
      TOKENS_JSON.write_text(dump(commit, collect(args.design_system / SOURCE_DIR)), encoding="utf-8", newline="\n")
      return 0
    rust = generate(json.loads(TOKENS_JSON.read_text(encoding="utf-8")))
  except TokenError as error:
    print(error, file=sys.stderr)
    return 1

  if args.command == "generate":
    TOKENS_RS.write_text(rust, encoding="utf-8", newline="\n")
  elif not TOKENS_RS.exists() or TOKENS_RS.read_text(encoding="utf-8") != rust:
    print(f"{TOKENS_RS.name} 가 {TOKENS_JSON.name} 과 다릅니다. tokens.py generate 를 실행하세요", file=sys.stderr)
    return 1
  return 0


if __name__ == "__main__":
  sys.exit(main())
