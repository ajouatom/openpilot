#!/usr/bin/env python3
"""libcarrot_onroad.so 를 지금 코드와 함께 써도 되는지 확인하는 manifest 를 만들고 검사한다. 기기와 CI 가 함께 쓴다.

check 는 소스가 하나라도 다르면 거부한다. 기기는 그런 라이브러리가 없으면 check_usable 로 앞서 만든 것을 찾는다. 화면
코드만 바뀌었으면 그대로 쓸 수 있고, 함께 도는 프로그램과 맞아야 하는 것(ABI, 부르는 파이썬, 메시지, msgq, 그림 파일)이 다르면 거부한다.
메시지 정의는 화면이 읽는 항목만 적어 두고, 그것이 바뀌거나 없어졌을 때만 거부한다.
capnp 는 항목이 늘어도 이미 있던 항목의 자리를 옮기지 않으므로, 늘어난 것은 옛 라이브러리도 그대로 읽는다.

  input_hash.py print                     지금 코드의 입력 해시
  input_hash.py write <폴더>              그 폴더의 라이브러리에 manifest.json 을 붙인다
  input_hash.py check <폴더>              맞으면 0, 다르면 이유를 적고 1

--arch 를 안 주면 실행하는 컴퓨터의 구조를 쓴다.
"""
import argparse
import hashlib
import json
import os
import platform
import re
import runpy
import sys
from pathlib import Path

SCHEMA = 3
ABI = 3
LIBRARY = 'libcarrot_onroad.so'
MANIFEST = 'manifest.json'
ROOT = Path(__file__).resolve().parents[5]

WORKSPACE = 'openpilot/selfdrive/ui/onroad_native'
# vendor/ 는 Cargo.lock 의 체크섬으로 cargo 가 확인하므로 넣지 않는다.
WORKSPACE_FILES = ('Cargo.toml', 'Cargo.lock', 'rust-toolchain.toml', '.cargo/config.toml')
WORKSPACE_DIRS = ('crates', 'assets')
# 기기에서는 이 폴더들 안에 SCons 결과물이 생긴다. 소스만 고르도록 확장자까지 적는다.
SHARED_INPUTS = (
  'openpilot/cereal/include/*.capnp',
  'opendbc_repo/opendbc/car/include/*.capnp',
  'msgq_repo/msgq/*.cc',
  'msgq_repo/msgq/*.h',
  'msgq_repo/msgq/visionipc/*.cc',
  'msgq_repo/msgq/visionipc/*.h',
)
IGNORED_DIRS = {'target', '__pycache__'}
ASSETS = f'{WORKSPACE}/assets'  # 라이브러리가 켜질 때 여기서 읽는다
# 라이브러리를 직접 부르는 쪽. 앞서 만든 라이브러리는 그때의 이 파일들하고만 맞는다.
HOST_FILES = ('openpilot/selfdrive/ui/native_host.py', 'openpilot/selfdrive/ui/native_recorder.py')

# crates/ingest/build.rs 가 Rust 로 바꾸는 파일과 같다.
MESSAGES = ('openpilot/cereal/log.capnp', 'openpilot/cereal/custom.capnp', 'openpilot/cereal/deprecated.capnp',
            'opendbc_repo/opendbc/car/car.capnp')
SENDERS = 'openpilot/cereal/services.py'
SERVICES = f'{WORKSPACE}/crates/ingest/src/service.rs'
# 화면이 읽지 않아 늘어도 되는 enum. 알림은 글로 받는다.
UNREAD_ENUMS = ('EventName',)
TOKEN = re.compile(r'#[^\n]*|"[^"\n]*"|[{};]|[^\s{};#"]+')


class InputError(RuntimeError):
  """입력 파일이 빠져 해시를 셀 수 없다."""


class Mismatch(RuntimeError):
  """라이브러리가 없거나 지금 코드와 다르다."""


def _walk(folder: Path) -> list[Path]:
  found = []
  for parent, dirs, names in os.walk(folder):
    dirs[:] = [d for d in dirs if d not in IGNORED_DIRS and not d.startswith('.')]
    found += [Path(parent, name) for name in names if not name.startswith('.')]
  return found


def input_files(root: Path = ROOT) -> list[Path]:
  workspace = root / WORKSPACE
  files = [workspace / name for name in WORKSPACE_FILES]
  for path in files:
    if not path.is_file():
      raise InputError(f'missing input: {path.relative_to(root).as_posix()}')

  for name in WORKSPACE_DIRS:
    found = _walk(workspace / name)
    if not found:
      raise InputError(f'missing input: {WORKSPACE}/{name}')
    files += found
  return files + shared_files(root)


def shared_files(root: Path = ROOT) -> list[Path]:
  files = []
  for pattern in SHARED_INPUTS:
    found = [p for p in root.glob(pattern) if p.is_file()]
    if not found:
      raise InputError(f'missing input: {pattern}')
    files += found
  return files


def assets(root: Path = ROOT) -> list[str]:
  return sorted(path.relative_to(root / ASSETS).as_posix() for path in _walk(root / ASSETS))


def _read(root: Path, name: str) -> str:
  try:
    return (root / name).read_text(encoding='utf-8')
  except FileNotFoundError:
    raise InputError(f'missing input: {name}') from None


def _declarations(name: str, text: str) -> dict[str, dict[str, list[str]]]:
  """struct 와 enum 마다, 그 안의 자리(자신과 group, union)별 항목. 주석과 띄어쓰기는 뺀다."""
  found = {name: {name: []}}
  scopes = [(name, name)]  # (struct 나 enum, 그 안의 자리)
  words: list[str] = []
  for token in TOKEN.findall(text):
    if token.startswith('#'):
      continue
    if token not in '{};':
      words.append(token)
      continue
    line, words = re.sub(r'\s*([:=,()])\s*', r'\1', ' '.join(words)), []
    owner, place = scopes[-1]
    if token == '}':
      scopes.pop()
    elif token == ';':
      found[owner][place].append(line)
    else:
      inner = f'{place}/{line}'
      if line.startswith(('struct ', 'enum ')):
        owner = inner
        found[owner] = {}
      else:
        found[owner][place].append(line)
      found[owner][inner] = []
      scopes.append((owner, inner))
    if not scopes:
      break
  if len(scopes) != 1 or words:
    raise InputError(f'cannot parse {name}')
  return found


def messages(root: Path = ROOT) -> dict[str, list[str]]:
  """화면이 받는 메시지에서 닿는 정의 전부와, 보내는 쪽의 주기와 큐 크기."""
  services = re.findall(r'^\s*\w+ "(\w+)" [\d.]+ \w+;$', _read(root, SERVICES), re.MULTILINE)
  declarations = {}
  for name in MESSAGES:
    declarations |= _declarations(name.rsplit('/', 1)[-1], _read(root, name))
  named: dict[str, list[str]] = {}
  for owner in declarations:
    if '/' in owner:
      named.setdefault(re.split(r'[ (]', owner.rsplit('/', 1)[-1])[1], []).append(owner)

  # Event 는 화면이 구독하는 것만 본다. 나머지 서비스는 늘거나 바뀌어도 상관없다.
  events = [line for owner in named.pop('Event', []) for lines in declarations[owner].values() for line in lines]
  event = {line.split('@')[0].strip(): line for line in events}
  _read(root, SENDERS)
  senders = runpy.run_path(str(root / SENDERS)).get('SERVICE_LIST', {})
  unknown = [name for name in services if name not in event or name not in senders]
  if not services or unknown:
    raise InputError(f'no message definition for: {", ".join(unknown) or "any service"}')
  found = {'Event': [event[name] for name in ('logMonoTime', 'valid', *services) if name in event],
           'services.py': [f'{name} {senders[name].frequency:g} {int(senders[name].queue_size)}' for name in services]}

  waiting = list(found['Event'])
  while waiting:
    for name in re.findall(r'\w+', waiting.pop()):
      for owner in named.pop(name, ()):
        found |= declarations[owner]
        waiting += [line for lines in declarations[owner].values() for line in lines]
  return found


def _check_messages(built: object, now: dict[str, list[str]]) -> None:
  if not isinstance(built, dict) or not built:
    raise Mismatch('no message definitions')
  for place, lines in built.items():
    lost = set(lines) - set(now.get(place, ()))
    # 화면은 모르는 enum 값이나 union 항목이 오면 그 메시지를 버리기도 한다. 그래서 여기는 늘어도 거부한다.
    kind = place.rsplit('/', 1)[-1]
    if (kind.startswith('enum ') and kind.split()[1] not in UNREAD_ENUMS) or kind.endswith('union'):
      lost |= set(now.get(place, ())) - set(lines)
    if lost or place not in now:
      raise Mismatch(f'message definition changed: {place}: {", ".join(sorted(lost)) or "gone"}')


def host_hash(root: Path = ROOT) -> str:
  return hashlib.sha256('\0'.join(_read(root, name) for name in HOST_FILES).encode()).hexdigest()


def rust_version(root: Path = ROOT) -> str:
  text = (root / WORKSPACE / 'rust-toolchain.toml').read_text(encoding='utf-8')
  channel = re.search(r'^channel\s*=\s*"([^"]+)"', text, re.MULTILINE)
  if channel is None:
    raise InputError('rust-toolchain.toml has no channel')
  return channel[1]


def _hash(seed: str, files: list[Path], root: Path) -> str:
  digest = hashlib.sha256(f'{seed}\n'.encode())
  for name, path in sorted((path.relative_to(root).as_posix(), path) for path in files):
    # 윈도우에서 받은 소스는 줄바꿈만 CRLF 로 바뀌어 있다.
    content = path.read_bytes().replace(b'\r\n', b'\n')
    digest.update(f'{name} {hashlib.sha256(content).hexdigest()}\n'.encode())
  return digest.hexdigest()


def input_hash(root: Path = ROOT, arch: str | None = None) -> str:
  files = input_files(root)
  return _hash(f'{SCHEMA} {ABI} {arch or platform.machine()} {rust_version(root)}', files, root)


def shared_hash(root: Path = ROOT) -> str:
  """다른 프로세스와 메모리를 나눠 쓰는 코드. 라이브러리 안에 든 것과 기기에서 빌드한 것이 같아야 한다."""
  return _hash('shared', shared_files(root), root)


def file_hash(path: Path) -> str:
  with path.open('rb') as f:
    return hashlib.file_digest(f, 'sha256').hexdigest()


def write_manifest(folder: Path, root: Path = ROOT, arch: str | None = None) -> dict:
  arch = arch or platform.machine()
  library = folder / LIBRARY
  if not library.is_file():
    raise Mismatch(f'no {LIBRARY} in {folder}')
  manifest = {'schema': SCHEMA, 'abi': ABI, 'arch': arch, 'rust': rust_version(root),
              'inputs': input_hash(root, arch), 'shared': shared_hash(root), 'host': host_hash(root),
              'assets': assets(root),
              'files': {LIBRARY: file_hash(library)}, 'messages': messages(root)}
  # 전원이 끊겨도 반쯤 쓴 manifest 가 남지 않게 한다.
  partial = folder / f'{MANIFEST}.new'
  with partial.open('w', encoding='utf-8', newline='\n') as f:
    f.write(json.dumps(manifest, indent=2) + '\n')
    f.flush()
    os.fsync(f.fileno())
  partial.replace(folder / MANIFEST)
  return manifest


def check(folder: Path, inputs: str, root: Path = ROOT, arch: str | None = None) -> Path:
  """지금 코드로 만든 라이브러리의 경로를 돌려준다. 아니면 Mismatch."""
  return _check(folder, {'rust': rust_version(root), 'inputs': inputs}, root, arch)


def check_usable(folder: Path, root: Path = ROOT, arch: str | None = None) -> Path:
  """앞선 코드로 만들었어도 지금 함께 쓸 수 있는 라이브러리의 경로를 돌려준다. 아니면 Mismatch."""
  return _check(folder, {'shared': shared_hash(root), 'host': host_hash(root)}, root, arch)


def _check(folder: Path, wanted: dict[str, str], root: Path, arch: str | None) -> Path:
  try:
    manifest = json.loads((folder / MANIFEST).read_text(encoding='utf-8'))
  except FileNotFoundError:
    raise Mismatch('no manifest') from None
  except (OSError, ValueError) as e:
    raise Mismatch(f'unreadable manifest: {e}') from None
  if not isinstance(manifest, dict):
    raise Mismatch('unreadable manifest')

  expected = {'schema': SCHEMA, 'abi': ABI, 'arch': arch or platform.machine()} | wanted
  for key, value in expected.items():
    if manifest.get(key) != value:
      raise Mismatch(f'{key} is {manifest.get(key)!r}, expected {value!r}')
  _check_messages(manifest.get('messages'), messages(root))
  pictures = manifest.get('assets')
  if not isinstance(pictures, list) or not pictures:
    raise Mismatch('no asset list')
  if lost := set(pictures) - set(assets(root)):
    raise Mismatch(f'missing assets: {", ".join(sorted(lost))}')

  files = manifest.get('files')
  library = folder / LIBRARY
  try:
    if not isinstance(files, dict) or files.get(LIBRARY) != file_hash(library):
      raise Mismatch(f'{LIBRARY} does not match its manifest')
  except OSError as e:
    raise Mismatch(f'cannot read {LIBRARY}: {e.strerror}') from None
  return library


def main() -> int:
  parser = argparse.ArgumentParser(description='Onroad library manifest')
  parser.add_argument('command', choices=('print', 'write', 'check'))
  parser.add_argument('folder', nargs='?', type=Path)
  parser.add_argument('--arch', default=platform.machine())
  args = parser.parse_args()
  if (args.folder is None) != (args.command == 'print'):
    parser.error('write and check need a folder, print takes none')

  try:
    if args.command == 'print':
      print(input_hash(arch=args.arch))
    elif args.command == 'write':
      print(write_manifest(args.folder, arch=args.arch)['inputs'])
    else:
      print(check(args.folder, input_hash(arch=args.arch), arch=args.arch))
  except (InputError, Mismatch) as e:
    print(e, file=sys.stderr)
    return 1
  return 0


if __name__ == '__main__':
  sys.exit(main())
