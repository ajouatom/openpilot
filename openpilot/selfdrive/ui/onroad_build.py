"""새 네이티브 온로드의 코드가 완성 파일보다 먼저 올라왔으면 기기에서 직접 빌드한다.

부팅할 때 C++ 빌드(system/manager/build.py) 다음에 돌고, 끝나야 openpilot 이 켜진다. 빌드하지 못해도 부팅은 막지 않는다.
그때 화면은 앞서 만든 라이브러리로 나온다(renderer_select.find_library).
Rust 는 처음 필요할 때 한 번 받는다(third_party/rust). 완성 파일이 코드와 다시 맞으면 받은 압축 파일만 두고 지운다.
"""
import importlib
import json
import os
import platform
import re
import shutil
import signal
import subprocess
import sys
import time
from collections.abc import Callable
from pathlib import Path

MAX_FAILURES = 2  # 같은 코드가 이만큼 실패하면 그만둔다
JOBS = 6  # 메모리가 모자라면 build.sh 가 줄여서 다시 한다
FETCH_LIMIT = 120  # 초. Rust 를 다 못 받았으면 다음 부팅에 이어서 받는다. 연결이 아예 없으면 훨씬 일찍 그만둔다
TIME_LIMIT = 600  # 초. 넘으면 이전 화면으로 부팅하고 다음에 이어서 한다
NEEDED_BYTES = 1_000_000_000
CANNOT_BUILD = 2
NOT_FETCHED = 3
OUT_OF_TIME = 124
NAME = 'onroad_native'
# 한 번에 다 묶는 최적화는 메모리를 많이 쓰고 중간에 이어서 할 수 없다. 완성 파일이 올 때까지 쓸 것이라 가볍게 만든다.
ENVIRONMENT = {'CARROT_ONROAD_PC': '0', 'CARGO_PROFILE_RELEASE_LTO': 'false', 'CARGO_PROFILE_RELEASE_CODEGEN_UNITS': '16',
               'CARROT_RUST_JOBS': str(JOBS), 'CARROT_RUST_FETCH_LIMIT': str(FETCH_LIMIT)}

Show = Callable[[str], object]


def _state(store: Path) -> Path:
  return store / f'{NAME}.build.json'


def _failures(store: Path, inputs: str) -> int:
  try:
    state = json.loads(_state(store).read_text(encoding='utf-8'))
    return int(state['failures']) if state['inputs'] == inputs else 0
  except (OSError, ValueError, KeyError, TypeError):
    return 0


def _clean(store: Path) -> None:
  for name in ('toolchain', 'cargo-home', f'build/{NAME}', f'out/{NAME}'):
    shutil.rmtree(store / name, ignore_errors=True)
  for name in (_state(store).name, f'{NAME}.log'):
    (store / name).unlink(missing_ok=True)


def _path() -> str:
  """Cap'n Proto 는 C++ 빌드가 쓰는 파이썬 패키지에 들어 있다."""
  try:
    return f"{os.environ['PATH']}{os.pathsep}{importlib.import_module('capnproto').BIN_DIR}"
  except (ImportError, AttributeError):
    return os.environ['PATH']


def _progress(workspace: Path, store: Path) -> str:
  """지금 무엇을 하는지 한 줄. 아직 아무 기록도 없으면 준비 중이다."""
  try:
    log = store / f'{NAME}.log'
    if log.exists() and (done := len(re.findall(r'^ +Compiling ', log.read_text(errors='replace'), re.MULTILINE))):
      total = (workspace / 'Cargo.lock').read_text().count('[[package]]')
      return f'Building Modern UI · {min(done, total)}/{total}'
    if (store / 'toolchain').is_dir() and not any((store / 'toolchain').glob('[0-9]*')):
      size = sum(p.stat().st_size for p in (store / 'archives').iterdir())
      return f'Downloading Rust · {size // 1_000_000} MB / 100 MB'
  except OSError:
    pass
  return 'Preparing Modern UI build'


def _compile(root: Path, workspace: Path, store: Path, library: str, show: Show) -> int:
  """build.sh 의 종료 코드. 이 프로세스가 멈추거나 시간이 다 되면 컴파일러까지 함께 멈춘다."""
  (store / f'{NAME}.log').unlink(missing_ok=True)
  command = ['bash', str(root / 'third_party/rust/build.sh'), str(workspace), library]
  process = subprocess.Popen(command, env=os.environ | ENVIRONMENT | {'PATH': _path(), 'CARROT_RUST_DIR': str(store)},
                             stdin=subprocess.DEVNULL, start_new_session=True)
  started = time.monotonic()
  try:
    while True:
      try:
        return process.wait(timeout=1)
      except subprocess.TimeoutExpired:
        elapsed = time.monotonic() - started
        if elapsed > TIME_LIMIT:
          return OUT_OF_TIME
        minutes, seconds = divmod(int(elapsed), 60)
        show(f'{_progress(workspace, store)} · {minutes:02d}:{seconds:02d}')
  finally:
    try:
      os.killpg(process.pid, signal.SIGKILL)
    except ProcessLookupError:
      pass


def _loads(library: Path, abi: int) -> bool:
  """망가진 것을 화면이 읽기 전에 다른 프로세스에서 먼저 열어 본다."""
  code = 'import ctypes, sys; sys.exit(ctypes.CDLL(sys.argv[1]).carrot_onroad_abi_version() != int(sys.argv[2]))'
  return subprocess.run([sys.executable, '-c', code, str(library), str(abi)], timeout=30).returncode == 0


def build(store: Path, show: Show = print) -> str:
  """할 일을 끝까지 하고 결과를 한 줄로 돌려준다."""
  from openpilot.selfdrive.ui.onroad_native.tools import input_hash

  workspace = input_hash.ROOT / input_hash.WORKSPACE
  inputs = input_hash.input_hash()
  for folder in (workspace / 'prebuilt' / platform.machine(), store / 'out' / NAME):
    try:
      input_hash.check(folder, inputs)
    except input_hash.Mismatch:
      continue
    if folder.parent.name == 'prebuilt':
      _clean(store)
    return f'nothing to build, {folder} is current'

  failures = _failures(store, inputs)
  if failures >= MAX_FAILURES:
    return f'gave up, this code already failed {failures} times'
  started = time.monotonic()
  store.mkdir(parents=True, exist_ok=True)
  if shutil.disk_usage(store).free < NEEDED_BYTES:
    return 'cannot build here, not enough free space'
  result = _compile(input_hash.ROOT, workspace, store, input_hash.LIBRARY, show)
  if result == CANNOT_BUILD:
    return 'cannot build here'
  if result == NOT_FETCHED:
    return 'Rust is not downloaded yet, continuing at the next boot'

  out = store / 'out' / NAME
  if result == 0:
    if input_hash.input_hash() != inputs:
      shutil.rmtree(out, ignore_errors=True)
      return 'the code changed during the build'
    if _loads(out / input_hash.LIBRARY, input_hash.ABI):
      input_hash.write_manifest(out)
      shutil.rmtree(store / 'build' / NAME, ignore_errors=True)
      return f'built in {time.monotonic() - started:.0f} s, used from now on'
    shutil.rmtree(out, ignore_errors=True)
  _state(store).write_text(json.dumps({'inputs': inputs, 'failures': failures + 1}), encoding='utf-8')
  return f'failed ({result}), see {store / f"{NAME}.log"}'


def run(show: Show) -> None:
  """부팅 중에 부른다. 무엇이 잘못되어도 부팅은 계속된다."""
  try:
    from openpilot.selfdrive.ui.renderer_select import native_requested, store
    result = build(store(), show) if native_requested() else 'not needed, legacy is selected'
  except Exception as e:
    result = f'stopped: {e!r}'
  print(f'Modern UI build: {result}')
