"""새 네이티브 온로드의 코드가 완성 파일보다 먼저 올라왔으면 기기에서 직접 빌드한다.

manager 가 주차 중에만 띄우고 시동이 켜지면 멈춘다. 멈춘 빌드는 다음 주차 때 이어서 한다. 끝날 때까지 화면은 앞서 만든
라이브러리로 나오고(renderer_select.find_library), 빌드한 것은 다음에 UI 가 켜질 때부터 쓴다.
Rust 는 처음 한 번 인터넷에서 받는다(third_party/rust). 완성 파일이 코드와 다시 맞으면 받은 것과 빌드한 것을 지운다.
"""
import json
import os
import platform
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

DONE = Path('/dev/shm/carrot-onroad-build.done')  # 있으면 이번 부팅에서는 더 할 일이 없다
RETRY = 120.0  # 초. 인터넷이 없을 때
MAX_FAILURES = 2  # 같은 코드가 이만큼 실패하면 그만둔다
JOBS = 4
NO_CONNECTION = 3
CANNOT_BUILD = 2
NAME = 'onroad_native'
# 한 번에 다 묶는 최적화는 메모리를 많이 쓰고 중간에 이어서 할 수 없다. 완성 파일이 올 때까지 쓸 것이라 가볍게 만든다.
ENVIRONMENT = {'CARROT_ONROAD_PC': '0', 'CARGO_PROFILE_RELEASE_LTO': 'false', 'CARGO_PROFILE_RELEASE_CODEGEN_UNITS': '16',
               'CARROT_RUST_JOBS': str(JOBS)}


def wanted(started: bool) -> bool:
  """manager 가 0.5초마다 부른다."""
  return not started and not DONE.exists()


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


def _quietly() -> None:
  """다른 일이 없을 때만 돈다."""
  os.nice(19)
  if hasattr(os, 'SCHED_IDLE'):
    os.sched_setscheduler(0, os.SCHED_IDLE, os.sched_param(0))


def _compile(root: Path, workspace: Path, store: Path, library: str) -> int:
  """build.sh 의 종료 코드. 이 프로세스가 멈추면 컴파일러까지 함께 멈춘다."""
  command = ['bash', str(root / 'third_party/rust/build.sh'), str(workspace), library]
  process = subprocess.Popen(command, env=os.environ | ENVIRONMENT | {'CARROT_RUST_DIR': str(store)}, stdin=subprocess.DEVNULL,
                             stdout=subprocess.DEVNULL, start_new_session=True, preexec_fn=_quietly)
  try:
    return process.wait()
  finally:
    try:
      os.killpg(process.pid, signal.SIGKILL)
    except ProcessLookupError:
      pass


def _loads(library: Path, abi: int) -> bool:
  """망가진 것을 화면이 읽기 전에 다른 프로세스에서 먼저 열어 본다."""
  code = 'import ctypes, sys; sys.exit(ctypes.CDLL(sys.argv[1]).carrot_onroad_abi_version() != int(sys.argv[2]))'
  return subprocess.run([sys.executable, '-c', code, str(library), str(abi)], timeout=30).returncode == 0


def build(store: Path) -> str:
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
  while (result := _compile(input_hash.ROOT, workspace, store, input_hash.LIBRARY)) == NO_CONNECTION:
    time.sleep(RETRY)
  if result == CANNOT_BUILD:
    return 'cannot build here'

  out = store / 'out' / NAME
  if result == 0:
    if input_hash.input_hash() != inputs:
      shutil.rmtree(out, ignore_errors=True)
      return 'the code changed during the build'
    if _loads(out / input_hash.LIBRARY, input_hash.ABI):
      input_hash.write_manifest(out)
      shutil.rmtree(store / 'build' / NAME, ignore_errors=True)
      return f'built in {time.monotonic() - started:.0f} s, used from the next start of the UI'
    shutil.rmtree(out, ignore_errors=True)
  _state(store).write_text(json.dumps({'inputs': inputs, 'failures': failures + 1}), encoding='utf-8')
  return f'failed ({result}), see {store / f"{NAME}.log"}'


def main() -> None:
  from openpilot.common.swaglog import cloudlog
  from openpilot.selfdrive.ui.renderer_select import native_requested, store

  def stop(*_):
    raise KeyboardInterrupt
  signal.signal(signal.SIGTERM, stop)
  try:
    result = build(store()) if native_requested() else 'not needed, legacy is selected'
  except Exception as e:
    result = f'stopped: {e!r}'
  cloudlog.warning(f'onroad renderer build: {result}')
  DONE.touch()


if __name__ == '__main__':
  main()
