"""주행 화면을 기존 raylib UI 와 새 네이티브 온로드 중 무엇이 그릴지 UI 를 시작할 때 한 번 정한다.

환경 변수 CARROT_UI_RENDERER=legacy|native 가 Param CarrotUiRenderer(0 기존, 1 네이티브, 기본값 1)보다 앞선다. 모르는 값은 기존 UI.

터미널에서 켜고 끄기 (/data/openpilot 에서):
  켜기  python3 -c "from openpilot.common.params import Params; Params().put_int('CarrotUiRenderer', 1)"
  끄기  python3 -c "from openpilot.common.params import Params; Params().put_int('CarrotUiRenderer', 0)"
  적용  pkill -f selfdrive.ui.ui        (manager 가 UI 를 다시 띄운다. 주차 중에만)
  강제  export CARROT_UI_RENDERER=native  (openpilot 을 띄우기 전에. legacy 면 Param 과 상관없이 기존 UI)

켰는데 기존 UI 가 나오면 이유는 swaglog 의 "onroad renderer" 줄에 있다. 한 번 실패하면 그 부팅 동안, 세 부팅 연속
실패하면 계속 기존 UI 로 간다. 그리기 시작하고 5분 안에 기기가 통째로 꺼지면 다음 부팅은 기존 UI 로, 그것이 두 번
이어지면 계속 기존 UI 로 간다. 위의 켜기 명령을 다시 실행하면 실패 기록을 잊고 새로 시도한다.
"""
import json
import os
import sys
import time
from pathlib import Path

ENV = 'CARROT_UI_RENDERER'
PARAM = 'CarrotUiRenderer'
CLEAN_EXEC = 'CARROT_UI_CLEAN_EXEC'
MAX_FAILED_BOOTS = 3
MAX_DEVICE_DEATHS = 2
SURVIVED = 300.0  # 초. 이만큼 그렸으면 그 뒤에 전원이 끊겨도 네이티브 탓으로 보지 않는다

BOOT_STATE = Path('/dev/shm/carrot-onroad.json')  # 재부팅하면 사라진다
RUNNING = Path('/dev/shm/carrot-onroad.running')
BOOT_ID = Path('/proc/sys/kernel/random/boot_id')

BIG_SERVICES = ['deviceState', 'pandaStates', 'wideRoadCameraState', 'selfdriveState', 'carControl', 'carrotMan']
# C4 는 정차 판단(carState), 온보딩의 운전자 확인(driverMonitoringState, driverStateV2), 장착 각도 저장(liveCalibration)을
# Python 이 한다.
MICI_SERVICES = [*BIG_SERVICES, 'carState', 'driverMonitoringState', 'driverStateV2', 'liveCalibration']

_active = False


class Unavailable(RuntimeError):
  """네이티브를 쓸 수 없어 기존 UI 로 간다."""


def _requested_by_env() -> bool | None:
  value = os.environ.get(ENV)
  return None if value is None else value == 'native'


def native_requested() -> bool:
  forced = _requested_by_env()
  if forced is not None:
    return forced
  try:
    from openpilot.common.params import Params
    return Params().get(PARAM, return_default=True) == 1
  except Exception:
    return False  # 새 키를 모르는 옛 params 바이너리로도 UI 는 떠야 한다


def native_active() -> bool:
  return _active


def ui_services(legacy: list[str]) -> list[str]:
  """Python UI 가 구독할 메시지. 네이티브일 때 나머지는 네이티브가 구독한다."""
  if not _active:
    return legacy
  from openpilot.system.ui.lib.application import gui_app
  return BIG_SERVICES if gui_app.big_ui() else MICI_SERVICES


def _read_json(path: Path) -> dict:
  try:
    value = json.loads(path.read_text(encoding='utf-8'))
    return value if isinstance(value, dict) else {}
  except (OSError, ValueError):
    return {}


def _write_json(path: Path, value: dict, sync: bool = False) -> None:
  from openpilot.common.swaglog import cloudlog
  try:
    path.parent.mkdir(parents=True, exist_ok=True)
    partial = path.with_name(f'{path.name}.new')
    with partial.open('w', encoding='utf-8') as f:
      f.write(json.dumps(value))
      if sync:
        f.flush()
        os.fsync(f.fileno())
    partial.replace(path)
    if sync and os.name == 'posix':
      folder = os.open(path.parent, os.O_RDONLY)
      try:
        os.fsync(folder)
      finally:
        os.close(folder)
  except OSError as e:
    cloudlog.warning(f'onroad renderer: cannot write {path}: {e}')


def store() -> Path:
  return Path(os.environ.get('CARROT_RUST_DIR', '/data/carrot_rust'))


class Failures:
  """실패를 부팅 단위로 기억한다. 토글을 다시 쓰면(파일 시각이 바뀌면) 옛 기록은 없는 것으로 본다."""

  def __init__(self):
    self._history_path = store() / 'onroad_native.failures.json'
    try:
      self._boot = BOOT_ID.read_text().strip()
    except OSError:
      self._boot = ''
    self._toggle = self._toggle_stamp()
    self._first_drawn: float | None = None
    self._marked = False
    self._survived = False

  @staticmethod
  def _toggle_stamp() -> int:
    try:
      from openpilot.common.params import Params
      return os.stat(Params().get_param_path(PARAM)).st_mtime_ns
    except Exception:
      return 0

  def _read(self, path: Path) -> dict:
    value = _read_json(path)
    return value if value.get('toggle') == self._toggle else {}

  def begin(self) -> None:
    """시도해도 되면 실행 표시를 남기고, 아니면 Unavailable."""
    try:
      pid = int(RUNNING.read_text())
    except FileNotFoundError:
      pid = None
    except (OSError, ValueError):
      pid = 0
    if pid is not None:
      if pid not in (0, os.getpid()) and Path(f'/proc/{pid}').exists():
        raise Unavailable(f'process {pid} is already using it')
      # 표시를 지우지 못하고 끝났다 = 충돌했거나 강제 종료됐다.
      self.record('the UI process died', display_lost=True)

    state = self._read(BOOT_STATE)
    if state.get('display_lost'):
      from openpilot.selfdrive.ui.native_display import reset_lost_display
      _write_json(BOOT_STATE, state | {'display_lost': False})
      reset_lost_display()
    if state.get('failed'):
      raise Unavailable(f'failed earlier in this boot: {state["failed"]}')
    history = self._read(self._history_path)
    if history.get('drawing') not in (None, self._boot):
      # 끝났다는 표시 없이 부팅이 바뀌었다 = 그리다가 기기가 통째로 꺼졌다. /dev/shm 의 표시는 그때 함께 사라진다.
      reason = 'the device went off while it was drawing'
      history = self._died(history, reason)
      if _requested_by_env() is None:
        _write_json(BOOT_STATE, {'toggle': self._toggle, 'failed': reason, 'display_lost': False})
        raise Unavailable(f'{reason} in the last boot')
    deaths = history.get('deaths', 0)
    if deaths >= MAX_DEVICE_DEATHS and _requested_by_env() is None:
      raise Unavailable(f'the device went off {deaths} times: {history.get("reason")}')
    boots = history.get('boots', 0)
    if history.get('tried') not in (self._boot, history.get('failed')):
      boots = 0  # 지난번에 시도한 부팅은 실패 없이 끝났다
    if boots >= MAX_FAILED_BOOTS and _requested_by_env() is None:
      raise Unavailable(f'failed in {boots} boots in a row: {history.get("reason")}')
    if history.get('tried') != self._boot:
      _write_json(self._history_path, history | {'toggle': self._toggle, 'tried': self._boot, 'boots': boots})
    try:
      RUNNING.write_text(str(os.getpid()))
    except OSError as e:
      raise Unavailable(f'cannot write {RUNNING}: {e.strerror}') from None

  def _died(self, history: dict, reason: str) -> dict:
    boot = history.pop('drawing')
    if history.get('failed') != boot:
      history |= {'boots': history.get('boots', 0) + 1}
    history |= {'toggle': self._toggle, 'tried': boot, 'failed': boot, 'deaths': history.get('deaths', 0) + 1, 'reason': reason}
    _write_json(self._history_path, history, sync=True)
    return history

  def drawing(self, on: bool) -> None:
    """화면을 쥐기 직전과 돌려준 직후에 부른다. 기기가 꺼져도 남도록 디스크까지 쓴다."""
    if on == self._marked or self._survived or not self._boot:
      return
    if on and self._first_drawn is None:
      self._first_drawn = time.monotonic()
    self._marked = on
    history = self._read(self._history_path)
    history.pop('drawing', None)
    if on:
      history |= {'toggle': self._toggle, 'drawing': self._boot}
    _write_json(self._history_path, history, sync=True)

  def tick(self) -> None:
    """그리는 동안 부른다. 오래 버텼으면 표시와 꺼진 횟수를 지운다."""
    if self._survived or not self._marked or time.monotonic() - self._first_drawn < SURVIVED:
      return
    self._survived, self._marked = True, False
    history = self._read(self._history_path)
    for key in ('drawing', 'deaths'):
      history.pop(key, None)
    _write_json(self._history_path, history)

  def record(self, reason: str, display_lost: bool = False) -> None:
    _write_json(BOOT_STATE, {'toggle': self._toggle, 'failed': reason, 'display_lost': display_lost})
    history = self._read(self._history_path)
    if history.get('drawing') == self._boot:
      del history['drawing']
    self._marked = False
    if history.get('failed') != self._boot:
      history |= {'toggle': self._toggle, 'tried': self._boot, 'failed': self._boot, 'boots': history.get('boots', 0) + 1}
    _write_json(self._history_path, history | {'reason': reason})
    self.finish()

  def finish(self) -> None:
    self.drawing(False)
    RUNNING.unlink(missing_ok=True)


def find_library() -> Path:
  """지금 코드로 만든 라이브러리. 없으면 앞서 만든 것 가운데 지금도 쓸 수 있는 것.

  코드만 먼저 올라오면 기기가 부팅할 때 빌드하지만(onroad_build.py), 못 할 때도 있다. 그때도 새 화면이 나와야 한다.
  """
  import platform
  from openpilot.common.swaglog import cloudlog
  from openpilot.selfdrive.ui.onroad_native.tools import input_hash

  folders = (input_hash.ROOT / input_hash.WORKSPACE / 'prebuilt' / platform.machine(), store() / 'out' / 'onroad_native')
  reasons = []
  try:
    inputs = input_hash.input_hash()
    for folder in folders:
      try:
        return input_hash.check(folder, inputs)
      except input_hash.Mismatch as e:
        reasons.append(f'{folder}: {e}')
    for folder in folders:
      try:
        library = input_hash.check_usable(folder)
      except input_hash.Mismatch as e:
        reasons.append(f'{folder}: {e}')
        continue
      cloudlog.warning(f'onroad renderer: using a library older than the code: {"; ".join(reasons)}')
      return library
  except (input_hash.InputError, OSError) as e:
    reasons.append(str(e))
  raise Unavailable('; '.join(reasons))


def _restart_without_preimports() -> None:
  # manager 가 토글이 꺼진 채 UI 를 미리 import 했으면 기존 구독이 이미 만들어져 있다. 같은 PID 로 새로 시작한다.
  if os.environ.get(CLEAN_EXEC) == '1':
    raise Unavailable('ui_state was created before the renderer was chosen')
  module = 'openpilot.selfdrive.ui.ui'
  os.execve(sys.executable, [sys.executable, '-m', module], os.environ | {CLEAN_EXEC: '1'})


def load_native():
  """네이티브를 쓸 수 있으면 NativeHost, 아니면 None. ui_state 를 만들기 전에 부른다."""
  global _active
  if not native_requested():
    return None

  from openpilot.common.swaglog import cloudlog
  source = 'param' if _requested_by_env() is None else 'env'
  try:
    if 'openpilot.selfdrive.ui.ui_state' in sys.modules:
      _restart_without_preimports()
    os.environ.pop(CLEAN_EXEC, None)
    failures = Failures()
    failures.begin()
    try:
      from openpilot.selfdrive.ui.native_host import NativeHost
      host = NativeHost(find_library(), failures)
    except BaseException:
      failures.finish()
      raise
  except Exception as e:
    cloudlog.warning(f'onroad renderer: legacy, {source} asked for native: {e}')
    return None
  _active = True
  cloudlog.info(f'onroad renderer: native ({source})')
  return host
