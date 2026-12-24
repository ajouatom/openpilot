"""네이티브 온로드(libcarrot_onroad.so)를 켜고, raylib 과 화면을 주고받고, 끈다.

켜고 끄는 방법과 고르는 순서는 renderer_select.py 에 있다. 개발용 환경 변수:
  CARROT_UI_PRESENT=auto|plane|composite   CARROT_UI_RASTER=auto|gles|cpu   CARROT_UI_FOLLOW=auto|camera|model

주행 화면이 보이는 동안 raylib 은 멈추고 메인 스레드는 20 Hz 로 이벤트와 ui_state 만 돌린다. 설정이나 대화상자가
열리면 화면을 돌려받아 raylib 이 그린다. 그리는 중에 실패하면 기록하고 예외로 끝낸다. manager 가 UI 를 다시 띄우면
renderer_select 가 기존 UI 를 고른다.
"""
import ctypes
import math
import os
import signal
import sys
import threading
import time
from enum import IntEnum
from pathlib import Path

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui import native_display
from openpilot.selfdrive.ui.native_recorder import Recorder
from openpilot.selfdrive.ui.onroad_native.tools.input_hash import ABI, ROOT, WORKSPACE

TICK = 0.05  # 밝기 필터가 20 Hz 를 가정한다
LOG_EVERY = 60.0
YIELD_TIMEOUT_MS = 1500  # 느린 한 장 때문에 기존 UI 로 가지 않을 만큼 길게
STOP_TIMEOUT = 2.0
PRESENT = {'auto': 0, 'plane': 1, 'composite': 2}
RASTER = {'auto': 0, 'gles': 1, 'cpu': 2}
FOLLOW = {'auto': 0, 'camera': 1, 'model': 2}
DEVICE = {'tici': 1, 'tizi': 1, 'mici': 2}
RECORDING = ('start_recording', 'stop_recording', 'toggle_recording', 'is_recording')


class EventKind(IntEnum):
  SETTINGS = 1
  CARROT_WEB = 2
  FAILED = 3
  TOUCHED = 4
  EXPERIMENTAL = 5
  BOOKMARK = 6


class Config(ctypes.Structure):
  _fields_ = [('size', ctypes.c_uint32), ('device', ctypes.c_uint32), ('present', ctypes.c_uint32), ('raster', ctypes.c_uint32),
              ('follow', ctypes.c_uint32), ('assets_dir', ctypes.c_char_p), ('locale', ctypes.c_char_p)]


class Event(ctypes.Structure):
  _fields_ = [('kind', ctypes.c_uint32), ('value', ctypes.c_int32)]


class Stats(ctypes.Structure):
  _fields_ = [('size', ctypes.c_uint32), ('frames', ctypes.c_uint64), ('dropped', ctypes.c_uint64),
              ('draw_ms_avg', ctypes.c_float), ('draw_ms_max', ctypes.c_float), ('last_error', ctypes.c_int32),
              ('uneven', ctypes.c_uint64), ('delay_ms_avg', ctypes.c_float)]


SIGNATURES = {
  'abi_version': ([], ctypes.c_uint32),
  'create': ([ctypes.POINTER(Config), ctypes.POINTER(ctypes.c_void_p)], ctypes.c_int32),
  'start': ([ctypes.c_void_p, ctypes.c_int32], ctypes.c_int32),
  'wait_event': ([ctypes.c_void_p, ctypes.c_uint32, ctypes.POINTER(Event)], ctypes.c_int32),
  'yield_display': ([ctypes.c_void_p, ctypes.c_uint32], ctypes.c_int32),
  'record': ([ctypes.c_void_p, ctypes.c_int32], ctypes.c_int32),
  'stats': ([ctypes.c_void_p, ctypes.POINTER(Stats)], ctypes.c_int32),
  'stop': ([ctypes.c_void_p], None),
}


class NativeFailure(RuntimeError):
  """네이티브가 더 그릴 수 없다. UI 프로세스를 끝내고 기존 UI 로 다시 시작한다."""


def _option(name: str, values: dict[str, int]) -> int:
  value = os.environ.get(name, 'auto')
  if value not in values:
    cloudlog.warning(f'onroad renderer: unknown {name}={value}, using auto')
  return values.get(value, 0)


def _load(path: Path) -> dict:
  library = ctypes.CDLL(str(path))
  functions = {}
  for name, (arguments, result) in SIGNATURES.items():
    function = getattr(library, f'carrot_onroad_{name}')
    function.argtypes, function.restype = arguments, result
    functions[name] = function
    if name == 'abi_version' and function() != ABI:
      raise RuntimeError(f'ABI {function()}, expected {ABI}')
  return functions


class NativeHost:
  def __init__(self, library: Path, failures):
    from openpilot.system.hardware import HARDWARE
    from openpilot.system.ui.lib.application import gui_app
    from openpilot.system.ui.lib.multilang import multilang

    self._failures = failures
    self._app = gui_app
    self._handle = ctypes.c_void_p()
    self._stopper: threading.Thread | None = None
    self._event = Event()
    self._next_tick = 0.0
    self._debug = None
    self._drawn = (0, 0.0)  # 지난번에 알린 장 수와 그린 시간의 합
    self._functions = _load(library)
    device = DEVICE.get(HARDWARE.get_device_type(), 0)
    self._recorder = Recorder(library, device, lambda fd: self._functions['record'](self._handle, fd))

    config = Config(ctypes.sizeof(Config), device,
                    _option('CARROT_UI_PRESENT', PRESENT), _option('CARROT_UI_RASTER', RASTER),
                    _option('CARROT_UI_FOLLOW', FOLLOW), os.fsencode(ROOT / WORKSPACE / 'assets'), multilang.language.encode())
    result = self._functions['create'](ctypes.byref(config), ctypes.byref(self._handle))
    if result != 0 or not self._handle:
      raise RuntimeError(f'create failed ({result})')
    try:
      self._drm_fd = native_display.open_drm()
    except OSError as e:
      self._stop('no DRM fd')
      raise RuntimeError(f'no DRM fd: {e}') from e

    # raylib 의 신호 처리기와 atexit 은 gui_app.close 를 부른다. 네이티브가 먼저 멈춰야 하므로 그 앞에 끼운다.
    self._close_raylib = gui_app.close
    gui_app.close = self.close
    for number in (signal.SIGINT, signal.SIGTERM):  # init_window 가 바꿔 달 때까지
      signal.signal(number, self._exit)

  def frames(self, layout):
    """gui_app.render() 를 대신한다. 네이티브가 그리는 동안은 20 Hz 로 False 를 낸다."""
    # ui_state 는 렌더러를 고른 뒤에 만들어져야 해서 파일 맨 위에서 가져올 수 없다.
    from openpilot.selfdrive.ui.native_road_view import NativeRoadView
    from openpilot.selfdrive.ui.ui_state import device, ui_state
    self._road, self._device, self._state = NativeRoadView.current, device, ui_state
    raylib = self._app.render()
    while True:
      if self._should_draw(layout):
        yield from self._drive(layout, raylib)
      rendered = next(raylib, None)
      if rendered is None:
        return
      self._subscribe_for_driver_camera()
      yield rendered

  def close(self) -> None:
    self._stop('closing')
    self._failures.finish()
    self._close_raylib()

  def record_exception(self, error: Exception) -> None:
    """Python 쪽 예외로 UI 가 끝난다. manager 가 fork 한 프로세스는 atexit 을 부르지 않으므로 여기서 이유를 남긴다."""
    if isinstance(error, NativeFailure):
      return  # 이미 남겼다
    reason = f'exception: {error!r}'
    cloudlog.exception(f'onroad renderer: {reason}')
    self._failures.record(reason)
    self._stop(reason)

  def _exit(self, _signal, _frame) -> None:
    self.close()
    sys.exit(0)

  def _should_draw(self, layout) -> bool:
    return self._state.started and self._device.awake and self._app.get_active_widget() is layout and self._road.showing()

  def _drive(self, layout, raylib):
    self._take_display(raylib)
    self._next_tick = time.monotonic()
    log_at = self._next_tick + LOG_EVERY
    while self._should_draw(layout):
      self._app.mouse_events.clear()
      self._next_tick = max(self._next_tick + TICK, time.monotonic())
      left = TICK
      while left > 0 and self._should_draw(layout):
        left = self._next_tick - time.monotonic()
        result = self._functions['wait_event'](self._handle, max(0, math.ceil(left * 1000)), ctypes.byref(self._event))
        if result < 0:
          self._fail(f'wait_event failed ({result})')
        if result == 0:
          break
        self._handle_event(layout, self._event.kind, self._event.value)
      layout.update_without_render()
      self._road.save_position()
      self._publish_debug()
      self._failures.tick()
      if self._next_tick >= log_at:
        log_at += LOG_EVERY
        self._log_stats()
      yield False
    self._return_display()

  def _take_display(self, raylib) -> None:
    recording = self._app.is_recording()
    self._app.stop_recording()
    native_display.pause_raylib(raylib)
    # 녹화 버튼과 Carrot Web 은 gui_app 의 이 함수들만 안다. 네이티브가 그리는 동안에는 네이티브 녹화로 바꿔 끼운다.
    for name in RECORDING:
      setattr(self._app, name, getattr(self._recorder, name))
    self._failures.drawing(True)
    result = self._functions['start'](self._handle, self._drm_fd)
    if result != 0:
      self._fail(f'start failed ({result})')
    if recording:
      self._recorder.start_recording()

  def _return_display(self) -> None:
    self._log_stats()
    recording = self._recorder.is_recording()
    self._recorder.stop_recording()
    result = self._functions['yield_display'](self._handle, YIELD_TIMEOUT_MS)
    if result != 0:
      self._fail(f'yield_display failed ({result})')
    self._failures.drawing(False)
    for name in RECORDING:
      delattr(self._app, name)
    native_display.resume_raylib()
    # 설정을 열어도 녹화는 새 파일로 이어진다.
    if recording and self._state.started:
      self._app.start_recording()

  def _handle_event(self, layout, kind: int, value: int) -> None:
    from openpilot.selfdrive.ui.widgets.carrot_web_dialog import CarrotWebDialog
    if kind == EventKind.FAILED:
      self._fail(f'renderer failed ({value})')
    self._keep_awake()
    if kind == EventKind.SETTINGS:
      layout.open_settings_from_road(toggles=value == 1)
    elif kind == EventKind.CARROT_WEB:
      self._app.push_widget(CarrotWebDialog())
    elif kind == EventKind.TOUCHED:
      self._road.tap()
    elif kind == EventKind.EXPERIMENTAL:
      _toggle_experimental_mode()
    elif kind == EventKind.BOOKMARK and self._road.bookmark_callback:
      self._road.bookmark_callback()

  def _keep_awake(self) -> None:
    # device.update() 가 이 목록을 보고 화면 꺼짐과 밝기 시간을 다시 센다.
    from openpilot.system.ui.lib.application import MouseEvent, MousePos
    self._app.mouse_events.append(MouseEvent(MousePos(0, 0), 0, False, False, True, time.monotonic()))

  def _subscribe_for_driver_camera(self) -> None:
    # 설정의 운전자 카메라 미리보기만 이 메시지를 읽는다. 열릴 때 한 번 구독해 평소의 구독 수를 줄인다.
    from openpilot.selfdrive.ui.onroad.driver_camera_dialog import DriverCameraDialog
    from openpilot.selfdrive.ui.ui_state import ui_state
    if isinstance(self._app.get_active_widget(), DriverCameraDialog) and 'driverStateV2' not in ui_state.sm.services:
      add_services(ui_state.sm, ['driverStateV2', 'driverMonitoringState'])

  def _publish_debug(self) -> None:
    """기존 주행 화면이 내던 uiDebug. Carrot Web 은 이것으로 녹화 중인지 안다."""
    from openpilot.cereal import messaging
    self._debug = self._debug or messaging.PubMaster(['uiDebug'])
    message = messaging.new_message('uiDebug', valid=True)
    message.uiDebug.recording = self._recorder.is_recording()
    if stats := self._read_stats():
      frames, total = stats.frames, stats.frames * stats.draw_ms_avg
      if frames > self._drawn[0]:
        message.uiDebug.drawTimeMillis = max(0.0, (total - self._drawn[1]) / (frames - self._drawn[0]))
      self._drawn = frames, total
    self._debug.send('uiDebug', message)

  def _read_stats(self) -> Stats | None:
    stats = Stats(size=ctypes.sizeof(Stats))
    return stats if self._functions['stats'](self._handle, ctypes.byref(stats)) == 0 else None

  def _log_stats(self) -> None:
    if stats := self._read_stats():
      cloudlog.info(f'onroad renderer: frames={stats.frames} dropped={stats.dropped} draw_ms_avg={stats.draw_ms_avg:.2f} ' +
                    f'draw_ms_max={stats.draw_ms_max:.2f} uneven={stats.uneven} delay_ms_avg={stats.delay_ms_avg:.1f} last_error={stats.last_error}')

  def _fail(self, reason: str) -> None:
    cloudlog.error(f'onroad renderer: {reason}, restarting with the legacy UI')
    self._failures.record(reason)  # 멈추는 사이 종료 신호가 와도 이유는 남는다
    self._stop(reason)
    raise NativeFailure(reason)

  def _stop(self, reason: str) -> None:
    """멈추고 해제한다. 네이티브가 응답하지 않으면 돌아오지 않고 프로세스를 끝낸다."""
    if self._stopper is None:
      handle, self._handle = self._handle, None
      if not handle:
        return
      stopper = threading.Thread(target=self._functions['stop'], args=(handle,), daemon=True)
      stopper.start()
      self._stopper = stopper  # 기다리는 사이 온 종료 신호도 같은 스레드를 기다린다
    self._stopper.join(STOP_TIMEOUT)
    if self._stopper.is_alive():
      # 멈춘 스레드가 EGL 을 쥐고 있을 수 있다. raylib 을 닫거나 atexit 을 거치면 같이 멈춰 화면이 굳은 채 남는다.
      self._failures.record(f'{reason}, and the renderer did not stop', display_lost=True)
      os._exit(1)


def _toggle_experimental_mode() -> None:
  # 조건은 기존 onroad/exp_button.py 와 같다.
  from openpilot.selfdrive.ui.ui_state import ui_state
  if ui_state.params.get_bool('ExperimentalModeConfirmed') and ui_state.has_longitudinal_control:
    ui_state.params.put_bool('ExperimentalMode', not ui_state.sm['selfdriveState'].experimentalMode)


def add_services(sm, names: list[str]) -> None:
  """이미 도는 SubMaster 에 메시지를 더 구독한다. 앞서 받은 값은 그대로 둔다."""
  from openpilot.cereal import messaging
  late = messaging.SubMaster(names)
  for field in ('seen', 'updated', 'recv_time', 'recv_frame', 'sock', 'data', 'logMonoTime', 'static_freq_services',
                'alive', 'freq_ok', '_received_freq_ok', 'valid', 'freq_tracker'):
    getattr(sm, field).update(getattr(late, field))
  for name in names:
    sm.poller.registerSocket(late.sock[name])
  sm.services = [*sm.services, *names]
