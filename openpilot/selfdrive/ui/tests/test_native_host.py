import ctypes
import importlib.util
import os
import shutil
import subprocess
import sys
import threading
import time
from collections import namedtuple
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

UI_DIR = Path(__file__).resolve().parents[1]
HEADER_DIR = UI_DIR / 'onroad_native/crates/app/include'


def load(name):
  # swaglog 는 기기 라이브러리를 끌고 와서 윈도우에서 읽히지 않는다.
  with pytest.MonkeyPatch.context() as patch:
    patch.setitem(sys.modules, 'openpilot.common.swaglog', NS(cloudlog=None))
    patch.setitem(sys.modules, 'openpilot.system.hardware', NS(PC=True))
    if name != 'native_display':
      patch.setitem(sys.modules, 'openpilot.selfdrive.ui.native_display', NS())
    spec = importlib.util.spec_from_file_location(f'tested_{name}', UI_DIR / f'{name}.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


nh = load('native_host')
FAKE_LIBRARY = """
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "carrot_onroad.h"
#ifndef ABI
#define ABI CARROT_ONROAD_ABI
#endif
static int32_t option(const char *name) { const char *v = getenv(name); return v ? atoi(v) : 0; }
uint32_t carrot_onroad_abi_version(void) { return ABI; }
int32_t carrot_onroad_create(const carrot_onroad_config *c, void **handle) {
  if (c->size != sizeof(*c) || c->device != 1 || c->present != 2 || c->raster != 1 || c->follow != 2) return -10;
  if (!strstr(c->assets_dir, "onroad_native") || strcmp(c->locale, "ko")) return -11;
  *handle = malloc(1);
  return option("FAKE_CREATE");
}
int32_t carrot_onroad_start(void *h, int32_t fd) { return h && fd == 7 ? 0 : -1; }
int32_t carrot_onroad_wait_event(void *h, uint32_t ms, carrot_onroad_event *out) { out->kind = 5; out->value = -7; return ms <= 100; }
int32_t carrot_onroad_yield_display(void *h, uint32_t ms) { return 0; }
int32_t carrot_onroad_stats(void *h, carrot_onroad_stats_t *s) {
  if (s->size != sizeof(*s)) return -1;
  s->frames = 1ull << 40; s->dropped = 3; s->draw_ms_avg = 1.5f; s->draw_ms_max = 2.5f; s->last_error = -4;
  s->uneven = 5; s->delay_ms_avg = 32.5f;
  return 0;
}
int32_t carrot_onroad_record(void *h, int32_t fd) { return h && fd >= -1 ? 0 : -1; }
int32_t carrot_onroad_recorder(int32_t fd, uint32_t device, const char *folder) {
  char byte;
  if (device != 1 || strcmp(folder, "/data/media/0/videos")) return -1;
  while (read(fd, &byte, 1) > 0) {}
  fputs("one file", stderr);
  return option("FAKE_RECORDER");
}
void carrot_onroad_stop(void *h) { free(h); }
"""


class Left(BaseException):
  """os._exit 대신. 그 뒤의 코드는 돌지 않는다."""


class App:
  """gui_app 에서 호스트가 쓰는 부분. render() 의 프레임 경계와 화면 꺼짐을 흉내 낸다."""
  def __init__(self, calls):
    self.calls, self.stack, self.mouse_events, self.closing = calls, [], [], False
    self.rendering, self.recording = True, False

  def render(self):
    while not self.closing:
      if not self.rendering:
        self.calls.append('parked')
        yield False
        continue
      self.calls.append('raylib')
      yield True

  def set_should_render(self, on): self.rendering = on
  def get_active_widget(self): return self.stack[-1]
  def push_widget(self, widget): self.stack.append(widget)
  def start_recording(self): self.recording = True
  def stop_recording(self): self.recording = False
  def is_recording(self): return self.recording
  def big_ui(self): return True
  def close(self): self.calls.append('close_window')


class Library:
  """C 함수 대신 쓰는 가짜. events 에 넣은 것을 차례로 돌려준다."""
  def __init__(self, calls):
    self.calls, self.events, self.results, self.timeouts, self.stop_gate = calls, [], {}, [], None
    self.drawn = []  # stats 가 차례로 돌려줄 (장 수, 평균 ms)

  def functions(self):
    return {name: getattr(self, name) for name in nh.SIGNATURES}

  def abi_version(self): return nh.ABI
  def create(self, config, handle):
    handle._obj.value = 1
    return self.results.get('create', 0)

  def start(self, handle, fd):
    self.calls.append(f'start {fd}')
    return self.results.get('start', 0)

  def wait_event(self, handle, timeout_ms, event):
    self.timeouts.append(timeout_ms)
    if self.events:
      result = self.events.pop(0)
      if isinstance(result, int):
        return result
      event._obj.kind, event._obj.value = result
      return 1
    time.sleep(timeout_ms / 1000)
    return 0

  def yield_display(self, handle, timeout_ms):
    self.calls.append('yield')
    return self.results.get('yield_display', 0)

  def record(self, handle, fd):
    self.calls.append('record')
    return self.results.get('record', 0)

  def stats(self, handle, stats):
    stats._obj.frames, stats._obj.draw_ms_avg = self.drawn.pop(0) if self.drawn else (0, 0.0)
    return self.results.get('stats', 0)

  def stop(self, handle):
    if self.stop_gate:
      self.stop_gate.wait(5)
    self.calls.append('stop')


class FakeRecorder:
  def __init__(self, library, device, connect):
    self.on = False

  def start_recording(self): self.on = True
  def stop_recording(self): self.on = False
  def toggle_recording(self): self.on = not self.on
  def is_recording(self): return self.on


@pytest.fixture
def ui(monkeypatch):
  calls = []
  app = App(calls)
  library = Library(calls)
  failures = NS(reasons=[], finished=0)
  failures.record = lambda reason, display_lost=False: failures.reasons.append((reason, display_lost))
  failures.finish = lambda: setattr(failures, 'finished', failures.finished + 1)
  failures.drawing = lambda on: calls.append(f'mark {on}')
  failures.tick = lambda: None
  params = {'ExperimentalModeConfirmed': True}
  state = NS(started=True, has_longitudinal_control=True, sm={'selfdriveState': NS(experimentalMode=False)},
             params=NS(get_bool=params.get, put_bool=params.__setitem__))
  road = NS(on=True, taps=0, bookmarks=0, showing=lambda: road.on)
  road.tap = lambda: setattr(road, 'taps', road.taps + 1)
  road.save_position = lambda: None
  road.bookmark_callback = lambda: setattr(road, 'bookmarks', road.bookmarks + 1)
  layout = NS(ticks=0, settings=[])
  layout.update_without_render = lambda: setattr(layout, 'ticks', layout.ticks + 1)
  layout.open_settings_from_road = lambda toggles: (layout.settings.append(toggles), setattr(road, 'on', False))
  app.stack.append(layout)

  class DriverCameraDialog:
    pass

  def pause(frames):
    app.set_should_render(False)
    next(frames)

  def resume():
    calls.append('resume')
    app.set_should_render(True)
  sent = []
  messaging = NS(PubMaster=lambda names: NS(send=lambda name, message: sent.append((name, message.uiDebug))),
                 new_message=lambda name, valid: NS(uiDebug=NS(drawTimeMillis=0.0, recording=False)))
  modules = {
    'openpilot.cereal': NS(messaging=messaging),
    'openpilot.system.hardware': NS(HARDWARE=NS(get_device_type=lambda: 'tici'), PC=True),
    'openpilot.system.ui.lib.application': NS(gui_app=app, MouseEvent=lambda *a: a, MousePos=lambda *a: a),
    'openpilot.system.ui.lib.multilang': NS(multilang=NS(language='ko')),
    'openpilot.selfdrive.ui.ui_state': NS(ui_state=state, device=NS(awake=True)),
    'openpilot.selfdrive.ui.native_road_view': NS(NativeRoadView=NS(current=road)),
    'openpilot.selfdrive.ui.widgets.carrot_web_dialog': NS(CarrotWebDialog=lambda: 'web'),
    'openpilot.selfdrive.ui.onroad.driver_camera_dialog': NS(DriverCameraDialog=DriverCameraDialog),
  }
  for name, module in modules.items():
    monkeypatch.setitem(sys.modules, name, module)
  monkeypatch.setattr(nh, 'cloudlog', NS(**dict.fromkeys(('info', 'warning', 'error', 'exception'), lambda m: None)))
  monkeypatch.setattr(nh, 'native_display', NS(open_drm=lambda: 7, pause_raylib=pause, resume_raylib=resume))
  monkeypatch.setattr(nh.signal, 'signal', lambda *args: None)
  monkeypatch.setattr(nh, 'Recorder', FakeRecorder)
  monkeypatch.setattr(nh, 'TICK', 0.005)
  monkeypatch.setattr(nh, 'STOP_TIMEOUT', 0.05)

  def leave(code):
    calls.append(f'exit {code}')
    raise Left
  monkeypatch.setattr(nh.os, '_exit', leave)
  original = nh._load
  monkeypatch.setattr(nh, '_load', lambda path: library.functions())
  return NS(app=app, library=library, failures=failures, state=state, sent=sent, params=params, road=road, layout=layout, calls=calls, load=original,
            dialog=DriverCameraDialog, host=lambda: nh.NativeHost(Path('lib.so'), failures))


def test_raylib_draws_offroad_without_touching_the_display(ui):
  ui.state.started = False
  frames = ui.host().frames(ui.layout)
  assert [next(frames) for _ in range(3)] == [True] * 3
  assert ui.calls == ['raylib'] * 3


def test_native_replaces_raylib_while_driving(ui):
  frames = ui.host().frames(ui.layout)
  assert [next(frames) for _ in range(4)] == [False] * 4
  assert ui.calls == ['parked', 'mark True', 'start 7'] and ui.layout.ticks == 4
  assert max(ui.library.timeouts) <= 100 and len(ui.library.timeouts) == 4  # 한 틱에 한 번만 깬다

  ui.state.started = False
  assert next(frames) is True
  assert ui.calls == ['parked', 'mark True', 'start 7', 'yield', 'mark False', 'resume', 'raylib']


def test_events_are_read_even_when_every_tick_runs_late(ui):
  ui.layout.update_without_render = lambda: time.sleep(nh.TICK * 2)
  frames = ui.host().frames(ui.layout)
  next(frames)
  for _ in range(3):
    ui.library.events.append((nh.EventKind.TOUCHED, 0))
    next(frames)
  assert ui.road.taps == 3 and not ui.library.events


@pytest.mark.parametrize('value, toggles', [(0, False), (1, True)])
def test_settings_give_the_display_to_raylib_and_closing_takes_it_back(ui, value, toggles):
  frames = ui.host().frames(ui.layout)
  next(frames)
  ui.library.events.append((nh.EventKind.SETTINGS, value))
  next(frames)
  assert ui.layout.settings == [toggles]
  assert next(frames) is True and ui.calls[-4:] == ['yield', 'mark False', 'resume', 'raylib']
  ui.road.on = True
  assert next(frames) is False and ui.calls.count('start 7') == 2


def test_dialog_on_top_is_drawn_by_raylib(ui):
  frames = ui.host().frames(ui.layout)
  next(frames)
  ui.library.events.append((nh.EventKind.CARROT_WEB, 0))
  next(frames)
  assert ui.app.stack[-1] == 'web' and next(frames) is True
  ui.app.stack.pop()
  assert next(frames) is False


def test_touch_events(ui):
  frames = ui.host().frames(ui.layout)
  next(frames)
  ui.library.events += [(nh.EventKind.TOUCHED, 0), (nh.EventKind.BOOKMARK, 0), (nh.EventKind.EXPERIMENTAL, 0)]
  for _ in range(4):
    next(frames)
    if ui.library.events == []:
      break
  assert ui.road.taps == 1 and ui.road.bookmarks == 1 and ui.params['ExperimentalMode'] is True
  assert ui.app.mouse_events and ui.app.mouse_events[0][4]  # device 가 left_down 으로 본다
  next(frames)
  next(frames)
  assert not ui.app.mouse_events


@pytest.mark.parametrize('confirmed, longitudinal', [(False, True), (True, False)])
def test_experimental_mode_keeps_the_legacy_conditions(ui, confirmed, longitudinal):
  ui.params['ExperimentalModeConfirmed'] = confirmed
  ui.state.has_longitudinal_control = longitudinal
  frames = ui.host().frames(ui.layout)
  ui.library.events.append((nh.EventKind.EXPERIMENTAL, 0))
  next(frames)
  assert 'ExperimentalMode' not in ui.params


def test_recording_follows_whoever_draws(ui):
  ui.app.start_recording()
  host = ui.host()
  frames = host.frames(ui.layout)
  next(frames)
  assert not ui.app.recording and host._recorder.on and ui.app.is_recording()  # 기존 녹화는 끝내고 이어받는다
  ui.app.toggle_recording()
  assert not ui.app.is_recording()
  ui.app.start_recording()
  assert not ui.app.recording
  ui.road.on = False
  next(frames)
  assert ui.app.recording and not host._recorder.on
  ui.app.stop_recording()
  ui.road.on = True
  next(frames)
  assert not ui.app.is_recording()


def test_recording_ends_with_the_drive(ui):
  host = ui.host()
  frames = host.frames(ui.layout)
  next(frames)
  ui.app.start_recording()
  ui.state.started = False
  next(frames)
  assert not ui.app.recording and not host._recorder.on


def test_ui_debug_keeps_flowing_and_says_whether_it_records(ui):
  ui.library.drawn = [(2, 4.0), (4, 5.0), (4, 5.0)]
  frames = ui.host().frames(ui.layout)
  for _ in range(3):
    next(frames)
    ui.app.start_recording()
  assert [name for name, _ in ui.sent] == ['uiDebug'] * 3
  assert [message.drawTimeMillis for _, message in ui.sent] == [4.0, 6.0, 0.0]
  assert [message.recording for _, message in ui.sent] == [False, True, True]


@pytest.mark.parametrize('results, events, reason', [
  ({'start': -3}, [], 'start failed (-3)'),
  ({}, [-5], 'wait_event failed (-5)'),
  ({}, [(nh.EventKind.FAILED, -9)], 'renderer failed (-9)'),
])
def test_failure_while_driving_is_recorded_and_ends_the_process(ui, results, events, reason):
  ui.library.results, ui.library.events = results, events
  with pytest.raises(nh.NativeFailure):
    next(ui.host().frames(ui.layout))
  assert ui.failures.reasons == [(reason, False)] and ui.calls[-1] == 'stop'


def test_failing_to_return_the_display_is_a_failure(ui):
  ui.library.results = {'yield_display': -2}
  frames = ui.host().frames(ui.layout)
  next(frames)
  ui.state.started = False
  with pytest.raises(nh.NativeFailure):
    next(frames)
  assert ui.failures.reasons == [('yield_display failed (-2)', False)] and 'resume' not in ui.calls


def test_hung_renderer_ends_the_process_without_touching_raylib(ui):
  ui.library.events, ui.library.stop_gate = [-5], threading.Event()
  with pytest.raises(Left):
    next(ui.host().frames(ui.layout))
  ui.library.stop_gate.set()
  assert ui.failures.reasons == [('wait_event failed (-5)', False), ('wait_event failed (-5), and the renderer did not stop', True)]
  assert ui.calls[1:4] == ['mark True', 'start 7', 'exit 1'] and 'close_window' not in ui.calls


def test_closing_with_a_hung_renderer_is_a_failure(ui):
  frames = ui.host().frames(ui.layout)
  next(frames)
  ui.library.stop_gate = threading.Event()
  with pytest.raises(Left):
    ui.app.close()
  # 멈추기를 기다리는 사이 온 종료 신호도 raylib 을 닫지 않는다.
  with pytest.raises(Left):
    ui.app.close()
  ui.library.stop_gate.set()
  assert ui.failures.reasons == [('closing, and the renderer did not stop', True)] * 2
  assert not ui.failures.finished and 'close_window' not in ui.calls


def test_native_stops_before_the_raylib_window_closes(ui):
  frames = ui.host().frames(ui.layout)
  next(frames)
  ui.app.close()
  ui.app.close()
  assert ui.calls[3:] == ['stop', 'close_window', 'close_window']
  assert ui.failures.finished and not ui.failures.reasons


def test_python_exception_is_recorded_once_with_its_reason(ui):
  host = ui.host()
  next(host.frames(ui.layout))
  host.record_exception(nh.NativeFailure('already recorded'))
  assert not ui.failures.reasons
  host.record_exception(KeyError('modelV2'))
  assert ui.failures.reasons == [("exception: KeyError('modelV2')", False)] and ui.calls[-1] == 'stop'


def test_a_finger_held_during_the_handover_is_forgotten(monkeypatch):
  display = load('native_display')
  app = NS(mouse_events=[1], _last_mouse_event=NS(left_down=True), set_should_render=lambda on: None)
  event = namedtuple('MouseEvent', 'pos slot left_pressed left_released left_down t')
  monkeypatch.setitem(sys.modules, 'pyray', NS())
  monkeypatch.setitem(sys.modules, 'openpilot.selfdrive.ui.ui_state', NS(device=NS(awake=True)))
  monkeypatch.setitem(sys.modules, 'openpilot.system.ui.lib.application',
                      NS(gui_app=app, MouseEvent=event, MousePos=lambda x, y: (x, y), MouseState=None))
  display.resume_raylib()
  assert not app.mouse_events and not app._last_mouse_event.left_down


def test_create_or_drm_failure_leaves_raylib_untouched(ui, monkeypatch):
  close = ui.app.close
  ui.library.results = {'create': -1}
  with pytest.raises(RuntimeError, match='create failed'):
    ui.host()
  ui.library.results = {}

  def fail():
    raise OSError('no magic')
  monkeypatch.setattr(nh.native_display, 'open_drm', fail)
  with pytest.raises(RuntimeError, match='no magic'):
    ui.host()
  assert ui.app.close == close and ui.calls == ['stop']


def test_the_drawing_record_is_logged_while_driving(ui, monkeypatch):
  lines = []
  monkeypatch.setattr(nh.cloudlog, 'info', lines.append)
  monkeypatch.setattr(nh, 'LOG_EVERY', 0.0)
  frames = ui.host().frames(ui.layout)
  next(frames)
  next(frames)
  assert len(lines) == 2 and 'uneven=0' in lines[0]


def test_driver_camera_subscribes_once_when_opened(ui, monkeypatch):
  added = []

  def add(sm, names):
    added.append(names)
    sm.services += names
  monkeypatch.setattr(nh, 'add_services', add)
  ui.state.started = False
  ui.state.sm = NS(services=['deviceState'])
  frames = ui.host().frames(ui.layout)
  next(frames)
  assert not added
  ui.app.push_widget(ui.dialog())
  next(frames)
  next(frames)
  assert added == [['driverStateV2', 'driverMonitoringState']]


@pytest.fixture
def compiled(ui, tmp_path, monkeypatch):
  if sys.platform != 'linux' or shutil.which('gcc') is None:
    pytest.skip('needs gcc on Linux')

  def build(*flags):
    source = tmp_path / 'fake.c'
    source.write_text(FAKE_LIBRARY)
    path = tmp_path / f'lib{len(flags)}.so'
    subprocess.run(['gcc', '-shared', '-fPIC', '-Wall', '-Wextra', '-Wno-unused-parameter', '-Werror', *flags, f'-I{HEADER_DIR}', str(source), '-o', str(path)],
                   check=True)
    return path
  monkeypatch.setattr(nh, '_load', ui.load)
  monkeypatch.setenv('CARROT_UI_PRESENT', 'composite')
  monkeypatch.setenv('CARROT_UI_RASTER', 'gles')
  monkeypatch.setenv('CARROT_UI_FOLLOW', 'model')
  return build


def test_real_library_matches_the_header(ui, compiled):
  host = nh.NativeHost(compiled(), ui.failures)
  next(host.frames(ui.layout))
  assert (host._event.kind, host._event.value) == (5, -7)
  stats = nh.Stats(size=ctypes.sizeof(nh.Stats))
  assert host._functions['stats'](host._handle, ctypes.byref(stats)) == 0
  assert (stats.frames, stats.dropped, stats.draw_ms_avg, stats.draw_ms_max, stats.last_error) == (1 << 40, 3, 1.5, 2.5, -4)
  assert (stats.uneven, stats.delay_ms_avg) == (5, 32.5)
  assert host._functions['record'](host._handle, -1) == 0 and host._functions['record'](None, 3) == -1
  host.close()


@pytest.fixture
def recorder(monkeypatch):
  if sys.platform != 'linux':
    pytest.skip('needs Linux')
  from openpilot.selfdrive.ui import native_recorder
  said, kept = [], []
  log = NS(info=said.append, error=said.append)
  monkeypatch.setitem(sys.modules, 'openpilot.common.swaglog', NS(cloudlog=log))

  def connect(fd):
    # 네이티브처럼 복제해서 쥐고 있다가 그만두라면 닫는다.
    while kept:
      os.close(kept.pop())
    if fd >= 0:
      kept.append(os.dup(fd))
    return 0

  def make(code=None, library=Path('lib.so')):
    made = native_recorder.Recorder(library, 1, connect)
    if code:
      made._command = [sys.executable, '-c', code]
    return made
  yield NS(make=make, said=said)
  connect(-1)


def wait(done):
  limit = time.monotonic() + 20
  while not done():
    assert time.monotonic() < limit
    time.sleep(0.005)


def test_the_recorder_process_lives_as_long_as_the_recording(recorder, compiled):
  made = recorder.make(library=compiled())
  for _ in range(2):  # 화면 쪽은 매 틱 부른다
    made.start_recording()
    process = made._process
  assert made.is_recording() and process is not None
  made.stop_recording()
  assert not made.is_recording() and process in made._closing
  made.start_recording()  # 앞의 파일을 마무리하는 동안에도 새로 시작한다
  assert made.is_recording() and made._process is not process
  made.toggle_recording()
  wait(lambda: made.is_recording() or not made._closing)
  assert recorder.said == ['screen recorder: exit 0: one file'] * 2


def test_a_recorder_that_dies_is_not_started_again_until_turned_off(recorder):
  made = recorder.make('import sys; sys.exit("no chip")')
  made.start_recording()
  wait(lambda: not made.is_recording())
  assert recorder.said == ['screen recorder: exit 1: no chip', 'screen recorder: ended by itself']
  made.start_recording()
  assert not made.is_recording() and len(recorder.said) == 2
  made.stop_recording()
  made.start_recording()
  assert made._process is not None
  made.stop_recording()


def test_a_refused_connection_gives_up(recorder):
  made = recorder.make('import sys; sys.stdin.read()')
  made._connect = lambda fd: -1
  made.start_recording()
  assert not made.is_recording() and made._broken
  wait(lambda: made.is_recording() or not made._closing)


def test_other_abi_missing_functions_and_broken_files_are_refused(ui, compiled, tmp_path, monkeypatch):
  with pytest.raises(RuntimeError, match=f'ABI 99, expected {nh.ABI}'):
    nh.NativeHost(compiled('-DABI=99'), ui.failures)
  with pytest.raises(AttributeError):
    nh.NativeHost(compiled('-Dcarrot_onroad_stats=other_name', '-g'), ui.failures)
  (tmp_path / 'broken.so').write_bytes(b'not a library')
  with pytest.raises(OSError):
    nh.NativeHost(tmp_path / 'broken.so', ui.failures)
  monkeypatch.setenv('FAKE_CREATE', '-5')
  with pytest.raises(RuntimeError, match=r'create failed \(-5\)'):
    nh.NativeHost(compiled(), ui.failures)


def test_c4_saves_the_mounting_angle_once_per_change(monkeypatch):
  status = NS(calibrated=1)
  saved, big = [], [False]
  calib = NS(rpyCalib=[0.0, 0.0174533, -0.0349066], calStatus=1)

  class Messages(dict):
    updated, valid = {'liveCalibration': True}, {'liveCalibration': True}

  state = NS(sm=Messages(liveCalibration=calib), params=NS(put=lambda key, value: saved.append((key, value))))
  application = NS(FontWeight=None, TextAlignment=None, TextAlignmentVertical=None, gui_app=NS(big_ui=lambda: big[0]))
  for name, module in {
    'pyray': NS(Rectangle=None), 'openpilot.cereal': NS(log=NS(LiveCalibrationData=NS(Status=status))),
    'openpilot.selfdrive.ui.ui_state': NS(ui_state=state), 'openpilot.system.ui.lib.application': application,
    'openpilot.system.ui.widgets': NS(Widget=object), 'openpilot.system.ui.widgets.label': NS(gui_text_box=None),
  }.items():
    monkeypatch.setitem(sys.modules, name, module)
  road = load('native_road_view').NativeRoadView()
  road.save_position()
  road.save_position()
  assert saved == [('DevicePosition', '1.0° v 2.0° >')]
  for change in ({'calStatus': 0}, {'calStatus': 1, 'rpyCalib': []}):
    calib.__dict__.update(change)
    road.save_position()
  calib.rpyCalib, big[0] = [0.0, -0.05, 0.05], True
  road.save_position()
  assert len(saved) == 1
