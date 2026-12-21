"""Verify hardwared writes NetworkMetered synchronously only on startup and changes."""
import ast
from pathlib import Path
import queue
from types import SimpleNamespace

import pytest


ROOT = Path(__file__).resolve().parents[3]


def _load_hardware_thread():
  path = ROOT / "openpilot/system/hardware/hardwared.py"
  tree = ast.parse(path.read_text(encoding="utf-8"))
  fn = next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "hardware_thread")
  return fn, str(path)


class _Filter:
  def __init__(self, initial, *_args, **_kwargs):
    self.x = initial

  def update(self, value):
    self.x = value
    return value


class _SubMaster(dict):
  def __init__(self):
    super().__init__(
      peripheralState=SimpleNamespace(pandaType="unknown", voltage=12000, to_dict=dict),
      gpsLocationExternal=SimpleNamespace(to_dict=dict),
      selfdriveState=SimpleNamespace(enabled=False),
      pandaStates=[],
    )
    self.frame = 0
    self.updated = dict.fromkeys(self, False)
    self.alive = dict.fromkeys(self, False)
    self.recv_time = dict.fromkeys(self, 0.0)

  def update(self, _timeout):
    self.frame += 1


def _hw_state(metered: bool) -> SimpleNamespace:
  return SimpleNamespace(
    network_type="wifi",
    network_info=None,
    network_metered=metered,
    network_strength="great",
    network_stats={"wwanTx": 0, "wwanRx": 0},
    modem_temps=[],
  )


def _new_device_state():
  return SimpleNamespace(
    cpuTempC=[],
    gpuTempC=[],
    memoryTempC=0.0,
    pmicTempC=[],
    fanSpeedPercentDesired=0,
    to_dict=dict,
  )


class _Harness:
  def __init__(self):
    self.drop_write = False
    self.writes: list[bool] = []
    self.nonblocking_writes: list[bool] = []
    self.published: list[bool] = []
    harness = self

    class _Params:
      metered = None

      def get(self, key, return_default=False):
        if key == "NetworkMetered":
          return self.metered
        return 0.0 if return_default and key.startswith("Uptime") else None

      def get_bool(self, _key):
        return False

      def put(self, _key, _value):
        pass

      def put_bool(self, key, value):
        if key == "NetworkMetered":
          assert isinstance(value, bool)
          harness.writes.append(value)
          if not harness.drop_write:
            self.metered = value
          harness.drop_write = False

      def put_bool_nonblocking(self, key, value):
        if key == "NetworkMetered":
          harness.nonblocking_writes.append(value)

    class _PubMaster:
      def __init__(self, _services):
        pass

      def send(self, service, msg):
        if service == "deviceState":
          harness.published.append(msg.deviceState.networkMetered)

    class _Hardware:
      def initialize_hardware(self):
        pass

      def get_thermal_config(self):
        return SimpleNamespace(get_msg=_new_device_state)

      def get_device_type(self):
        return "pc"

      def get_gpu_usage_percent(self):
        return 0.0

      def get_screen_brightness(self):
        return 50.0

      def booted(self):
        return True

      def set_power_save(self, _enabled):
        pass

      def get_current_power_draw(self):
        return 0.0

      def get_som_power_draw(self):
        return 0.0

    class _PowerMonitoring:
      def calculate(self, *_args):
        pass

      def get_power_used(self):
        return 0

      def get_car_battery_capacity(self):
        return 0

      def should_shutdown(self, *_args):
        return False

    thermal_status = SimpleNamespace(yellow=1, red=2, danger=3)
    band = SimpleNamespace(min_temp=None, max_temp=None)
    fn, filename = _load_hardware_thread()
    ns = {
      "messaging": SimpleNamespace(
        PubMaster=_PubMaster,
        SubMaster=lambda *_a, **_kw: _SubMaster(),
        new_message=lambda _s, valid=True: SimpleNamespace(deviceState=_new_device_state(), valid=valid, to_dict=dict),
      ),
      "ThermalStatus": thermal_status,
      "THERMAL_BANDS": {1: band},
      "NetworkType": SimpleNamespace(none="none"),
      "NetworkStrength": SimpleNamespace(unknown="unknown"),
      "HardwareState": SimpleNamespace,
      "FirstOrderFilter": _Filter,
      "TEMP_TAU": 5.0,
      "DT_HW": 0.5,
      "Params": _Params,
      "_CarParamsCache": lambda: SimpleNamespace(update=lambda _p: None, is_tesla=False),
      "PowerMonitoring": _PowerMonitoring,
      "HARDWARE": _Hardware(),
      "FanController": lambda *_a: SimpleNamespace(update=lambda *_b: 0),
      "PANDA_STATES_TIMEOUT": 150,
      "ONROAD_CYCLE_TIME": 1,
      "SERVICE_LIST": {"pandaStates": SimpleNamespace(frequency=10.0)},
      "DISCONNECT_TIMEOUT": 5.0,
      "time": SimpleNamespace(monotonic=lambda: 100.0),
      "cloudlog": SimpleNamespace(error=lambda *_a, **_kw: None, warning=lambda *_a, **_kw: None,
                                  event=lambda *_a, **_kw: None, exception=lambda *_a, **_kw: None),
      "queue": queue,
      "get_available_percent": lambda default=100.0: default,
      "psutil": SimpleNamespace(virtual_memory=lambda: SimpleNamespace(percent=0.0), cpu_percent=lambda percpu=True: []),
      "TICI": False,
      "PC": True,
      "OFFROAD_DANGER_TEMP": 75,
      "terms_version": "1",
      "training_version": "1",
      "set_offroad_alert_if_changed": lambda *_a, **_kw: None,
      "log": SimpleNamespace(PandaState=SimpleNamespace(PandaType=SimpleNamespace(unknown="unknown"))),
      "statlog": SimpleNamespace(sample=lambda *_a: None, gauge=lambda *_a: None),
      "strip_deprecated_keys": lambda d: d,
      "gpio_set": lambda *_a: None,
      "GPIO": SimpleNamespace(SOM_ST_IO=0),
    }
    exec(compile(ast.Module(body=[fn], type_ignores=[]), filename, "exec"), ns)
    self._hardware_thread = ns["hardware_thread"]

  def run(self, sequence: list[bool | None]) -> tuple[list[bool], list[bool]]:
    self.writes.clear()
    self.nonblocking_writes.clear()
    self.published.clear()

    class _Queue:
      def __init__(self, items):
        self._items = iter(items)

      def get_nowait(self):
        item = next(self._items, None)
        if item is None:
          raise queue.Empty
        return _hw_state(item)

    class _EndEvent:
      def __init__(self, limit):
        self._remaining = limit

      def is_set(self):
        if self._remaining <= 0:
          return True
        self._remaining -= 1
        return False

    # pandaStates runs at 10 Hz with DT_HW = 0.5, so the 2 Hz body executes every 5th frame.
    self._hardware_thread(_EndEvent(len(sequence) * 5), _Queue(sequence))
    assert self.nonblocking_writes == []
    return list(self.writes), list(self.published)


@pytest.mark.parametrize(
  ("sequence", "expected_writes", "expected_published"),
  [
    ([None, None, None, None], [False], [False, False, False, False]),
    ([True, None, True, None], [True], [True, True, True, True]),
    ([False, False, True, True, None, False, False, True], [False, True, False, True],
     [False, False, True, True, True, False, False, True]),
  ],
)
def test_network_metered_written_only_when_changed(sequence, expected_writes, expected_published):
  writes, published = _Harness().run(sequence)
  assert writes == expected_writes
  assert published == expected_published


def test_network_metered_writes_again_after_thread_restart():
  harness = _Harness()
  assert harness.run([False, False])[0] == [False]
  assert harness.run([False, False])[0] == [False]


def test_metered_retries_failed_write_on_next_hardware_sample():
  harness = _Harness()
  harness.drop_write = True
  assert harness.run([True, None, None, True, True])[0] == [True, True]
