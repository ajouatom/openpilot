import ast
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from opendbc.car.tesla.speed_sync import SpeedSynchronizer
from opendbc.car.tesla.tesla_controls import TeslaControls
from openpilot.cereal import car
from openpilot.selfdrive.car.tests.test_toyota_pcm_mode0 import SubMaster, full_helper, make_cs, step  # noqa: F401


@pytest.mark.parametrize("active", [True, False])
def test_ring_uses_confirmed_native_speed_without_engagement(full_helper, active):  # noqa: F811
  helper = full_helper
  helper.CP.brand = "tesla"
  helper.tesla_sync = sync = SpeedSynchronizer()
  sync.native, sync.units = 75, 1
  sync.di_ns = time.clock_gettime_ns(getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC))
  cs = make_cs(75, enabled=True, cluster=75)
  sm = SubMaster(cs)
  sm.valid["carControl"] = sm.alive["carControl"] = True
  sm.recv_time["carControl"] = time.monotonic()
  sm["carControl"].longActive = active
  helper.bluetooth_commands.action = "accelCruise"
  assert step(helper, cs, sm) == pytest.approx(75)
  assert (sync.request is not None) == active
  assert sync.status == ("queued" if active else "longitudinal inactive/invalid")
  assert helper._activate_cruise == 0
  assert step(helper, make_cs(74, enabled=True, cluster=74), sm) == pytest.approx(74)


@pytest.mark.parametrize("interruption", [None, "stale", "park", "disabled"])
def test_wheel_release_through_card_and_cruise(full_helper, interruption):  # noqa: F811
  path = Path(__file__).parents[1] / "card.py"
  method = next(n for n in ast.walk(ast.parse(path.read_text())) if isinstance(n, ast.FunctionDef) and n.name == "_tesla_gesture")
  namespace = {"car": car}
  exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), "exec"), namespace)
  helper = full_helper
  helper.CP.brand = "tesla"
  cs = make_cs(75, enabled=True, cluster=75)
  sm = SubMaster(cs)
  sm.alive["carControl"] = sm.valid["carControl"] = True
  card = SimpleNamespace(sm=sm, v_cruise_helper=helper, tesla_lane_event=0,
                         tesla_controls=TeslaControls(0, 0, (2, 0, 0, 0, 0, 0)))
  for i, position in enumerate([85, 86, 85]):
    stamp = 10_000_000_000 + i * 100_000_000
    sm.logMonoTime = {"carControl": stamp - (300_000_000 if interruption == "stale" and i == 1 else 0)}
    cs.gearShifter = "park" if interruption == "park" and i == 1 else "drive"
    sm["carControl"].enabled = interruption != "disabled"
    frames = [(0x3C2, bytes((41, position)) + bytes(6), 1)]
    namespace["_tesla_gesture"](card, cs, [(stamp, frames)], stamp)
  step(helper, cs, sm)
  assert ("LongitudinalPersonality" in helper.params.values) == (interruption is None)
  assert helper.tesla_action is None
