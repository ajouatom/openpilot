import time

import pytest

from opendbc.car.tesla.speed_sync import SpeedSynchronizer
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
  assert helper._activate_cruise == 0
  assert step(helper, make_cs(74, enabled=True, cluster=74), sm) == pytest.approx(74)
