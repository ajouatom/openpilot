import os

import pytest

from openpilot.common import build_time
from openpilot.system.timed import ClockSync


@pytest.fixture
def sync(tmp_path, monkeypatch):
  monkeypatch.setattr(build_time, "LAST_SYNC", tmp_path / "time")
  monkeypatch.setattr(build_time, "NETWORK_SYNC", tmp_path / "marker")
  return ClockSync()


def test_offline_floor_is_not_a_clock_fix_and_a_step_needs_a_fresh_anchor(sync):
  wall = 1760000000
  build_time.remember_epoch(wall)
  assert not sync.update(wall + 30, 30, None)
  build_time.NETWORK_SYNC.touch()
  os.utime(build_time.NETWORK_SYNC, (wall + 7200, wall + 7200))
  assert sync.update(wall + 7201, 44, None)
  assert build_time.saved_epoch() == wall + 7201
  assert sync.update(wall + 7211, 54, None)
  assert not sync.update(wall + 7200, 65, None)
  build_time.NETWORK_SYNC.unlink()
  assert not sync.update(wall + 7201, 66, None)
  build_time.NETWORK_SYNC.touch()
  os.utime(build_time.NETWORK_SYNC, (wall + 7200, wall + 7200))
  assert not sync.update(wall + 7202, 67, None)


def test_only_a_matching_fix_can_confirm_the_system_clock(sync):
  wall = 1760000000
  assert not sync.update(wall, 30, wall + 120)
  assert not build_time.LAST_SYNC.exists()
  assert sync.update(wall + 120, 31, wall + 120.5)
  assert sync.update(wall + 121, 32, None)
  assert build_time.saved_epoch() == wall + 120
  assert sync.update(wall + 420, 331, None)
  assert build_time.saved_epoch() == wall + 420
