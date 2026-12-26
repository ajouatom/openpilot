import os
import subprocess
from datetime import UTC, datetime
from types import SimpleNamespace
from zoneinfo import ZoneInfo

import pytest

from openpilot.common.params import Params
from openpilot.selfdrive.carrot import carrot_serv
from openpilot.system import timed, zone_file
from openpilot.system.timezone_helper import apply_timezone, timezone_from_gps

NOW = 1782864000


@pytest.fixture
def app(tmp_path, monkeypatch):
  # Only install zone files in a temporary directory. Never change the host clock.
  sudo = tmp_path / "sudo"
  sudo.write_text('#!/bin/sh\n[ "$1" = -n ] || exit 1\nshift\nexec "$@"\n')
  sudo.chmod(0o700)
  monkeypatch.setenv("PATH", str(tmp_path) + os.pathsep + os.environ["PATH"])
  monkeypatch.setattr(zone_file, "LOCALTIME_PATH", tmp_path / "localtime")
  params = Params(str(tmp_path / "params"))
  monkeypatch.setattr(carrot_serv.CarrotServ, "update_params", lambda self: None)
  monkeypatch.setattr(carrot_serv, "Params", lambda *args: params)
  monkeypatch.setattr(carrot_serv, "PC", False)
  monkeypatch.setattr(carrot_serv, "time", SimpleNamespace(time=lambda: NOW, monotonic=lambda: 1.0))
  clock = []

  def run(cmd, *, check):
    assert check
    clock.append(cmd)

  monkeypatch.setattr(carrot_serv, "subprocess", SimpleNamespace(run=run, CalledProcessError=subprocess.CalledProcessError))
  return carrot_serv.CarrotServ(), clock


def test_cross_border_with_accurate_clock(app):
  serv, clock = app
  assert apply_timezone("Asia/Seoul", "wifi", serv.params)
  serv.update({"carrotIndex": 60, "epochTime": NOW, "timezone": "America/New_York"})
  path = zone_file.LOCALTIME_PATH
  assert serv.params.get("TimezoneName") == "America/New_York"
  assert serv.params.get("TimezoneSource") == "app"
  assert not apply_timezone("Asia/Seoul", "wifi", serv.params)
  assert not path.is_symlink()
  with path.open("rb") as f:
    local = ZoneInfo.from_file(f)
  # Spring forward and fall back on both sides of the transition.
  for month, day, hour, expected in [(3, 8, 7, ["01:59 -0500", "03:00 -0400"]), (11, 1, 6, ["01:59 -0400", "01:00 -0500"])]:
    t = datetime(2026, month, day, hour, tzinfo=UTC).timestamp()
    assert [datetime.fromtimestamp(t + dt, local).strftime("%H:%M %z") for dt in (-60, 0)] == expected

  serv.update({"carrotIndex": 61, "timezone": " Asia/Kathmandu "})
  assert path.read_bytes() == zone_file.zone_path("Asia/Kathmandu").read_bytes()
  inode = path.stat().st_ino
  serv.update({"carrotIndex": 120, "epochTime": NOW + 9, "timezone": "Asia/Kathmandu"})
  assert path.stat().st_ino == inode
  assert not clock


@pytest.mark.parametrize("fields", [{}, {"timezone": None}, {"timezone": "  "}, {"timezone": 7}, {"timezone": "Invalid/Zone"}])
def test_clock_without_valid_timezone(app, fields):
  serv, clock = app
  assert apply_timezone("Europe/Berlin", "wifi", serv.params)
  serv.update({"carrotIndex": 60, "epochTime": str(NOW + 10), **fields})
  assert clock == [["date", "-s", f"@{NOW + 10}"]]
  assert serv.params.get("TimezoneName") == "Europe/Berlin"
  assert serv.params.get("TimezoneSource") == "wifi"
  assert zone_file.LOCALTIME_PATH.read_bytes() == zone_file.zone_path("Europe/Berlin").read_bytes()


@pytest.mark.parametrize("epoch", [None, "bad", 0, NOW * 1000, float("inf")])
def test_timezone_without_valid_clock(app, epoch):
  serv, clock = app
  serv.update({"carrotIndex": 60, "epochTime": epoch, "timezone": "Australia/Sydney"})
  assert serv.params.get("TimezoneName") == "Australia/Sydney"
  assert not clock


def test_clock_failure_preserves_timezone_and_cadence(app, monkeypatch):
  serv, clock = app

  def fail(cmd, *, check):
    clock.append(cmd)
    raise PermissionError

  monkeypatch.setattr(carrot_serv.subprocess, "run", fail)
  serv.update({"carrotIndex": 59, "epochTime": NOW - 10, "timezone": "UTC"})
  assert not clock
  serv.update({"carrotIndex": 60, "epochTime": NOW - 10, "timezone": "Europe/London"})
  assert clock == [["date", "-s", f"@{NOW - 10}"]]
  assert serv.params.get("TimezoneName") == "Europe/London"


def test_gps_clock_and_app_timezone(app, monkeypatch):
  serv, clock = app
  assert apply_timezone(timezone_from_gps(-74), "gps", serv.params)
  serv.update({"carrotIndex": 1, "timezone": "America/New_York"})
  assert not apply_timezone(timezone_from_gps(15), "gps", serv.params)
  monkeypatch.setattr(timed, "time", carrot_serv.time)
  monkeypatch.setattr(timed, "subprocess", carrot_serv.subprocess)
  timed.set_time(NOW + 30)
  assert clock == [["sudo", "date", "-s", f"@{NOW + 30}"]]
  assert serv.params.get("TimezoneSource") == "app"
  assert serv.params.get("TimezoneName") == "America/New_York"
  assert zone_file.LOCALTIME_PATH.read_bytes() == zone_file.zone_path("America/New_York").read_bytes()
