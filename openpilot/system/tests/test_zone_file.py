import os
import subprocess
import time

import pytest

from openpilot.system import zone_file as zone
from openpilot.selfdrive.carrot.server.services.time_sync import sync_system_time_from_browser


@pytest.fixture
def localtime(tmp_path, monkeypatch):
  # Exercise the real install and rename tools, never privileged operations.
  sudo = tmp_path / "sudo"
  sudo.write_text('#!/bin/sh\n[ "$1" = -n ] || exit 1\nshift\nexec "$@"\n')
  sudo.chmod(0o700)
  monkeypatch.setenv("PATH", str(tmp_path) + os.pathsep + os.environ["PATH"])
  monkeypatch.setattr(zone, "LOCALTIME_PATH", tmp_path / "localtime")
  return zone.LOCALTIME_PATH


def test_migrate_and_repeat(localtime):
  seoul = zone.zone_path("Asia/Seoul")
  localtime.symlink_to(seoul)
  zone.migrate_zone_link()
  assert not localtime.is_symlink() and localtime.read_bytes() == seoul.read_bytes()
  inode = localtime.stat().st_ino
  assert not zone.install_zone("Asia/Seoul")
  assert localtime.stat().st_ino == inode
  assert zone.install_zone("UTC")
  assert not localtime.is_symlink() and localtime.read_bytes() == zone.zone_path("UTC").read_bytes()


def test_web_sync(localtime):
  localtime.symlink_to(zone.zone_path("Asia/Seoul"))
  result = sync_system_time_from_browser(int(time.time()*1000), "Asia/Seoul")
  assert result["ok"] and not result["applied"]
  assert not localtime.is_symlink() and localtime.is_file()


@pytest.mark.parametrize("name", ["", "../etc/passwd", "/etc/passwd", "Asia/../UTC", "zone.tab", "Missing/Bad"])
def test_invalid_zone(localtime, name):
  localtime.write_bytes(b"old")
  with pytest.raises((ValueError, OSError)):
    zone.install_zone(name)
  assert localtime.read_bytes() == b"old"


def test_failed_replace(localtime, monkeypatch):
  localtime.write_bytes(b"old")
  monkeypatch.setenv("PATH", str(localtime.parent) + os.pathsep + os.environ["PATH"])
  mv = localtime.parent / "mv"
  mv.write_text("#!/bin/sh\nexit 1\n")
  mv.chmod(0o700)
  with pytest.raises(subprocess.CalledProcessError):
    zone.install_zone("Asia/Seoul")
  assert localtime.read_bytes() == b"old"
  assert not list(localtime.parent.glob("localtime.*"))
