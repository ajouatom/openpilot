"""Actual module imports and native Params, using isolated storage and blocked HTTP."""
import importlib
import os

import pytest
import requests

from openpilot.common.api import api_get
from openpilot.common.params import Params
from openpilot.system.athena import registration
from openpilot.system.hardware.hw import Paths


@pytest.fixture(autouse=True)
def offline(monkeypatch, mocker):
  monkeypatch.delenv("COMMA_CONNECT_ENABLED", raising=False)
  transport = mocker.patch.object(requests.sessions.Session, "request", side_effect=AssertionError("unexpected network request"))
  yield
  transport.assert_not_called()


@pytest.mark.parametrize(("cached", "persisted", "expected"), [
  ("cached-id", "persisted-id", "cached-id"), (None, "persisted-id", "persisted-id"),
  (None, None, registration.UNREGISTERED_DONGLE_ID),
  (registration.UNREGISTERED_DONGLE_ID, "persisted-id", registration.UNREGISTERED_DONGLE_ID),
])
def test_offline_registration_native_params(monkeypatch, mocker, tmp_path, cached, persisted, expected):
  monkeypatch.setattr(Paths, "persist_root", lambda: str(tmp_path))
  params = Params()
  if cached:
    params.put("DongleId", cached)
  if persisted:
    (tmp_path / "comma").mkdir()
    (tmp_path / "comma/dongle_id").write_text(persisted, encoding="utf-8")
  key_read = mocker.patch.object(registration, "get_key_pair", side_effect=AssertionError("key read"))
  modem = mocker.patch.object(registration.HARDWARE, "get_imei", side_effect=AssertionError("modem wait"))
  assert registration.register(show_spinner=True) == expected
  assert params.get("DongleId") == (expected if cached or persisted else None)
  key_read.assert_not_called()
  modem.assert_not_called()


@pytest.mark.parametrize("session", [None, requests.Session()])
def test_real_api_transport_boundary(session):
  with pytest.raises(requests.exceptions.ConnectionError, match="comma Connect is disabled"):
    api_get("v2/pilotauth/", method="POST", access_token="test-token", session=session)


@pytest.mark.parametrize("name", ["openpilot.system.athena.athenad", "openpilot.system.athena.manage_athenad",
                                  "openpilot.system.loggerd.uploader"])
def test_daemon_entry_points(name):
  assert importlib.import_module(name).main() is None


def test_real_process_configuration():
  from openpilot.system.manager.process_config import managed_processes
  assert not managed_processes["manage_athenad"].enabled


def test_real_sentry_init(mocker):
  from openpilot.system import sentry
  init = mocker.patch.object(sentry.sentry_sdk, "init")
  assert sentry.init(sentry.SentryProject.SELFDRIVE) is False
  init.assert_not_called()


def test_real_prime_and_map_boundaries():
  from openpilot.selfdrive.ui.lib.prime_state import PrimeState, PrimeType
  from openpilot.selfdrive.navigation.tiles import RemoteTiles
  Params().put("PrimeType", int(PrimeType.LITE))
  prime = PrimeState()
  prime.start()
  prime._fetch_prime_status()
  assert prime.get_type() == PrimeType.LITE
  assert prime._thread is None
  prime._session.close()
  with pytest.raises(OSError, match="comma Connect map tiles are disabled"):
    RemoteTiles()


def test_local_stats_rotate_oldest_batch_only_at_limit(tmp_path, monkeypatch):
  from openpilot.system import statsd
  monkeypatch.setattr(statsd, "STATS_DIR_FILE_LIMIT", 200)
  for i in range(199):
    path = tmp_path / f"abcdef01_{198 - i}"
    path.touch()
    os.utime(path, (1000 + i, 1000 + i))
  assert statsd._make_stats_space(str(tmp_path))
  assert len(list(tmp_path.iterdir())) == 199

  (tmp_path / "00000000_0").touch()
  assert statsd._make_stats_space(str(tmp_path))
  assert {p.name for p in tmp_path.iterdir()} == {"00000000_0"} | {f"abcdef01_{i}" for i in range(197)}


def test_connect_preserves_pending_stats_at_limit(tmp_path, monkeypatch):
  from openpilot.system import statsd
  monkeypatch.setenv("COMMA_CONNECT_ENABLED", "1")
  monkeypatch.setattr(statsd, "STATS_DIR_FILE_LIMIT", 1)
  pending = tmp_path / "abcdef01_0"
  pending.write_text("pending")
  assert not statsd._make_stats_space(str(tmp_path))
  assert pending.read_text() == "pending"


def test_local_stats_protect_unrelated_entries(tmp_path, monkeypatch):
  from openpilot.system import statsd
  target = tmp_path / "unrelated"
  target.write_text("keep")
  (tmp_path / "tmpabcdef01_0").touch()
  (tmp_path / "abcdef01_1.tmp").touch()
  (tmp_path / "abcdef01_2").mkdir()
  (tmp_path / "abcdef01_3").symlink_to(target)
  (tmp_path / "abcdef01_4").hardlink_to(target)
  protected = set(tmp_path.iterdir())
  monkeypatch.setattr(statsd, "STATS_DIR_FILE_LIMIT", len(protected))
  assert not statsd._make_stats_space(str(tmp_path))
  assert set(tmp_path.iterdir()) == protected
  assert target.read_text() == "keep"


def test_local_stats_do_not_prune_through_directory_symlink(tmp_path, monkeypatch):
  from openpilot.system import statsd
  monkeypatch.setattr(statsd, "STATS_DIR_FILE_LIMIT", 1)
  target = tmp_path / "other"
  target.mkdir()
  keep = target / "abcdef01_0"
  keep.touch()
  stats = tmp_path / "stats"
  stats.symlink_to(target, target_is_directory=True)
  assert not statsd._make_stats_space(f"{stats}/")
  assert keep.is_file()


def test_local_stats_skip_locked_file(tmp_path, monkeypatch):
  from openpilot.system import statsd
  monkeypatch.setattr(statsd, "STATS_DIR_FILE_LIMIT", 3)
  paths = [tmp_path / f"abcdef01_{i}" for i in range(3)]
  for i, path in enumerate(paths):
    path.touch()
    os.utime(path, (1000 + i, 1000 + i))

  unlink = statsd.Path.unlink

  def guarded_unlink(path):
    if path == paths[0]:
      raise PermissionError
    unlink(path)

  monkeypatch.setattr(statsd.Path, "unlink", guarded_unlink)
  assert statsd._make_stats_space(str(tmp_path))
  assert set(tmp_path.iterdir()) == {paths[0], paths[2]}
