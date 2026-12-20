import os
import subprocess
from types import SimpleNamespace

import pytest

from openpilot.system.ui.lib import display_calibration as calibration


INVOCATION = b"0123456789abcdef0123456789abcdef"
SUCCESS = b"INFO: COMMA: Successfully setup color correction\n"


@pytest.fixture
def c3x(monkeypatch, mocker):
  monkeypatch.delenv("DISABLE_COLOR_CORRECTION", raising=False)
  monkeypatch.delenv("COLOR_CORRECTION_PATH", raising=False)
  monkeypatch.setattr(calibration, "version", lambda name: "6.0.0.1.post103")
  mocker.patch.object(subprocess, "check_output", side_effect=[INVOCATION + b"\n", SUCCESS])
  return SimpleNamespace(get_device_type=lambda: "tizi", get_os_version=lambda: "20.8-carrot-bt1")


@pytest.mark.parametrize("model", ["tizi", "c3x"])
def test_only_disable_shader_during_window_init(c3x, model):
  c3x.get_device_type = lambda: model
  with calibration.display_calibration(c3x) as calibrated:
    assert calibrated and os.environ["DISABLE_COLOR_CORRECTION"] == "1"
  assert "DISABLE_COLOR_CORRECTION" not in os.environ
  systemctl, journalctl = subprocess.check_output.call_args_list
  assert "magic.service" in systemctl.args[0]
  assert "-b" in journalctl.args[0]
  assert f"_SYSTEMD_INVOCATION_ID={INVOCATION.decode()}" in journalctl.args[0]
  assert 0 < systemctl.kwargs["timeout"] + journalctl.kwargs["timeout"] < 1


@pytest.mark.parametrize("outputs", [
  [b""], [b"invalid"], [INVOCATION, b""], [INVOCATION, b"Successfully setup screen calibration"],
  [INVOCATION, b"Failed to set SDE_DSPP_PCC_V4"], [FileNotFoundError()],
  [INVOCATION, subprocess.CalledProcessError(1, "journalctl")],
  [INVOCATION, subprocess.TimeoutExpired("journalctl", 0.4)],
])
def test_keep_shader_without_confirmed_correction(c3x, outputs):
  subprocess.check_output.side_effect = outputs
  with calibration.display_calibration(c3x) as calibrated:
    assert not calibrated and "DISABLE_COLOR_CORRECTION" not in os.environ


@pytest.mark.parametrize(("model", "release", "build"), [
  ("tici", "20.8-carrot-bt1", "103"), ("mici", "20.8-carrot-bt1", "103"),
  ("pc", "", "103"), ("tizi", "19.8-carrot-bt1", "103"), ("tizi", "20.8-carrot-bt1", "112"),
])
def test_unaffected_devices_skip_probe(c3x, monkeypatch, model, release, build):
  c3x.get_device_type = lambda: model
  c3x.get_os_version = lambda: release
  monkeypatch.setattr(calibration, "version", lambda name: "6.0.0.1.post" + build)
  with calibration.display_calibration(c3x) as calibrated:
    assert not calibrated and "DISABLE_COLOR_CORRECTION" not in os.environ
  subprocess.check_output.assert_not_called()


@pytest.mark.parametrize("key", ["DISABLE_COLOR_CORRECTION", "COLOR_CORRECTION_PATH"])
def test_preserve_overrides(c3x, monkeypatch, key):
  monkeypatch.setenv(key, "custom")
  with calibration.display_calibration(c3x) as calibrated:
    assert not calibrated and os.environ[key] == "custom"
  assert os.environ[key] == "custom"
  subprocess.check_output.assert_not_called()


def test_restore_environment_after_window_error(c3x):
  with pytest.raises(RuntimeError), calibration.display_calibration(c3x):
    assert os.environ["DISABLE_COLOR_CORRECTION"] == "1"
    raise RuntimeError
  assert "DISABLE_COLOR_CORRECTION" not in os.environ
