"""Start navigation with the real Params registry, not a permissive fake."""
import os

import pytest

from openpilot.common.params import Params, UnknownKeyName
from openpilot.selfdrive.carrot import carrot_serv


def test_optional_settings_use_defaults_for_unregistered_native_keys(tmp_path):
  params = Params(str(tmp_path / "params"))
  serv = carrot_serv.CarrotServ.__new__(carrot_serv.CarrotServ)
  serv.params = params
  key = "CarrotServUnregisteredRegressionKey"
  with pytest.raises(UnknownKeyName):
    params.get_int(key)
  assert serv._get_int_param(key, 17) == 17
  assert serv._get_bool_param(key, True) is True


@pytest.mark.parametrize("raw", [None, b"", b"2", b"21", b"12s", b"6.5", b"999999999999", b"\xff"])
def test_camera_margin_falls_back_independently(tmp_path, raw):
  params = Params(str(tmp_path / "params"))
  serv = carrot_serv.CarrotServ.__new__(carrot_serv.CarrotServ)
  serv.params = params
  for key, other, seconds in (("VehicleNaviSpeedCtrlEnd", "AutoNaviSpeedCtrlEnd", 3),
                              ("AutoNaviSpeedCtrlEnd", "VehicleNaviSpeedCtrlEnd", 20)):
    params.put(other, seconds)
    if raw is None:
      params.remove(key)
    else:
      with open(params.get_param_path(key), "wb") as f:
        f.write(raw)
    assert serv._camera_control_end(key) == 7
    assert serv._camera_control_end(other) == seconds


def test_navigation_starts_with_native_registered_defaults(tmp_path, monkeypatch):
  params = Params(str(tmp_path / "params"))
  # Use the same registered defaults that manager supplies on a fresh device.
  for key in params.all_keys():
    value = params.get_default_value(key)
    if value is not None:
      params.put(key, value)
  monkeypatch.setattr(carrot_serv, "Params", lambda *args: params)
  serv = carrot_serv.CarrotServ()
  serv.update_params()
  # The optional shared highway parameter is absent on carrot-wip. Its fallback
  # must not prevent any camera, bump or external-navigation output from starting.
  assert (serv.autoNaviSpeedCtrlEnd, serv.vehicleNaviSpeedCtrlEnd) == (7, 7)
  assert serv.autoTurnControlHighwaySpeed == 0
  assert not serv.vehicleNaviRouteDrive

  # Avoid relying on the filesystem clock advancing between two quick writes.
  os.utime(params.get_param_path(), (1, 1))
  serv._refresh_params()
  assert serv._params_stamp is not None
  new_mode = 0 if serv.autoTurnControl else 1
  params.put_int("AutoTurnControl", new_mode)
  serv._refresh_params()
  assert serv.autoTurnControl == new_mode
