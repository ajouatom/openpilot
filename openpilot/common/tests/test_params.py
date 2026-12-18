import pytest
import ast
import datetime
import os
import threading
import time
import uuid
from pathlib import Path

from openpilot.common.params import Params, ParamKeyFlag, UnknownKeyName
from openpilot.common.stop_go_params import read_stop_go_strengths


def test_stop_go_strength_preserves_zero_and_uses_default_when_missing(tmp_path):
  params = Params(str(tmp_path / "params"))
  assert read_stop_go_strengths(params) == (5, 5)
  params.put("StopGoStopStrength", 0)
  params.put("StopGoStartStrength", 20)
  assert read_stop_go_strengths(params) == (0, 10)
  params.put("StopGoStartStrength", -1)
  assert read_stop_go_strengths(params) == (0, 0)


@pytest.mark.parametrize("saved", [None, 0, 1])
def test_always_lateral_manager_preserves_existing_default_and_saved_choice(tmp_path, saved):
  params = Params(str(tmp_path / "params"))
  if saved is not None:
    params.put("AlwaysLateral", saved)
  manager = Path(__file__).resolve().parents[2] / "system/manager/manager.py"
  tree = ast.parse(manager.read_text())
  init = next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "manager_init")
  defaults = next(node for node in init.body if isinstance(node, ast.For) and ast.unparse(node.iter) == "params.all_keys()")
  exec(compile(ast.Module(body=[defaults], type_ignores=[]), str(manager), "exec"), {"params": params})
  assert params.get("AlwaysLateral") == (1 if saved is None else saved)


def test_model_v_signal_decel_retains_explicit_choice(tmp_path):
  path = str(tmp_path / "params")
  params = Params(path)
  assert not params.get_bool("ModelVSignalDecel")
  for enabled in (True, False):
    params.put_bool("ModelVSignalDecel", enabled)
    for flag in (ParamKeyFlag.CLEAR_ON_OFFROAD_TRANSITION, ParamKeyFlag.CLEAR_ON_MANAGER_START,
                 ParamKeyFlag.CLEAR_ON_IGNITION_ON, ParamKeyFlag.CLEAR_ON_ONROAD_TRANSITION):
      params.clear_all(flag)
      assert Params(path).get("ModelVSignalDecel", return_default=False) == enabled


class TestParams:
  def setup_method(self):
    self.params = Params()

  def test_params_put_and_get(self):
    self.params.put("DongleId", "cb38263377b873ee")
    assert self.params.get("DongleId") == "cb38263377b873ee"

  def test_params_non_ascii(self):
    st = b"\xe1\x90\xff"
    self.params.put("CarParams", st)
    assert self.params.get("CarParams") == st

  def test_params_get_cleared_manager_start(self):
    self.params.put("CarParams", b"test")
    self.params.put("DongleId", "cb38263377b873ee")
    assert self.params.get("CarParams") == b"test"

    undefined_param = self.params.get_param_path(uuid.uuid4().hex)
    with open(undefined_param, "w") as f:
      f.write("test")
    assert os.path.isfile(undefined_param)

    self.params.clear_all(ParamKeyFlag.CLEAR_ON_MANAGER_START)
    assert self.params.get("CarParams") is None
    assert self.params.get("DongleId") is not None
    assert not os.path.isfile(undefined_param)

  def test_params_two_things(self):
    self.params.put("DongleId", "bob")
    self.params.put("AthenadPid", 123)
    assert self.params.get("DongleId") == "bob"
    assert self.params.get("AthenadPid") == 123

  @pytest.mark.parametrize("flag", [ParamKeyFlag.CLEAR_ON_MANAGER_START, ParamKeyFlag.CLEAR_ON_OFFROAD_TRANSITION])
  def test_temporary_navigation_destination_lifecycle(self, tmp_path, flag):
    memory = Params(str(tmp_path / 'memory'))
    memory.put('NavDestinationTemporary', '{"latitude":37,"longitude":127}')
    assert Params(str(tmp_path / 'memory')).get('NavDestinationTemporary')
    assert self.params.get('NavDestinationTemporary') is None
    memory.clear_all(flag)
    assert memory.get('NavDestinationTemporary') is None

  def test_params_get_block(self):
    def _delayed_writer():
      time.sleep(0.1)
      self.params.put("CarParams", b"test")
    threading.Thread(target=_delayed_writer).start()
    assert self.params.get("CarParams") is None
    assert self.params.get("CarParams", block=True) == b"test"

  def test_params_unknown_key_fails(self):
    with pytest.raises(UnknownKeyName):
      self.params.get("swag")

    with pytest.raises(UnknownKeyName):
      self.params.get_bool("swag")

    with pytest.raises(UnknownKeyName):
      self.params.put("swag", "abc")

    with pytest.raises(UnknownKeyName):
      self.params.put_bool("swag", True)

  def test_remove_not_there(self):
    assert self.params.get("CarParams") is None
    self.params.remove("CarParams")
    assert self.params.get("CarParams") is None

  def test_get_bool(self):
    self.params.remove("IsMetric")
    assert not self.params.get_bool("IsMetric")

    self.params.put_bool("IsMetric", True)
    assert self.params.get_bool("IsMetric")

    self.params.put_bool("IsMetric", False)
    assert not self.params.get_bool("IsMetric")

    self.params.put("IsMetric", True)
    assert self.params.get_bool("IsMetric")

    self.params.put("IsMetric", False)
    assert not self.params.get_bool("IsMetric")

  @pytest.mark.parametrize("flag", [ParamKeyFlag.CLEAR_ON_MANAGER_START, ParamKeyFlag.CLEAR_ON_IGNITION_ON])
  def test_driver_monitoring_session_disable_clears_at_lifecycle_boundary(self, flag):
    self.params.put_bool("DriverMonitoringSessionDisabled", True)
    assert self.params.get_bool("DriverMonitoringSessionDisabled")
    self.params.clear_all(flag)
    assert not self.params.get_bool("DriverMonitoringSessionDisabled")

  def test_put_non_blocking_with_get_block(self):
    q = Params()
    def _delayed_writer():
      time.sleep(0.1)
      Params().put_nonblocking("CarParams", b"test")
    threading.Thread(target=_delayed_writer).start()
    assert q.get("CarParams") is None
    assert q.get("CarParams", True) == b"test"

  def test_put_bool_non_blocking_with_get_block(self):
    q = Params()
    def _delayed_writer():
      time.sleep(0.1)
      Params().put_bool_nonblocking("CarParams", True)
    threading.Thread(target=_delayed_writer).start()
    assert q.get("CarParams") is None
    assert q.get("CarParams", True) == b"1"

  def test_params_all_keys(self):
    keys = Params().all_keys()

    # sanity checks
    assert len(keys) > 20
    assert len(keys) == len(set(keys))
    assert b"CarParams" in keys

  def test_params_default_value(self):
    self.params.remove("LanguageSetting")
    self.params.remove("LongitudinalPersonality")
    self.params.remove("LiveParameters")

    assert self.params.get("LanguageSetting") is None
    assert self.params.get("LanguageSetting", return_default=False) is None
    assert isinstance(self.params.get("LanguageSetting", return_default=True), str)
    assert isinstance(self.params.get("LongitudinalPersonality", return_default=True), int)
    assert self.params.get("LiveParameters") is None
    assert self.params.get("LiveParameters", return_default=True) is None

  def test_params_get_type(self):
    # json
    self.params.put("ApiCache_FirehoseStats", {"a": 0})
    assert self.params.get("ApiCache_FirehoseStats") == {"a": 0}

    # int
    self.params.put("BootCount", 1441)
    assert self.params.get("BootCount") == 1441

    # bool
    self.params.put("AdbEnabled", True)
    assert self.params.get("AdbEnabled")
    assert isinstance(self.params.get("AdbEnabled"), bool)

    # time
    now = datetime.datetime.now(datetime.UTC)
    self.params.put("InstallDate", now)
    assert self.params.get("InstallDate") == now
