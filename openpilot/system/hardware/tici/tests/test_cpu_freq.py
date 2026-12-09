from itertools import product
from unittest.mock import Mock, call, patch

import pytest

from openpilot.cereal import log
from openpilot.system.hardware.clock import ClockController
from openpilot.system.hardware.tici import hardware as tici_hw
from openpilot.system.hardware.tici.hardware import Tici

GREEN = log.DeviceState.ThermalStatus.green
YELLOW = log.DeviceState.ThermalStatus.yellow
CPU = "/sys/devices/system/cpu/cpufreq"
GPU = "/sys/class/kgsl/kgsl-3d0"
FREQS = {
  f"{CPU}/policy0/cpuinfo_max_freq": "1766400\n",
  f"{CPU}/policy4/cpuinfo_max_freq": "2803200\n",
  f"{CPU}/policy4/scaling_available_frequencies": "825600 1689600 2150400 2227200 2323200 2803200\n",
}


@pytest.mark.parametrize("cpu,gpu", list(product(range(3), repeat=2)))
def test_independent_clock_limits(cpu, gpu):
  writes = {}
  with patch.object(tici_hw, "sudo_read", side_effect=FREQS.__getitem__), \
       patch.object(tici_hw, "sudo_write", side_effect=lambda v, p: writes.update({p: v})):
    Tici().apply_clock_modes(cpu, gpu)
  assert writes[f"{CPU}/policy0/scaling_max_freq"] == ("1689600", "1766400", "1766400")[cpu]
  assert writes[f"{CPU}/policy4/scaling_max_freq"] == ("1689600", "2227200", "2803200")[cpu]
  assert writes[f"{GPU}/devfreq/governor"] == ("performance", "msm-adreno-tz", "performance")[gpu]


@pytest.mark.parametrize("initial,target", list(product(range(3), repeat=2)))
def test_gpu_transition_respects_kgsl_clamping(initial, target):
  # The KGSL driver clamps every write to the current opposite bound.
  bounds = [(1, 1), (1, 0), (0, 0)]
  minimum, maximum = bounds[initial]

  def write(value, path):
    nonlocal minimum, maximum
    if path == f"{GPU}/min_pwrlevel":
      minimum = max(int(value), maximum)
    elif path == f"{GPU}/max_pwrlevel":
      maximum = min(int(value), minimum)

  with patch.object(tici_hw, "sudo_write", side_effect=write):
    Tici._apply_gpu_pwrlevel(target)
  assert (minimum, maximum) == bounds[target]


def test_cpu_target_respects_supported_steps_and_missing_limits():
  with patch.object(tici_hw, "sudo_read", return_value="1689600 2150400 2246400"):
    assert Tici._cpu_target_freq("4", 1) == "2150400"
  with patch.object(tici_hw, "sudo_read", side_effect=["", "2150400"]):
    assert Tici._cpu_target_freq("4", 1) == "2150400"
  with patch.object(tici_hw, "sudo_read", return_value=""):
    assert Tici._cpu_target_freq("4", 2) == "1689600"
    assert Tici._cpu_target_freq("0", 1) == "1689600"


def test_stock_defaults_and_live_changes_do_not_repeat_writes():
  hw, params = Mock(), Mock()
  values = {}
  params.get_int.side_effect = values.__getitem__
  clocks = ClockController(hw)
  clocks.update(params, 60., GREEN)
  hw.apply_clock_modes.assert_not_called()
  values["CpuClockMode"] = 2
  clocks.update(params, 60., GREEN)
  values["GpuClockMode"] = 1
  clocks.update(params, 60., GREEN)
  clocks.update(params, 60., GREEN)
  values["CpuClockMode"] = -1
  clocks.update(params, 60., GREEN)
  values["GpuClockMode"] = 3
  clocks.update(params, 60., GREEN)
  assert hw.apply_clock_modes.call_args_list == [call(2, 0), call(2, 1), call(0, 1), call(0, 0)]


@pytest.mark.parametrize("temp,status", [(80., GREEN), (72., YELLOW), (float("nan"), GREEN), (0., GREEN)])
def test_thermal_cap_survives_sleep_and_uses_latest_modes_after_cooling(temp, status):
  hw, params = Mock(), Mock()
  params.get_int.return_value = 2
  clocks = ClockController(hw)
  clocks.update(params, 75., GREEN)
  clocks.update(params, temp, status)
  clocks.restore_stock()
  params.get_int.return_value = 1
  clocks.update(params, 74., GREEN)
  clocks.update(params, 65., YELLOW)
  assert hw.apply_clock_modes.call_args_list == [call(2, 2), call(0, 0)]
  clocks.update(params, 70., GREEN)
  hw.apply_clock_modes.assert_called_with(1, 1)


def test_sleep_and_hot_wake_do_not_reapply_boost():
  hw, params = Mock(), Mock()
  params.get_int.return_value = 2
  clocks = ClockController(hw)
  clocks.update(params, 60., GREEN)
  clocks.restore_stock()
  clocks.update(params, 85., GREEN)
  assert hw.apply_clock_modes.call_args_list == [call(2, 2), call(0, 0)]
  clocks.update(params, 68., GREEN)
  hw.apply_clock_modes.assert_called_with(2, 2)


def test_rejected_clock_write_requests_stock_limits():
  hw, params = Mock(), Mock()
  params.get_int.return_value = 1
  hw.apply_clock_modes.side_effect = [OSError("unsupported governor"), None, None]
  clocks = ClockController(hw)
  clocks.update(params, 60., GREEN)
  clocks.update(params, 60., GREEN)
  assert hw.apply_clock_modes.call_args_list == [call(1, 1), call(0, 0)]
  params.get_int.return_value = 2
  clocks.update(params, 60., GREEN)
  hw.apply_clock_modes.assert_called_with(2, 2)


def test_failed_cpu_reset_still_restores_other_cluster_and_gpu():
  writes = {}

  def write(value, path):
    if path == f"{CPU}/policy0/scaling_max_freq":
      raise OSError("policy unavailable")
    writes[path] = value

  with patch.object(tici_hw, "sudo_write", side_effect=write), pytest.raises(OSError, match="policy unavailable"):
    Tici().apply_clock_modes(0, 0)
  assert writes[f"{CPU}/policy4/scaling_max_freq"] == "1689600"
  assert writes[f"{GPU}/min_pwrlevel"] == writes[f"{GPU}/max_pwrlevel"] == "1"
