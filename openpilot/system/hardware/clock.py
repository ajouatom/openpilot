import logging
import math
from typing import TYPE_CHECKING

from openpilot.cereal import log
from openpilot.system.hardware.base import HardwareBase

if TYPE_CHECKING:
  from openpilot.common.params import Params


def _read_mode(params: 'Params', key: str) -> int:
  try:
    value = params.get_int(key)
  except Exception:  # Includes UnknownKeyName during a params binding update.
    return 0
  return value if value in (0, 1, 2) else 0


class ClockController:
  """Apply user limits only while awake and after evaluating the thermal state."""
  def __init__(self, hardware: HardwareBase):
    self.hardware = hardware
    self.capped = False
    self.applied: tuple[int, int] | None = (0, 0)
    self.rejected: tuple[int, int] | None = None

  def _apply(self, modes: tuple[int, int]) -> None:
    if modes == self.applied:
      return
    try:
      self.hardware.apply_clock_modes(*modes)
      self.applied = modes
    except OSError:
      logging.exception("Could not apply clock modes %s", modes)
      self.applied = None
      if modes != (0, 0):
        self.rejected = modes
        self.restore_stock()

  def restore_stock(self) -> None:
    self._apply((0, 0))

  def update(self, params: 'Params', max_temp_c: float, thermal_status) -> None:
    if (thermal_status != log.DeviceState.ThermalStatus.green or not math.isfinite(max_temp_c)
        or max_temp_c <= 0 or max_temp_c >= 80):
      self.capped = True
    elif max_temp_c <= 70:
      self.capped = False

    if self.capped:
      self.restore_stock()
      return

    requested = (_read_mode(params, "CpuClockMode"), _read_mode(params, "GpuClockMode"))
    if requested == self.rejected:
      # Avoid repeatedly raising limits and rolling back on an unsupported device.
      self.restore_stock()
      return
    self.rejected = None
    self._apply(requested)
