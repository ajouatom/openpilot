"""CPU work shared with the Rust launcher. The pinned GPU runtime stays in its own interpreter."""
import ctypes
import os
from array import array

from openpilot.common.runtime_diagnostics import RuntimeDiagnostics


def _load():
  path = os.environ.get('USBGPU_FRAME_BRIDGE')
  if not path:
    return None
  try:
    lib = ctypes.PyDLL(path)  # hold the GIL while Rust borrows the arrays
    for call in (lib.egpu_finite_v1, lib.egpu_metrics_v1):
      call.restype = ctypes.c_bool
    lib.egpu_finite_v1.argtypes = (ctypes.c_void_p, ctypes.c_size_t, ctypes.c_size_t)
    lib.egpu_metrics_v1.argtypes = (ctypes.c_void_p, ctypes.c_void_p, ctypes.c_size_t)
    return lib
  except (AttributeError, OSError):
    return None  # older installations still have the NumPy checks


bridge = _load()


class WorkerDiagnostics(RuntimeDiagnostics):
  """Aggregate a stable metric layout without building a per-metric tuple every frame."""
  _names = ()

  def _accumulate(self, values):
    if self.frames == 1:
      self._names = tuple(values) if bridge and 0 < len(values) <= 64 else ()
      self._totals = array('d', [0.]) * (3 * len(self._names))
    if self._names:
      if tuple(values) == self._names:
        numbers = array('d', values.values())
        if bridge.egpu_metrics_v1(self._totals.buffer_info()[0], numbers.buffer_info()[0], len(numbers)):
          return
      # A changed set or ordering must not assign a sample to another metric.
      self.samples = self._summary()
      self._names = ()
    super()._accumulate(values)

  def _summary(self):
    if not self._names:
      return self.samples
    result = {}
    for i, name in enumerate(self._names):
      total, maximum, count = self._totals[3 * i:3 * i + 3]
      if count:
        result[name] = total, maximum, int(count)
    return result
