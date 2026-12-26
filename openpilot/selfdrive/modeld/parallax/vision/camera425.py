"""Read from separate camerad consumers outside modeld. No recording, no face outputs."""
import numpy as np
from .wide425 import SideStrips
from .windows425 import CabinWindows


def luma(buf, config):
  if (buf.width, buf.height) != (config.width, config.height) or buf.stride < buf.width:
    raise ValueError('unexpected camera geometry')
  return np.frombuffer(buf.data, np.uint8, buf.stride * buf.height).reshape(buf.height, buf.stride)[:, :buf.width]


class CameraViews:
  def __init__(self, device):
    self.device = device
    self.side = SideStrips(device.ecam.intrinsics)
    self.windows = CabinWindows()

  def wide(self, buf, rpy):
    if not np.isfinite(rpy).all() or len(rpy) != 3:
      raise ValueError('missing calibration')
    self.side.calibrate(rpy)
    return self.side.extract(luma(buf, self.device.ecam), wide=True)

  def cabin(self, fid, driver_fid, buf, rpy):
    if buf is None or driver_fid != fid:
      return None
    if not np.isfinite(rpy).all() or len(rpy) != 3:
      raise ValueError('missing calibration')
    image = luma(buf, self.device.dcam)
    self.windows.calibrate(rpy, self.device.dcam.focal_length, image.shape)
    return self.windows.extract(image)


class ViewMailbox:
  """One producer on the camera thread. JetlinkClient consumes without waiting for a camera."""
  def __init__(self, device, *, cabin=False):
    self.capture = CameraViews(device)
    self.cabin = cabin
    self.pending = {}

  def clear(self):
    self.pending.clear()

  def submit(self, fid, wide_buf, rpy, driver_fid=None, driver_buf=None):
    from jetlink import view_wire
    strips, wide = self.capture.wide(wide_buf, rpy)
    windows = None
    if self.cabin:
      try:
        windows = self.capture.cabin(fid, driver_fid, driver_buf, rpy)
      except (ValueError, IndexError, TypeError):
        pass
    self.pending[fid] = view_wire.encode(fid, strips, wide, windows)
    for key in list(self.pending):
      if not 0 <= fid - key <= 2:
        self.pending.pop(key, None)

  def __call__(self, fid):
    return self.pending.pop(fid, None)
