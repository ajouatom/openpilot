"""Boot-selected NOO map transport and v8 readout on the camera frame."""
import hashlib
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from jetlink import parallax_wire as px
from .noo_readout import Readout


def warm_parallax(client):
  """Exercise V4.4.6 before serving IPC. Discard every synthetic prediction."""
  spec = client.spec
  px.validate(spec)
  packed = np.zeros(spec.wire_packed_nelem, np.float32)
  image = np.zeros(spec.warped_shape, np.uint8)
  wire = packed[spec.packed_nelem:]
  fields = np.split(packed[:spec.packed_nelem], np.cumsum(spec.packed_sizes[:-1]))
  views = dict(zip(spec.packed_shapes, fields, strict=True))
  views['traffic_convention'][:] = (1., 0.)
  views['action_t'][:] = (.48, .375)
  strips = np.zeros((2, 80, 80), np.uint8)
  # A reset on every frame leaves the context empty. Use one contiguous
  # synthetic sequence to reach the first prediction after 30 history frames.
  predictions = 0
  for frame in range(36):
    sample = px.motion(2, 6., 0., False, False, frame, 1_000_000_000 + 50_000_000 * frame)
    px.add_sensors(sample, strips, None)
    wire[:px.MOTION] = sample
    reply = client.infer(image, packed, frame, reset=frame == 0)
    predictions += int(reply[px.PREFIX] == 2)
  # Reset the host even though the real client's first request resets again.
  packed.fill(0)
  cleared = client.infer(image, packed, 36, reset=True)
  if cleared[px.PREFIX:].any():
    raise ValueError('Parallax warmup did not clear its prediction')
  return {'frames': 36, 'predictions': predictions, 'reset': True}


class Navigation:
  def __init__(self):
    path = Path(__file__).parent
    for name, digest in (('weights7.json', '7099e2e266b6cad00d964ffc809c2ab41458d5be9660e0082cd2da90cda16491'),
                         ('weights8.json', 'c94e851e356e539e8b7e80667d463185040ca544353d06e9bc605e6780a1da32')):
      if hashlib.sha256((path / name).read_bytes().replace(b'\r\n', b'\n')).hexdigest() != digest:
        raise ValueError('NOO calibration mismatch')
    self.off, self.on = Readout(path), Readout(path)
    self.views = {'nav_map': np.zeros((256, 256), np.uint8), 'navigation': np.zeros(47, np.float32)}
    self.motion = self.route = None

  def pack(self, wire, metadata, motion):
    self.motion = motion
    self.route = None
    wire[px.SPEED:px.PIXELS.start] = 0.
    if motion is None:
      wire[px.PIXELS] = 0.
      return
    wire[px.SPEED] = motion[2]
    image, command = self.views['nav_map'], self.views['navigation']
    wire[px.COMMAND] = command
    if not metadata or not 0 < metadata[0] < 2**64 or time.monotonic_ns() >= metadata[2]:
      wire[px.PIXELS] = 0.
      return
    route = metadata[0]
    wire[px.ROUTE] = [(route >> shift) & 65535 for shift in (48, 32, 16, 0)]
    wire[px.PIXELS] = image.reshape(-1).view('<u2')
    if np.count_nonzero(command[:-1]) == 1 and max(command[10], command[15]) == 1 and 0 <= command[-1] <= 1 and image.any():
      self.route = route, int(np.argmax(command[:-1]))

  def predict(self, row):
    if self.motion is None:
      self.off.reset()
      self.on.reset()
      return None
    if row.shape != (px.REPLY,) or not np.isfinite(row).all():
      raise ValueError('Invalid NOO output')
    actual, _, curvature, _ = row[px.PREFIX:px.ACTION_END]
    forecast = SimpleNamespace(curvature=float(curvature)) if actual == 2 else None
    # Maintain a separate non-Parallax history. A missed deadline or a decel-only
    # section must not inject an ineligible Parallax steering prediction.
    base = self.off.select(*self.motion, row, None, self.route)
    steering = self.on.select(*self.motion, row, forecast, self.route)
    if not np.isfinite([base.curvature, steering.curvature]).all():
      raise ValueError('Non-finite NOO readout')
    return base.curvature if base.active else None, steering.curvature if steering.active else None, actual
