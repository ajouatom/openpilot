"""Jetlink v2 payload for the pinned stateful Big + Parallax graph."""
import hashlib
import logging
import time

import numpy as np

from jetlink.output_projection import canonical

# v3.10.1 shares the camera ONNX with v3.5. Require a matching policy handshake.
CAPABILITY = 'carrot_parallax_v3101'
MODEL_SHA = '74830595ed4276e9b897b3a38bb214f93fa58e684e1d1ccd3ee47241813e8be9'
SPEC_SHA = '50f643820370cb61799f1c871b71ee3753ba517cc5e00a5813b1065a84cd2900'
MOTION = 10
PREFIX = 2066
REPLY = PREFIX + 4


def validate(spec):
  if spec.sha256 != MODEL_SHA or hashlib.sha256(canonical(spec.to_dict()).encode()).hexdigest() != SPEC_SHA:
    raise ValueError('Parallax requires the pinned graph and tensor contract')


def motion(mode, speed, curvature, left, right, frame_id, eof):
  # Every uint16 limb is exactly representable in the shared float32 buffer.
  if not 0 <= frame_id < 2**32 or not 0 <= eof < 2**64:
    raise ValueError('Invalid camera counter')
  return np.array([mode, speed, curvature, int(left) + 2 * int(right), frame_id >> 16, frame_id & 65535,
                   eof >> 48, eof >> 32 & 65535, eof >> 16 & 65535, eof & 65535], np.float32)


class HostPolicy:
  """One engine, reset on session handover, invalid input and queue reset."""

  def __init__(self, spec):
    validate(spec)
    from openpilot.selfdrive.modeld.parallax.runner import ParallaxRunner
    from openpilot.selfdrive.modeld.parallax.context.runtime import Context
    self.runner = ParallaxRunner(context=Context(max_bridge=1))
    self.next_log = 0.

  def reset(self):
    self.runner.reset()

  def reply(self, row, sample, traffic):
    # The caller validates the entire row and updates recurrent state before projection.
    result = np.zeros(REPLY, np.float32)
    result[:PREFIX] = row[:PREFIX]
    if sample[0] == 0 and not np.any(sample[6:]):
      if self.runner.context.last_frame_id is not None:
        self.reset()
      return result
    try:
      mode, speed, curvature, blinkers, hi, lo, a, b, c, d = sample.tolist()
      if (mode not in (0, 1, 2) or blinkers not in range(4) or not np.isfinite(sample).all() or
          any(not x.is_integer() or not 0 <= x <= 65535 for x in (hi, lo, a, b, c, d))):
        raise ValueError('Invalid Parallax motion sample')
      # The stock camera graph already receives driverMonitoringState.isRHD
      # as the two traffic-convention floats. Reuse the exact same frame.
      side = traffic.reshape(-1).tolist()
      if side not in ([1., 0.], [0., 1.]):
        raise ValueError('Invalid traffic convention')
      self.runner.context.rhd = bool(side[1])
      frame = int(hi) << 16 | int(lo)
      eof = int(a) << 48 | int(b) << 32 | int(c) << 16 | int(d)
      pred = self.runner.step_output(frame, eof, speed, curvature, bool(int(blinkers) & 1), bool(int(blinkers) & 2), row,
                                     history_only=mode == 0)
      if mode in (1, 2) and pred is not None:
        result[PREFIX:] = mode, pred.acceleration, pred.curvature if mode == 2 else 0., pred.should_stop
    except Exception:
      self.reset()
      result[PREFIX:] = 0.
      if time.monotonic() >= self.next_log:
        logging.getLogger(__name__).exception('Discarding Parallax frame')
        self.next_log = time.monotonic() + 10
    return result
