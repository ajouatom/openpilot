"""Jetlink v2 payload for the pinned stateful Big + Parallax graph."""
import hashlib
import logging
import time

import numpy as np

from jetlink.output_projection import canonical

# v3.10.4 shares the camera ONNX with v3.5. Require a matching policy handshake.
CAPABILITY = 'carrot_parallax_v3104'
# Same graph, different head. Tag the mode on every request and action, including passive history.
V4_CAPABILITY = 'carrot_parallax_v402'
V4_SHA = '03f0cb2f3083b5144c84b85966e26856fee12d11a0dc297628ac6b40ec9216bb'
V4_TAG = 4020
MODEL_SHA = '74830595ed4276e9b897b3a38bb214f93fa58e684e1d1ccd3ee47241813e8be9'
SPEC_SHA = '50f643820370cb61799f1c871b71ee3753ba517cc5e00a5813b1065a84cd2900'
HEADER = 10
# Two uint8 luma pixels per finite float32 (every uint16 is exact).
SIDE = slice(HEADER + 1, HEADER + 1 + 80 * 80)
MEL = slice(SIDE.stop, SIDE.stop + 16 * 128)
MASK = slice(MEL.stop, MEL.stop + 16)
MOTION = MASK.stop
PREFIX = 2066
REPLY = PREFIX + 4


def validate(spec):
  if spec.sha256 != MODEL_SHA or hashlib.sha256(canonical(spec.to_dict()).encode()).hexdigest() != SPEC_SHA:
    raise ValueError('Parallax requires the pinned graph and tensor contract')


def motion(mode, speed, curvature, left, right, frame_id, eof):
  # Every uint16 limb is exactly representable in the shared float32 buffer.
  if not 0 <= frame_id < 2**32 or not 0 <= eof < 2**64:
    raise ValueError('Invalid camera counter')
  sample = np.zeros(MOTION, np.float32)
  sample[:HEADER] = (mode, speed, curvature, int(left) + 2 * int(right), frame_id >> 16, frame_id & 65535,
                     eof >> 48, eof >> 32 & 65535, eof >> 16 & 65535, eof & 65535)
  return sample


def add_sensors(sample, strips, audio):
  if strips is not None:
    if strips.dtype != np.uint8 or strips.shape != (2, 80, 80):
      raise ValueError('Invalid Parallax side view')
    sample[SIDE] = np.ascontiguousarray(strips).reshape(-1).view('<u2')
    sample[HEADER] = 1
  if audio is not None:
    mel, ok = audio
    if mel.shape != (16, 128) or ok.shape != (16,) or ok.dtype != np.bool_:
      raise ValueError('Invalid Parallax audio')
    sample[MEL] = np.where(ok[:, None], mel, 0.).reshape(-1)
    sample[MASK] = ok


def sensors(sample):
  pixels, ok = sample[SIDE], sample[MASK]
  if sample[HEADER] not in (0, 1) or not ((ok == 0) | (ok == 1)).all():
    raise ValueError('Invalid Parallax sensor flags')
  strips = audio = None
  if sample[HEADER]:
    if pixels.min() < 0 or pixels.max() > 65535 or not np.array_equal(pixels, np.floor(pixels)):
      raise ValueError('Invalid Parallax pixels')
    # Own the history even when the USB receive buffer is reused.
    strips = pixels.astype('<u2').view(np.uint8).reshape(2, 80, 80)
  elif pixels.any():
    raise ValueError('Missing Parallax side flag')
  mel = sample[MEL].reshape(16, 128)
  if mel[ok == 0].any():
    raise ValueError('Unmasked Parallax audio')
  if ok.any():
    audio = mel, ok.astype(bool)
  return strips, audio


class HostPolicy:
  """One engine, reset on session handover, invalid input and queue reset."""

  def __init__(self, spec):
    validate(spec)
    from openpilot.selfdrive.modeld.parallax.runner import ParallaxRunner
    from openpilot.selfdrive.modeld.parallax.context.runtime import Context
    self.runner = self.v3 = ParallaxRunner(context=Context(max_bridge=1))
    self.v4 = None
    self.next_log = 0.

  def reset(self):
    self.runner.reset()

  def _select_runner(self, v4):
    if v4 and self.v4 is None:
      from openpilot.selfdrive.modeld.parallax.context.v4 import V4Context
      from openpilot.selfdrive.modeld.parallax.heads.v4 import V4Head, WEIGHTS
      from openpilot.selfdrive.modeld.parallax.runner import ParallaxRunner
      if hashlib.sha256(WEIGHTS.read_bytes()).hexdigest() != V4_SHA:
        raise ValueError('Parallax V4 version mismatch')
      self.v4 = ParallaxRunner(context=V4Context(max_bridge=1), heads=V4Head())
    selected = self.v4 if v4 else self.v3
    if selected is not self.runner:
      self.reset()
      self.runner = selected
      self.reset()

  def reply(self, row, sample, traffic):
    # The caller validates the entire row and updates recurrent state before projection.
    result = np.zeros(REPLY, np.float32)
    result[:PREFIX] = row[:PREFIX]
    if sample.shape == (MOTION,) and not sample.any():
      if self.runner.context.last_frame_id is not None:
        self.reset()
      return result
    try:
      if sample.shape != (MOTION,):
        raise ValueError('Invalid Parallax packet size')
      mode, speed, curvature, blinkers, hi, lo, a, b, c, d = sample[:HEADER].tolist()
      wire_mode = mode
      v4 = wire_mode in (V4_TAG, V4_TAG + 1, V4_TAG + 2)
      if v4:
        mode -= V4_TAG
        if sample[HEADER:].any():
          raise ValueError('V4 does not accept side or audio data')
      if (mode not in (0, 1, 2) or blinkers not in range(4) or not np.isfinite(sample).all() or
          any(not x.is_integer() or not 0 <= x <= 65535 for x in (hi, lo, a, b, c, d))):
        raise ValueError('Invalid Parallax motion sample')
      # The stock camera graph already receives driverMonitoringState.isRHD
      # as the two traffic-convention floats. Reuse the exact same frame.
      side = traffic.reshape(-1).tolist()
      if side not in ([1., 0.], [0., 1.]):
        raise ValueError('Invalid traffic convention')
      self._select_runner(v4)
      self.runner.context.rhd = bool(side[1])
      frame = int(hi) << 16 | int(lo)
      eof = int(a) << 48 | int(b) << 32 | int(c) << 16 | int(d)
      strips, audio = (None, None) if v4 else sensors(sample)
      if strips is not None:
        self.runner.prepare_side(frame, strips)
      pred = self.runner.step_output(frame, eof, speed, curvature, bool(int(blinkers) & 1), bool(int(blinkers) & 2), row,
                                     audio=audio, history_only=mode == 0)
      if mode in (1, 2) and pred is not None:
        result[PREFIX:] = wire_mode, pred.acceleration, pred.curvature if mode == 2 else 0., pred.should_stop
    except Exception:
      self.reset()
      result[PREFIX:] = 0.
      if time.monotonic() >= self.next_log:
        logging.getLogger(__name__).exception('Discarding Parallax frame')
        self.next_log = time.monotonic() + 10
    return result
