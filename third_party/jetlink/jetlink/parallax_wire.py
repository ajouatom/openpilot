"""Jetlink v2 payload for the pinned stateful Big + Parallax graph."""
import hashlib
import logging
import struct
import time
import zlib

import numpy as np

from jetlink.output_projection import canonical

# The ONNX and the reply shape are shared with older policies. Require a matching HELLO.
STANDARD_CAPABILITY = 'carrot_parallax_v447_ready1'
NOO_CAPABILITY = 'carrot_springbock_noo_v8_px447_ready1'
WEIGHTS_SHA = 'f311456312413088fd510b1114c78d3d9fee3af8d1f137e558ce619da08658f5'
MODEL_SHA = '74830595ed4276e9b897b3a38bb214f93fa58e684e1d1ccd3ee47241813e8be9'
SPEC_SHA = '50f643820370cb61799f1c871b71ee3753ba517cc5e00a5813b1065a84cd2900'


def _v8_selected():
  from pathlib import Path
  if Path('/TICI').is_file():
    from openpilot.common.big_model_catalog import effective_id, parallax_profile
    return effective_id() == 'springbock-noo-v8' and parallax_profile() is not None
  # Only the signed NOO bundle contains these two immutable engine files.
  return all(Path(__file__).with_name(name).is_file() for name in ('turn.plan', 'curb.plan'))


V8 = _v8_selected()
CAPABILITY = NOO_CAPABILITY if V8 else STANDARD_CAPABILITY
READY_OBSERVATION = 6
HEADER = 10
# Two uint8 luma pixels per finite float32 (every uint16 is exact).
SIDE = slice(HEADER + 1, HEADER + 1 + 80 * 80)
MEL = slice(SIDE.stop, SIDE.stop + 16 * 128)
MASK = slice(MEL.stop, MEL.stop + 16)
MOTION = MASK.stop
# Base Parallax motion remains independent of NOO and may be completely absent.
SPEED = MOTION
ROUTE = slice(SPEED + 1, SPEED + 5)
COMMAND = slice(ROUTE.stop, ROUTE.stop + 47)
PIXELS = slice(COMMAND.stop, COMMAND.stop + 32768)
WIRE = PIXELS.stop if V8 else MOTION
PREFIX = 2066
ACTION_END = PREFIX + 4
SCENE_FIELDS = (('x', 5), ('lane_y', 20), ('lane_std', 20), ('lane_prob', 4), ('edge_y', 10), ('edge_std', 10),
                ('lead_prob', 3), ('lead', 72))
SCENE_SIZE = sum(n for _, n in SCENE_FIELDS)
REPLY = ACTION_END + SCENE_SIZE


def compact_noo(packed, spec):
  # Keep a finite float32 IPC buffer. Only the USB payload uses byte pixels.
  offset = spec.packed_nbytes + PIXELS.start * 4
  image = np.frombuffer(packed, '<f4', 32768, offset)
  route = np.frombuffer(packed, '<f4', 4, spec.packed_nbytes + ROUTE.start * 4)
  if not route.any():
    if image.any():
      raise ValueError('NOO pixels without route')
    return (packed[:offset],)
  if not np.isfinite(image).all() or image.min() < 0 or image.max() > 65535 or not np.array_equal(image, np.floor(image)):
    raise ValueError('Invalid NOO pixel pair')
  return packed[:offset], memoryview(image.astype('<u2')).cast('B')


def expand_noo(packed, spec, *, cached=None):
  offset = spec.packed_nbytes + PIXELS.start * 4
  if len(packed) not in (offset, offset + 65536) or (cached is not None and len(packed) != offset):
    raise ValueError('Invalid NOO request length')
  route = np.frombuffer(packed, '<f4', 4, spec.packed_nbytes + ROUTE.start * 4)
  pixels = packed[offset:] if cached is None else cached
  if bool(route.any()) != bool(len(pixels)):
    raise ValueError('NOO map and route disagree')
  result = np.zeros(spec.packed_nelem + PIXELS.stop, '<f4')
  result.view('u1')[:offset] = np.frombuffer(packed, 'u1', offset)
  if len(pixels):
    result[-32768:] = np.frombuffer(pixels, '<u2', 32768)
  return memoryview(result).cast('B')


# Negotiated separately from the v8 model contract. Full updates and clears
# retain the original format. Only a reference changes the inference payload.
MAP_CAPABILITY = 'carrot_noo_v8_map_ref_v1'
MAP_REF_FLAG = 1 << 8
_MAP_REF = struct.Struct('<II')  # frame of the full update, CRC32 of its pixels


class NooMaps:
  """One session-local snapshot. References never extend its lifetime."""
  def __init__(self, clock=time.monotonic):
    self.clock = clock
    self.clear()

  def clear(self):
    self.pixels = self.previous = None

  def _current(self, prefix, spec, frame, reset, lifetime):
    start = spec.packed_nbytes + ROUTE.start * 4
    route = bytes(prefix[start:start + 16])
    now = self.clock()
    if (reset or self.pixels is None or frame != (self.previous + 1) & 0xffffffff or
        route != self.route or not 0 <= now - self.started < lifetime):
      self.clear()
    self.previous = frame
    self.route = route
    return now

  def _remember(self, frame, now, pixels):
    self.pixels = pixels
    self.started = now
    self.token = _MAP_REF.pack(frame, zlib.crc32(pixels))

  def encode(self, parts, spec, frame, reset):
    if len(parts) == 1:  # no fresh route from modeld
      self.clear()
      return parts, 0
    prefix, image = parts
    # Refresh early to leave transport margin within the receiver's 500 ms cap.
    now = self._current(prefix, spec, frame, reset, .35)
    pixels = bytes(image)
    if self.pixels == pixels:
      return (prefix, self.token), MAP_REF_FLAG
    self._remember(frame, now, pixels)
    return (prefix, pixels), 0

  def decode(self, packed, spec, frame, reset, reference):
    offset = spec.packed_nbytes + PIXELS.start * 4
    now = self._current(packed, spec, frame, reset, .5)
    if reference:
      if self.pixels is None or len(packed) != offset + _MAP_REF.size or packed[offset:] != self.token:
        self.clear()
        raise ValueError('Invalid or expired NOO map reference')
      # Restore only the map. The route, navigation vector and motion are current.
      return expand_noo(packed[:offset], spec, cached=self.pixels)
    result = expand_noo(packed, spec)
    if len(packed) == offset:
      self.clear()
    else:
      # The transport can reuse its receive buffer as soon as inference ends.
      self._remember(frame, now, bytes(packed[offset:]))
    return result


def validate(spec):
  if spec.sha256 != MODEL_SHA or hashlib.sha256(canonical(spec.to_dict()).encode()).hexdigest() != SPEC_SHA:
    raise ValueError('Parallax requires the pinned graph and tensor contract')


def motion(mode, speed, curvature, left, right, frame_id, eof, *, left_blindspot=False, right_blindspot=False):
  # Every uint16 limb is exactly representable in the shared float32 buffer.
  if not 0 <= frame_id < 2**32 or not 0 <= eof < 2**64:
    raise ValueError('Invalid camera counter')
  sample = np.zeros(MOTION, np.float32)
  signals = int(left) + 2 * int(right) + 4 * int(left_blindspot) + 8 * int(right_blindspot)
  sample[:HEADER] = (mode, speed, curvature, signals, frame_id >> 16, frame_id & 65535,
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
    from openpilot.selfdrive.modeld.parallax.rev425.context.v4 import V4Context
    from openpilot.selfdrive.modeld.parallax.rev425.heads.v4 import V4Head, WEIGHTS
    if hashlib.sha256(WEIGHTS.read_bytes()).hexdigest() != WEIGHTS_SHA:
      raise ValueError('Parallax V4.4.7 weights do not match the USB policy')
    self.runner = ParallaxRunner(context=V4Context(max_bridge=1), heads=V4Head())
    self.next_log = 0.

  def reset(self):
    self.runner.reset()

  def _discard(self):
    self.reset()
    if time.monotonic() >= self.next_log:
      logging.getLogger(__name__).exception('Discarding Parallax frame')
      self.next_log = time.monotonic() + 10

  def prepare(self, sample, traffic):
    """Validate this frame and encode its side view without reading stock outputs."""
    if sample.shape == (MOTION,) and not sample.any():
      if self.runner.context.last_frame_id is not None:
        self.reset()
      return None
    try:
      if sample.shape != (MOTION,):
        raise ValueError('Invalid Parallax packet size')
      mode, speed, curvature, signals, hi, lo, a, b, c, d = sample[:HEADER].tolist()
      if (mode not in (0, 1, 2, READY_OBSERVATION) or signals not in range(16) or not np.isfinite(sample).all() or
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
      strips, audio = sensors(sample)
      if strips is not None:
        self.runner.prepare_side(frame, strips)
      # V4.4.7 forecasts from the preceding real frame. Finish this frame only
      # after Springbock has returned its validated, unmodified camera row.
      # NOO route data is not a Navigation Alpha feature. Use the official no-map path.
      self.runner.nav = None
      self.runner.set_blindspot(int(signals) & 4, int(signals) & 8)
      pred = self.runner.begin(frame, eof, speed, curvature, bool(int(signals) & 1), bool(int(signals) & 2),
                               audio=audio, history_only=mode == 0)
      return mode, pred
    except Exception:
      self._discard()
      return None

  def reply(self, row, sample, traffic):
    return self.reply_prepared(row, self.prepare(sample, traffic))

  def reply_prepared(self, row, prepared):
    # The caller validates the entire row and updates recurrent state before projection.
    result = np.zeros(REPLY, np.float32)
    result[:PREFIX] = row[:PREFIX]
    if prepared is None:
      return result
    try:
      mode, pred = prepared
      self.runner.finish(row)
      if mode == READY_OBSERVATION:
        # A tagged observation has no action or scene. Only a preceding, continuous
        # frame is usable. Do not resend a forecast after a gap or an exception.
        if pred is not None and pred.plan is not None:
          t, v = pred.plan[:, 0], pred.plan[:, 3]
          if (len(t) >= 2 and np.isfinite(t).all() and np.isfinite(v).all() and t[0] <= 3 and t[-1] >= 5 and
              np.all(np.diff(t) > 0) and -3.5 <= pred.acceleration <= 2.):
            result[PREFIX] = READY_OBSERVATION
            fid, stamp = int(pred.source_frame), int(pred.source_timestamp_ns)
            result[ACTION_END:ACTION_END+9] = (pred.acceleration, *np.interp((3., 5.), t, v),
                                              fid >> 16, fid & 65535, *((stamp >> s) & 65535 for s in (48, 32, 16, 0)))
        return result
      if mode in (1, 2) and pred is not None:
        result[PREFIX:ACTION_END] = mode, pred.acceleration, pred.curvature if mode == 2 else 0., pred.should_stop
        if pred.scene is not None:
          at = ACTION_END
          for key, count in SCENE_FIELDS:
            result[at:at+count] = pred.scene[key].reshape(count)
            at += count
    except Exception:
      self._discard()
      result[PREFIX:] = 0.
    return result
