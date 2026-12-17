"""Jetlink auxiliary inference for the bundled StripNet lane model only."""
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
from importlib.util import find_spec
import json
import os
from pathlib import Path
import struct
import threading
import time

LOAD, STATE, REQUEST, RESPONSE = 0x4010, 0x4011, 0x4013, 0x4014
MODEL = Path(__file__).resolve().parents[2] / 'openpilot/selfdrive/carrot/xiaoge/assets/lane_strip_v4.onnx'
INPUT_SHAPE = (1, 3, 128, 128)
LENGTH = struct.Struct('<I')


def encode(head, blob=b''):
  data = json.dumps(head, separators=(',', ':'), allow_nan=False).encode()
  return LENGTH.pack(len(data)) + data + blob


def decode(payload):
  if not 4 <= len(payload) <= 4 + 4096 + 3 * 128 * 128 * 4:
    raise ValueError('invalid auxiliary payload size')
  size, = LENGTH.unpack_from(payload)
  if not 0 < size <= min(4096, len(payload) - 4):
    raise ValueError('invalid auxiliary header size')
  head = json.loads(bytes(payload[4:4 + size]))
  if not isinstance(head, dict):
    raise ValueError('invalid auxiliary header')
  return head, bytes(payload[4 + size:])


def _low_priority():
  try:
    os.nice(10)
  except (AttributeError, OSError):
    pass


class LaneAux:
  """One low-priority CPU worker. No model paths or executable graphs from the wire."""
  def __init__(self, send):
    self.send = send
    self.worker = ThreadPoolExecutor(1, thread_name_prefix='ccnc-strip', initializer=_low_priority)
    self.pending = threading.BoundedSemaphore(2)
    self.closed = threading.Event()
    self.driving_idle = threading.Event()
    self.driving_idle.set()
    self.session = None
    self.digest = None

  @staticmethod
  def available():
    return MODEL.is_file() and find_spec('onnxruntime') is not None and find_spec('numpy') is not None

  def close(self):
    self.closed.set()
    self.driving_idle.set()
    self.worker.shutdown(wait=False, cancel_futures=True)

  def handle(self, message):
    # Copy before queuing. The transport may reuse the receive buffer.
    try:
      head, blob = decode(message.payload)
    except (ValueError, RecursionError):
      return
    if self.closed.is_set() or not self.pending.acquire(blocking=False):
      return
    self.worker.submit(self._run, message.msg_type, message.seq, head, blob, time.monotonic())

  def _run(self, kind, seq, head, blob, queued):
    try:
      digest = head.get('sha256')
      if kind == LOAD:
        try:
          if self.session is None or digest != self.digest:
            self._load(digest, head.get('nbytes'))
          response = encode({'sha256': digest, 'state': 'ready', 'device': 'Jetson ORT CPU'})
        except Exception as exc:
          response = encode({'sha256': digest, 'state': 'failed', 'detail': str(exc)[:160]})
      elif kind == REQUEST and type(head.get('id')) is int:
        try:
          if self.session is None or digest != self.digest or time.monotonic() - queued > 0.15:
            raise ValueError('stale or unavailable lane model')
          response = self._infer(head, blob)
        except Exception as exc:
          response = encode({'id': head['id'], 'ok': False, 'error': 'unavailable', 'detail': str(exc)[:160]})
      else:
        return
      # The v2 host gives a pending primary frame priority on the shared transport.
      self.driving_idle.wait()
      if not self.closed.is_set():
        self.send(STATE if kind == LOAD else RESPONSE, seq, (response,))
    finally:
      self.pending.release()

  def _load(self, digest, size):
    model = MODEL.read_bytes()
    if len(model) != size or sha256(model).hexdigest() != digest:
      raise ValueError('unsupported auxiliary model')
    import onnxruntime as ort
    options = ort.SessionOptions()
    options.intra_op_num_threads = 2
    options.inter_op_num_threads = 1
    options.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
    options.add_session_config_entry('session.intra_op.allow_spinning', '0')
    self.session = ort.InferenceSession(model, options, providers=['CPUExecutionProvider'])
    self.digest = digest

  def _infer(self, head, blob):
    import numpy as np
    names = head.get('outputs')
    if names != ['type', 'color']:
      raise ValueError('unexpected StripNet outputs')
    if head.get('input') == 'u8':
      tensor = np.frombuffer(blob, dtype=np.uint8).astype('<f4') / 255.
    else:
      tensor = np.frombuffer(blob, dtype='<f4')
    tensor = tensor.reshape(INPUT_SHAPE)
    if not np.isfinite(tensor).all():
      raise ValueError('non-finite StripNet input')
    start = time.monotonic()
    result = self.session.run(names, {'strip_ycbcr': tensor})
    elapsed = int((time.monotonic() - start) * 1e6)
    half = head.get('outputs_dtype') == 'f16'
    arrays = [np.asarray(a, dtype='<f2' if half else '<f4') for a in result]
    if [a.shape for a in arrays] != [(1, 5), (1, 3)] or any(not np.isfinite(a).all() for a in arrays):
      raise ValueError('invalid StripNet outputs')
    return encode({'ok': True, 'id': head['id'], 'run_us': elapsed, 'device': 'Jetson ORT CPU',
                   'outputs_dtype': 'f16' if half else 'f32',
                   'outputs': [{'name': name, 'shape': arr.shape} for name, arr in zip(names, arrays, strict=True)]},
                  b''.join(a.tobytes() for a in arrays))
