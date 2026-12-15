"""Multi-model optional ONNX worker (`carrot_aux_v1`) for the Carrot Jetlink session.

Supports:
- Pre-installed `lane_strip_v4.onnx` (fast 2-thread CPU lane-marking worker, ~0.7 ms)
- Pre-installed or dynamically uploaded (`MSG_CHUNK 0x4012`) models up to 64 MB
  such as public Apache-2.0 `yolox_s.onnx` (640x640) or `yolox_tiny.onnx` (416x416)
  for `ccnc-visiond` surrounding-vehicle & vehicle-class detection.
- Separate low-priority (`nice +10`) fast & heavy CPU worker pools so lane inference
  never queues behind object detection, and Jetson's GPU stays 100% free for main
  TensorRT driving (~25 ms).
"""
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
import importlib.util
import json
import os
from pathlib import Path
import struct
import threading
import time

CAPABILITY = "carrot_aux_v1"
CAPABILITY_V2 = "carrot_aux_v2"
LOAD, STATE, CHUNK, REQUEST, RESPONSE = 0x4010, 0x4011, 0x4012, 0x4013, 0x4014
KINDS = (LOAD, REQUEST, CHUNK)

MODEL = Path(__file__).with_name("lane_strip_v4.onnx")
_DEFAULT_CACHE = Path("/opt/carrot-jetlink/cache/ccnc_models")
MODEL_DIR = Path(
  os.environ.get(
    "CCNC_AUX_MODEL_DIR",
    str(_DEFAULT_CACHE if _DEFAULT_CACHE.parent.is_dir() else Path.home() / "ccnc_models"),
  )
)
LENGTH = struct.Struct("<I")

MAX_MODEL_BYTES = 64 * 1024 * 1024
MAX_PAYLOAD_BYTES = 16 * 1024 * 1024
HEAVY_MODEL_THRESHOLD = 5 * 1024 * 1024
MAX_PENDING_FAST = 2
MAX_PENDING_HEAVY = 2
MAX_QUEUE_AGE_FAST_S = 0.15
MAX_QUEUE_AGE_HEAVY_S = 0.60


def usable():
  return (
    importlib.util.find_spec("onnxruntime") is not None
    and importlib.util.find_spec("numpy") is not None
  )


def encode(head, blob=b""):
  raw = json.dumps(head, separators=(",", ":"), allow_nan=False).encode()
  return LENGTH.pack(len(raw)) + raw + blob


def decode(payload):
  if not 4 <= len(payload) <= MAX_PAYLOAD_BYTES:
    raise ValueError("invalid auxiliary payload size")
  size, = LENGTH.unpack_from(payload)
  if not 0 < size <= 4096 or size > len(payload) - 4:
    raise ValueError("invalid auxiliary header")
  head = json.loads(bytes(payload[4:4 + size]))
  if not isinstance(head, dict):
    raise ValueError("invalid auxiliary object")
  return head, bytes(payload[4 + size:])


def _valid_sha(digest):
  return (
    isinstance(digest, str)
    and len(digest) == 64
    and all(c in "0123456789abcdef" for c in digest)
  )


def _file_sha256(path):
  h = sha256()
  with path.open("rb") as f:
    for chunk in iter(lambda: f.read(1 << 20), b""):
      h.update(chunk)
  return h.hexdigest()


class _LoadedModel:
  __slots__ = ("sha", "nbytes", "heavy", "session", "input_name", "input_shape", "input_elems", "output_names", "device")

  def __init__(self, sha, nbytes, heavy, session, device):
    self.sha = sha
    self.nbytes = nbytes
    self.heavy = heavy
    self.session = session
    self.device = device
    inp = session.get_inputs()[0]
    self.input_name = inp.name
    shape = []
    elems = 1
    for idx, d in enumerate(inp.shape):
      if idx == 0 and (d is None or isinstance(d, str)):
        d = 1
      if not isinstance(d, int) or d <= 0:
        raise ValueError(f"dynamic or invalid input dim: {inp.shape}")
      shape.append(d)
      elems *= d
    self.input_shape = tuple(shape)
    self.input_elems = elems
    self.output_names = {o.name for o in session.get_outputs()}


class _UploadBuffer:
  __slots__ = ("sha", "nbytes", "received", "part_path", "fp", "hasher")

  def __init__(self, sha, nbytes, part_path):
    self.sha = sha
    self.nbytes = nbytes
    self.received = 0
    self.part_path = part_path
    self.fp = part_path.open("wb")
    self.hasher = sha256()

  def close(self, unlink=False):
    try:
      self.fp.close()
    except OSError:
      pass
    if unlink:
      try:
        self.part_path.unlink(missing_ok=True)
      except OSError:
        pass


class LaneAux:
  def __init__(self, send):
    self.send = send
    self.enabled = usable()
    self._np = None
    self._lock = threading.Lock()
    self._models = {}       # sha -> _LoadedModel
    self._loading = set()   # sha currently loading
    self._uploads = {}      # sha -> _UploadBuffer
    self._disk_index = {}   # sha -> Path
    self._pending_fast = 0
    self._pending_heavy = 0
    self.fast_worker = ThreadPoolExecutor(
      1, thread_name_prefix="ccnc-aux-fast", initializer=self._low_priority
    )
    self.heavy_worker = ThreadPoolExecutor(
      1, thread_name_prefix="ccnc-aux-heavy", initializer=self._low_priority
    )
    self.closed = False
    if self.enabled:
      self._scan_disk_models()

  @staticmethod
  def _low_priority():
    try:
      os.nice(10)
    except (AttributeError, OSError):
      pass

  def _scan_disk_models(self):
    candidates = []
    if MODEL.is_file():
      candidates.append(MODEL)
    try:
      MODEL_DIR.mkdir(parents=True, exist_ok=True)
      for p in MODEL_DIR.glob("*.onnx"):
        if p.is_file():
          candidates.append(p)
    except OSError:
      pass
    for p in candidates:
      try:
        sz = p.stat().st_size
        if 0 < sz <= MAX_MODEL_BYTES:
          self._disk_index[_file_sha256(p)] = p
      except OSError:
        continue

  def _find_on_disk(self, digest, nbytes):
    p = self._disk_index.get(digest)
    if p is not None and p.is_file():
      try:
        if p.stat().st_size == nbytes:
          return p
      except OSError:
        pass
    cached = MODEL_DIR / f"{digest}.onnx"
    if cached.is_file():
      try:
        if cached.stat().st_size == nbytes:
          self._disk_index[digest] = cached
          return cached
      except OSError:
        pass
    return None

  def close(self):
    with self._lock:
      self.closed = True
      uploads = list(self._uploads.values())
      self._uploads.clear()
    for up in uploads:
      up.close(unlink=True)
    self.fast_worker.shutdown(wait=False, cancel_futures=True)
    self.heavy_worker.shutdown(wait=False, cancel_futures=True)

  def reply(self, kind, seq, head, blob=b""):
    if not self.closed:
      self.send(kind, seq, (encode(head, blob),))

  def _load_from_path(self, seq, digest, nbytes, path):
    try:
      if self.closed:
        return
      import numpy as np
      import onnxruntime as ort

      data = path.read_bytes()
      if len(data) != nbytes or sha256(data).hexdigest() != digest:
        raise ValueError("model sha256/size mismatch")

      heavy = nbytes >= HEAVY_MODEL_THRESHOLD
      options = ort.SessionOptions()
      options.intra_op_num_threads = 4 if heavy else 2
      options.inter_op_num_threads = 1
      options.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL

      providers = ["CPUExecutionProvider"]
      device = "Jetson ORT CPU"
      if heavy and os.environ.get("CCNC_AUX_GPU", "0") == "1":
        avail = ort.get_available_providers()
        if "CUDAExecutionProvider" in avail:
          providers = [
            ("CUDAExecutionProvider", {"arena_extend_strategy": "kSameAsRequested"}),
            "CPUExecutionProvider",
          ]
          device = "Jetson ORT CUDA"

      session = ort.InferenceSession(data, options, providers=providers)
      loaded = _LoadedModel(digest, nbytes, heavy, session, device)
      with self._lock:
        self._np = np
        self._models[digest] = loaded
      head = {"sha256": digest, "state": "ready", "device": device}
    except Exception as exc:
      head = {"sha256": digest, "state": "failed", "detail": str(exc)[:160]}
    finally:
      with self._lock:
        self._loading.discard(digest)
    self.reply(STATE, seq, head)

  def _infer(self, seq, job, digest, heavy, names, data, input_dtype, outputs_dtype, queued_at):
    blob = b""
    try:
      if self.closed:
        return
      with self._lock:
        model = self._models.get(digest)
        np = self._np
      if model is None or np is None:
        head = {"id": job, "ok": False, "error": "unavailable"}
      else:
        max_age = MAX_QUEUE_AGE_HEAVY_S if heavy else MAX_QUEUE_AGE_FAST_S
        if time.monotonic() - queued_at > max_age:
          head = {"id": job, "ok": False, "error": "stale"}
        else:
          if not all(n in model.output_names for n in names):
            raise ValueError(f"unknown output requested: {names}")
          if input_dtype == "u8":
            if len(data) != model.input_elems:
              raise ValueError(f"u8 input size {len(data)} != {model.input_elems}")
            tensor = (np.frombuffer(data, dtype=np.uint8).astype("<f4") / 255.0).reshape(model.input_shape)
          else:
            expected_bytes = model.input_elems * 4
            if len(data) != expected_bytes:
              raise ValueError(f"f32 input size {len(data)} != {expected_bytes}")
            tensor = np.frombuffer(data, dtype="<f4").reshape(model.input_shape)
            if not np.isfinite(tensor).all():
              raise ValueError("non-finite input tensor")

          t0 = time.monotonic()
          result = model.session.run(names, {model.input_name: tensor})
          run_us = int((time.monotonic() - t0) * 1e6)

          use_f16 = outputs_dtype == "f16"
          out_dtype = "<f2" if use_f16 else "<f4"
          meta = []
          blobs = []
          for name, array in zip(names, result, strict=True):
            arr = np.asarray(array, dtype="<f4")
            if not np.isfinite(arr).all():
              raise ValueError(f"non-finite output {name}")
            meta.append({"name": name, "shape": list(arr.shape)})
            blobs.append(arr.astype(out_dtype, copy=False).tobytes())
          head = {
            "id": job,
            "ok": True,
            "outputs": meta,
            "device": model.device,
            "run_us": run_us,
          }
          if use_f16:
            head["outputs_dtype"] = "f16"
          blob = b"".join(blobs)
    except Exception as exc:
      head = {"id": job, "ok": False, "error": "infer", "detail": str(exc)[:160]}
    finally:
      with self._lock:
        if heavy:
          self._pending_heavy = max(0, self._pending_heavy - 1)
        else:
          self._pending_fast = max(0, self._pending_fast - 1)
    self.reply(RESPONSE, seq, head, blob)

  def _handle_load(self, seq, head, data):
    digest = head.get("sha256")
    nbytes = head.get("nbytes")
    if (
      not self.enabled
      or not _valid_sha(digest)
      or type(nbytes) is not int
      or not (0 < nbytes <= MAX_MODEL_BYTES)
      or data
    ):
      self.reply(STATE, seq, {"sha256": digest, "state": "failed", "detail": "invalid model load request"})
      return

    with self._lock:
      if self.closed:
        return
      loaded = self._models.get(digest)
      if loaded is not None:
        self.reply(STATE, seq, {"sha256": digest, "state": "ready", "device": loaded.device})
        return
      if digest in self._loading:
        self.reply(STATE, seq, {"sha256": digest, "state": "loading"})
        return

    disk_path = self._find_on_disk(digest, nbytes)
    if disk_path is not None:
      with self._lock:
        if self.closed:
          return
        self._loading.add(digest)
      worker = self.heavy_worker if nbytes >= HEAVY_MODEL_THRESHOLD else self.fast_worker
      worker.submit(self._load_from_path, seq, digest, nbytes, disk_path)
      return

    # Not on disk yet: request upload chunks from Comma 4
    try:
      MODEL_DIR.mkdir(parents=True, exist_ok=True)
      part = MODEL_DIR / f"{digest}.onnx.part"
      with self._lock:
        old = self._uploads.pop(digest, None)
        if old is not None:
          old.close(unlink=True)
        self._uploads[digest] = _UploadBuffer(digest, nbytes, part)
      self.reply(STATE, seq, {"sha256": digest, "state": "need_upload"})
    except OSError as exc:
      self.reply(STATE, seq, {"sha256": digest, "state": "failed", "detail": str(exc)[:160]})

  def _handle_chunk(self, seq, head, data):
    digest = head.get("sha256")
    offset = head.get("offset")
    if not self.enabled or not _valid_sha(digest) or type(offset) is not int or not data:
      return
    ready_path = None
    nbytes = 0
    with self._lock:
      up = self._uploads.get(digest)
      if up is None:
        return
      if offset != up.received or up.received + len(data) > up.nbytes:
        self._uploads.pop(digest, None)
        up.close(unlink=True)
        self.reply(STATE, seq, {"sha256": digest, "state": "failed", "detail": "chunk offset mismatch"})
        return
      try:
        up.fp.write(data)
        up.hasher.update(data)
        up.received += len(data)
      except OSError as exc:
        self._uploads.pop(digest, None)
        up.close(unlink=True)
        self.reply(STATE, seq, {"sha256": digest, "state": "failed", "detail": str(exc)[:160]})
        return
      if up.received == up.nbytes:
        self._uploads.pop(digest, None)
        got_sha = up.hasher.hexdigest()
        part_path = up.part_path
        nbytes = up.nbytes
        up.close(unlink=False)
        if got_sha != digest:
          try:
            part_path.unlink(missing_ok=True)
          except OSError:
            pass
          self.reply(STATE, seq, {"sha256": digest, "state": "failed", "detail": "uploaded sha256 mismatch"})
          return
        final_path = MODEL_DIR / f"{digest}.onnx"
        try:
          part_path.replace(final_path)
        except OSError as exc:
          self.reply(STATE, seq, {"sha256": digest, "state": "failed", "detail": str(exc)[:160]})
          return
        self._disk_index[digest] = final_path
        self._loading.add(digest)
        ready_path = final_path

    if ready_path is not None:
      worker = self.heavy_worker if nbytes >= HEAVY_MODEL_THRESHOLD else self.fast_worker
      worker.submit(self._load_from_path, seq, digest, nbytes, ready_path)

  def _handle_request(self, seq, head, data):
    job = head.get("id")
    digest = head.get("sha256")
    names = head.get("outputs")
    input_dtype = head.get("input", "f32")
    outputs_dtype = head.get("outputs_dtype", "f32")
    if type(job) is not int:
      return
    if (
      not self.enabled
      or not _valid_sha(digest)
      or not isinstance(names, list)
      or not names
      or not all(isinstance(n, str) for n in names)
    ):
      self.reply(RESPONSE, seq, {"id": job, "ok": False, "error": "unavailable"})
      return

    rejected = False
    with self._lock:
      if self.closed:
        return
      model = self._models.get(digest)
      if model is None:
        rejected = True
      elif model.heavy:
        if self._pending_heavy >= MAX_PENDING_HEAVY:
          rejected = True
        else:
          self._pending_heavy += 1
          self.heavy_worker.submit(self._infer, seq, job, digest, True, list(names), data, input_dtype, outputs_dtype, time.monotonic())
      else:
        if self._pending_fast >= MAX_PENDING_FAST:
          rejected = True
        else:
          self._pending_fast += 1
          self.fast_worker.submit(self._infer, seq, job, digest, False, list(names), data, input_dtype, outputs_dtype, time.monotonic())
    if rejected:
      self.reply(RESPONSE, seq, {"id": job, "ok": False, "error": "unavailable"})

  def handle(self, message):
    try:
      head, data = decode(message.payload)
    except (ValueError, UnicodeError, TypeError):
      return
    seq = message.seq
    if message.msg_type == LOAD:
      self._handle_load(seq, head, data)
    elif message.msg_type == CHUNK:
      self._handle_chunk(seq, head, data)
    elif message.msg_type == REQUEST:
      self._handle_request(seq, head, data)
