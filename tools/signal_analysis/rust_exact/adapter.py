"""OpenCV adapter. Rust owns recognition. Supply the same cv2 primitive kernels as the reference."""
import ctypes as ct
import json
import math
import weakref
import cv2
import numpy as np

_PTR = ct.c_void_p
_CV = ct.CFUNCTYPE(ct.c_int, ct.c_int, ct.POINTER(ct.c_int32), _PTR, _PTR, _PTR, _PTR)


def _view(addr, w, h, depth=1):
  return np.frombuffer((ct.c_ubyte * (w*h*depth)).from_address(addr), np.uint8).reshape(h, w, depth) if depth > 1 else (
    np.frombuffer((ct.c_ubyte * (w*h)).from_address(addr), np.uint8).reshape(h, w))


def _crop(addr, stride, x, y, w, h):
  return _view(addr, stride, y+h)[y:, x:x+w]


def _copy(dst, a):
  assert a.flags.c_contiguous
  ct.memmove(dst, a.ctypes.data, a.nbytes)


def _kernel(op, p, a, b, out, aux):
  if op == 0:
    _copy(out, cv2.cvtColor(_view(a, *p[:2], 3), cv2.COLOR_RGB2GRAY))
  elif op == 1:
    image = _crop(a, *p[:5])
    _copy(out, cv2.morphologyEx(image, cv2.MORPH_TOPHAT if p[5] else cv2.MORPH_CLOSE, np.ones((p[7], p[6]), np.uint8)))
  elif op == 2:
    mask = cv2.compare(_view(a, *p[:2]), p[2], cv2.CMP_LT)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if 0 < len(contours) <= p[3]:
      _copy(out, np.array([(*cv2.boundingRect(c), cv2.contourArea(c)) for c in contours], np.float64))
    return len(contours)
  elif op == 3:
    depth = cv2.CV_16U if p[2] else cv2.CV_32S
    n, ids, stats, centers = cv2.connectedComponentsWithStats(_view(a, *p[:2]), connectivity=8, ltype=depth)
    if 0 < n-1 <= p[4]:
      _copy(out, np.column_stack((stats[1:], centers[1:])))
      if p[3]:
        _copy(aux, ids.astype(np.int32, copy=False))
    return n-1
  elif op == 4:
    mask = np.pad((_crop(a, *p[:5]) > p[5]).astype(np.uint8), 1)
    _, radius, _, location = cv2.minMaxLoc(cv2.distanceTransform(mask, cv2.DIST_L2, 5))
    _copy(out, np.array([radius, *location], np.float64))
  elif op == 5:
    search, template = _crop(a, *p[:5]), _crop(b, p[0], *p[5:9])
    mask = None
    x, y, w, h = p[9:13]
    if w:
      mask = np.ones(template.shape, np.uint8)
      mask[y:y+h, x:x+w] = 0
    _copy(out, cv2.matchTemplate(search, template, cv2.TM_CCOEFF_NORMED, mask=mask))
  else:
    raise ValueError(op)
  return 0


class RustTracker:
  """Single-owner tracker. Create a new instance for a new stream."""
  def __init__(self, path, *, daytime_cores=False, robust_tracking=False, conservative_green=False, verified_lamps=False,
               recover_red=False, faster_green=False, dim_green=False):
    lib = self.lib = ct.CDLL(str(path))
    lib.tracker_new.argtypes = [ct.c_uint32]
    lib.tracker_new.restype = _PTR
    lib.tracker_free.argtypes = [_PTR]
    lib.tracker_free.restype = None
    lib.tracker_process.argtypes = [_PTR, _CV, _PTR, ct.c_size_t, ct.c_int, ct.c_int, ct.c_double, ct.c_int]
    lib.tracker_process.restype = ct.c_char_p
    self._kernel = _CV(self._call)
    self.handle = lib.tracker_new(daytime_cores | robust_tracking << 1 | conservative_green << 2 | verified_lamps << 3 |
                                  recover_red << 4 | faster_green << 5 | dim_green << 6)
    self._free = weakref.finalize(self, lib.tracker_free, self.handle)

  def _call(self, *args):
    try:
      return _kernel(*args)
    except BaseException as exc:
      self.error = exc
      return -1

  def process(self, rgb, timestamp, *, allow_green=True, stopped=False):
    if not self.handle or not math.isfinite(timestamp) or rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[-1] != 3:
      raise ValueError("Expected an open tracker, a finite timestamp and RGB8 pixels")
    rgb = np.ascontiguousarray(rgb)
    self.error = None
    result = self.lib.tracker_process(self.handle, self._kernel, rgb.ctypes.data, rgb.nbytes, rgb.shape[1], rgb.shape[0],
                                      timestamp, int(bool(allow_green)) | (int(bool(stopped)) << 1))
    if not result:
      raise ValueError("Failed to process frame") from self.error
    return json.loads(result)

  def close(self):
    if self.handle:
      self._free()
      self.handle = None
    self._kernel = None

  def __enter__(self):
    return self

  def __exit__(self, *args):
    self.close()
