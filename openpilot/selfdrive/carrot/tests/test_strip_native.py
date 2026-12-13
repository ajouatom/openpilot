# Optional Cython `_strip_native` (Qualified4 41040496e/0d5d88f8d, built by lane_type/SConscript on the device) must stay
# bit-identical to the numpy/OpenCV reference in strip_extractor.py. Skipped where the extension is not built (this PC).
import numpy as np
import pytest

native = pytest.importorskip("openpilot.selfdrive.carrot.lane_type._strip_native")


def test_column_map_matches_numpy_double_order():
  rng = np.random.default_rng(0)
  edge0, edge1 = rng.uniform(-500, 1500, 40), rng.uniform(-500, 1500, 40)
  t = (np.arange(128 * 4) + .5) / (128 * 4)
  mx, half = np.empty((40, t.size), np.float32), np.empty((40, t.size), np.float32)
  native.column_map(edge0, edge1, t, mx, half)
  ref = (edge0[:, None] + t[None, :] * (edge1 - edge0)[:, None]).astype(np.float32)
  assert np.array_equal(mx, ref)
  assert np.array_equal(half, ref * np.float32(.5))


def test_area4_interleave_is_truncated_mean_of_four():
  rng = np.random.default_rng(1)
  planes = [rng.integers(0, 256, (24, 64), dtype=np.uint8) for _ in range(3)]
  out = np.empty((24, 16, 3), np.uint8)
  native.area4_interleave(*planes, out)
  ref = np.stack([(p.reshape(24, 16, 4).astype(np.uint32).sum(-1) >> 2).astype(np.uint8) for p in planes], axis=-1)
  assert np.array_equal(out, ref)
  assert native.STRIDED_AREA4
