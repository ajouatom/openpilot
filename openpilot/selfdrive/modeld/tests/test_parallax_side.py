"""Side view (wide camera strips at the head's 8 history slots): the head against its PyTorch network, the per-frame token store,
the strip sampler and modeld's side path."""

import numpy as np

from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.selfdrive.modeld.parallax.heads.edge import LAYERS
from openpilot.selfdrive.modeld.parallax.heads.geometry import from_grid, make_cells
from openpilot.selfdrive.modeld.parallax.heads.head import Head
from openpilot.selfdrive.modeld.parallax.vision.side import FULL_RANGE, HALF_RANGE, SIZE, SideStrips
from openpilot.selfdrive.modeld.tests.test_parallax310_head import fixture

# armc.SideHistoryWide (W/park54/fov/fixed/armc.py) with the packaged weights, seed-4242 strips at every slot (side_refs.py)
SIDE_REFERENCE = [
  [-0.32444122433662415, -2.7008094787597656, -0.8885446190834045, -0.982865035533905, 0.07293007522821426, -2.1354613304138184],
  [-0.9405257701873779, -2.2059926986694336, -1.357006549835205, -0.5209400057792664, -2.414433479309082, -5.77468204498291],
  [-0.4175519645214081, 2.8917856216430664, 1.881614089012146, 0.06928101927042007, 0.17028500139713287, 3.2385940551757812],
]
# the same network with black strips at every slot (no wide camera)
BLACK_REFERENCE = [
  [-0.3202972412109375, -2.7235138416290283, -0.9001145958900452, -0.9888741374015808, 0.07537678629159927, -2.1523916721343994],
  [-0.9368695616722107, -2.1689298152923584, -1.3448593616485596, -0.5220453143119812, -2.4272375106811523, -5.789246559143066],
  [-0.41869527101516724, 2.908259630203247, 1.8896682262420654, 0.06862153112888336, 0.17015932500362396, 3.25335955619812],
]


def strips(seed=4242):
  return np.random.RandomState(seed).randint(0, 256, size=(8, 2, 2, 80, 80)).astype(np.uint8)


def args_for(case):
  base, raw, early, delta = fixture(case)
  cells = make_cells(early, np.stack([from_grid(g) for g in raw]), delta)
  return (*base[:-1], cells[0], base[-1]), delta


def test_side_forecast():
  head = Head()
  assert head.side is not None
  s = strips()
  for case in range(3):
    args, delta = args_for(case)
    tokens = [head.side.tokens(s[j]) for j in range(8)]
    actual = head.predict(*args, side_tokens=tokens, delta=delta)
    np.testing.assert_allclose(actual, SIDE_REFERENCE[case], atol=.0002, rtol=.0001)
    # no tokens at all and no token at any slot are both the black-strip network
    black = head.predict(*args, side_tokens=None, delta=delta)
    np.testing.assert_allclose(black, BLACK_REFERENCE[case], atol=.0002, rtol=.0001)
    np.testing.assert_array_equal(head.predict(*args, side_tokens=[None] * 8, delta=delta), black)
    # one slot without tokens reads black strips there only
    partial = list(tokens)
    partial[3] = None
    expected = list(tokens)
    expected[3] = head.side.tokens(np.zeros((2, 2, 80, 80), np.uint8))
    np.testing.assert_array_equal(head.predict(*args, side_tokens=partial, delta=delta), head.predict(*args, side_tokens=expected, delta=delta))


def test_strips():
  cam = DEVICE_CAMERAS[('mici', 'os04c10')].ecam
  side = SideStrips(cam.intrinsics)
  luma = np.full((cam.height, cam.width), 200, np.uint8)
  side.calibrate(np.array([0., -.025, .025]))
  out = side.extract(luma)
  assert out.shape == (2, SIZE, SIZE) and out.dtype == np.uint8
  # inside the sensor the flat image stays flat (in training's full-range luma); the outer edge of each strip leaves the sensor: black
  assert (out[1, :, :20] == FULL_RANGE[200]).all() and (out[:, :, -1] == 0).any()
  grid = side.grid.copy()
  side.calibrate(np.array([0., -.025, .025]))
  assert side.grid is not None and np.array_equal(grid, side.grid)
  side.calibrate(np.array([0., -.025, .035]))
  assert not np.array_equal(grid, side.grid)


def test_encoder_matches_plain_conv():
  # the matmul encoder against the direct sum over kernel taps
  enc = Head().side
  for pair in (strips()[0], np.zeros((2, 2, 80, 80), np.uint8), np.full((2, 2, 80, 80), 255, np.uint8)):
    x = pair.astype(float)
    x = (x - x.mean(axis=(-1, -2), keepdims=True)) / (x.std(axis=(-1, -2), keepdims=True, ddof=1) + 4.)
    x = np.stack([x[:, 0, :, ::-1], x[:, 1]]).transpose(0, 2, 3, 1)
    for i, (conv, (k, stride, pad)) in enumerate(zip(enc.convs, LAYERS, strict=True)):
      weight = conv.weight.reshape(k, k, x.shape[-1], -1)
      x = np.pad(x, ((0, 0), (pad, pad), (pad, pad), (0, 0)))
      out = conv.out_size
      x = conv.bias + sum(x[:, dy:dy + stride * out:stride, dx:dx + stride * out:stride] @ weight[dy, dx] for dy in range(k) for dx in range(k))
      if i < 3:
        x = x / (1. + np.exp(-x))
    np.testing.assert_allclose(enc.tokens(pair), x.reshape(50, -1) + enc.position, atol=1e-4)


def test_strips_match_direct_sampling():
  cam = DEVICE_CAMERAS[('mici', 'os04c10')].ecam
  side = SideStrips(cam.intrinsics)
  luma = np.random.default_rng(7).integers(0, 256, (cam.height, cam.width), dtype=np.uint8)
  half = HALF_RANGE[luma.reshape(cam.height // 2, 2, cam.width // 2, 2).astype(int).sum(axis=(1, 3))].astype(float)
  padded = np.pad(half, 400)  # 0 outside the image
  for rpy in ([0., 0., 0.], [.01, .06, -.05], [0., -.09, .08]):
    side.calibrate(np.array(rpy))
    x, y = side.grid[..., 0], side.grid[..., 1]
    x0, y0 = np.floor(x).astype(int), np.floor(y).astype(int)
    fx, fy = x - x0, y - y0
    x0, y0 = x0 + 400, y0 + 400
    expected = (padded[y0, x0] * (1 - fx) * (1 - fy) + padded[y0, x0 + 1] * fx * (1 - fy) +
                padded[y0 + 1, x0] * (1 - fx) * fy + padded[y0 + 1, x0 + 1] * fx * fy)
    np.testing.assert_array_equal(side.extract(luma), np.floor(expected + .5).reshape(2, SIZE, SIZE))


def test_half_range_map():
  # the halved pixel of a flat 2x2 block equals the full-range map of that value; a block inside the camera's limited range
  # (16 to 235, where the map does not clip) is within 1 level of map-then-mean
  rng = np.random.default_rng(1)
  assert all(HALF_RANGE[4 * v] == FULL_RANGE[v] for v in range(256))
  blocks = rng.integers(16, 236, (20000, 4))
  exact = np.floor(FULL_RANGE[blocks].mean(axis=1) + .5)
  assert np.abs(HALF_RANGE[blocks.sum(axis=1)] - exact).max() <= 1


def test_full_range_map():
  # PyAV 'gray' (training) on limited-range luma: (Y - 16) * 255 / 219, rounded and clipped
  assert FULL_RANGE[16] == 0 and FULL_RANGE[235] == 255 and FULL_RANGE[0] == 0 and FULL_RANGE[255] == 255 and FULL_RANGE[126] == 128


def test_side_history_bounded_and_never_uses_future_tokens():
  from openpilot.selfdrive.modeld.parallax.context.runtime import Context
  ctx = Context()
  early, recent, future = object(), object(), object()
  ctx.side_tokens.update({10: early, 12: recent, 19: future})
  assert ctx.slot_tokens(9) is None
  assert ctx.slot_tokens(11) is early
  assert ctx.slot_tokens(12) is recent
  assert ctx.slot_tokens(16) is recent
  assert ctx.slot_tokens(17) is None
  ctx.reset()
  assert ctx.slot_tokens(12) is None


def test_native_matches_numpy_across_calibrations_and_strides(tmp_path, monkeypatch):
  import shutil
  import subprocess
  import pytest
  from pathlib import Path
  from openpilot.selfdrive.modeld.parallax.vision import side as module

  native = module._sampler
  if native is None:
    if not shutil.which('cc'):
      pytest.skip('native compiler unavailable')
    path = tmp_path / 'strips.so'
    subprocess.run(['cc', '-O2', '-shared', '-fPIC', '-ffp-contract=off', '-fno-fast-math',
                    str(Path(module.__file__).with_name('strips.c')), '-o', str(path)], check=True)
    native = module._load_sampler(path)
  assert native is not None
  cam = DEVICE_CAMERAS[('mici', 'os04c10')].ecam
  side = SideStrips(cam.intrinsics)
  rng = np.random.default_rng(807)
  for width, height in ((cam.width, cam.height), (1928, 1208), (320, 240)):
    for rpy in ([0., 0., 0.], [.1, -.025, .025], [0., -.12, -.3]):
      side.calibrate(rpy)
      luma = rng.integers(256, size=(height, width+64), dtype=np.uint8)[:, :width]
      monkeypatch.setattr(module, '_sampler', None)
      expected = side.extract(luma)
      monkeypatch.setattr(module, '_sampler', native)
      np.testing.assert_array_equal(side.extract(luma), expected)
      np.testing.assert_array_equal(side.extract(luma.copy()), expected)
