import numpy as np
import pytest
from jetlink import view_wire as vw


def test_round_trip():
  samples = [np.arange(np.prod(shape), dtype='u1').reshape(shape) for shape in vw.SHAPES]
  for flags in (0, 1, 3, 4, 5, 7):
    src = [im if flags & 1 << i else None for i, im in enumerate(samples)]
    packet = bytearray(vw.encode(123, *src))
    dst = vw.decode(123, packet)
    with pytest.raises(ValueError):
      vw.decode(124, packet)
    with pytest.raises(ValueError):
      vw.decode(123, packet[:-1])
    packet[-1] ^= 1
    with pytest.raises(ValueError):
      vw.decode(123, packet)
    for a, b in zip(src, dst):
      if a is None:
        assert b is None
      else:
        assert np.array_equal(a, b)
  with pytest.raises(ValueError):
    vw.encode(4, None, samples[1], None)
  with pytest.raises(ValueError):
    vw.encode(4, samples[0], samples[1], samples[1])


def test_dropped_and_reset():
  from concurrent.futures import Future
  from jetlink.views_host import ShadowViews
  test = ShadowViews.__new__(ShadowViews)
  test.policy = type("Dummy", (), {"reset": lambda self: None})()
  test.generation = 0
  test.reset()
  test.pending = [None, None]
  test.skipped = [0, 0]
  test.failed = [0, 0]
  answers = []
  for lag, reset, ok in [(1, False, True), (5, False, True), (6, False, False), (1, True, False)]:
    future = Future()
    test.pending[0] = test.generation, 1, future
    if reset:
      test.reset()
    future.set_result((np.ones(2), 1.2))
    answers.clear()
    test._step(0, 1+lag, None, lambda k,v: answers.append(k))
    assert bool(answers) == ok
  assert not any(test.images)
