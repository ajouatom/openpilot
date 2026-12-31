import math
import pytest

from .candidate import Replay, bounded_extra, second


def sample(i, primary=1, y=0.0, speed=5.0):
  return {
    "mt": i * 0.05,
    "v": 12.0,
    "ax": 0.0,
    "blink": 1,
    "steer": 4.0,
    "w": 0.02,
    "valid": True,
    "skew": 0.005,
    "vis": (60.0, 0.0, speed, 0.8, 1.0),
    "active": True,
    "gas": False,
    "brake": False,
    "one": {"status": True, "radarTrackId": primary, "dRel": 60.0 if primary == 2 else 30.0},
    "two": None,
    "obs": {1: (30.0 - 0.35 * i, y, speed, y, 0.0, 0.0)},
  }


class TestSupplement:
  def test_bridge_preserves_primary(self):
    m = Replay()
    for i in range(6):
      assert m.step(sample(i)) == []
    f = sample(6, 2)
    hits = m.step(f)
    assert hits == [("bridge", 1)]
    assert second(f, hits)["radarTrackId"] == 1
    assert f["one"]["radarTrackId"] == 2
    for k, v in [("two", f["one"]), ("active", False), ("valid", False), ("gas", True), ("brake", True)]:
      assert second({**f, k: v}, hits, True) is None
    for i in range(7, 16):
      hits = m.step(sample(i, 2))
    assert not hits

  def test_reentry_and_cancellation(self):
    for cancel in (True, False):
      m = Replay()
      for i in range(6):
        m.step(sample(i, y=2.0))
      for i in range(6, 10):
        m.step({**sample(i, 2, 2.0), "w": 0.0})
      for i in range(10, 13):
        assert m.step(sample(i, 2, 2.0)) == []
      f = sample(13, 2, 2.0)
      if cancel:
        f["blink"] = 0
      assert m.step(f) == [] if cancel else [("return", 1)]

  def test_gaps_invalidate_history(self):
    for field, value in [("skew", 0.3), ("skew", math.nan), ("valid", False), ("obs", {}), ("mt", 4.0)]:
      m = Replay()
      for i in range(5):
        m.step(sample(i))
      m.step({**sample(5), field: value})
      assert m.step(sample(6, 2)) == []

  def test_stationary_is_not_a_supplement(self):
    m = Replay()
    for i in range(20):
      assert not m.step(sample(i, 1 if i < 6 else 2, speed=0.0))

  def test_limit_is_one_sided(self):
    assert bounded_extra(0.0, -0.6, 0.05) == pytest.approx(-0.075)
    assert bounded_extra(-0.075, -0.6, 0.1) == pytest.approx(-0.15)
    assert bounded_extra(-0.075, -0.6, 0.02) == pytest.approx(-0.105)
    assert bounded_extra(-0.075, -0.01, 0.05) == -0.01
    assert bounded_extra(-0.075, 0.1, 0.05) == 0.0
    for dt in [0.0, -0.01, 0.2, math.nan]:
      assert bounded_extra(-0.1, -0.5, dt) == 0.0
    assert bounded_extra(-0.1, math.nan, 0.05) == 0.0
