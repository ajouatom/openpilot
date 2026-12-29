from pathlib import Path
import sys
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'third_party/jetlink'))
from jetlink import park_client as pc


def test_phase_guard_requires_two_contiguous_intervals_and_measured_load():
  assert pc.optional_view_busy(200000000, 150000000, (100000000, 39500))
  assert not pc.optional_view_busy(200000000, 150000000, (100000000, 39499))
  assert not pc.optional_view_busy(200000000, 100000000, (50000000, 40000))
  assert not pc.optional_view_busy(200000000, 150000000, (50000000, 40000))
  assert not pc.optional_view_busy(200000000, 150000000, (0, 0))


def test_shed_only_optional_view_and_resume_after_busy_pair(monkeypatch):
  feed = object.__new__(pc.ParkFeed)
  def empty(_):
    raise BlockingIOError

  feed.sock = object()
  feed.pipe = SimpleNamespace(recv=empty, send=lambda _: None)
  feed.previous, feed.last, feed.parked = 150000000, 0, False
  feed.prior_view = (100000000, 40000)
  feed.last_view = feed.rtt = (150000000, 35000)
  client = SimpleNamespace(last_request_bytes=492920, last_timings=(1, 2, 3))
  monkeypatch.setattr(pc.time, 'monotonic_ns', lambda: feed.sof + 39000000)
  for frame, should_send in enumerate((False, True, True)):
    previous = feed.previous
    feed.sof = previous + 50000000
    feed.pending = {previous: pc.META.pack(previous, previous + 10000000) + bytes(pc.vw.MAX_PACKET)}
    packet = feed.take(False)
    assert packet[:pc.STAMP.size] == pc.STAMP.pack(b'DV25', feed.sof)
    assert (len(packet) > pc.STAMP.size) == should_send
    assert (feed.report is not None) == should_send
    assert not feed.pending
    feed.record(0, .004, .035, client)
  assert not pc.research_budget_ok(300000000, 200000000, 10000000, 35000)
