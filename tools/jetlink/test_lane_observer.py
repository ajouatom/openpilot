import base64
import json
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))
import hud_protocol
import lane_observer as observer
from lane_snapshot import RoadPair, pack


def model():
  def line(y):
    return NS(x=[i * i * 0.1875 for i in range(33)], y=[y] * 33, z=[1.2] * 33)

  return NS(
    frameId=42,
    timestampEof=10**9,
    laneLines=[line(y) for y in (-5, -1.7, 1.7, 5.1)],
    laneLineProbs=[0.2, 0.9, 0.9, 0.2],
    roadEdges=[line(-6), line(5.5)],
  )


def test_late_geometry():
  data = []
  pair = RoadPair(
    NS(sub_sock=lambda *args, **kwargs: None, recv_one_or_none=lambda sock: data.pop(0) if data else None)
  )
  cam = dict(frame=42, capture_time=1.0)
  assert pair.update(cam, 1.04) == []
  m = model()
  m.timestampEof += 5000000
  data.extend([NS(valid=False, modelV2=model()), NS(valid=True, modelV2=m)])
  assert pair.update(None, 1.08) == []
  data.append(NS(valid=True, modelV2=model()))
  assert pair.update(None, 1.13) == [pack(model())]
  assert pair.update(cam, 1.26) == []
  m.roadEdges[1].x[5] += 1
  assert pack(m) is None


def test_optional_dropped_first():
  base = dict(cameras=dict(road='x' * 98000), events=dict(navRoute='route'))
  assert json.loads(hud_protocol.encode_snapshot(dict(base, lane_shadow=[pack(model())]))) == base


def test_default_disabled(monkeypatch):
  monkeypatch.setattr(observer, 'read_snapshot', lambda: (1, dict(cameras={})))
  monkeypatch.setattr(observer.subprocess, 'Popen', lambda *a, **kw: pytest.fail('unexpected worker'))
  assert observer.start_observer() is None


def test_preview_cached_once():
  cv2 = pytest.importorskip('cv2')
  jpeg = base64.b64encode(cv2.imencode('.jpg', np.zeros((240, 384), np.uint8))[1]).decode()
  cam = dict(source_width=1344, source_height=760, width=384, height=240, frame=42, capture_time=1.0, jpeg=jpeg)
  cal = [0.0, 0.0, 0.0]
  pair = dict(sent=1.14, lane_shadow=[pack(model())])
  for offset, age in [(0, 1.14), (0.003, 1.14), (0, 1.26)]:
    w = observer.Observer()
    assert w.read(dict(sent=1.04, cameras=dict(road=dict(cam, capture_time=1 + offset))), cal) is None
    result = w.read(dict(pair, sent=age), cal)
    if offset or age > 1.25:
      assert result is None
    else:
      assert result[0] == 42 and result[2][-1] == 0
      assert w.read(pair, cal) is None
  with pytest.raises(ValueError):
    observer.unpack(pack(model()), [0, np.nan, 0])


def test_gap_and_marking_veto():
  pytest.importorskip('cv2')
  from lane_marks import Window

  w = Window()
  r = observer.unpack(pack(model()), [0, 0, 0])
  dash = [True, 25, 2, 0.35, 0, False, 0, 0]

  def sample(i, v):
    r[:2] = [2 * i, 1 + 0.1 * i]
    return w.add(r, v)[-1]

  assert [sample(i, dash) for i in range(6)] == [0, 0, 0, 0, 0, 1]
  assert sample(9, dash) == 0
  assert sample(10, [True, 110, 2, 0.65, 0, False, 0, 0]) == 0
  assert sample(11, [True, 30, 3, 0.45, 0, False, 5, 0]) == 0
  assert sample(12, dash) == 0
