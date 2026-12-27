from collections import deque
from types import SimpleNamespace as NS
import base64
import json
import os
from pathlib import Path
import struct
import time

import numpy as np
import pytest

from openpilot.selfdrive.modeld import steering_research as r
from tools.jetlink.study import score, worker, sender, device


def permission(yes=True, logging=True):
  return NS(get_bool=lambda k: {'CarrotResearchMode': yes, 'DisableLogging': not logging}[k])


def test_explicit_permission():
  from openpilot.selfdrive.carrot.server.services.params import filter_param_backup_values
  from openpilot.selfdrive.carrot.server.services.assistant_settings import DENIED_SETTINGS

  assert all(not r.opted_in(p) for p in (permission(False), permission(True, False), permission("1"), None))
  assert r.opted_in(permission())
  assert filter_param_backup_values({'CarrotResearchMode': True}) == {}
  assert 'CarrotResearchMode' in DENIED_SETTINGS
  catalog = json.loads((Path(__file__).parents[2] / 'carrot_settings.json').read_bytes())
  (item,) = [p for p in catalog['params'] if p['name'] == 'CarrotResearchMode']
  assert item['default'] == 0 and item['control'] == 'toggle'


def row(i, flags=0):
  return (
    i,
    10**10 + i * 50_000_000,
    10**10 + i * 50_000_000 + 50_000_000,
    4.0,
    0.03,
    0.01,
    0.02,
    flags,
    *([0.0, 0.0, 0.01] * 3),
  )


def predictions():
  return [0.0, 0.0, 0.01, 0.0, 0.02, 0.029, *([0.0, 0.0, 0.02] * 3), *([0.0, 0.0, 0.029] * 3), 0.0]


@pytest.mark.parametrize('fault', ['gap', 'active', 'time', 'speed', None])
def test_score(fault):
  c = score.Comparison()
  for i in range(70):
    x = list(row(i))
    if i == 6:
      if fault == 'gap':
        continue
      if fault == 'active':
        x[7] = 16
      if fault == 'time':
        x[2] += 100_000_000
      if fault == 'speed':
        x[3] = 0.0
    c.update(tuple(x), predictions() if i == 4 else None)
  for i, values in enumerate(c.stats):
    assert values == ([1, 20000, 10000, 1000, 0, 0, 0, 0, 1] if not fault and i % 4 == 1 else [0] * 9)


def test_device_filter():
  class Feed(dict):
    pass

  sm = Feed(
    modelV2=NS(nooReadout=NS(present=True)),
    carState=NS(canValid=True, gearShifter='drive', standstill=False, vEgo=6.0),
    controlsState=NS(parallaxSteeringActive=False),
    carControl=NS(latActive=True),
  )
  sm.valid = sm.alive = sm.updated = dict.fromkeys(sm, True)
  sm.logMonoTime = dict.fromkeys(sm, 0)
  assert device.observe(sm, 0, None, None) is None
  sm['carControl'].latActive = False
  sm['carState'].gearShifter = 'park'
  assert device.observe(sm, 0, None, None) is None
  assert device.observe(sm, 160_000_000, None, None) is None


def test_join_and_stale_packet(tmp_path):
  join = worker.Join()
  path = tmp_path / 'packet'
  for i in range(80):
    now = i * 0.05
    x = row(i)
    msg = ['a' * 16, now, base64.b64encode(score.SAMPLE.pack(*x)).decode()]
    path.write_bytes(struct.pack('<d', now) + json.dumps(dict(version=1, sent=now, study426=msg)).encode())
    token, rows = worker.snapshot(path, now)
    assert token == 'a' * 16
    with pytest.raises(ValueError):
      worker.snapshot(path, now + 1)
    feature = score.HEADER.pack(*x[:2]) + bytes(19968 * 4)
    join.add(feature, now)
    join.update(rows, now + 0.1)
    join.update(rows, now + 0.11)
  assert join.stats.stats[1][0] > 0
  assert len(join.pending) == 0 and len(join.meta) <= 24


def test_no_frame_before_consent_and_pause_under_load():
  class Channel:
    def __init__(self):
      self.messages = []
      self.count = 0

    def recv(self, n):
      if self.messages:
        return self.messages.pop()
      raise BlockingIOError

    def sendmsg(self, parts):
      assert len(b''.join(parts)) == worker.LENGTH
      self.count += 1

  channel = Channel()
  tap = object.__new__(sender.Sender)
  tap.tx = channel
  tap.summary = None
  tap.until = tap.stable = tap.previous_us = 0
  tap.slow = deque(maxlen=20)
  tap.paused = False
  f = np.zeros(22040, dtype='f4')

  def step(us=33000):
    return tap.submit(f, np.zeros(10), us, 100)

  assert step() is None and channel.count == 0
  channel.messages.append(json.dumps([time.monotonic(), 'a' * 16, score.Comparison().stats]).encode())
  step()
  assert channel.count == 1
  for _ in range(4):
    step(46000)
  assert tap.paused and channel.count == 3
  channel.messages.append(b'off')
  assert step() is None and channel.count == 3


def test_summary_is_allowlisted():
  d = score.Comparison()
  d.stats[0] = [1, 1, 2, 1, 1, 2, 1, 1, 0]
  item = score.document(d.stats)
  assert score.merge_summaries([item, item])['totals'][0][0] == 2
  for bad in [
    dict(item, location='x'),
    dict(item, totals=[[1] * 9] * 12),
    dict(item, totals=[]),
    dict(item, totals=[['x'] * 9] * 12),
  ]:
    with pytest.raises(ValueError):
      score.merge_summaries([bad])


def test_local_storage(tmp_path, monkeypatch):
  root = tmp_path / 'out'
  c = score.Comparison()
  c.stats[0][0] = 1
  assert r.save(c.stats, permission(False), root=root) is None and not root.exists()
  root.mkdir(mode=0o700)
  if os.name == 'nt':
    monkeypatch.setattr(os, 'getuid', lambda: 0, raising=False)
    real_stat = Path.stat

    def fake_stat(path, **kw):
      if path == root:
        return NS(st_mode=0o40700, st_uid=0)
      return real_stat(path, **kw)

    monkeypatch.setattr(Path, 'stat', fake_stat)
  monkeypatch.setattr(r.shutil, 'disk_usage', lambda _: NS(free=2 << 30))
  for _ in range(10):
    p = r.save(c.stats, permission(), root=root)
    assert json.loads(p.read_bytes()) == score.document(c.stats)
  assert len(list(root.iterdir())) == 8
  monkeypatch.setattr(r.shutil, 'disk_usage', lambda _: NS(free=512 << 20))
  assert r.save(c.stats, permission(), root=root) is None
  if os.name == 'posix':
    from openpilot.selfdrive.modeld.steering_summary import export_summary

    assert export_summary(root)['totals'][0][0] == 8
    (root / 'summary-not-regular.json').symlink_to(p)
    with pytest.raises((ValueError, OSError)):
      export_summary(root)


@pytest.mark.parametrize("old,current,band", [(0, .012, 0), (.032, .033, 1), (.04, .025, 2), (.004, .005, 3), (-.03, .03, 0)])
def test_phase_mirror(old, current, band):
  assert score.phase(old, current) == score.phase(-old, -current) == band


def test_phase_is_causal_and_trend_uses_publication_time():
  c = score.Comparison()
  for i in range(24):
    x = list(row(i))
    x[4] = i * 0.004
    c.update(tuple(x), predictions() if i == 4 else None)
  assert c.stats[0][0] == c.stats[4][0] == 1
  assert c.stats[0][4:6] == [16000, 0]
  assert c.stats[4][4:6] == [76000, 0]
  assert sum(r[0] for r in c.stats) == 2
  with pytest.raises(ValueError):
    score.merge_summaries([dict(score.document(c.stats), schema='jetson-noo-hybrid426-trial-1')])


def test_long_anchors_are_noo():
  from tools.jetlink.study.model import Estimator
  est = Estimator()
  for i in range(40):
    x = list(row(i))
    x[-6:] = [8., .2, -.011, 12., .3, -.012]
    y = est.step(tuple(x), np.zeros(19968, dtype='f4'))
  assert y is not None
  np.testing.assert_allclose(y[18:24], x[-6:])
  assert y[17] != x[-7]


def test_study_isolated_from_legacy_v4214():
  import hashlib
  from tools.jetlink.study import model
  from openpilot.selfdrive.modeld.parallax.heads import v4
  from openpilot.selfdrive.modeld.parallax.context.v4 import V4Context
  baseline = v4.weights()
  assert hashlib.sha256(v4.WEIGHTS.read_bytes()).hexdigest() == '9d7d0728e778b81c0b0a1ace2e61c86081c672a3d770d14cda9a0bacfca98fe6'
  raw = (model.ROOT / 'parallax427.npz').read_bytes()
  with pytest.raises(ValueError):
    v4.checked_weights(raw[:-1], model.SHA)
  w = v4.checked_weights(raw, model.SHA)
  est = model.Estimator()
  assert v4.weights() is baseline
  live = v4.V4Head()
  assert all(np.array_equal(value, baseline[key]) for key, value in live.params.items())
  assert any(not np.array_equal(v, live.params[k]) for k, v in est.r.heads.params.items())
  assert all(np.array_equal(v, w[k]) for k, v in est.r.heads.params.items())
  assert all(np.array_equal(v, w['ctx.' + k]) for k, v in est.r.context.v4.items())
  assert all(np.array_equal(v, baseline['ctx.' + k]) for k, v in V4Context().v4.items())
  assert '427' in r.ROOT.name
  old = dict(score.document(score.Comparison().stats), schema='jetson-noo-hybrid426-phases-2')
  with pytest.raises(ValueError):
    score.merge_summaries([old])
