from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.modeld import ioniq_shadow as sh


@pytest.mark.parametrize('original', [0, 1, 2])
@pytest.mark.parametrize('mode', [0, 2])
def test_steering_never_leaks(original, mode):
  row = np.array([11., 21., mode, .5, .01, 1., 23.], dtype=np.float32)
  if not mode:
    row[2:] = 0
  row.flags.writeable = False
  output, forecast = sh.split_reply(row, 2, original)
  assert (forecast == row[4]) if mode else np.isnan(forecast)
  expected = row.copy()
  if original == 0:
    expected[2:] = 0
  elif mode and original == 1:
    expected[2], expected[4] = 1, 0
  np.testing.assert_array_equal(output, expected)
  restored, _ = sh.split_reply(expected, 2, original)
  np.testing.assert_array_equal(restored, expected)


def sample(i, speed=6, valid=True):
  t = 1_000_000_000+i*50_000_000
  return (i, t, t+20_000_000, t+25_000_000, valid, speed, .015) + (0.,)*(len(sh.COLUMNS)-7) + (.9, .9) + (.09,)*7 + (6.,)*7


def test_history_and_missing_values():
  e = sh.Estimator()
  for i in range(10):
    assert e.step(sample(i)) is None
  assert abs(e.step(sample(10))-.015) <= .9/36
  assert e.step(sample(11, 10.01)) is None
  assert e.step(sample(12, 10.)) is not None
  assert e.step(sample(14)) is None
  assert e.step(sample(15, valid=False)) is None
  assert e.step(sample(16, .8)) is None
  assert not e.rows


def test_overload_and_writer_failure(monkeypatch):
  r = object.__new__(sh.Recorder)
  monkeypatch.setattr(sh.subprocess, 'Popen', lambda *a, **kw: NS(stdin=NS(fileno=lambda: 999)))
  monkeypatch.setattr(sh.os, 'set_blocking', lambda *_: None)
  r.__init__(sh.ROOT)
  msg = NS(valid=False, logMonoTime=1, modelV2=NS(modelExecutionTime=.051, frameId=1, timestampEof=1, orientationRate=NS(z=[]),
           velocity=NS(x=[]), laneLineProbs=[], action=NS(desiredCurvature=.01, parallaxMode=0), nooReadout=NS(baseActive=False, baseAfter=.01)))
  cs = NS(vEgo=5., steeringAngleDeg=0., steeringPressed=False, parallaxAutoState=0)
  args = (msg, cs, NS(curvature=.01, parallaxSteeringActive=False), NS(latActive=False), (.02, 0, 10., 20.), 51., 0)
  def full(*args):
    raise BlockingIOError
  monkeypatch.setattr(sh.os, 'write', full)
  for i in range(3):
    msg.modelV2.frameId = i
    r.record(*args)
  assert r.paused and r.missed == 3 and r.enabled
  monkeypatch.setattr(sh.os, 'write', lambda fd, data: len(data))
  msg.modelV2.modelExecutionTime = .035
  for i in range(3, 103):
    msg.modelV2.frameId = i
    r.record(*args[:-2], 43., 0)
  assert not r.paused

  def closed(*args):
    raise BrokenPipeError
  monkeypatch.setattr(sh.os, 'write', closed)
  r.record(*args)
  assert not r.enabled


def test_publication_jitter_recovers_only_after_clean_window():
  b = sh.ShadowBudget()
  for i in range(3):
    assert b.update(i, 42., 50., 0) == (i == 2)
  # Four 48-50 ms samples do not restart the entire recovery window.
  for i in range(3, 22):
    assert b.update(i, 42., 49. if i % 5 == 0 else 46., 0)
  assert not b.update(22, 42., 46., 0)


def test_no_resumption_without_headroom_or_on_latest_slow_sample():
  b = sh.ShadowBudget()
  for i in range(3):
    b.update(i, 43., 51., 0)
  for i in range(3, 103):
    assert b.update(i, 43., 48., 0)
  for i in range(103, 118):
    assert b.update(i, 43., 45., 0)
  assert b.update(118, 43., 48., 0)
  assert not b.update(119, 43., 45., 0)
  for i in range(120, 123):
    assert b.update(i, 43., 51., 0) == (i == 122)
  for i in range(123, 142):
    assert b.update(i, 43., 45., 0)
  assert b.update(142, 43., 48., 0)
  assert not b.update(143, 43., 45., 0)


@pytest.mark.parametrize('fault', ['model', 'gap', 'drop', 'invalid'])
def test_strict_recovery_for_hard_faults(fault):
  b = sh.ShadowBudget()
  b.update(0, 42., 45., 0)
  i = 2 if fault == 'gap' else 1
  b.update(i, 50. if fault == 'model' else 42., float('nan') if fault == 'invalid' else 51., int(fault == 'drop'))
  assert not b.update(i+1, 42., 50., 0)
  assert b.update(i+2, 42., 50., 0)
  for j in range(3, 102):
    assert b.update(i+j, 42., 46., 0)
  assert not b.update(i+102, 42., 46., 0)
