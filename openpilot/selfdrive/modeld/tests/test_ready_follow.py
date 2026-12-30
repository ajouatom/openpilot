import json
from types import SimpleNamespace as NS

import numpy as np
import pytest

from jetlink import parallax_wire as px
from openpilot.cereal import log
from openpilot.common import big_model_catalog as catalog
from openpilot.selfdrive.car.tests.test_parallax_auto import Scene
from openpilot.selfdrive.controls.lib.ready_follow import ReadyFollow, ready_trim
from openpilot.selfdrive.modeld.jetlink.contracts import ModelSpec, parse_outputs
from openpilot.selfdrive.modeld.parallax import policy, ready
from openpilot.selfdrive.modeld.parse_model_outputs import Parser


def test_host_isolation(monkeypatch):
  s = Scene()
  spec = ModelSpec.from_dict(json.loads((catalog.DIRECTORY / 'parallax.json').read_text()))
  host = px.HostPolicy(spec)
  rng = np.random.default_rng(15)
  monkeypatch.setattr(ready, 'time', NS(monotonic=lambda: now))
  monkeypatch.setattr(policy, 'time', NS(monotonic=lambda: now))
  valid = 0
  for i in range(80):
    s.step()
    now = s.now
    s['carState'].parallaxAutoState = 6
    ts = round((now-.06)*1e9)
    meta = NS(frame_id=i, timestamp_eof=ts, timestamp_sof=ts)
    sample = policy.request(3, s, meta, meta, True, now)
    assert sample[0] == 6
    row = rng.normal(0., .1, spec.output_nelem).astype(np.float32)
    reply = host.reply(row, sample, np.array([1., 0.]))
    np.testing.assert_array_equal(reply[:px.PREFIX], row[:px.PREFIX])
    parsed = parse_outputs(Parser(), spec, reply)
    model = log.ModelDataV2()
    policy.publish(parsed, model.action, 3, s, meta, meta, True, now-.035)
    assert not model.action.parallaxMode and not model.action.parallaxCurvature
    if i >= 30:
      assert '_parallax' not in parsed and '_parallax_scene' not in parsed
      vals = parsed['_ready_forecast']
      ready.publish_forecast(model, vals, s, meta, meta, True, 3, now-.035)
      valid += model.readyForecast.present
      for age, delta in [(.06, 0), (.035, 1)]:
        other = log.ModelDataV2()
        meta.frame_id = i + delta
        ready.publish_forecast(other, vals, s, meta, meta, True, 3, now-age)
        assert not other.readyForecast.present
  assert valid > 40
  s['carState'].gearShifter = 'park'
  assert policy.request(3, s, meta, meta, True, now) is None
  s['carState'].gearShifter = 'drive'
  s['carState'].parallaxAutoState = 2
  assert policy.request(3, s, meta, meta, True, now)[0] == 0


@pytest.mark.parametrize('veto', ['mode', 'gap', 'stale', 'forecast', 'park', 'stamp', 'stock', 'gas', 'steering', 'brake', 'off',
                                  'stop', 'switch', 'fcw', 'cut', 'signal', 'strong', 'nan', 'wrong', 'track', 'active', 'indicator'])
def test_admission(veto):
  s = Scene()
  cs, m, p = s['carState'], s['modelV2'], s['longitudinalPlan']
  p.hasLead, p.aTarget = True, -.1
  m.nooReadout.present = True
  m.velocity.t, m.velocity.x = [0., 3., 5.], [15., 13., 11.]
  lead = s['radarState'].leadOne
  lead.status, lead.radar, lead.radarTrackId, lead.vLead, lead.vRel, lead.dRel, lead.aLeadK = True, True, 9, 14., -1., 30., -.5
  g = ReadyFollow()
  for i in range(13):
    s.step()
    cs.parallaxAutoState = 6
    ts = 10_000_000_000 + 50_000_000*i
    m.frameId, m.timestampEof = i+1, ts
    m.readyForecast = dict(present=True, sourceFrame=i, sourceEof=ts-50_000_000, accel=-.6, speed3=13., speed5=11.)
    if i == 12:
      if veto == 'gap':
        m.frameId += 1
        m.readyForecast.sourceFrame += 1
      elif veto == 'stale':
        s.logMonoTime['radarState'] = 0
      elif veto == 'forecast':
        m.readyForecast.speed3 = 15.
      elif veto == 'park':
        m.readyForecast.parkedTest = True
      elif veto == 'stamp':
        m.readyForecast.sourceEof = 0
      elif veto == 'stock':
        m.velocity.x = [15., 15., 15.]
      elif veto == 'gas':
        cs.gasPressed = True
      elif veto == 'brake':
        cs.brakePressed = True
      elif veto == 'steering':
        cs.steeringPressed = True
      elif veto == 'off':
        cs.parallaxAutoState = 2
      elif veto == 'indicator':
        cs.rightBlinker = True
      elif veto == 'stop':
        p.shouldStop = True
      elif veto == 'switch':
        lead.radarTrackId = 12
      elif veto == 'fcw':
        p.fcw = True
      elif veto == 'cut':
        lead.cutOutConfidence = 1
      elif veto == 'signal':
        p.signalObservationColor = 1
      elif veto == 'strong':
        p.aTarget = -2.
      elif veto == 'nan':
        m.readyForecast.accel = float('nan')
      elif veto == 'wrong':
        m.action.parallaxMode = 3
      elif veto == 'track':
        lead.status = False
    result = g.update(s, cs, not (i == 12 and veto == 'active'), s.now, 1 if i == 12 and veto == 'mode' else 3)
    if 10 <= i < 12:
      assert result == pytest.approx(-.6)
    else:
      assert result is None


def test_limit():
  assert ready_trim(0, -1., .4, .2, .01) == .005
  assert ready_trim(.35, -1., .4, .2, .01) == .35
  assert ready_trim(.35, -1., -2., -.1, .01) == 0
  assert ready_trim(.35, -1., -.1, -2., .01) == 0
  assert ready_trim(.35, None, -.1, -.1, .01) == 0
