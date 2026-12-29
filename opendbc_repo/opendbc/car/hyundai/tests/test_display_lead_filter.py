from copy import deepcopy
from types import SimpleNamespace

import pytest

from opendbc.car.hyundai.hyundaicanfd import DisplayLeadLateralFilter
from opendbc.car.hyundai.tests.test_ccnc_lead import send_ccnc
from opendbc.car.hyundai.tests.test_scc_lead import make_cs, make_radar, send


def radar(**kwargs):
  return make_radar(radar=True, radarTrackId=32, **kwargs)


def test_filter_reduces_jitter_and_retains_sustained_lateral_motion():
  smooth = DisplayLeadLateralFilter()
  assert smooth.update(radar(yRel=0)).lateral == 0
  outputs = [smooth.update(radar(yRel=0.8 if tick % 2 else -0.8)).lateral for tick in range(200)]
  assert max(abs(value) for value in outputs) < 0.03
  outputs = [smooth.update(radar(yRel=-1)).lateral for _ in range(40)]
  assert 0.60 < outputs[-1] < 0.65  # About 63% response after the 0.4 s time constant.
  assert all(a < b for a, b in zip(outputs, outputs[1:], strict=False))


def test_role_change_keeps_filter_but_new_target_resets_it():
  smooth = DisplayLeadLateralFilter()
  state = radar(yRel=0, dRel=20)
  smooth.update(state)
  state.leadTwo = radar(yRel=-1, dRel=20).leadOne
  state.leadOne.radarTrackId = 52
  state.leadOne.dRel = 40
  # Same track moved to leadTwo without a physical range jump.
  assert 0 < smooth.update(state).lateral < 0.03
  state.leadTwo.radarTrackId = 60
  assert smooth.update(state).lateral == 1
  state.leadTwo.dRel = 10
  state.leadTwo.yRel = 2
  assert smooth.update(state).lateral == -2  # Reused ID with discontinuous range.


@pytest.mark.parametrize("missing", [None, radar(status=False), radar(yRel=float("nan"))])
def test_missing_target_clears_both_messages_and_reacquires_without_old_history(monkeypatch, missing):
  smooth = DisplayLeadLateralFilter()
  smooth.update(radar(yRel=-2))
  display = smooth.update(missing)
  assert display.lateral == 0
  assert send(make_cs(missing), hud_lead=display)["HUD_LEAD_INFO"] == 0
  cc = send_ccnc(monkeypatch, missing, hud_lead=display)
  assert cc["FF_DETECT"] == cc["FF_LATERAL"] == 0
  assert smooth.update(radar(yRel=1)).lateral == -1


def test_shared_filter_can_packing_preserves_control_fields_and_oem_class(monkeypatch):
  smooth = DisplayLeadLateralFilter()
  model = SimpleNamespace(position=SimpleNamespace(x=[0, 50], y=[0, 1]))
  state = radar(dRel=25, yRel=-0.5)
  assert smooth.update(state, model).lateral == 0
  state.leadOne.yRel = -2.5
  original = deepcopy(state)
  for _ in range(40):
    display = smooth.update(state, model)
  assert 1.2 < display.lateral < 1.3
  assert state == original
  cs = make_cs(state)
  cs.modelV2 = model
  raw = send(cs)
  filtered = send(cs, hud_lead=display)
  assert {k: v for k, v in filtered.items() if k not in ("CHECKSUM", "ACC_ObjLatPos")} == {
    k: v for k, v in raw.items() if k not in ("CHECKSUM", "ACC_ObjLatPos")
  }
  cc = send_ccnc(monkeypatch, state, model=model, hud_lead=display,
                 stock=dict(FF_DETECT=12, FF_DISTANCE=25, FF_LATERAL=2))
  assert cc["FF_LATERAL"] == pytest.approx(filtered["ACC_ObjLatPos"])
  assert cc["FF_DETECT"] == 12
  assert cc["FF_DISTANCE"] == filtered["ACC_ObjDist"] == 25


def test_filter_state_is_per_vehicle():
  first, second = DisplayLeadLateralFilter(), DisplayLeadLateralFilter()
  first.update(radar(yRel=-2))
  assert second.update(radar(yRel=1)).lateral == -1


def test_both_senders_use_one_geometry_sample_per_control_tick(monkeypatch):
  from unittest.mock import Mock
  from opendbc.car.hyundai import hyundaicanfd as fd

  select = Mock(wraps=fd._display_lead)
  geometry = Mock(wraps=fd._display_lead_lateral)
  monkeypatch.setattr(fd, "_display_lead", select)
  monkeypatch.setattr(fd, "_display_lead_lateral", geometry)
  smooth = DisplayLeadLateralFilter()
  state = radar(yRel=0.1)
  for frame in range(20):
    display = smooth.update(state)
    if frame % 2 == 0:
      send(make_cs(state), hud_lead=display)
    if frame % 5 == 0:
      send_ccnc(monkeypatch, state, hud_lead=display, with_target=True)
  assert select.call_count == geometry.call_count == 20


def test_shared_readers_skip_geometry_but_not_filter_ticks(monkeypatch):
  from unittest.mock import Mock
  from openpilot.cereal import log
  from opendbc.car.hyundai import hyundaicanfd as fd

  def target(y):
    return log.RadarState.new_message(leadOne={"status": True, "dRel": 30., "yRel": y}).as_reader()

  sample = Mock(wraps=fd._display_snapshot)
  monkeypatch.setattr(fd, "_display_snapshot", sample)
  smooth = DisplayLeadLateralFilter()
  model = log.ModelDataV2.new_message().as_reader()
  assert smooth.update(target(0.), model).lateral == 0.
  radar_state = target(-1.)
  outputs = [smooth.update(radar_state, model).lateral for _ in range(10)]
  assert sample.call_count == 2
  assert all(a < b for a, b in zip(outputs, outputs[1:], strict=False))
  model = log.ModelDataV2.new_message(position={"x": [0., 60.], "y": [0., 1.]}).as_reader()
  assert smooth.update(radar_state, model).raw_lateral == 0.5
  assert smooth.update(None, model).lead is None
  assert smooth.update(radar_state, model).lateral == 0.5
  assert sample.call_count == 5
