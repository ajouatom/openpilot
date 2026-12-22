from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.carrot.lead_entry import LeadEntryPreview, entry_accel, preview_vehicle
from openpilot.selfdrive.car import cruise


class Messages(dict):
  def tick(self, now):
    self.alive = self.valid = {k: True for k in self}
    self.recv_time = {k: now for k in self}
    self.logMonoTime = {k: round(now * 1e9) - 1_000_000 for k in self}


@pytest.fixture
def scene():
  cs = car.CarState(canValid=True, vEgo=1.9, vEgoCluster=1.9, aEgo=.15, gearShifter='drive')
  cs.cruiseState.available = True
  radar = log.RadarState()
  lead = radar.leadOne
  lead.status, lead.radar, lead.radarTrackId, lead.modelProb = True, True, 38, .99
  lead.dRel, lead.vRel, lead.vLead, lead.aLeadK = 6.05, -1., .9, -.58
  plan = log.LongitudinalPlan(longitudinalPlanSource='lead0', xState=0)
  sm = Messages(radarState=radar, longitudinalPlan=plan, carControl=car.CarControl(latActive=True))
  sm.tick(1.)
  return cs, sm


@pytest.mark.parametrize('brand', ['hyundai', 'toyota', 'gm', 'volkswagen', 'honda'])
@pytest.mark.parametrize('pcm', [False, True])
def test_scope(brand, pcm):
  cp = car.CarParams(brand=brand, pcmCruise=pcm, openpilotLongitudinalControl=True)
  assert preview_vehicle(cp)
  cp.openpilotLongitudinalControl = False
  assert not preview_vehicle(cp)


@pytest.mark.parametrize("obj,field,value", [
  ('cs', 'gasPressed', True), ('cs', 'brakePressed', True), ('cs', 'canValid', False), ('cs', 'brakeHoldActive', True),
  ('cs', 'parkingBrake', True), ('cs', 'leftBlinker', True), ('cs', 'steeringPressed', True), ('cs', 'standstill', True),
  ('cs', 'vEgo', 3.), ('cs', 'gearShifter', 'reverse'), ('cs', 'stockAeb', True), ('cs', 'steeringAngleDeg', 15.),
  ('lead', 'dRel', float('nan')), ('lead', 'dRel', 7.9), ('lead', 'aLeadK', 0.), ('lead', 'radar', False),
  ('lead', 'vRel', 0.), ('lead', 'vLead', -.2), ('lead', 'modelProb', .6), ('lead', 'yRel', .8),
  ('plan', 'xState', 5), ('plan', 'fcw', True), ('plan', 'shouldStop', True), ('plan', 'signalAssistAction', 1),
  ('plan', 'signalObservationColor', 1), ('plan', 'longitudinalPlanSource', 'cruise'),
  ('second', 'status', True), ('cutin', 'status', True), ('errors', 'canError', True),
])
def test_no_preview(scene, obj, field, value):
  cs, sm = scene
  r, p = sm['radarState'], sm['longitudinalPlan']
  setattr(dict(cs=cs, lead=r.leadOne, plan=p, second=r.leadTwo, cutin=r.leadCutInRisk, errors=r.radarErrors)[obj], field, value)
  assert entry_accel(cs, r, p) is None


def arm(scene):
  cs, sm = scene
  state = LeadEntryPreview()
  for now in (1., 1.05, 1.10):
    sm.tick(now)
    value = state.update(sm, cs, now, True)
    if now < 1.10:
      assert value is None
  assert value == pytest.approx(-1. / 4.1)
  return state


def test_handover_requires_request_and_expires(scene):
  cs, sm = scene
  state = arm(scene)
  assert state.update(sm, cs, 1.11, True, True) is None
  state = arm(scene)
  cs.activateCruise = 1
  assert state.update(sm, cs, 1.11, True, True) == pytest.approx(-.02)
  cs.activateCruise = 0
  for i in range(1, 32):
    now = 1.11 + i * .01
    sm.tick(now)
    val = state.update(sm, cs, now, True, True)
    if i < 30:
      assert -.35 <= val < 0.
    if i > 30:
      assert val is None


@pytest.mark.parametrize("reason", ['stale', 'invalid', 'cancel', 'switch', 'brake', 'cutin', 'out_of_order'])
def test_abort_cannot_reuse_old_demand(scene, reason):
  cs, sm = scene
  state = arm(scene)
  cs.activateCruise = 1
  assert state.update(sm, cs, 1.11, True, True) is not None
  cs.activateCruise = 0
  sm.tick(1.12)
  if reason == 'stale':
    sm.logMonoTime['longitudinalPlan'] = 900_000_000
  elif reason == 'invalid':
    sm.valid['radarState'] = False
  elif reason == 'switch':
    sm['radarState'].leadOne.radarTrackId += 1
  elif reason == 'brake':
    cs.brakePressed = True
  elif reason == 'cutin':
    sm['radarState'].leadCutInRisk.status = True
  elif reason == 'out_of_order':
    sm.logMonoTime['radarState'] = 1_070_000_000
  assert state.update(sm, cs, 1.12, reason != 'cancel', True) is None
  cs.brakePressed = sm['radarState'].leadCutInRisk.status = False
  sm.tick(1.13)
  assert state.update(sm, cs, 1.13, True, True) is None


def test_duplicate_packet(scene):
  cs, sm = scene
  state = LeadEntryPreview()
  for i in range(15):
    assert state.update(sm, cs, 1. + i * .01, True) is None


@pytest.mark.parametrize('metric', [True, False])
@pytest.mark.parametrize('block', ['none', 'timer', 'disabled', 'cancel', 'latOff', 'button', 'gas', 'hold', 'noDist', 'stale'])
def test_automatic_request_through_cruise_helper(scene, monkeypatch, block, metric):
  cs, sm = scene

  class Settings:
    def __init__(self, *args): pass
    def get_int(self, k):
      return {'AutoCruiseControl': int(block != 'disabled'), 'CruiseOnDist': 0 if block == 'noDist' else 400,
              'CruiseSpeedUnit': 10, 'CruiseSpeedUnitBasic': 1, 'CruiseButtonLongDelay': 40}.get(k, 0)
    def get_bool(self, k): return False
    def get_float(self, k): return float(self.get_int(k))

  monkeypatch.setattr(cruise, 'Params', Settings)
  monkeypatch.setattr(cruise, 'CommandReader', lambda *a: NS(read=lambda **kw: None))
  cp = car.CarParams(brand='hyundai', carFingerprint='HYUNDAI_IONIQ_5', openpilotLongitudinalControl=True)
  helper = cruise.VCruiseCarrot(cp)
  # Both pedals have been released for a while, no pedal-edge request.
  helper._gas_pressed_count = helper._brake_pressed_count = -100
  helper._cancel_timer = 80 if block == 'timer' else 0
  helper._cruise_cancel_state = block == 'cancel'
  sm['carControl'].latActive = block != 'latOff'
  sm.alive.update(drivingModelData=False)
  sm.seen = {'carrotMan': False}
  cs.gasPressed = block == 'gas'
  cs.brakeHoldActive = block == 'hold'
  if block == 'button':
    cs.buttonEvents = [car.CarState.ButtonEvent(type='cancel', pressed=True)]
  for i in range(15):
    now = 1. + i * .01
    sm.tick(now)
    sm.alive.update(drivingModelData=False)
    if block == 'stale':
      sm.logMonoTime['carControl'] = 1
    monkeypatch.setattr(cruise.time, 'monotonic', lambda: now)
    helper.update_v_cruise(cs, sm, metric)
    assert helper._check_safe_stop(cs, 4)[0]
    assert (helper._activate_cruise > 0) == (i >= 9 and block == 'none')
  if block == 'none':
    assert helper.log == 'Cruise on (lead preview)'
    sm['radarState'].leadOne.dRel = 5.
    helper.update_v_cruise(cs, sm, metric)
    assert helper.log == 'Cruise on (fcw)'


@pytest.mark.parametrize('speed', [3., 6., 13.89, 22.22, 30., 36.11, 40.])
@pytest.mark.parametrize('pedal', [True, False])
def test_moving_preview_requires_active_control_and_does_not_request_engagement(scene, speed, pedal):
  cs, sm = scene
  cs.vEgo, cs.gasPressed = speed, pedal
  plan, lead = sm['longitudinalPlan'], sm['radarState'].leadOne
  plan.desiredDistance = lead.dRel = 5. + 1.5 * speed
  lead.vLead, lead.vRel = speed - 2., -2.
  request, controller = LeadEntryPreview(), LeadEntryPreview(controller=True)
  for k in range(4):
    now = 1. + k * .05
    sm.tick(now)
    lead.dRel -= .1
    assert request.update(sm, cs, now, True) is None
    assert controller.update(sm, cs, now, True) is None
  cs.gasPressed = False
  assert cs.activateCruise == 0
  assert -.02 <= controller.update(sm, cs, 1.16, True, active=True) < 0.
  for k in range(1, 37):
    now = 1.16 + k * .01
    sm.tick(now)
    lead.dRel -= .02
    val = controller.update(sm, cs, now, True, active=True)
    if k < 30:
      assert -.35 <= val < 0.
    if k > 30:
      assert val is None


@pytest.mark.parametrize('reason', ['far', 'gas', 'brake', 'blink', 'swap', 'jump', 'high', 'reset', 'nan', 'stale', 'danger'])
def test_no_moving_correction_when_evidence_changes(scene, reason):
  cs, sm = scene
  lead = sm['radarState'].leadOne
  controller = LeadEntryPreview(controller=True)
  plan = sm['longitudinalPlan']
  plan.longitudinalPlanSource = 'cruise'
  plan.desiredDistance, lead.dRel = 30., 30.
  cs.vEgo, lead.vLead = 22., 21.
  for now in (1., 1.05, 1.10):
    sm.tick(now)
    assert controller.update(sm, cs, now, True) is None
  assert controller.accel is not None
  if reason == 'far':
    plan.desiredDistance = 23.
  elif reason == 'gas':
    cs.gasPressed = True
  elif reason == 'brake':
    cs.brakePressed = True
  elif reason == 'blink':
    cs.rightBlinker = True
  elif reason == 'swap':
    lead.radarTrackId += 1
  elif reason == 'jump':
    lead.dRel -= 3.
  elif reason == 'high':
    cs.vEgo, lead.vLead = 41., 40.
  elif reason == 'reset':
    controller.clear()
  elif reason == 'nan':
    plan.desiredDistance = float('nan')
  elif reason == 'stale':
    sm.valid['radarState'] = False
  elif reason == 'danger':
    plan.fcw = True
  assert controller.update(sm, cs, 1.11, True, active=True) is None
