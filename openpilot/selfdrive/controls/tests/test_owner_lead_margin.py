from types import SimpleNamespace as Obj
import pytest

from openpilot.selfdrive.controls.lib.lead_margin import LeadMargin


class Inputs(dict):
  def __init__(self):
    super().__init__(
      carState=Obj(vEgo=9., canValid=True, gearShifter='drive', standstill=False,
                   leftBlinker=False, rightBlinker=False, gasPressed=False, brakePressed=False),
      carControl=Obj(longActive=True, actuators=Obj(parallaxActive=False)), controlsState=Obj(),
      selfdriveState=Obj(enabled=True),
      radarState=Obj(leadOne=Obj(status=True, radar=True, radarTrackId=44, dRel=8., vRel=-1., yRel=.2)),
    )
    self.valid = dict.fromkeys(self, True)
    self.logMonoTime = {}
    self.margin = LeadMargin()
    self.now = 0.

  def run(self, dt=.05, target=-.3, minimum=-2., enabled=True, stale=None, desired=14.):
    self.now += dt
    self.logMonoTime = {s: int((self.now - (.2 if s == stale else .015))*1e9) for s in self}
    return self.margin.apply(self, self.now, target, desired, enabled, minimum)


@pytest.fixture
def active():
  u = Inputs()
  a = [u.run() for _ in range(41)]
  assert min(a[:10]) == -.3 and a[-1] == -.75
  assert max(abs(b-c) for b, c in zip(a, a[1:])) <= .35*.05+1e-8
  return u


@pytest.mark.parametrize('attr,value', [
  ('brakePressed', True), ('gasPressed', True), ('canValid', False), ('leftBlinker', True),
  ('rightBlinker', True), ('standstill', True), ('gearShifter', 'park'), ('vEgo', 3.), ('vEgo', 23.),
])
def test_driver_and_vehicle(active, attr, value):
  setattr(active['carState'], attr, value)
  assert active.run() == -.3


@pytest.mark.parametrize('attr,value', [
  ('radarTrackId', 45), ('radarTrackId', -1), ('status', False), ('radar', False),
  ('yRel', 1.3), ('vRel', float('nan')), ('dRel', float('inf')),
])
def test_tracking(active, attr, value):
  setattr(active['radarState'].leadOne, attr, value)
  assert active.run() == -.3


@pytest.mark.parametrize('service', list(Inputs()))
def test_data_age(active, service):
  assert active.run(stale=service) == -.3
  active.valid[service] = False
  assert active.run() == -.3


def test_unmodified_targets(active):
  assert active.run(minimum=-.35) == -.35
  assert active.run(target=-1.7) >= -1.8
  assert active.run(target=-3.1) == -3.1
  assert active.run(target=.25) == .25
  assert active.run(dt=.25) == -.3
  assert active.run(enabled=False) == -.3
  assert active.run(desired=float('nan')) == -.3


@pytest.mark.parametrize('flag', ['disabled', 'parallax', 'inactive'])
def test_active_state(active, flag):
  if flag == 'disabled':
    active['selfdriveState'].enabled = False
  elif flag == 'parallax':
    active['carControl'].actuators.parallaxActive = True
  else:
    active['carControl'].longActive = False
  assert active.run() == -.3


def test_no_deficit_or_opening():
  u = Inputs()
  lead = u['radarState'].leadOne
  lead.dRel = 15.
  assert all(u.run() == -.3 for _ in range(40))
  lead.dRel, lead.vRel = 8., 1.
  assert all(u.run() == -.3 for _ in range(40))
