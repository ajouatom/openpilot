from types import SimpleNamespace

import pytest

from openpilot.selfdrive.carrot import bump_shake
from openpilot.selfdrive.carrot.bump_shake import BumpShake
from openpilot.selfdrive.carrot.carrot_serv import CarrotServ

V = 7.0  # m/s
DT = 0.05
# (metres from the front wheels' hit, pitch rate) measured on one bump of route 00000002--89d6c2a69e, minute 6
BUMP = ((0.0, -0.17), (1.6, 0.0), (3.2, 0.24), (4.8, 0.05), (6.4, -0.13), (8.0, 0.0))


def _shape(x, points):
  for (x0, y0), (x1, y1) in zip(points, points[1:], strict=False):
    if x0 <= x < x1:
      return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
  return 0.0


def _drive(hits, point=100.0, end=99.0, roll=0.0, noise=0.0, pose=True, distance=None):
  """Drive to `end` metres; returns the odometer of the release or None. `hits` = where the front wheels meet a bump."""
  shake, x, step = BumpShake(), 0.0, 0
  while x < end:
    x += V * DT
    step += 1
    rate = sum(_shape(x - hit, BUMP) for hit in hits) + (noise if step % 4 < 2 else -noise)
    left = distance(x) if distance else point - x
    sample = (step * DT, rate, rate * roll) if pose else None
    if shake.update(V * DT, max(0.0, left), sample):
      return x
  return None


def test_releases_right_after_the_rear_wheels_when_the_navigation_point_is_late():
  released = _drive([75.0])
  assert 75.0 + bump_shake.WHEELBASE_M < released < 85.0


@pytest.mark.parametrize("kwargs", [
  dict(hits=[]),                     # painted bump or a flat one
  dict(hits=[75.0], pose=False),     # no pose
  dict(hits=[75.0], roll=0.9),       # pothole under one wheel
  dict(hits=[75.0], noise=0.08),     # rough road all the way
  dict(hits=[55.0]),                 # farther than the window: another bump, not this one
])
def test_unclear_cases_stay_with_the_navigation_point(kwargs):
  assert _drive(**kwargs) is None


def test_distance_dropout_keeps_the_release_and_the_next_bump_starts_over():
  shake, x = BumpShake(), 0.0
  states = {}
  for step in range(1, 700):
    x += V * DT
    left = 0.0 if 86.0 < x < 92.0 else (100.0 - x if x < 100.0 else 180.0 - x)
    states[round(x)] = shake.update(V * DT, max(0.0, left), (step * DT, _shape(x - 75.0, BUMP), 0.0))
    if x > 150.0:
      break
  assert states[85] and not states[89] and states[95]
  assert not states[105] and not states[145]


def _serv(enabled):
  serv = CarrotServ.__new__(CarrotServ)
  serv.speedBumpShakeRelease = enabled
  serv.bump_shake = BumpShake()
  serv.vehicle_bump_passed = False
  serv.external_navigation_active = False
  serv.vehicleNaviCanControl = 1
  serv.autoNaviSpeedCtrlMode = 3
  serv.autoNaviSpeedBumpEndDistance = 2.0
  serv._clear_vehicle_bump_hold()
  return serv


class _SM(dict):
  def __init__(self, stamp, rate, alive=True):
    axis = SimpleNamespace(x=0.0, y=rate, z=0.0, valid=True)
    super().__init__(livePose=SimpleNamespace(angularVelocityDevice=axis, inputsOK=True, sensorsOK=True))
    self.alive = self.valid = {'livePose': alive}
    self.logMonoTime = {'livePose': int(stamp * 1e9)}


@pytest.mark.parametrize("enabled, alive, early", [(True, True, True), (False, True, False), (True, False, False)])
def test_carrot_serv_stops_slowing_only_when_enabled_and_the_pose_is_alive(enabled, alive, early):
  serv, x, released = _serv(enabled), 0.0, None
  for step in range(1, 400):
    x += V * DT
    CS = SimpleNamespace(speedBumpDistance=max(0.0, 100.0 - x), vEgo=V, vCruise=60.0, gasPressed=False, brakePressed=False,
                         steeringAngleDeg=0.0)
    serv._update_vehicle_bump_passed(CS, _SM(step * DT, _shape(x - 75.0, BUMP), alive), V * DT)
    if not serv._speed_bump_control_active(serv._effective_vehicle_bump_distance(CS, V * DT, step * DT)):
      released = x
      break
  assert (released < 86.0) if early else released >= 98.0
