import math
from types import SimpleNamespace as NS

from openpilot.selfdrive.car.nav_turn import NavTurn


class SM(dict):
  """SubMaster stand-in, 20 Hz: every service fresh unless listed in `stale`."""
  def __init__(self):
    super().__init__(carrotMan=NS(atcType='none', xDistToTurn=0), carControl=NS(latActive=True),
                     selfdriveState=NS(active=True, atcTurnStartMonoTime=0, atcTurnDirection='none'), carrotNavi=None,
                     livePose=NS(inputsOK=True, sensorsOK=True, posenetOK=True, orientationNED=NS(valid=True, z=0.)))
    self.valid = dict.fromkeys(self, True) | {'carrotNavi': False}
    self.alive, self.recv_time, self.stale, self.services = dict(self.valid), {}, set(), set(self)

  def tick(self, now):
    for s in self:
      if s not in self.stale:
        self.recv_time[s] = now


class Drive:
  def __init__(self, enabled=True):
    self.sm, self.nav, self.now, self.enabled = SM(), NavTurn(), 100., enabled
    self.cs = NS(canValid=True, vEgo=10., latEnabled=True, steerFaultTemporary=False, steerFaultPermanent=False, gearShifter='drive',
                 autoBlinkerPaused=False, standstill=False, steeringAngleDeg=0., steeringPressed=False, steeringTorque=0.)
    self.sm.tick(self.now)
    self.run(1.)

  def run(self, seconds, speed=None, angle=None, yaw_rate=0.):
    if speed is not None:
      self.cs.vEgo, self.cs.standstill = speed, speed == 0
    if angle is not None:
      self.cs.steeringAngleDeg = angle
    out = []
    for _ in range(round(seconds * 20)):
      self.now += .05
      self.sm['livePose'].orientationNED.z += yaw_rate * .05
      self.sm.tick(self.now)
      out.append(self.nav.update(self.sm, self.cs, self.now, self.enabled, False))
    return out

  def announce(self, side, distance=50):
    self.sm['carrotMan'].atcType, self.sm['carrotMan'].xDistToTurn = f'turn {side}', distance
    self.sm['selfdriveState'].atcTurnStartMonoTime, self.sm['selfdriveState'].atcTurnDirection = int((self.now + .04) * 1e9), side


def test_turn_is_held_through_a_red_light_and_ends_with_the_wheel():
  for side, out, sign in (('left', 3, 1), ('right', 4, -1)):
    d = Drive()
    assert set(d.run(2.)) == {0}
    d.announce(side)
    assert set(d.run(3., speed=10.)) == {out}  # 30 m closer
    d.sm['carControl'].latActive = False       # drops at a stop
    assert set(d.run(90., speed=0.)) == {out}  # red light
    d.sm['carControl'].latActive = True
    assert set(d.run(2., speed=5.)) == {out}
    d.sm['carrotMan'].atcType = 'none'         # navigation already moved on inside the junction
    assert set(d.run(3., speed=5., angle=sign * 200, yaw_rate=-sign * math.radians(30))) == {out}
    assert set(d.run(1., angle=0.)) == {0}     # wheel back: done
    assert set(d.run(5.)) == {0}


def test_turn_never_taken_ends_by_distance():
  d = Drive()
  d.announce('right')
  assert set(d.run(7., speed=10.)) == {4}
  d.sm['carrotMan'].atcType = 'none'
  assert d.run(5., speed=10.)[-1] == 0  # 30 m past the turn with a straight wheel


def test_lost_inputs_or_the_driver_end_it():
  def cancel(d):
    d.cs.autoBlinkerPaused = True

  def neutral(d):
    d.cs.gearShifter = 'neutral'

  def disengage(d):
    d.sm['carControl'].latActive, d.cs.latEnabled = False, False

  def no_pose(d):
    d.sm.stale.add('livePose')

  def no_navigation(d):
    d.sm.stale.add('carrotMan')

  for change in (cancel, neutral, disengage, no_pose, no_navigation):
    d = Drive()
    d.announce('left')
    assert set(d.run(1.)) == {3}
    change(d)
    assert d.run(1.5)[-1] == 0, change.__name__


def test_switched_off_or_joined_late_does_nothing():
  d = Drive(enabled=False)
  d.announce('left')
  assert set(d.run(2.)) == {0}
  d.enabled = True  # a turn already announced is not joined
  assert set(d.run(2.)) == {0}
