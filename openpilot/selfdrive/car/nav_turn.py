"""Navigation left/right turn -> our Hyundai Kick lamp (carcontroller.kick_pulse), CAN-FD.

Why: our Kick started only on a lane-line crossing, a model lane change or a remote press. carrot-wip lights navigation
turns through KickOutput, which this branch does not use (CANFD_BLINKER_KICK = 0) and which refuses a car without a stock
0x16A (Sorento MQ4: its P test lit, its navigation turns did not, owner report 2026-12-29).

The turn itself is not judged here: TurnJourney is the same start / finish policy the USB and BLE adapters use. It starts
on selfdrived's turn cue (carrotMan.atcType becoming "turn left/right", 43-60 m before the turn), holds through a red light
and ends when the wheel comes back after a measured turn, on a driver counter-steer, or 30-60 m past a turn never taken."""
import math

from tools.jetlink.blink_turn_journey import Travel, TurnJourney  # noqa: TID251 -- shared indicator policy
from tools.jetlink.blink_turn_location import navigation_cancelled  # noqa: TID251 -- shared indicator policy


class NavTurn:
  def __init__(self):
    self.travel, self.journey = Travel(), TurnJourney()

  @staticmethod
  def _fresh(sm, service, now, limit=.35):
    return sm.valid[service] and sm.alive[service] and 0 <= now - sm.recv_time[service] < limit

  def update(self, sm, cs, now, enabled, always_lateral):
    """-> 3 left, 4 right (kick_pulse sides), 0 no turn. Call at 20 Hz: a gap over 0.35 s drops the running turn."""
    # carrotMan may pause for up to 1 s in the middle of a turn without the lamp going out
    nav = self._fresh(sm, 'carrotMan', now, 1. if self.journey.active else .35)
    ok = cs.canValid and math.isfinite(cs.vEgo) and all(self._fresh(sm, s, now) for s in ('carControl', 'selfdriveState'))
    ss = sm['selfdriveState']
    # same admission as the adapters (blink_source.automatic_control_allowed): latActive drops at a stop, a turn does not end there
    lateral = sm['carControl'].latActive or ((ss.active or always_lateral) and cs.latEnabled and
                                             not cs.steerFaultTemporary and not cs.steerFaultPermanent)
    valid = (ok and nav and lateral and str(cs.gearShifter) == 'drive' and
             not cs.autoBlinkerPaused and not navigation_cancelled(sm, now))
    heading = None
    if self._fresh(sm, 'livePose', now):
      pose = sm['livePose']
      if pose.inputsOK and pose.sensorsOK and pose.posenetOK and pose.orientationNED.valid:
        heading = pose.orientationNED.z
    travel = self.travel.update(now, cs.vEgo, ok, standstill=cs.standstill, gear=str(cs.gearShifter))
    turn = self.journey.update(now, enabled, valid, ss.atcTurnStartMonoTime / 1e9, str(ss.atcTurnDirection),
                               sm['carrotMan'].atcType, travel=travel, distance=sm['carrotMan'].xDistToTurn, speed=cs.vEgo,
                               angle=cs.steeringAngleDeg, heading=heading, pressed=cs.steeringPressed, torque=cs.steeringTorque)
    return {'left': 3, 'right': 4}[turn[1]] if turn else 0
