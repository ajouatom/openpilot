from openpilot.cereal import car


def blindspot_advisory(cs, sm, now, car_time, mode, mute_stopped):
  if (mode not in (1, 2) or not 0 <= now - car_time <= .2 or not cs.canValid or cs.canTimeout or cs.vehicleSensorsInvalid
      or cs.gearShifter != car.CarState.GearShifter.drive or cs.leftBlinker == cs.rightBlinker
      or not (cs.leftBlinker and cs.leftBlindspot or cs.rightBlinker and cs.rightBlindspot)
      or (mute_stopped and (cs.standstill or cs.vEgo < .5))):
    return False
  return (sm.all_checks(['deviceState', 'carControl']) and sm['deviceState'].started
          and 0 <= now - sm.logMonoTime['deviceState'] * 1e-9 <= 2.
          and 0 <= now - sm.logMonoTime['carControl'] * 1e-9 <= .2
          and (mode == 2 or sm['carControl'].latActive))
