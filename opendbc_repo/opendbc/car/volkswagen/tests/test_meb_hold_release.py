import pytest

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.structs import CarParams
from opendbc.car.volkswagen.carcontroller import CarController
from opendbc.car.volkswagen.carstate import CarState
from opendbc.car.volkswagen.values import CAR, DBC, VolkswagenFlags

LongCtrlState = structs.CarControl.Actuators.LongControlState
HOLD, RELEASE = 1, 4


class Car:
  def __init__(self, candidate=CAR.VOLKSWAGEN_ID4_MK2):
    self.gen2 = bool(candidate.config.flags & VolkswagenFlags.MEB_GEN2)
    self.CP = CarParams(carFingerprint=candidate, flags=int(candidate.config.flags), openpilotLongitudinalControl=True,
                        transmissionType='automatic', wheelSpeedFactor=1.0, vEgoStarting=0.5, vEgoStopping=0.1)
    self.CS = CarState(self.CP)
    self.parsers = self.CS.get_can_parsers(self.CP)
    self.CC = CarController(DBC[candidate], self.CP)
    self.sent = CANParser(DBC[candidate][Bus.pt], [("ACC_18", 0)], 0)
    self.t = 0

  def step(self, state, accel, v_ego, hms_status, stopped):
    pt = self.parsers[Bus.pt].vl
    if self.gen2:
      pt["VMM_02"]["HMS_Status"] = hms_status
    pt["ESC_50"]["Motion_State"] = 3 if stopped else 1
    pt["Motor_51"]["TSK_Status"] = 3
    out = self.CS.update(self.parsers)
    out.vEgo = out.vEgoRaw = v_ego
    self.CS.out = out
    control = structs.CarControl(enabled=True, longActive=True)
    control.actuators.longControlState = state
    control.actuators.accel = accel
    control = control.as_reader()
    for _ in range(self.CC.CCP.ACC_CONTROL_STEP):
      self.t += 10_000_000
      _, msgs = self.CC.update(control, self.CS, self.t)
      self.sent.update([(self.t, [(m[0], m[1], 0) for m in msgs])])
    return int(self.sent.vl["ACC_18"]["ACC_Anforderung_HMS"])


def test_no_release_request_while_rolling():
  # gas released at ~1.6 km/h: the planner is "starting" but the hold manager isn't holding
  car = Car()
  assert all(car.step(LongCtrlState.starting, 0.8, 0.45, 0, False) != RELEASE for _ in range(10))
  assert car.step(LongCtrlState.stopping, -0.5, 0.4, 0, False) == HOLD


@pytest.mark.parametrize("state", [LongCtrlState.starting, LongCtrlState.pid])
def test_release_from_hold_is_sustained(state):
  car = Car()
  for _ in range(5):
    assert car.step(LongCtrlState.stopping, -0.5, 0.0, 1, True) == HOLD
  assert car.step(state, 0.8, 0.0, 1, True) == RELEASE
  # HMS_Status leaves holding as soon as the release is accepted, the request must continue
  for hms_status, stopped, v_ego in ((5, True, 0.0), (5, True, 0.0), (0, False, 0.1), (0, False, 0.2)):
    assert car.step(state, 0.8, v_ego, hms_status, stopped) == RELEASE


def test_gen1_is_unchanged():
  # HMS_Status isn't available in this message before 2024
  car = Car(CAR.VOLKSWAGEN_ID4_MK1)
  assert car.step(LongCtrlState.starting, 0.8, 0.45, None, False) == RELEASE
