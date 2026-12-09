import unittest
from itertools import product
from unittest.mock import patch

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.tesla.carstate import CarState
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.radar_interface import RADAR_START_ADDR
from opendbc.car.tesla.values import CAR, CANBUS, FSD_14_FW, TeslaFlags, TeslaSafetyFlags


def gen2_fingerprint(vehicle_bus=True):
  fp = gen_empty_fingerprint()
  fp[CANBUS.autopilot_party][0x399] = 8
  fp[CANBUS.party].update({0x1E5: 8, 0x293: 8})
  if vehicle_bus:
    fp[CANBUS.vehicle].update({0x3F5: 8, 0x40A: 8})
  return fp


class TestTeslaGen2(unittest.TestCase):
  def params(self, fp, candidate=CAR.TESLA_MODEL_Y, long=False):
    with patch('opendbc.car.tesla.interface.Params') as params:
      params.return_value.get_bool.return_value = False
      if candidate == CAR.TESLA_MODEL_X:
        # Model X has no torque-table entry in the baseline. Exercise its Tesla
        # configuration directly without claiming full platform support.
        cp = CarInterface.get_std_params(CAR.TESLA_MODEL_Y)
        cp.carFingerprint = candidate
        cp.steerRatio = candidate.config.specs.steerRatio
        return CarInterface._get_params(cp, candidate, fp, [], long, False, False)
      return CarInterface.get_params(candidate, fp, [], long, False, False)

  def test_detection_requires_supported_model_bus_length_and_body_protocol(self):
    for candidate, bus, size, legacy_body, new_body in product(CAR, (0, 1, 2), (3, 7, 8), (False, True), (False, True)):
      with self.subTest(candidate=candidate, bus=bus, size=size, legacy=legacy_body, body=new_body):
        fp = gen_empty_fingerprint()
        fp[bus][0x399] = size
        if legacy_body:
          fp[0][0x311] = 7
        if new_body:
          fp[0][0x1E5] = 8
        cp = self.params(fp, candidate)
        expected = candidate == CAR.TESLA_MODEL_Y and bus == 2 and size == 8 and not legacy_body and new_body
        self.assertEqual(bool(cp.flags & TeslaFlags.HW4_GEN2), expected)
        self.assertEqual(bool(cp.safetyConfigs[0].safetyParam & TeslaSafetyFlags.HW4_GEN2), expected)

  def test_incomplete_vehicle_bus_never_assumes_buckled(self):
    for missing in (0x3F5, 0x40A):
      for size in (None, 2, 7):
        with self.subTest(missing=missing, size=size):
          fp = gen2_fingerprint()
          if size is None:
            del fp[1][missing]
          else:
            fp[1][missing] = size
          cp = self.params(fp)
          self.assertFalse(cp.flags & TeslaFlags.HW4_GEN2_VEHICLE_BUS)
          cs = CarState(cp)
          self.assertTrue(cs.update(cs.get_can_parsers(cp)).seatbeltUnlatched)

  def test_legacy_radar_and_settings_paths_unchanged(self):
    for candidate, settings, radar, extension, long in product(CAR, (False, True), (False, True), (False, True), (False, True)):
      with self.subTest(candidate=candidate, settings=settings, radar=radar, extension=extension, long=long):
        fp = gen_empty_fingerprint()
        fp[0][0x311] = 7
        if settings:
          fp[2][0x293] = 8
        if radar:
          fp[1][RADAR_START_ADDR] = 8
        if extension:
          fp[1][0x3DF] = 8
        cp = self.params(fp, candidate, long)
        self.assertFalse(cp.flags & TeslaFlags.HW4_GEN2)
        self.assertEqual(cp.radarUnavailable, not radar or candidate == CAR.TESLA_MODEL_X)
        self.assertEqual(bool(cp.flags & TeslaFlags.MISSING_DAS_SETTINGS), not settings)
        self.assertEqual(cp.dashcamOnly, candidate == CAR.TESLA_MODEL_X)
        cs = CarState(cp)
        parsers = cs.get_can_parsers(cp)
        parsers[Bus.party].vl['UI_warning'].update(anyDoorOpen=1, buckleStatus=0, leftBlinkerBlinking=2, rightBlinkerBlinking=0, highBeam=1)
        parsers[Bus.ap_party].vl['DAS_status'].update(DAS_blindSpotRearLeft=1, DAS_blindSpotRearRight=0)
        state = cs.update(parsers)
        self.assertTrue(state.doorOpen and state.seatbeltUnlatched and state.leftBlinker and state.genericToggle and state.leftBlindspot)
        self.assertFalse(state.rightBlinker or state.rightBlindspot)
        self.assertEqual(Bus.body in parsers, extension)

  def test_gen2_raw_frames_and_dropout(self):
    cp = self.params(gen2_fingerprint())
    cs = CarState(cp)
    parsers = cs.get_can_parsers(cp)
    party = CANPacker('tesla_model3_party')
    vehicle = CANPacker('tesla_model3_vehicle')
    frames = [party.make_can_msg('VehicleStatus', 0, {'allDoorsClosed': 1}),
              party.make_can_msg('DAS_settings', 0, {'DAS_autosteerEnabled': 1}),
              party.make_can_msg('DAS_status_399', 2, {'DAS_blindSpotRearRight': 1}),
              vehicle.make_can_msg('ID3F5VCFRONT_lighting', 1, {'VCFRONT_indicatorLeftRequest': 1}),
              vehicle.make_can_msg('SeatBeltStatus', 1, {'driverBuckleStatus': 1})]
    now = 20_000_000_000
    for parser in parsers.values():
      parser.update([(now, frames)])
    state = cs.update(parsers)
    self.assertFalse(state.doorOpen or state.seatbeltUnlatched or state.rightBlinker)
    self.assertTrue(state.leftBlinker and state.rightBlindspot and state.invalidLkasSetting)
    self.assertNotIn(0x311, parsers[Bus.party].message_states)
    self.assertTrue(parsers[Bus.ap_party].message_states[0x39B].ignore_alive)
    self.assertTrue(parsers[Bus.adas].can_valid)
    parsers[Bus.adas].update([(now + 3_000_000_000, [])])
    for _ in range(5):
      valid = parsers[Bus.adas].can_valid
    self.assertFalse(valid)

  def test_fsd14_and_longitudinal_flags_remain_independent(self):
    for gen2, long in product((False, True), repeat=2):
      with self.subTest(gen2=gen2, long=long):
        fp = gen2_fingerprint() if gen2 else gen_empty_fingerprint()
        fw = [structs.CarParams.CarFw(ecu=structs.CarParams.Ecu.eps, fwVersion=FSD_14_FW[CAR.TESLA_MODEL_Y][0])]
        with patch('opendbc.car.tesla.interface.Params') as params:
          params.return_value.get_bool.return_value = False
          cp = CarInterface.get_params(CAR.TESLA_MODEL_Y, fp, fw, long, False, False)
        self.assertTrue(cp.flags & TeslaFlags.FSD_14)
        expected = TeslaSafetyFlags.FSD_14 | (TeslaSafetyFlags.HW4_GEN2 if gen2 else 0) | (TeslaSafetyFlags.LONG_CONTROL if long else 0)
        self.assertEqual(cp.safetyConfigs[0].safetyParam, expected)
        self.assertEqual(cp.openpilotLongitudinalControl, long)

  def test_truncated_new_messages_cannot_clear_faults(self):
    cp = self.params(gen2_fingerprint())
    parsers = CarState.get_can_parsers(cp)
    for bus, addr in ((Bus.party, 0x1E5), (Bus.ap_party, 0x399), (Bus.adas, 0x3F5), (Bus.adas, 0x40A)):
      with self.subTest(bus=bus, addr=addr):
        parser = parsers[bus]
        parser.update([(20_000_000_000, [(addr, bytes([255]) * 3, parser.bus)])])
        self.assertNotIn(addr, parser.dat)
