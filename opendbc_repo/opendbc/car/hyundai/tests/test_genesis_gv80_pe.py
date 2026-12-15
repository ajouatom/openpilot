from types import SimpleNamespace

import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.hyundai import carstate, hyundaicanfd, interface, spas
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, HyundaiExtFlags, HyundaiFlags

# Real 2027MY GV80 PE (ccIC, ADAS harness) frames recorded 2026-11-29..12-07.
PE_GEAR_ALT_NONDRIVE = bytes.fromhex('2a1d000010ff07180100ff070000000000000000000000000000000000000000')
PE_TPMS_38PSI = bytes.fromhex('00000000262626260100000000000000')
PE_GPS_374 = bytes.fromhex('a49f1e026f7eaf07')
PE_GPS_2D2 = bytes.fromhex('b2b62b1987ae9d5b')
PE_HDG_2D3 = bytes.fromhex('2037150500000000')
PE_380_SECTION_80 = bytes.fromhex('df2ff8004900000000001042501071000000000000000000')
PE_4B9_ROUTE_SEG = bytes.fromhex('cc07410100000000')
PE_4DC_RAMP_CURVE = bytes.fromhex('c62781022e00206c')
PE_4A3_FREEWAY_100 = bytes.fromhex('41649a0940000100')
PE_4B4_SECTION_106 = bytes.fromhex('06004d0db18c488d')
PE_4BE_BUMP_317M = bytes.fromhex('060000003d410804')
PE_4BE_FLAGGED_50 = bytes.fromhex('b14206002e01080c')
PE_4BE_ZONE_100 = bytes.fromhex('5701000000000804')


def _pe_fingerprint():
  bus0 = {
    0x040: 32, 0x060: 32, 0x0A0: 24, 0x0EA: 24, 0x100: 32, 0x125: 16,
    0x165: 24, 0x16A: 32, 0x175: 24, 0x1AA: 16, 0x1B5: 32, 0x1CF: 8,
    0x1FA: 32, 0x2AF: 8, 0x374: 8, 0x3A0: 16, 0x3C1: 8, 0x411: 8, 0x412: 8,
    0x413: 8, 0x4A3: 8, 0x4B4: 8, 0x4B8: 8, 0x4B9: 8, 0x4BA: 8, 0x4BE: 8, 0x4BF: 8,
  }
  bus1 = {0x100: 32, 0x110: 32, 0x165: 16, 0x230: 8, 0x362: 32, 0x380: 24, 0x3A0: 16}
  for addr in range(0x235, 0x249):
    bus1[addr] = 32
  for addr in range(0x3A5, 0x3C5):
    bus1[addr] = 24
  bus2 = {
    0x0CB: 24, 0x12A: 16, 0x160: 16, 0x161: 32, 0x162: 32, 0x1A0: 32,
    0x1BA: 24, 0x1DA: 32, 0x1E0: 16, 0x1E5: 16, 0x1EA: 32, 0x200: 8,
  }
  return {0: bus0, 1: bus1, 2: bus2}


def _mock_params(monkeypatch, *, hda2=1, camera_scc=1, navi_ctrl=1):
  vals = {
    'CanfdHDA2': hda2,
    'HyundaiCameraSCC': camera_scc,
    'VehicleNaviCanControl': navi_ctrl,
    'AutoNaviSpeedCtrlMode': 2,
    'AutoNaviSpeedBumpSpeed': 32,
    'VehicleNaviSectionAvgControl': 1,
    'EnableRadarTracks': 3,
    'EnableCornerRadar': 2,
  }
  params = SimpleNamespace(get_int=lambda key: vals.get(key, 0), get_bool=lambda key: key == 'ControlsReady',
                           get=lambda key: repr(_pe_fingerprint()), put_bool=vals.__setitem__)
  monkeypatch.setattr(interface, 'Params', lambda: params)
  monkeypatch.setattr(carstate, 'Params', lambda: params)
  monkeypatch.setattr(hyundaicanfd, 'Params', lambda: params)


def test_gv80_pe_params_match_measured_topology(monkeypatch):
  _mock_params(monkeypatch)
  cp = CarInterface.get_params(CAR.GENESIS_GV80_PE, _pe_fingerprint(), [], False, False, False)
  assert cp.steerControlType == structs.CarParams.SteerControlType.angle
  assert cp.flags & HyundaiFlags.ANGLE_CONTROL
  assert cp.flags & HyundaiFlags.CANFD_HDA2
  assert cp.flags & HyundaiFlags.CANFD_HDA2_ALT_STEERING
  assert cp.flags & HyundaiFlags.CANFD_CAMERA_SCC
  assert cp.flags & HyundaiFlags.CANFD_ALT_GEARS
  assert not (cp.flags & HyundaiFlags.CANFD_ALT_BUTTONS)
  assert cp.extFlags & HyundaiExtFlags.NAVI_CLUSTER
  assert cp.extFlags & HyundaiExtFlags.CORNER_RADAR_OBJECTS_235
  assert spas.kick_compatible(_pe_fingerprint(), 0, True)


def test_gv80_pe_empty_fingerprint_has_angle_and_torque_override(monkeypatch):
  _mock_params(monkeypatch, hda2=0, camera_scc=0)
  cp = CarInterface.get_params(CAR.GENESIS_GV80_PE, {0: {}, 1: {}, 2: {}}, [], False, False, False)
  assert cp.steerControlType == structs.CarParams.SteerControlType.angle
  assert cp.flags & HyundaiFlags.ANGLE_CONTROL


def test_gv80_pe_carstate_parses_gear_step_tpms_gnss_and_navi(monkeypatch):
  _mock_params(monkeypatch)
  cp = CarInterface.get_params(CAR.GENESIS_GV80_PE, _pe_fingerprint(), [], False, False, False)
  cs = carstate.CarState(cp)
  cs.is_metric = True
  cs.vehicleNaviCanControl = 1
  cs.speedcamSectionAvgControl = True
  cs.controls_ready_count = 122
  parsers = cs.get_can_parsers(cp)
  pt_bus = parsers[Bus.pt].bus
  cam_bus = parsers[Bus.cam].bus
  assert cs.TPMS

  packer = CANPacker('hyundai_canfd_generated')
  frames_pt = [
    packer.make_can_msg('ACCELERATOR_BRAKE_ALT', pt_bus, {}),
    packer.make_can_msg('TCS', pt_bus, {}),
    packer.make_can_msg('WHEEL_SPEEDS', pt_bus, {}),
    packer.make_can_msg('STEERING_SENSORS', pt_bus, {}),
    packer.make_can_msg('MDPS', pt_bus, {}),
    packer.make_can_msg('CRUISE_BUTTONS', pt_bus, {}),
    packer.make_can_msg('CRUISE_BUTTONS_ALT', pt_bus, {}),
    packer.make_can_msg('DOORS_SEATBELTS', pt_bus, {}),
    packer.make_can_msg('ESP_STATUS', pt_bus, {}),
    packer.make_can_msg('BLINKERS', pt_bus, {}),
    (0x040, PE_GEAR_ALT_NONDRIVE, pt_bus),
    (0x3A0, PE_TPMS_38PSI, pt_bus),
    (0x4BE, PE_4BE_BUMP_317M, pt_bus),
  ]
  frames_cam = [
    packer.make_can_msg('SCC_CONTROL', cam_bus, {}),
    packer.make_can_msg('ADRV_0x161', cam_bus, {}),
    packer.make_can_msg('CCNC_0x162', cam_bus, {}),
    packer.make_can_msg('ADRV_0x1ea', cam_bus, {}),
    packer.make_can_msg('ADRV_0x160', cam_bus, {}),
    packer.make_can_msg('ADRV_0x200', cam_bus, {}),
    packer.make_can_msg('LFA_ALT', cam_bus, {}),
    packer.make_can_msg('LFAHDA_CLUSTER', cam_bus, {}),
  ]
  parsers[Bus.pt].update([1_000_000_000, frames_pt])
  parsers[Bus.cam].update([1_000_000_000, frames_cam])
  cs.monitor_fingerprint(parsers, True)
  ret = cs.update_canfd(parsers)

  # Non-drive GEAR_ALT step must be masked to 0 just like pre-facelift GV80
  assert ret.gearShifter == structs.CarState.GearShifter.park
  assert ret.gearStep == 0

  # 0x4BE bump decoded (TPMS 0x3A0 is dynamically subscribed on first update_canfd)
  assert ret.vehicleNaviAvailable and ret.vehicleNaviActive
  assert ret.speedBumpDistance == pytest.approx(317.0)

  # Real 0x4B4 section frame (avg=106 km/h) + 0x4BE kind=7 100 km/h zone activates section control
  assert (int.from_bytes(PE_4B4_SECTION_106, 'little') >> 21) & 0x1FF == 106
  parsers[Bus.pt].update([1_100_000_000, [
    (0x3A0, PE_TPMS_38PSI, pt_bus),
    (0x4A3, PE_4A3_FREEWAY_100, pt_bus),
    (0x4BE, PE_4BE_ZONE_100, pt_bus),
    (0x4B4, PE_4B4_SECTION_106, pt_bus),
  ]])
  ret2 = cs.update_canfd(parsers)
  assert ret2.tpms.fl == pytest.approx(38.0)
  assert ret2.vehicleNaviSectionActive
  assert ret2.vehicleNaviSpeed == pytest.approx(100.0)

  # 0x4BE 0x642B1 high-flag profile must not arm a false 50 km/h camera cap,
  # and 0x374 VEHICLE_POSITION_374 must decode live coordinates.
  parsers[Bus.pt].update([1_200_000_000, [
    (0x374, PE_GPS_374, pt_bus),
    (0x4BE, PE_4BE_FLAGGED_50, pt_bus),
  ]])
  ret3 = cs.update_canfd(parsers)
  assert not any(e['type'] == 'camera' for e in cs.vehicleNaviEvents)
  assert ret3.vehicleNaviSpeed == pytest.approx(100.0)
  assert parsers[Bus.pt].vl['VEHICLE_POSITION_374']['LATITUDE'] == pytest.approx(35.561380)
  assert parsers[Bus.pt].vl['VEHICLE_POSITION_374']['LONGITUDE'] == pytest.approx(128.941679)

  # A-CAN 1:0x380 (CANFD_NAVI_STATUS_380) is subscribed on Bus.alt only as a speed limit fallback, never as an EV4 alert.
  alt_bus = parsers[Bus.alt].bus
  assert 'CANFD_NAVI_STATUS_380' in parsers[Bus.alt].vl
  parsers[Bus.pt].update([1_300_000_000, [(0x4A3, bytes(8), pt_bus)]])
  parsers[Bus.alt].update([1_300_000_000, [(0x380, PE_380_SECTION_80, alt_bus)]])
  ret4 = cs.update_canfd(parsers)
  assert cs.ev4NaviStatus is None
  assert ret4.speedLimit == pytest.approx(80.0)

  # 10 Hz 0:0x2D2 + 0:0x2D3 (overlay) GNSS overrides 1 Hz 0:0x374 with native heading.
  for i in range(3):
    t_ns = 1_400_000_000 + i * 100_000_000
    parsers[Bus.pt].update([t_ns, [
      (0x2D2, PE_GPS_2D2, pt_bus),
      (0x2D3, PE_HDG_2D3, pt_bus),
    ]])
    ret_gps = cs.update_canfd(parsers)
  assert ret_gps.vehicleGps.valid
  assert ret_gps.vehicleGps.headingValid
  assert ret_gps.vehicleGps.latitude == pytest.approx(35.396376, abs=1e-4)
  assert ret_gps.vehicleGps.longitude == pytest.approx(128.834918, abs=1e-4)
  assert ret_gps.vehicleGps.headingDeg == pytest.approx(77.52, abs=0.1)

  # 0:0x4DC ramp curve (path_index=9, ptype=1) is decoded alongside 0x4B9 (path_index=8).
  assert 'NEW_MSG_4DC' in parsers[Bus.pt].vl
  parsers[Bus.pt].update([1_700_000_000, [
    (0x4A3, PE_4A3_FREEWAY_100, pt_bus),
    (0x4B9, PE_4B9_ROUTE_SEG, pt_bus),
    (0x4DC, PE_4DC_RAMP_CURVE, pt_bus),
  ]])
  assert cs.update_canfd(parsers).speedLimit == pytest.approx(100.)
  assert cs.vehicleNaviCurvePathIndex == 8
  # The recorded R~1854 m curve decodes but must not fill the speed-control buffer.
  decoded = cs._decode_vehicle_navi_curve(parsers[Bus.pt].vl['NEW_MSG_4DC'])
  assert decoded['path_index'] == 9 and decoded['offset'] == 1990
  assert cs.vehicleNaviRampTimestamp == 1_700_000_000
  assert cs.vehicleNaviRampCurves == []

  # Use a sharper synthetic curve to verify storage and the main/ramp path gate.
  packer = CANPacker(carstate.GV80_PE_DBC)
  for i, path in enumerate((8, 9)):
    ramp = packer.make_can_msg('NEW_MSG_4DC', pt_bus, {
      'PROSHORT_OFFSET': 300, 'PROSHORT_PATH_INDEX': path, 'PROSHORT_PROFILE_TYPE': 1,
      'PROSHORT_VALUE_0': 490, 'PROSHORT_DISTANCE': 5,
    })
    parsers[Bus.pt].update([1_800_000_000 + i * 100_000_000, [ramp]])
    cs.update_canfd(parsers)
    assert len(cs.vehicleNaviRampCurves) == i
  assert cs.vehicleNaviRampCurves[0]['target'] == pytest.approx(cs.totalDistance + 300)
  parsers[Bus.pt].update([2_500_000_000, [(0x4A3, bytes(8), pt_bus)]])
  assert cs.update_canfd(parsers).speedLimit == 0  # stale A-CAN status cannot supply a limit


def test_gv80_pe_firmware_is_distinct_from_gv80():
  from opendbc.car.fw_versions import match_fw_to_car_exact
  from opendbc.car.hyundai.fingerprints import FW_VERSIONS

  for model in (CAR.GENESIS_GV80, CAR.GENESIS_GV80_PE):
    versions = {(addr, sub): set(fw) for (_, addr, sub), fw in FW_VERSIONS[model].items()}
    assert match_fw_to_car_exact(versions, 'hyundai') == {model}


def test_gv80_pe_section_not_cleared_by_380_pulse(monkeypatch):
  # 페리 GV80(ccIC)은 0:0x4B4로 구간단속을 판정한다.
  # 1:0x380 b10=0x10 펄스가 kind 7 프로파일과 겹쳐도 EV4 전용 UsesNaviStatus가 켜지면 안 된다.
  _mock_params(monkeypatch)
  cp = CarInterface.get_params(CAR.GENESIS_GV80_PE, _pe_fingerprint(), [], False, False, False)
  cs = carstate.CarState(cp)
  cs.vehicleNaviCanControl = 1
  cs.speedcamSectionAvgControl = True
  cs.vehicleNaviZoneControlSupported = True
  cs.ev4NaviStatus = (100, 0x10)
  cs.vehicleNaviRouteResetTimestamp = 0
  cs._is_alt_legacy_navi_arch = lambda: False
  cs._decode_vehicle_navi_profile = lambda values: values
  cs._vehicle_navi_profile_allowed = lambda *args, **kwargs: True
  cs._classify_vehicle_navi_profile = lambda profile: ("speed_limit_zone", 100.0)
  cs._handle_vehicle_navi_profile(
    {"value": 100, "offset": 0, "path_index": 8, "profile_type": 2, "kind": 7},
    timestamp=1_000_000_000,
    ret=type("Ret", (), {"speedLimit": 100.0})(),
    speed_limit_cam=True,
    on_controlled_access_road=True,
    hda_fresh=True,
    now_ns=1_000_000_000,
  )
  assert cs.vehicleNaviSpeedZoneActive
  assert not cs.vehicleNaviSpeedZoneUsesNaviStatus
