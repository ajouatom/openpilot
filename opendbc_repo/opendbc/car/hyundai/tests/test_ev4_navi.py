from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.hyundai import carstate, hyundaicanfd
from opendbc.car.hyundai.values import CAR, HyundaiFlags


@pytest.fixture(params=[False, True], ids=['hda1', 'hda2'])
def ev4(request, monkeypatch):
  params = Mock()
  params.get_int.return_value = 0
  params.get_bool.side_effect = lambda key: key in ('ControlsReady', 'VehicleNaviSectionAvgControl')
  params.get.return_value = '{0: {}, 1: {}, 2: {}}'
  monkeypatch.setattr(carstate, 'Params', lambda: params)
  monkeypatch.setattr(hyundaicanfd, 'Params', lambda: params)
  flags = HyundaiFlags.CANFD | HyundaiFlags.EV | HyundaiFlags.CANFD_CAMERA_SCC
  if request.param:
    flags |= HyundaiFlags.CANFD_HDA2
  cp = structs.CarParams(carFingerprint=CAR.KIA_EV4, flags=int(flags), safetyConfigs=[{}])
  state = carstate.CarState(cp)
  state.is_metric = True
  state.vehicleNaviCanControl = 1
  parsers = state.get_can_parsers(cp)
  for parser in parsers.values():
    parser.controls_ready = True
  return state, parsers, CANPacker('hyundai_canfd_generated')


def receive(state, parsers, time_s, frames=()):
  for parser in parsers.values():
    parser.update([int(time_s * 1e9), list(frames)])
  state.monitor_fingerprint(parsers, True)


def output(state, parser, speed=0.):
  ret = SimpleNamespace(speedLimit=speed, vEgo=0.)
  state._update_vehicle_navi_events(parser, ret, False)
  return ret


def test_ev4_logged_camera_is_cached_before_fingerprint_registration(ev4):
  state, parsers, _ = ev4
  parser = parsers[Bus.pt]
  # EV4 0000030c/8, camera preview 60 km/h at 2000 m.
  receive(state, parsers, 1., [(0x93, bytes.fromhex('89090cffffffffffd1000000d0e70814ffffffffffffffff'), parser.bus)])
  state.controls_ready_count = 122
  receive(state, parsers, 1.2)
  assert state.navi_profile_4be is parser.vl[carstate.CANFD_NAVI_PROFILE_MSG]
  ret = output(state, parser)
  assert ret.vehicleNaviAvailable and ret.vehicleNaviActive
  assert ret.speedLimit == 60.
  assert state.vehicleNaviCameraTarget == 2000.


@pytest.mark.parametrize('mode,route,expected', [(0, 1, False), (1, 0, True), (2, 0, False), (2, 1, True), (3, 1, True)])
def test_ev4_bump_uses_existing_mode_and_route_admission(ev4, mode, route, expected):
  state, parsers, packer = ev4
  parser = parsers[Bus.pt]
  state.vehicleNaviCanControl = mode
  state.controls_ready_count = 122
  raw = (8 << 13) | (route << 22) | (3 << 24)
  frames = [
    packer.make_can_msg(carstate.CANFD_NAVI_SEGMENT_MSG, parser.bus,
                       {f'BYTE_{i+1}': (raw >> (8*i)) & 255 for i in range(8)}),
    packer.make_can_msg(carstate.CANFD_NAVI_PROFILE_MSG, parser.bus,
                       {'PROLONG_VALUE': 6, 'PROLONG_OFFSET': 150, 'PROLONG_PATH_INDEX': 8, 'PROLONG_PROFILE_TYPE': 16}),
  ]
  receive(state, parsers, 1., frames)
  ret = output(state, parser)
  assert ret.vehicleNaviActive == expected
  assert ret.speedBumpDistance == (150 if expected else 0)


@pytest.mark.parametrize('ending', ['surface', 'ramp', 'path_change', 'reset', 'stale_hda', 'turn_before_bump'])
def test_ev4_retains_route_bump_preview_until_a_confirmed_surface_approach(ev4, ending):
  state, parsers, packer = ev4
  parser = parsers[Bus.pt]
  bus = parser.bus
  state.controls_ready_count = 122

  def segment(path=8, road=1, route=1, offset=0):
    raw = offset | (path << 13) | (route << 22) | (road << 24)
    return packer.make_can_msg(carstate.CANFD_NAVI_SEGMENT_MSG, bus,
                                {f'BYTE_{i+1}': (raw >> (8*i)) & 255 for i in range(8)})

  receive(state, parsers, 1., [
    _hda_lc_frame(packer, bus, 100),
    segment(),
    packer.make_can_msg(carstate.CANFD_NAVI_PROFILE_MSG, bus,
                        {'PROLONG_VALUE': 6, 'PROLONG_OFFSET': 1993, 'PROLONG_PATH_INDEX': 8, 'PROLONG_PROFILE_TYPE': 16}),
  ])
  assert output(state, parser).speedBumpDistance == 0
  receive(state, parsers, 1.1, [packer.make_can_msg(carstate.CANFD_NAVI_PROFILE_MSG, bus,
                                 {'PROLONG_VALUE': 6, 'PROLONG_OFFSET': 1999,
                                  'PROLONG_PATH_INDEX': 9, 'PROLONG_PROFILE_TYPE': 16})])
  assert output(state, parser).speedBumpDistance == 0

  # Observing a future surface segment does not authorize a bump from the motorway.
  receive(state, parsers, 2., [segment(road=5, offset=1400), _hda_lc_frame(packer, bus, 100)])
  state.totalDistance = 1900.
  assert output(state, parser).speedBumpDistance == 0

  if ending == 'reset':
    receive(state, parsers, 3., [segment(route=2), _hda_lc_frame(packer, bus, 40, link_class=5)])
    assert output(state, parser).speedBumpDistance == 0
  frames = [segment(path=9 if ending == 'path_change' else 8, road=5)]
  if ending != 'stale_hda':
    frames.append(_hda_lc_frame(packer, bus, 40, link_class=2 if ending == 'ramp' else 5))
  if ending == 'turn_before_bump':
    frames.append(CANPacker(carstate.CANFD_NAVI_TBT_DBC).make_can_msg(carstate.CANFD_NAVI_TBT_MSG, bus,
                                    {'TBT_DISPLAY_TYPE': 0x43, 'TBT_DISTANCE_TURN_POINT': 10}))
  receive(state, parsers, 5., frames)
  ret = output(state, parser)
  if ending == 'turn_before_bump':
    assert ret.vehicleNaviTurnInfo == 2 and ret.vehicleNaviTurnDistance == 10
  assert ret.speedBumpDistance == (93. if ending == 'surface' else 0.)

  if ending == 'surface':
    # A restored candidate must disappear on a subsequent switch back to a ramp.
    receive(state, parsers, 6., [_hda_lc_frame(packer, bus, 40, link_class=2)])
    assert output(state, parser).speedBumpDistance == 0


def test_ev4_padding_does_not_refresh_route_or_keep_bump_after_timeout(ev4):
  state, parsers, packer = ev4
  parser = parsers[Bus.pt]
  state.vehicleNaviCanControl = 2
  state.controls_ready_count = 122
  raw = (8 << 13) | (1 << 22) | (3 << 24)
  receive(state, parsers, 1., [packer.make_can_msg(carstate.CANFD_NAVI_SEGMENT_MSG, parser.bus,
                             {f'BYTE_{i+1}': (raw >> (8*i)) & 255 for i in range(8)})])
  output(state, parser)
  state._add_vehicle_navi_event('bump', 0, 6, 100.)
  padding = (0x99, bytes.fromhex('502627ffffffffffffffffffffffffffffffffffffffffff'), parser.bus)
  receive(state, parsers, 1.1, [padding])
  assert output(state, parser).speedBumpDistance == 100.
  assert state.vehicleNaviSegmentTimestamp == 1_000_000_000
  receive(state, parsers, 3.1, [padding])
  assert output(state, parser).speedBumpDistance == 0.
  assert state.vehicleNaviRouteState == 0


def test_ev4_unvalidated_position_cannot_activate_section(ev4):
  state, parsers, _ = ev4
  parser = parsers[Bus.pt]
  state.controls_ready_count = 122
  # Real EV4 0x092 payload. The proposed legacy-position mapping decodes an
  # impossible 384 km/h average and would incorrectly establish a section cap.
  receive(state, parsers, 1., [(0x92, bytes.fromhex('24da2affffffffffd40c0070113dffff'), parser.bus)])
  assert not output(state, parser, 100.).vehicleNaviSectionActive


def test_ev4_logged_hda_marks_availability_without_profile(ev4):
  state, parsers, _ = ev4
  parser = parsers[Bus.pt]
  state.controls_ready_count = 122
  receive(state, parsers, 1., [(0x364, bytes.fromhex('a4517e0000000000416e9a0900000100'), parser.bus)])
  ret = output(state, parser)
  assert ret.vehicleNaviAvailable
  assert not ret.vehicleNaviActive
  assert state.hda_info_4a3['SPEED_LIMIT'] == 110
  assert state.hda_info_4a3['CountryCode'] == 410


def test_ev4_logged_bump_uses_profile_distance(ev4):
  state, parsers, _ = ev4
  parser = parsers[Bus.pt]
  state.controls_ready_count = 122
  receive(state, parsers, 1., [(0x93, bytes.fromhex('7b04ecffffffffff060000005de40804ffffffffffffffff'), parser.bus)])
  ret = output(state, parser)
  assert ret.vehicleNaviActive
  assert ret.speedBumpDistance == 1117.


def test_ev4_missing_optional_navigation_does_not_add_timeouts(ev4):
  state, parsers, packer = ev4
  parser = parsers[Bus.pt]
  for frame in range(1, 301):
    receive(state, parsers, frame * .02, [packer.make_can_msg('CRUISE_BUTTONS', parser.bus, {'COUNTER': frame % 16})])
  assert parser.can_valid
  assert not output(state, parser).vehicleNaviAvailable


# Logged EV4 frames, 0000033a--5e9dbab0d4 (2026-11-21 school-zone passes).
EV4_PROFILE_77 = bytes.fromhex('f00c8affffffffff7700000000e0080cffffffffffffffff')
EV4_PROFILE_D7 = bytes.fromhex('80d412ffffffffffd700000000e0080cffffffffffffffff')
EV4_STATUS = {  # (warning byte 10, limit byte 12) -> A-CAN 0x380/24B
  (0, 0): bytes.fromhex('a4d3a9000000200000000012001071000000000000000000'),
  (0, 30): bytes.fromhex('4ce6120000002000000000121e1071000000000000000000'),
  (0, 60): bytes.fromhex('5567f10000002000000000123c1071000000000000000000'),
  (1, 0): bytes.fromhex('2102d1000000200000000112001071000000000000000000'),
  (1, 30): bytes.fromhex('4d1ea40000002000000001121e1071000000000000000000'),
  # 00000320--5f1dce4517 (2026-11-18 motorway, three confirmed section-enforcement entries)
  (0, 100): bytes.fromhex('a6f177000000200000000012641071000000000000000000'),
  (0x10, 100): bytes.fromhex('3d8600000000200000001012641071000000000000000000'),
  (0x1b, 100): bytes.fromhex('6c392a000000200000001b12641071000000000000000000'),
  (0x10, 60): bytes.fromhex('b3257c0000002000000010123c1071000000000000000000'),
}


def school_output(state, parsers):
  ret = SimpleNamespace(speedLimit=0., vEgo=0.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
  return ret


def school_receive(state, parsers, time_s, status=None, profile=None):
  frames = []
  if status is not None:
    frames.append((0x380, EV4_STATUS[status], parsers[Bus.alt].bus))
  if profile is not None:
    frames.append((0x93, profile, parsers[Bus.pt].bus))
  receive(state, parsers, time_s, frames)
  return school_output(state, parsers)


def school_zone_entered(ev4):
  state, parsers, _ = ev4
  state.vehicleNaviSchoolZoneControl = True
  state.controls_ready_count = 122
  # 0x380 shows 30 about 0.6 s before 0x77 (5/5 logged school-zone passes).
  school_receive(state, parsers, 1.0, status=(0, 30))
  assert state.navi_status_380 is parsers[Bus.alt].vl[carstate.CANFD_NAVI_STATUS_MSG]
  ret = school_receive(state, parsers, 1.6, status=(0, 30), profile=EV4_PROFILE_77)
  return state, parsers, ret


def test_ev4_school_zone_confirmed_by_acan_limit(ev4):
  state, parsers, ret = school_zone_entered(ev4)
  # 0x364 stays MapSource=1 on EV4; the A-CAN 30 confirms instead.
  assert ret.schoolZoneActive
  assert ret.speedLimit == 30
  assert state.vehicleNaviSchoolZoneUsesNaviStatus
  assert not state.vehicleNaviSchoolZoneUsesCameraStatus


@pytest.mark.parametrize('status', [None, (0, 0), (0, 60)])
def test_ev4_school_zone_needs_acan_30(ev4, status):
  state, parsers, _ = ev4
  state.vehicleNaviSchoolZoneControl = True
  state.controls_ready_count = 122
  school_receive(state, parsers, 1.0, status=status)
  ret = school_receive(state, parsers, 1.6, status=status, profile=EV4_PROFILE_77)
  assert not ret.schoolZoneActive
  assert not state.vehicleNaviSchoolZoneActive


def test_ev4_acan_30_alone_does_not_activate_school_zone(ev4):
  state, parsers, _ = ev4
  state.vehicleNaviSchoolZoneControl = True
  state.controls_ready_count = 122
  for t in (1.0, 1.5, 2.0):
    ret = school_receive(state, parsers, t, status=(0, 30))
  assert not ret.schoolZoneActive


def test_ev4_school_zone_holds_through_logged_gaps(ev4):
  state, parsers, _ = school_zone_entered(ev4)
  t = 1.6
  # Logged inside-zone gaps: 30 hidden ~4 s without warning, ~7.7 s while
  # the pedestrian warning (code 1) stays on.
  for status, duration in (((0, 0), 4.0), ((1, 30), 5.0), ((1, 0), 7.7), ((0, 30), 2.0)):
    end = t + duration
    while t < end:
      t = round(t + 0.5, 3)
      ret = school_receive(state, parsers, t, status=status)
      assert ret.schoolZoneActive, (status, t)


def test_ev4_school_zone_releases_after_sustained_loss(ev4):
  state, parsers, _ = school_zone_entered(ev4)
  # The release timer starts at the first frame showing limit 0 / no warning.
  lost_start = t = 2.1
  while t < lost_start + 7.5:
    assert school_receive(state, parsers, t, status=(0, 0)).schoolZoneActive, t
    t = round(t + 0.5, 3)
  t = round(lost_start + 8.0, 3)
  assert not school_receive(state, parsers, t, status=(0, 0)).schoolZoneActive
  assert not state.vehicleNaviSchoolZoneActive


def test_ev4_school_zone_releases_on_different_limit(ev4):
  state, parsers, _ = school_zone_entered(ev4)
  ret = school_receive(state, parsers, 2.0, status=(0, 60))
  assert not ret.schoolZoneActive


def test_ev4_school_zone_releases_when_acan_goes_stale(ev4):
  state, parsers, _ = school_zone_entered(ev4)
  ret = school_receive(state, parsers, 1.6 + 1.5)  # no 0x380 for 1.5 s
  assert not ret.schoolZoneActive


def test_ev4_school_zone_new_non_30_zone_profile_clears(ev4):
  state, parsers, _ = school_zone_entered(ev4)
  ret = school_receive(state, parsers, 2.0, status=(0, 60), profile=EV4_PROFILE_D7)
  assert not ret.schoolZoneActive


def test_ev4_school_zone_disabled_by_setting(ev4):
  state, parsers, _ = ev4
  state.vehicleNaviSchoolZoneControl = False
  state.controls_ready_count = 122
  school_receive(state, parsers, 1.0, status=(0, 30))
  ret = school_receive(state, parsers, 1.6, status=(0, 30), profile=EV4_PROFILE_77)
  assert not ret.schoolZoneActive


# 17:50:33 section entry: kind 7, offset 0, 100 km/h (0x157). The identical
# profile also arrives without a 0x380 section alert (17:28:40, not a section).
EV4_PROFILE_SECTION_100 = bytes.fromhex('e20b3affffffffff5701000000e0080cffffffffffffffff')


def section_entered(ev4):
  state, parsers, _ = ev4
  state.controls_ready_count = 122
  # 0x380 shows 0x10 at the section limit ~0.2-0.5 s before kind 7 (3/3 confirmed).
  school_receive(state, parsers, 1.0, status=(0x10, 100))
  ret = school_receive(state, parsers, 1.4, status=(0x10, 100), profile=EV4_PROFILE_SECTION_100)
  return state, parsers, ret


def test_ev4_section_confirmed_by_acan_alert(ev4):
  state, parsers, ret = section_entered(ev4)
  assert ret.vehicleNaviSectionActive
  assert ret.vehicleNaviSpeed == 100
  assert state.vehicleNaviSpeedZoneUsesNaviStatus


@pytest.mark.parametrize('status', [None, (0, 100), (0x10, 60), (0x1b, 100)])
def test_ev4_section_needs_alert_at_same_limit(ev4, status):
  state, parsers, _ = ev4
  state.controls_ready_count = 122
  school_receive(state, parsers, 1.0, status=status)
  ret = school_receive(state, parsers, 1.4, status=status, profile=EV4_PROFILE_SECTION_100)
  assert not ret.vehicleNaviSectionActive
  assert not state.vehicleNaviSpeedZoneActive


def test_ev4_section_alert_alone_does_not_activate(ev4):
  state, parsers, _ = ev4
  state.controls_ready_count = 122
  for t in (1.0, 1.5, 2.0):
    ret = school_receive(state, parsers, t, status=(0x10, 100))
  assert not ret.vehicleNaviSectionActive


def test_ev4_section_holds_while_limit_agrees(ev4):
  state, parsers, _ = section_entered(ev4)
  t = 1.4
  # The alert drops after ~5 s, a later 0x1B notice and an alert-less repeat
  # of the same profile must not end the section (17:50 pass).
  for status, duration, profile in (((0, 100), 10.0, None), ((0x1b, 100), 5.0, None),
                                    ((0, 100), 0.5, EV4_PROFILE_SECTION_100), ((0, 100), 60.0, None)):
    end = t + duration
    while t < end:
      t = round(t + 0.5, 3)
      ret = school_receive(state, parsers, t, status=status, profile=profile)
      profile = None
      assert ret.vehicleNaviSectionActive, (status, t)
      assert ret.vehicleNaviSpeed == 100


def test_ev4_section_releases_on_different_limit(ev4):
  state, parsers, _ = section_entered(ev4)
  ret = school_receive(state, parsers, 2.0, status=(0, 60))
  assert not ret.vehicleNaviSectionActive
  assert not state.vehicleNaviSpeedZoneActive


def test_ev4_section_releases_when_acan_goes_stale(ev4):
  state, parsers, _ = section_entered(ev4)
  ret = school_receive(state, parsers, 1.4 + 1.5)
  assert not ret.vehicleNaviSectionActive


def test_ev4_section_releases_after_sustained_blank_limit(ev4):
  state, parsers, _ = section_entered(ev4)
  lost_start = t = 2.0
  while t < lost_start + 7.5:
    assert school_receive(state, parsers, t, status=(0, 0)).vehicleNaviSectionActive, t
    t = round(t + 0.5, 3)
  assert not school_receive(state, parsers, round(lost_start + 8.0, 3), status=(0, 0)).vehicleNaviSectionActive


# 00000348--52a1230766 (2026-11-22). 0x094 announces the section once, with the
# start camera's 0x093 profile: 16:41:51 offset 1990 m, 397 x 20 m, 90 km/h;
# the driver confirmed the 16:43-16:51 section (7.9 km by odometer).
EV4_SECTION_094_7940 = bytes.fromhex('34a1c8ffffffffffc607f9c60000136e' + 'ff' * 16)
EV4_CURVE_094 = bytes.fromhex('7db8aaffffffffffce07f94f0460006a' + 'ff' * 16)  # type 1 curve slot
EV4_STATUS[(0, 90)] = bytes.fromhex('f210690000002000000000125a1071000000000000000000')


def section_094_receive(state, parsers, time_s, distance, status=(0, 90), proshort=None):
  state.totalDistance = distance
  frames = [(0x380, EV4_STATUS[status], parsers[Bus.alt].bus)] if status is not None else []
  if proshort is not None:
    frames.append((0x94, proshort, parsers[Bus.pt].bus))
  receive(state, parsers, time_s, frames)
  return school_output(state, parsers)


def section_094_announced(ev4):
  state, parsers, _ = ev4
  state.controls_ready_count = 122
  ret = section_094_receive(state, parsers, 1.0, 1000., proshort=EV4_SECTION_094_7940)
  assert state.navi_proshort_094 is parsers[Bus.pt].vl[carstate.CANFD_NAVI_PROSHORT_MSG]
  return state, parsers, ret


def test_ev4_094_decodes_logged_section():
  values = {'PROSHORT_OFFSET': 1990, 'PROSHORT_PATH_INDEX': 8, 'PROSHORT_DISTANCE': 397,
            'PROSHORT_VALUE_0': 0, 'PROSHORT_VALUE_1': 608, 'PROSHORT_PROFILE_TYPE': 16}
  assert carstate.CarState._decode_ev4_navi_section(values) == (1990, 7940, 90, 8)
  assert carstate.CarState._decode_ev4_navi_section({**values, 'PROSHORT_VALUE_1': 544})[2] == 80


@pytest.mark.parametrize('change', [{'PROSHORT_PROFILE_TYPE': 1}, {'PROSHORT_VALUE_0': 2},
                                    {'PROSHORT_VALUE_1': 10}, {'PROSHORT_VALUE_1': 0x80},
                                    {'PROSHORT_DISTANCE': 0}, {'PROSHORT_OFFSET': 0}])
def test_ev4_094_rejects_non_section_profiles(change):
  values = {'PROSHORT_OFFSET': 1990, 'PROSHORT_PATH_INDEX': 8, 'PROSHORT_DISTANCE': 397,
            'PROSHORT_VALUE_0': 0, 'PROSHORT_VALUE_1': 608, 'PROSHORT_PROFILE_TYPE': 16}
  assert carstate.CarState._decode_ev4_navi_section({**values, **change}) is None


def test_ev4_094_section_spans_start_to_end(ev4):
  state, parsers, ret = section_094_announced(ev4)
  assert not ret.vehicleNaviSectionActive  # start camera is still 1990 m ahead
  t = 1.0
  for distance, inside in ((2989., False), (2990., True), (6000., True), (10929., True), (10930., False)):
    t = round(t + 0.5, 3)
    ret = section_094_receive(state, parsers, t, distance)
    assert ret.vehicleNaviSectionActive == inside, distance
    if inside:
      assert ret.vehicleNaviSpeed == 90
  assert state.ev4Section is None


def test_ev4_094_curve_slot_is_not_a_section(ev4):
  state, parsers, _ = ev4
  state.controls_ready_count = 122
  section_094_receive(state, parsers, 1.0, 1000., proshort=EV4_CURVE_094)
  assert state.ev4Section is None
  assert not section_094_receive(state, parsers, 1.5, 3000.).vehicleNaviSectionActive


def test_ev4_094_section_kept_through_different_approach_limit(ev4):
  state, parsers, _ = ev4
  state.controls_ready_count = 122
  # 16:11:03 / 16:57:59 / 17:31:58: announced while still on a 40/90/70 road.
  section_094_receive(state, parsers, 1.0, 1000., status=(0, 60), proshort=EV4_SECTION_094_7940)
  t = 1.0
  for _ in range(20):
    t = round(t + 0.5, 3)
    assert not section_094_receive(state, parsers, t, 2000., status=(0, 60)).vehicleNaviSectionActive
  assert state.ev4Section is not None
  assert section_094_receive(state, parsers, t + 0.5, 3000.).vehicleNaviSectionActive


def test_ev4_094_section_survives_blank_and_brief_other_limit(ev4):
  state, parsers, _ = section_094_announced(ev4)
  # Inside: 0x380 blanks its limit, and a ramp limit flickers for <3 s
  # (suspended meanwhile, never capped at the wrong road's limit).
  t, distance = 1.0, 3000.
  for status in [(0, 0)] * 10 + [(0, 60)] * 5 + [(0, 90)] * 2:
    t = round(t + 0.5, 3)
    distance += 10.
    ret = section_094_receive(state, parsers, t, distance, status=status)
    assert ret.vehicleNaviSectionActive == (status != (0, 60)), (t, status)
  assert state.ev4Section is not None


def test_ev4_094_section_drops_when_leaving_the_road(ev4):
  state, parsers, _ = section_094_announced(ev4)
  # 16:15:17: the driver took a 60 km/h exit; the start point is then reached
  # on that other road, which suspends and then drops the section.
  t = 1.0
  for _ in range(6):  # first 60 past the start at 1.5 s; still held at 4.0 s
    t = round(t + 0.5, 3)
    assert not section_094_receive(state, parsers, t, 3000., status=(0, 60)).vehicleNaviSectionActive
  assert state.ev4Section is not None
  section_094_receive(state, parsers, 4.5, 3000., status=(0, 60))
  assert state.ev4Section is None
  assert not section_094_receive(state, parsers, 5.0, 4000.).vehicleNaviSectionActive


def test_ev4_094_section_needs_navi_can_control(ev4):
  state, parsers, _ = section_094_announced(ev4)
  state.vehicleNaviCanControl = 0
  assert not section_094_receive(state, parsers, 1.5, 3000.).vehicleNaviSectionActive


def test_ev4_094_section_cleared_by_route_reset(ev4):
  state, parsers, _ = section_094_announced(ev4)
  state._clear_vehicle_navi_events()
  assert not section_094_receive(state, parsers, 1.5, 3000.).vehicleNaviSectionActive


# Real logged EV4 bus 0 0x363 frames (16B):
# - avg=0 during Route 348 S2 (POS_OFFSET=12, POS_RANGE_AVG_SPEED=0)
# - avg=510 (0x1FE) cold-boot invalid from 0000031f--0
EV4_POS_363_ZERO = bytes.fromhex('10f88600000000000c0009403092d004')
EV4_POS_363_BOOT_510 = bytes.fromhex('32b20000000000000000c03f00000000')
# EV9 0x4B4 active payload (0c00454b3092d08c, POS_RANGE_AVG_SPEED=90) in CANFD 0x363 wrapper
EV4_POS_363_AVG_90 = bytes.fromhex('00000000000000000c00454b3092d08c')
# Real EV4 bus 0 0x093 frames:
# - end90: Route 348 seg 49 t=3279.81, kind=0 90 km/h @ 1998 m (section end camera)
# - slot1: Route 348 seg 53 t=3523.60, slot 0 = ff*8, slot 1 = kind=2 40 km/h @ 840 m
EV4_PROFILE_093_END90 = bytes.fromhex('e61a72ffffffffff30010000cee7080cffffffffffffffff')
EV4_PROFILE_093_SLOT1_ONLY = bytes.fromhex('62c676ffffffffffffffffffffffffff9200000048e30904')


def _hda_frame(packer, bus, limit_kph, map_source=1):
  return packer.make_can_msg(carstate.CANFD_HDA_INFO_MSG, bus, {
    'LinkClass': 1,
    'SPEED_LIMIT': limit_kph,
    'CountryCode': 410,
    'MapSource': map_source,
  })


def _pos_363_receive(state, parsers, time_s, distance, frame_363, *, speed=90., status=None):
  state.totalDistance = distance
  frames = [(0x363, frame_363, parsers[Bus.pt].bus)] if frame_363 is not None else []
  if status is not None:
    frames.append((0x380, EV4_STATUS[status], parsers[Bus.alt].bus))
  receive(state, parsers, time_s, frames)
  ret = SimpleNamespace(speedLimit=speed, vEgo=20.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
  return ret


def test_ev4_363_position_dbc_ignores_zero_and_boot_invalid_and_keeps_094_and_380(ev4):
  state, parsers, _ = ev4
  state.controls_ready_count = 122
  parser = parsers[Bus.pt]

  ret = _pos_363_receive(state, parsers, 1.0, 100., EV4_POS_363_ZERO)
  assert state.navi_position_4b4 is parser.vl[carstate.CANFD_NAVI_POSITION_MSG]
  assert state.navi_position_4b4['POS_OFFSET'] == 12
  assert state.navi_position_4b4['POS_RANGE_AVG_SPEED'] == 0
  assert not ret.vehicleNaviSectionActive

  ret = _pos_363_receive(state, parsers, 1.2, 105., EV4_POS_363_BOOT_510)
  assert state.navi_position_4b4['POS_RANGE_AVG_SPEED'] == 510
  assert not ret.vehicleNaviSectionActive

  # Streaming avg=0 on 0x363 must never clear an active 0x094 section.
  section_094_receive(state, parsers, 1.5, 1000., proshort=EV4_SECTION_094_7940)
  ret = _pos_363_receive(state, parsers, 2.0, 3500., EV4_POS_363_ZERO, speed=0., status=(0, 90))
  assert ret.vehicleNaviSectionActive
  assert ret.vehicleNaviSpeed == 90
  assert state.ev4Section is not None

  # Nor may avg=0 clear an active A-CAN 0x380 kind-7 section.
  state.ev4Section = None
  school_receive(state, parsers, 2.2, status=(0x10, 100))
  school_receive(state, parsers, 2.6, status=(0x10, 100), profile=EV4_PROFILE_SECTION_100)
  ret = _pos_363_receive(state, parsers, 3.0, 3520., EV4_POS_363_ZERO, speed=0., status=(0, 100))
  assert ret.vehicleNaviSectionActive
  assert ret.vehicleNaviSpeed == 100


def test_ev4_363_range_average_activates_overrides_and_releases(ev4, monkeypatch):
  state, parsers, _ = ev4
  state.controls_ready_count = 122

  # Active 0x094 section takes backseat when 0x363 provides authoritative range average,
  # and both release cleanly when 0x363 drops back to 0 near section end.
  section_094_receive(state, parsers, 1.0, 1000., proshort=EV4_SECTION_094_7940)
  assert _pos_363_receive(state, parsers, 1.5, 3000., EV4_POS_363_ZERO, speed=0., status=(0, 90)).vehicleNaviSectionActive

  ret = _pos_363_receive(state, parsers, 2.0, 3050., EV4_POS_363_AVG_90, speed=90.)
  assert ret.vehicleNaviSectionActive
  assert ret.vehicleNaviSpeed == 90
  assert state.vehicleNaviSpeedZoneUsesPosition

  ret = _pos_363_receive(state, parsers, 2.5, 10880., EV4_POS_363_ZERO, speed=90.)
  assert not ret.vehicleNaviSectionActive
  assert not state.vehicleNaviSpeedZoneUsesPosition
  assert state.ev4Section is None

  # 0x363 timeout releases the position-latched section.
  ret = _pos_363_receive(state, parsers, 3.0, 12000., EV4_POS_363_AVG_90, speed=90.)
  assert ret.vehicleNaviSectionActive
  assert _pos_363_receive(state, parsers, 3.8, 12020., None, speed=90.).vehicleNaviSectionActive
  assert not _pos_363_receive(state, parsers, 4.1, 12030., None, speed=90.).vehicleNaviSectionActive

  # PV5 (canfd_wrapped_navi) also registers CANFD_NAVI_POSITION_363 and honors avg > 0.
  params = Mock()
  params.get_int.return_value = 0
  params.get_bool.side_effect = lambda key: key in ('ControlsReady', 'VehicleNaviSectionAvgControl')
  params.get.return_value = '{0: {}, 1: {}, 2: {}}'
  monkeypatch.setattr(carstate, 'Params', lambda: params)
  monkeypatch.setattr(hyundaicanfd, 'Params', lambda: params)
  pv5_cp = structs.CarParams(carFingerprint=CAR.KIA_PV5,
                             flags=int(HyundaiFlags.CANFD | HyundaiFlags.EV | HyundaiFlags.CANFD_CAMERA_SCC),
                             safetyConfigs=[{}])
  pv5_state = carstate.CarState(pv5_cp)
  pv5_state.is_metric = True
  pv5_state.vehicleNaviCanControl = 1
  pv5_parsers = pv5_state.get_can_parsers(pv5_cp)
  for p in pv5_parsers.values():
    p.controls_ready = True
  pv5_state.controls_ready_count = 122
  assert _pos_363_receive(pv5_state, pv5_parsers, 1.0, 100., EV4_POS_363_AVG_90, speed=90.).vehicleNaviSectionActive
  assert not _pos_363_receive(pv5_state, pv5_parsers, 1.5, 120., EV4_POS_363_ZERO, speed=90.).vehicleNaviSectionActive


def test_ev4_093_end_camera_snap_and_filters(ev4):
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus

  section_094_receive(state, parsers, 1.0, 1000., proshort=EV4_SECTION_094_7940)
  assert state.ev4Section['end'] == 10930.

  # Mid-section 90 km/h kind=3 mobile camera near end, wrong-speed kind=0, and far kind=0 must NOT snap.
  state.totalDistance = 10000.
  ignored_frames = [
    packer.make_can_msg(carstate.CANFD_NAVI_PROFILE_MSG, bus,
                        {'PROLONG_VALUE': 0x133, 'PROLONG_OFFSET': 880, 'PROLONG_CYCLIC_COUNTER': 1, 'PROLONG_PROFILE_TYPE': 16}),
    packer.make_can_msg(carstate.CANFD_NAVI_PROFILE_MSG, bus,
                        {'PROLONG_VALUE': 0x110, 'PROLONG_OFFSET': 890, 'PROLONG_CYCLIC_COUNTER': 2, 'PROLONG_PROFILE_TYPE': 16}),
    packer.make_can_msg(carstate.CANFD_NAVI_PROFILE_MSG, bus,
                        {'PROLONG_VALUE': 0x130, 'PROLONG_OFFSET': 400, 'PROLONG_CYCLIC_COUNTER': 3, 'PROLONG_PROFILE_TYPE': 16}),
  ]
  for i, frame in enumerate(ignored_frames):
    receive(state, parsers, 2.0 + i * 0.2, [frame])
    school_output(state, parsers)
  assert state.ev4Section['end'] == 10930.
  assert not state.ev4Section['end_snapped']

  # Too close to start (<= start + 500 m) cannot snap either.
  state.totalDistance = 3000.
  receive(state, parsers, 3.0, [packer.make_can_msg(carstate.CANFD_NAVI_PROFILE_MSG, bus, {
    'PROLONG_VALUE': 0x130, 'PROLONG_OFFSET': 400, 'PROLONG_CYCLIC_COUNTER': 0, 'PROLONG_PROFILE_TYPE': 16})])
  school_output(state, parsers)
  assert state.ev4Section['end'] == 10930.

  # Real logged 0x093 kind=0 90 km/h @ 1998 m from d=8880 -> target=10878 (52 m before 10930).
  state.totalDistance = 8880.
  receive(state, parsers, 4.0, [(0x93, EV4_PROFILE_093_END90, bus)])
  school_output(state, parsers)
  assert state.ev4Section['end'] == 10878.
  assert state.ev4Section['end_snapped']
  assert section_094_receive(state, parsers, 4.5, 10877.).vehicleNaviSectionActive
  assert not section_094_receive(state, parsers, 5.0, 10878.).vehicleNaviSectionActive


def test_ev4_364_mapsource_falling_syncs_start_and_end(ev4):
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus

  section_094_receive(state, parsers, 1.0, 1000., proshort=EV4_SECTION_094_7940)  # start=2990, end=10930

  # Start approach: MapSource=2 at 2960, drops 2->1 at 2975 (15 m before 2990).
  state.totalDistance = 2960.
  receive(state, parsers, 1.5, [_hda_frame(packer, bus, 90, map_source=2)])
  assert not state._update_vehicle_navi_events(parsers[Bus.pt], SimpleNamespace(speedLimit=90., vEgo=20.), True, parsers[Bus.alt])
  state.totalDistance = 2975.
  receive(state, parsers, 2.0, [_hda_frame(packer, bus, 90, map_source=1)])
  ret = SimpleNamespace(speedLimit=90., vEgo=20.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
  assert state.ev4Section['start'] == 2975.
  assert state.ev4Section['end'] == 10915.
  assert state.ev4Section['entered']
  assert ret.vehicleNaviSectionActive

  # Mid-section MapSource 2->1 at d=5000 must NOT end the section.
  state.totalDistance = 4900.
  receive(state, parsers, 2.5, [_hda_frame(packer, bus, 90, map_source=2)])
  state._update_vehicle_navi_events(parsers[Bus.pt], SimpleNamespace(speedLimit=90., vEgo=20.), True, parsers[Bus.alt])
  state.totalDistance = 5000.
  receive(state, parsers, 3.0, [_hda_frame(packer, bus, 90, map_source=1)])
  ret = SimpleNamespace(speedLimit=90., vEgo=20.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
  assert ret.vehicleNaviSectionActive
  assert state.ev4Section is not None

  # End camera MapSource 2->1 at d=10865 (50 m before 10915) finishes immediately.
  state.totalDistance = 10700.
  receive(state, parsers, 3.5, [_hda_frame(packer, bus, 90, map_source=2)])
  state._update_vehicle_navi_events(parsers[Bus.pt], SimpleNamespace(speedLimit=90., vEgo=20.), True, parsers[Bus.alt])
  state.totalDistance = 10865.
  receive(state, parsers, 4.0, [_hda_frame(packer, bus, 90, map_source=1)])
  ret = SimpleNamespace(speedLimit=90., vEgo=20.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
  assert not ret.vehicleNaviSectionActive
  assert state.ev4Section is None


def test_ev4_093_slot1_decodes_logged_frame_and_queues_camera(ev4):
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus

  # Logged EV4_PROFILE_093_SLOT1_ONLY has path_index=9 (off-path branch camera): decoded, then filtered out.
  decoded_slot1 = carstate.CarState._decode_canfd_profile_slot1(EV4_PROFILE_093_SLOT1_ONLY)
  assert decoded_slot1 is not None and decoded_slot1['PROLONG_PATH_INDEX'] == 9
  state.totalDistance = 200.
  receive(state, parsers, 1.0, [(0x93, EV4_PROFILE_093_SLOT1_ONLY, bus)])
  school_output(state, parsers)
  assert state.vehicleNaviEvents == []

  # Mainline path_index=8 camera in slot 1 IS queued cleanly.
  slot1_mainline = bytes.fromhex('62c676ffffffffffffffffffffffffff9200000048e30804')
  receive(state, parsers, 1.5, [(0x93, slot1_mainline, bus)])
  school_output(state, parsers)
  assert len(state.vehicleNaviEvents) == 1
  assert state.vehicleNaviEvents[0] == {'type': 'camera', 'speed': 40, 'kind': 2, 'target': 1040.0}

  # Zero-padded slot 1 (from CANPacker single-slot msg) is ignored cleanly.
  state.vehicleNaviEvents.clear()
  receive(state, parsers, 2.0, [packer.make_can_msg(carstate.CANFD_NAVI_PROFILE_MSG, bus, {
    'PROLONG_VALUE': 0xffffffff, 'PROLONG_OFFSET': 8191, 'PROLONG_PROFILE_TYPE': 31})])
  school_output(state, parsers)
  assert state.vehicleNaviEvents == []


def test_ev4_094_queues_back_to_back_next_section(ev4):
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus

  section_094_receive(state, parsers, 1.0, 1000., proshort=EV4_SECTION_094_7940)  # A: 2990..10930, 90 kph
  assert section_094_receive(state, parsers, 1.5, 3000.).vehicleNaviSectionActive

  # Approaching A's end at d=9000, announce B starting at 9000 + 1990 = 10990 (80 kph, 6520 m).
  next_094 = packer.make_can_msg(carstate.CANFD_NAVI_PROSHORT_MSG, bus, {
    'PROSHORT_OFFSET': 1990, 'PROSHORT_PATH_INDEX': 8, 'PROSHORT_DISTANCE': 326,
    'PROSHORT_VALUE_0': 0, 'PROSHORT_VALUE_1': 17 << 5, 'PROSHORT_PROFILE_TYPE': 16})[1]
  ret = section_094_receive(state, parsers, 2.0, 9000., proshort=next_094)
  assert ret.vehicleNaviSectionActive and ret.vehicleNaviSpeed == 90
  assert state.ev4NextSection is not None and state.ev4NextSection['speed'] == 80

  # Exiting A promotes B without activating early before 10990.
  ret = section_094_receive(state, parsers, 2.5, 10930.)
  assert not ret.vehicleNaviSectionActive
  assert state.ev4Section is not None and state.ev4Section['speed'] == 80
  assert state.ev4NextSection is None

  # Entering B at 10990 activates 80 kph cap.
  ret = section_094_receive(state, parsers, 3.0, 10990., status=(0, 0))
  assert ret.vehicleNaviSectionActive and ret.vehicleNaviSpeed == 80


def test_ev4_364_limit_mismatch_fallback_drops_section_when_380_blank(ev4):
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus

  section_094_receive(state, parsers, 1.0, 1000., proshort=EV4_SECTION_094_7940)
  assert section_094_receive(state, parsers, 1.5, 3000., status=(0, 90)).vehicleNaviSectionActive

  # 0x380 blanks limit to 0 on exit ramp, while fresh 0x364 switches SPEED_LIMIT to 60.
  state.totalDistance = 3100.
  t = 2.0
  for step in range(6):
    t = round(2.0 + step * 0.5, 2)
    receive(state, parsers, t, [(0x380, EV4_STATUS[(0, 0)], parsers[Bus.alt].bus), _hda_frame(packer, bus, 60)])
    assert not school_output(state, parsers).vehicleNaviSectionActive
  assert state.ev4Section is not None  # < 3 s elapsed (2.0..4.5 = 2.5 s)

  receive(state, parsers, 5.0, [(0x380, EV4_STATUS[(0, 0)], parsers[Bus.alt].bus), _hda_frame(packer, bus, 60)])
  assert not school_output(state, parsers).vehicleNaviSectionActive
  assert state.ev4Section is None


def test_ev4_363_zero_does_not_latch_unconfirmed_kind7(ev4):
  state, parsers, _ = ev4
  state.controls_ready_count = 122

  _pos_363_receive(state, parsers, 1.0, 100., EV4_POS_363_ZERO, speed=100.)
  for time_s, cam_active in ((1.4, False), (1.8, True)):
    receive(state, parsers, time_s, [(0x93, EV4_PROFILE_SECTION_100, parsers[Bus.pt].bus),
                                     (0x363, EV4_POS_363_ZERO, parsers[Bus.pt].bus)])
    ret = SimpleNamespace(speedLimit=100. if cam_active else 0., vEgo=20.)
    state._update_vehicle_navi_events(parsers[Bus.pt], ret, cam_active, parsers[Bus.alt])
    assert not ret.vehicleNaviSectionActive
    assert not state.vehicleNaviSpeedZoneActive


def test_ev4_route_reset_keeps_entered_section_but_clears_unentered_and_next(ev4):
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus
  reset_raw = (2 << 22) | (1 << 24)
  reset_msg = lambda: packer.make_can_msg(
    carstate.CANFD_NAVI_SEGMENT_MSG, bus, {f'BYTE_{i + 1}': (reset_raw >> (8 * i)) & 255 for i in range(8)})

  # Before entry, CalculatedRoute == 2 still clears the pending announcement.
  section_094_receive(state, parsers, 1.0, 1000., proshort=EV4_SECTION_094_7940)
  assert state.ev4Section is not None and not state.ev4Section['entered']
  receive(state, parsers, 1.2, [reset_msg()])
  assert not school_output(state, parsers).vehicleNaviSectionActive
  assert state.ev4Section is None

  # Once entered (e.g., tunnel GPS re-anchor), CalculatedRoute == 2 preserves ev4Section
  # while still dropping any queued ev4NextSection.
  section_094_receive(state, parsers, 2.0, 1000., proshort=EV4_SECTION_094_7940)
  assert section_094_receive(state, parsers, 2.5, 3000.).vehicleNaviSectionActive
  next_094 = packer.make_can_msg(carstate.CANFD_NAVI_PROSHORT_MSG, bus, {
    'PROSHORT_OFFSET': 1990, 'PROSHORT_PATH_INDEX': 8, 'PROSHORT_DISTANCE': 326,
    'PROSHORT_VALUE_0': 0, 'PROSHORT_VALUE_1': 17 << 5, 'PROSHORT_PROFILE_TYPE': 16})[1]
  assert section_094_receive(state, parsers, 3.0, 9000., proshort=next_094).vehicleNaviSectionActive
  assert state.ev4NextSection is not None

  state.totalDistance = 9050.
  receive(state, parsers, 3.5, [reset_msg(), (0x380, EV4_STATUS[(0, 90)], parsers[Bus.alt].bus)])
  ret = school_output(state, parsers)
  assert ret.vehicleNaviSectionActive
  assert ret.vehicleNaviSpeed == 90
  assert state.ev4Section is not None and state.ev4Section['entered']
  assert state.ev4NextSection is None


def test_ev4_section_end_clears_matching_380_kind7_zone(ev4):
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus

  sec_100 = packer.make_can_msg(carstate.CANFD_NAVI_PROSHORT_MSG, bus, {
    'PROSHORT_OFFSET': 1990, 'PROSHORT_PATH_INDEX': 8, 'PROSHORT_DISTANCE': 397,
    'PROSHORT_VALUE_0': 0, 'PROSHORT_VALUE_1': 21 << 5, 'PROSHORT_PROFILE_TYPE': 16})[1]
  section_094_receive(state, parsers, 1.0, 1000., status=(0, 100), proshort=sec_100)  # 2990..10930
  assert section_094_receive(state, parsers, 1.5, 3000., status=(0, 100)).vehicleNaviSectionActive

  # Late-section repeat of 0x380 0x10 + 0x093 kind=7 at the same 100 km/h limit.
  state.totalDistance = 10500.
  receive(state, parsers, 2.0, [(0x380, EV4_STATUS[(0x10, 100)], parsers[Bus.alt].bus)])
  school_output(state, parsers)
  receive(state, parsers, 2.2, [(0x380, EV4_STATUS[(0x10, 100)], parsers[Bus.alt].bus),
                                (0x93, EV4_PROFILE_SECTION_100, bus)])
  ret = school_output(state, parsers)
  assert ret.vehicleNaviSectionActive and ret.vehicleNaviSpeed == 100
  assert state.vehicleNaviSpeedZoneUsesNaviStatus

  # Advancing past the section endpoint releases both ev4Section and matching kind-7 latch
  # even if 0x380 stays at highway limit (0, 100).
  ret = section_094_receive(state, parsers, 2.5, 10930., status=(0, 100))
  assert state.ev4Section is None
  assert not ret.vehicleNaviSectionActive
  assert not state.vehicleNaviSpeedZoneActive


def test_ev4_094_start_does_not_activate_early_on_kind7_and_holds_after_mapsource_drop(ev4):
  """Regression for 0000034e--2b1a03be10 (2026-11-27): 0x094 5560m 80kph announced at -1996m,
  0x364 MapSource=2 + unconfirmed 0x093 kind=7 at -622m must NOT activate section early,
  then MapSource 2->1 at start activates and holds 80 kph across the section."""
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus

  ev4_094_5560_80 = bytes.fromhex('0000000000000000cc07798b0000116a' + 'ff' * 16)
  ev4_093_kind7_80 = packer.make_can_msg(carstate.CANFD_NAVI_PROFILE_MSG, bus, {
    'PROLONG_VALUE': 0x117, 'PROLONG_OFFSET': 0, 'PROLONG_CYCLIC_COUNTER': 1, 'PROLONG_PATH_INDEX': 8, 'PROLONG_PROFILE_TYPE': 16})
  section_094_receive(state, parsers, 1.0, 4375.5, status=(0, 100), proshort=ev4_094_5560_80)
  assert state.ev4Section is not None and state.ev4Section['speed'] == 80

  # 622 m before start: MapSource=2 + unconfirmed kind=7 must NOT activate section early.
  state.totalDistance = 5749.9
  receive(state, parsers, 2.0, [_hda_frame(packer, bus, 80, map_source=2), ev4_093_kind7_80])
  ret = SimpleNamespace(speedLimit=80., vEgo=21.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, True, parsers[Bus.alt])
  assert not ret.vehicleNaviSectionActive
  assert not state.vehicleNaviSpeedZoneActive

  # Start camera passage (-2.3 m): MapSource 2->1 syncs start and holds 80 kph section.
  state.totalDistance = 6369.2
  receive(state, parsers, 3.0, [_hda_frame(packer, bus, 80, map_source=1)])
  ret = SimpleNamespace(speedLimit=80., vEgo=21.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
  assert ret.vehicleNaviSectionActive
  assert ret.vehicleNaviSpeed == 80

  # Still inside section 1 km past start.
  state.totalDistance = 7369.2
  receive(state, parsers, 4.0, [_hda_frame(packer, bus, 80, map_source=1)])
  ret = SimpleNamespace(speedLimit=80., vEgo=21.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
  assert ret.vehicleNaviSectionActive
  assert ret.vehicleNaviSpeed == 80

  # Respects VehicleNaviSectionAvgControl == False suppression.
  state.speedcamSectionAvgControl = False
  ret = SimpleNamespace(speedLimit=80., vEgo=21.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
  assert not ret.vehicleNaviSectionActive


def _hda_lc_frame(packer, bus, limit_kph, map_source=1, link_class=1):
  return packer.make_can_msg(carstate.CANFD_HDA_INFO_MSG, bus, {
    'LinkClass': link_class,
    'SPEED_LIMIT': limit_kph,
    'CountryCode': 410,
    'MapSource': map_source,
  })


def test_ev4_094_ignores_section_when_live_364_never_saw_start_camera(ev4):
  """If 0x094 announced a section but the car merged/bypassed around the start gate
  (live 0x364 approached start without MapSource=2), section control MUST NOT activate."""
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus

  section_094_receive(state, parsers, 1.0, 1000., proshort=EV4_SECTION_094_7940)  # start=2990, end=10930
  # Live 0x364 streaming MapSource=1 during approach (no start camera warning).
  for i, dist in enumerate((2600., 2800., 2950., 2995., 3100.)):
    state.totalDistance = dist
    receive(state, parsers, 2.0 + i * 0.5, [_hda_lc_frame(packer, bus, 90, map_source=1, link_class=1)])
    ret = SimpleNamespace(speedLimit=90., vEgo=25.)
    state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
    assert not ret.vehicleNaviSectionActive

  # Past start + sync margin without ever seeing start camera -> section dropped cleanly.
  state.totalDistance = 3200.
  receive(state, parsers, 5.0, [_hda_lc_frame(packer, bus, 90, map_source=1, link_class=1)])
  ret = SimpleNamespace(speedLimit=90., vEgo=25.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
  assert not ret.vehicleNaviSectionActive
  assert state.ev4Section is None


def test_ev4_kind7_380_requires_start_camera_pass_when_364_live(ev4):
  """Regression for 00000356--8, 0000035d--22, 0000035d--92..93 and mid-section merges:
  with live 0x364, 0x380 0x10 + 0x093 kind=7 without passing a start camera must NOT latch."""
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus

  # Case 1: Non-section road / mid-section ramp merge (LinkClass 2 -> 1, MapSource=1).
  state.totalDistance = 100.
  receive(state, parsers, 1.0, [_hda_lc_frame(packer, bus, 60, map_source=1, link_class=2)])
  state._update_vehicle_navi_events(parsers[Bus.pt], SimpleNamespace(speedLimit=60., vEgo=15.), False, parsers[Bus.alt])

  state.totalDistance = 160.
  receive(state, parsers, 2.0, [
    _hda_lc_frame(packer, bus, 100, map_source=1, link_class=1),
    (0x380, EV4_STATUS[(0x10, 100)], parsers[Bus.alt].bus),
  ])
  state._update_vehicle_navi_events(parsers[Bus.pt], SimpleNamespace(speedLimit=100., vEgo=22.), False, parsers[Bus.alt])

  state.totalDistance = 170.
  receive(state, parsers, 2.4, [
    _hda_lc_frame(packer, bus, 100, map_source=1, link_class=1),
    (0x380, EV4_STATUS[(0x10, 100)], parsers[Bus.alt].bus),
    (0x93, EV4_PROFILE_SECTION_100, bus),
  ])
  ret = SimpleNamespace(speedLimit=100., vEgo=22.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
  assert not ret.vehicleNaviSectionActive
  assert not state.vehicleNaviSpeedZoneActive

  # Case 2: Approaching start camera (MapSource=2 still ON, not yet passed; e.g. 0000035d--22 exit ramp)
  # must also NOT prematurely latch on 0x380 0x10 + kind=7.
  state.totalDistance = 500.
  receive(state, parsers, 10.0, [
    _hda_lc_frame(packer, bus, 100, map_source=2, link_class=1),
    (0x380, EV4_STATUS[(0x10, 100)], parsers[Bus.alt].bus),
  ])
  state._update_vehicle_navi_events(parsers[Bus.pt], SimpleNamespace(speedLimit=100., vEgo=22.), True, parsers[Bus.alt])
  state.totalDistance = 510.
  receive(state, parsers, 10.4, [
    _hda_lc_frame(packer, bus, 100, map_source=2, link_class=1),
    (0x380, EV4_STATUS[(0x10, 100)], parsers[Bus.alt].bus),
    (0x93, EV4_PROFILE_SECTION_100, bus),
  ])
  ret2 = SimpleNamespace(speedLimit=100., vEgo=22.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret2, True, parsers[Bus.alt])
  assert not ret2.vehicleNaviSectionActive

  # Case 3: Genuine start camera pass (MapSource 2 -> 1) followed immediately by 0x380 0x10 + kind=7 DOES latch.
  state.totalDistance = 650.
  receive(state, parsers, 15.0, [
    _hda_lc_frame(packer, bus, 100, map_source=1, link_class=1),
    (0x380, EV4_STATUS[(0x10, 100)], parsers[Bus.alt].bus),
  ])
  state._update_vehicle_navi_events(parsers[Bus.pt], SimpleNamespace(speedLimit=100., vEgo=22.), False, parsers[Bus.alt])
  state.totalDistance = 660.
  receive(state, parsers, 15.4, [
    _hda_lc_frame(packer, bus, 100, map_source=1, link_class=1),
    (0x380, EV4_STATUS[(0x10, 100)], parsers[Bus.alt].bus),
    (0x93, EV4_PROFILE_SECTION_100, bus),
  ])
  ret3 = SimpleNamespace(speedLimit=100., vEgo=22.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret3, False, parsers[Bus.alt])
  assert ret3.vehicleNaviSectionActive
  assert ret3.vehicleNaviSpeed == 100


def test_ev4_ramp_merge_before_start_gate_still_activates_section(ev4):
  """Regression for 0000035d--125..127: merging from IC ramp BEFORE the start gate,
  then seeing MapSource=2 start camera, activates section enforcement normally."""
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus

  # Announced on approach road (lc=5), then IC ramp (lc=2) -> freeway (lc=1) BEFORE start gate.
  state.totalDistance = 1000.
  receive(state, parsers, 1.0, [
    _hda_lc_frame(packer, bus, 60, map_source=1, link_class=5),
    (0x94, EV4_SECTION_094_7940, bus),
  ])
  state._update_vehicle_navi_events(parsers[Bus.pt], SimpleNamespace(speedLimit=60., vEgo=18.), False, parsers[Bus.alt])

  state.totalDistance = 1800.
  receive(state, parsers, 20.0, [_hda_lc_frame(packer, bus, 60, map_source=1, link_class=2)])
  state._update_vehicle_navi_events(parsers[Bus.pt], SimpleNamespace(speedLimit=60., vEgo=18.), False, parsers[Bus.alt])

  state.totalDistance = 2100.
  receive(state, parsers, 30.0, [_hda_lc_frame(packer, bus, 90, map_source=1, link_class=1)])
  state._update_vehicle_navi_events(parsers[Bus.pt], SimpleNamespace(speedLimit=90., vEgo=24.), False, parsers[Bus.alt])

  # Start camera warning approaches and passes at d=2990.
  state.totalDistance = 2600.
  receive(state, parsers, 45.0, [_hda_lc_frame(packer, bus, 90, map_source=2, link_class=1)])
  state._update_vehicle_navi_events(parsers[Bus.pt], SimpleNamespace(speedLimit=90., vEgo=24.), True, parsers[Bus.alt])

  state.totalDistance = 2990.
  receive(state, parsers, 60.0, [
    _hda_lc_frame(packer, bus, 90, map_source=1, link_class=1),
    (0x380, EV4_STATUS[(0, 90)], parsers[Bus.alt].bus),
  ])
  ret = SimpleNamespace(speedLimit=90., vEgo=24.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
  assert ret.vehicleNaviSectionActive
  assert ret.vehicleNaviSpeed == 90


def test_ev4_363_mid_section_merge_ignores_section_but_keeps_end_camera(ev4):
  """Merging from an IC ramp straight into an active 0x363 range-avg section without
  passing a start gate ignores section-avg control while still decelerating for the end camera."""
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus

  # 1. On IC ramp (lc=2, MapSource=1, avg=0).
  state.totalDistance = 100.
  receive(state, parsers, 1.0, [
    _hda_lc_frame(packer, bus, 40, map_source=1, link_class=2),
    (0x363, EV4_POS_363_ZERO, bus),
  ])
  ret_ramp = SimpleNamespace(speedLimit=40., vEgo=15.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret_ramp, False, parsers[Bus.alt])
  assert not ret_ramp.vehicleNaviSectionActive

  # 2. Merge directly into mid-section (lc=1, MapSource=2, avg=90 simultaneously -> no start camera pass!).
  state.totalDistance = 150.
  receive(state, parsers, 3.0, [
    _hda_lc_frame(packer, bus, 90, map_source=2, link_class=1),
    (0x363, EV4_POS_363_AVG_90, bus),
  ])
  ret_merge = SimpleNamespace(speedLimit=90., vEgo=25.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret_merge, True, parsers[Bus.alt])
  state.update_speed_limit(ret_merge, True, distance_time_changed=False)
  assert state.vehicleNaviSectionMergeIgnored
  assert not ret_merge.vehicleNaviSectionActive
  assert not ret_merge.vehicleNaviActive
  assert ret_merge.speedLimitDistance == 0.0

  # 3. Approaching end camera inside the merged section -> end camera DOES decelerate normally.
  state.totalDistance = 2000.
  state.vehicleNaviEvents = [{'type': 'camera', 'speed': 90, 'kind': 0, 'target': 2300.0}]
  receive(state, parsers, 75.0, [
    _hda_lc_frame(packer, bus, 90, map_source=2, link_class=1),
    (0x363, EV4_POS_363_AVG_90, bus),
  ])
  ret_end = SimpleNamespace(speedLimit=90., vEgo=25.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret_end, True, parsers[Bus.alt])
  state.update_speed_limit(ret_end, True, distance_time_changed=False)
  assert not ret_end.vehicleNaviSectionActive
  assert ret_end.vehicleNaviActive
  assert ret_end.speedLimitDistance == pytest.approx(300.0 - 25.0 * carstate.DT_CTRL)

  # 4. After exiting section (avg=0), ignore flag clears for future sections.
  state.totalDistance = 2350.
  receive(state, parsers, 90.0, [
    _hda_lc_frame(packer, bus, 90, map_source=1, link_class=1),
    (0x363, EV4_POS_363_ZERO, bus),
  ])
  ret_exit = SimpleNamespace(speedLimit=90., vEgo=25.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret_exit, False, parsers[Bus.alt])
  assert not state.vehicleNaviSectionMergeIgnored
  assert not ret_exit.vehicleNaviSectionActive


def test_ev4_atc_controlled_access_requires_fresh_road_evidence(ev4):
  state, parsers, packer = ev4
  parser = parsers[Bus.pt]
  state.controls_ready_count = 122
  receive(state, parsers, 1., [_hda_lc_frame(packer, parser.bus, 100)])
  assert output(state, parser).vehicleNaviControlledAccessRoad

  receive(state, parsers, 4.)
  assert not output(state, parser).vehicleNaviControlledAccessRoad

  segment = (8 << 13) | (1 << 22) | (2 << 24)
  receive(state, parsers, 5., [
    _hda_lc_frame(packer, parser.bus, 80, link_class=0),
    packer.make_can_msg(carstate.CANFD_NAVI_SEGMENT_MSG, parser.bus,
                        {f'BYTE_{i+1}': (segment >> (8*i)) & 255 for i in range(8)}),
    packer.make_can_msg(carstate.CANFD_NAVI_POSITION_MSG, parser.bus, {}),
  ])
  assert output(state, parser).vehicleNaviControlledAccessRoad

  receive(state, parsers, 8., [_hda_lc_frame(packer, parser.bus, 50, link_class=5)])
  assert not output(state, parser).vehicleNaviControlledAccessRoad


@pytest.mark.parametrize('lead_m', [684., 690.])
def test_ev4_camera_warning_matches_exact_093_profile_at_real_warning_lead(ev4, lead_m):
  # EV4 0x364 MapSource=2 starts speed * 7.6 m before the camera (90 km/h -> 684-689 m on 00000371/0000035d/
  # 00000373). The 6.0 s virtual window (540 m) used to miss the exact 0x093 profile, clamping the cap 150 m early.
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus
  state.totalDistance = 0.
  receive(state, parsers, 1.0, [(0x93, EV4_PROFILE_093_END90, bus)])  # kind=0 90 km/h @ 1998 m
  ret = SimpleNamespace(speedLimit=0., vEgo=25.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
  assert [e['target'] for e in state.vehicleNaviEvents if e['type'] == 'camera'] == [1998.0]

  state.totalDistance = 1998. - lead_m
  receive(state, parsers, 1.2, [_hda_frame(packer, bus, 90, map_source=2)])
  ret = SimpleNamespace(speedLimit=90., vEgo=25.)
  assert state._update_vehicle_navi_events(parsers[Bus.pt], ret, True, parsers[Bus.alt])
  assert state.vehicleNaviCameraStatusEvent is not None
  assert state.vehicleNaviCameraStatusEvent['target'] == 1998.0
  assert state.vehicleNaviCameraTarget == 1998.0
  assert ret.speedLimit == 90


def test_ev4_camera_warning_lead_keeps_longer_user_distance_time(ev4):
  state, _, _ = ev4
  state.vehicleSpeedCameraDistanceTime = 6.0
  assert state._vehicle_navi_camera_status_lead_time() == carstate.VEHICLE_NAVI_EV4_CAMERA_WARNING_LEAD_S
  state.vehicleSpeedCameraDistanceTime = 12.0
  assert state._vehicle_navi_camera_status_lead_time() == 12.0
  state.canfd_ev4_navi = False
  state.vehicleSpeedCameraDistanceTime = 6.0
  assert state._vehicle_navi_camera_status_lead_time() == 6.0


@pytest.mark.parametrize('display_type,tbt_m,expect_section', [
  (0x42, 3000, False),   # route exits right 3 km into the 7.94 km section: no average can be measured -> no cap
  (0x43, 3000, False),   # city right turn before the end
  (0x42, 7850, True),    # exit only 80 m before the end camera (inside the 200 m margin): keep the cap
  (0xB7, 3000, True),    # straight continuation guidance: still on the section road
  (0xB2, 3000, True),    # tollgate on the section road
])
def test_ev4_section_cap_skipped_when_route_exits_before_end(ev4, display_type, tbt_m, expect_section):
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  section_094_receive(state, parsers, 1.0, 1000., proshort=EV4_SECTION_094_7940)  # 2990..10930 m, 90 km/h
  assert section_094_receive(state, parsers, 1.5, 3000.).vehicleNaviSectionActive
  tbt = CANPacker(carstate.CANFD_NAVI_TBT_DBC).make_can_msg(carstate.CANFD_NAVI_TBT_MSG,
                            parsers[Bus.pt].bus, {'ALIVE_COUNTER': 1, 'TBT_DISPLAY_TYPE': display_type,
                                                  'TBT_DISTANCE_TURN_POINT': tbt_m, 'TBT_SCALE': 0})
  state.totalDistance = 3100.
  receive(state, parsers, 2.0, [(0x380, EV4_STATUS[(0, 90)], parsers[Bus.alt].bus), tbt])
  ret = school_output(state, parsers)
  assert ret.vehicleNaviSectionActive == expect_section
  assert state.vehicleNaviSectionRouteExit == (not expect_section)
  assert state.ev4Section is not None   # the section itself is still tracked; only its cap is skipped


def test_ev4_far_lookahead_frc1_segment_does_not_clear_surface_bump(ev4):
  # Real 000003a6 seg7 sequence: car is on a surface road (FRC=5) with a bump 350 m ahead;
  # 0x099 then streams the future expressway segment 1248 m ahead (FRC=1). That distant
  # lookahead must not overwrite the current road class or purge the bump before arrival.
  state, parsers, packer = ev4
  parser = parsers[Bus.pt]
  bus = parser.bus
  state.controls_ready_count = 122
  state.totalDistance = 4900.0

  seg_frc5_now = (0) | (8 << 13) | (1 << 22) | (5 << 24)
  seg_frc1_far = (1248) | (8 << 13) | (1 << 22) | (1 << 24)
  receive(state, parsers, 1.0, [
    _hda_lc_frame(packer, bus, 60, link_class=0),
    packer.make_can_msg(carstate.CANFD_NAVI_POSITION_MSG, bus, {}),
    packer.make_can_msg(carstate.CANFD_NAVI_SEGMENT_MSG, bus,
                        {f'BYTE_{i+1}': (seg_frc5_now >> (8*i)) & 255 for i in range(8)}),
    packer.make_can_msg(carstate.CANFD_NAVI_PROFILE_MSG, bus,
                        {'PROLONG_VALUE': 6, 'PROLONG_OFFSET': 350, 'PROLONG_PATH_INDEX': 8, 'PROLONG_PROFILE_TYPE': 16}),
  ])
  ret = output(state, parser)
  assert state.vehicleNaviRoadClass == 5
  assert not ret.vehicleNaviControlledAccessRoad
  assert ret.speedBumpDistance == pytest.approx(350.0)

  state.totalDistance = 4947.0
  receive(state, parsers, 2.0, [
    _hda_lc_frame(packer, bus, 60, link_class=0),
    packer.make_can_msg(carstate.CANFD_NAVI_POSITION_MSG, bus, {}),
    packer.make_can_msg(carstate.CANFD_NAVI_SEGMENT_MSG, bus,
                        {f'BYTE_{i+1}': (seg_frc1_far >> (8*i)) & 255 for i in range(8)}),
  ])
  ret = output(state, parser)
  assert state.vehicleNaviRoadClass == 5
  assert not ret.vehicleNaviControlledAccessRoad
  assert ret.speedBumpDistance == pytest.approx(303.0)

  # Once the car actually reaches the FRC=1 segment (4947 + 1248 = 6195 m), road class updates.
  state.totalDistance = 6200.0
  receive(state, parsers, 3.0, [
    _hda_lc_frame(packer, bus, 80, link_class=0),
    packer.make_can_msg(carstate.CANFD_NAVI_POSITION_MSG, bus, {}),
  ])
  ret = output(state, parser)
  assert state.vehicleNaviRoadClass == 1
  assert ret.vehicleNaviControlledAccessRoad


@pytest.mark.parametrize('display_type,direction,link_class,expected_turn', [
  (0x51, 0x00, 0, 2),   # surface overpass right side-road exit (far icon, 000003a6 seg2..7)
  (0x51, 0x00, 1, 4),   # controlled-access right exit
  (0x2C, 0x0C, 0, 2),   # close-range right side-road exit (0x51 -> 0x2C dir=0x0C, 000003a6 seg7)
  (0x2C, 0x0C, 1, 4),   # controlled-access close-range right exit
  (0x2C, 0x24, 0, 9),   # straight overpass entry (0x58 -> 0x2C dir=0x24, 00000356/0000035d) stays straight
  (0x2C, 0x00, 0, 9),   # default/unmarked 0x2C stays straight
  (0x63, 0x00, 0, 2),   # compound right-then-left city turn (000003a8 seg7)
])
def test_ev4_tbt_overpass_right_exit_0x51_and_0x2c_direction(display_type, direction, link_class, expected_turn):
  decoded = carstate.CarState._decode_vehicle_navi_tbt({
    'TBT_DISPLAY_TYPE': display_type,
    'TBT_SIDE_STREET': 0x0000,
    'TBT_DIRECTION': direction,
    'TBT_BAR_GRAPH_LEVEL': 0,
    'TBT_DISTANCE_TURN_POINT': 90,
    'TBT_SCALE': 0,
    'TBT_DIST_DECIMAL': 0,
    'TBT_NEXT_DISTANCE': 500,
    'TBT_NEXT_SCALE': 0,
    'TBT_NEXT_DIST_DECIMAL': 0,
  }, link_class=link_class)
  assert decoded is not None
  assert decoded['turn_info'] == expected_turn


@pytest.mark.parametrize("approach", [0x60, 0x69])
@pytest.mark.parametrize("exit_link,side,expected", [(6, 0, 10), (5, 0, 2), (6, 0xFFFF, 2)])
def test_ev4_stock_roundabout_tbt_preserves_confirmed_exit(ev4, approach, exit_link, side, expected):
  state, parsers, packer = ev4
  parser = parsers[Bus.pt]
  state.controls_ready_count = 122

  def tbt(time_s, code, distance, link=5, source=0):
    receive(state, parsers, time_s, [
      _hda_lc_frame(packer, parser.bus, 50, link_class=link),
      CANPacker(carstate.CANFD_NAVI_TBT_DBC).make_can_msg(carstate.CANFD_NAVI_TBT_MSG, parser.bus, {
        "TBT_DISPLAY_TYPE": code, "TBT_SIDE_STREET": source, "TBT_DISTANCE_TURN_POINT": distance,
      }),
    ])
    return output(state, parser).vehicleNaviTurnInfo

  assert tbt(1.0, approach, 700, source=0xFFFF) == -1
  assert tbt(1.2, approach, 700) == 10
  assert tbt(1.4, approach, 5) == 10
  assert tbt(1.6, 0x43, 30, exit_link, side) == expected
  assert tbt(1.8, 0x43, 5) == expected  # HDA link class has left the roundabout.
  assert tbt(2.0, 0x43, 45) == 2        # A fresh right turn replaces the roundabout exit.
  assert tbt(2.2, approach, 5) == 10
  assert tbt(2.4, 0x09, 0) == -1
  assert tbt(2.6, 0x43, 30, 6) == 2     # Reroute clears roundabout context.
  state.canfd_ev4_navi = False
  assert tbt(2.8, approach, 700) == -1  # The stock icons are validated for EV4.


def test_ev4_curve_buffer_skips_straight_samples_and_preserves_distant_tight_ramp(ev4):
  # Real 000003a8 Dunnae IC bug: 63/64 buffer slots were filled with R >= 800 m (>=150 km/h)
  # straight/ultra-gentle samples, so the R=49 m (36.6 km/h) IC loop ramp 1700 m ahead was evicted on arrival.
  state, _, _ = ev4
  state.totalDistance = 3750.0
  curves = []
  # 1. Straight / ultra-gentle samples (R >= 800 m -> ref >= 150 km/h) must not consume buffer slots.
  for i in range(100):
    state._add_vehicle_navi_curve(curves, {"offset": 10.0 + i * 15.0, "span": 20.0, "curvature": 1.0 / (800.0 + i * 10.0)})
  assert curves == []

  # 2. Even when > VEHICLE_NAVI_MAX_CURVES genuine gentle curves (R=700 m -> ~127 km/h) fill the buffer,
  # a sharp upcoming IC loop ramp (R=49 m -> 36.6 km/h) farther ahead must survive severity-based eviction.
  for i in range(carstate.VEHICLE_NAVI_MAX_CURVES + 20):
    state._add_vehicle_navi_curve(curves, {"offset": 10.0 + i * 10.0, "span": 20.0, "curvature": 1.0 / 700.0})
  state._add_vehicle_navi_curve(curves, {"offset": 1708.0, "span": 100.0, "curvature": 1.0 / 49.4})
  assert len(curves) == carstate.VEHICLE_NAVI_MAX_CURVES
  assert any(abs(c["target"] - (3750.0 + 1708.0)) < 1.0 and c["speed"] < 40.0 for c in curves)


def test_ev4_segment_road_horizon_preserves_future_boundary_on_nearer_update(ev4):
  state, _, _ = ev4
  state.totalDistance = 1000.0
  state._update_vehicle_navi_segment_road_horizon({"offset": 0, "functional_road_class": 5}, reset=True)
  state._update_vehicle_navi_segment_road_horizon({"offset": 1800, "functional_road_class": 6})
  state._update_vehicle_navi_segment_road_horizon({"offset": 500, "functional_road_class": 4})
  assert (2800.0, 6) in state.vehicleNaviSegmentRoadHorizon
  assert (1500.0, 4) in state.vehicleNaviSegmentRoadHorizon
  state.totalDistance = 1600.0
  state._sync_vehicle_navi_segment_road_class()
  assert state.vehicleNaviRoadClass == 4
  state.totalDistance = 2850.0
  state._sync_vehicle_navi_segment_road_class()
  assert state.vehicleNaviRoadClass == 6
