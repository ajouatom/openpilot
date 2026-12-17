import pytest

from tools.naver_ci.controller_tests.test_bump_parity import drive as drive  # noqa: TID251
from openpilot.selfdrive.carrot.naver_navigation_protocol import parse_naver_navigation_v1
from openpilot.selfdrive.carrot.tests.test_naver_navigation_protocol import inactive_frame


def camera_frame(sequence=1, revision=1, road_limit=80, distance=30):
  frame = inactive_frame('idle')
  frame.update(lifecycle='guiding', sequence=sequence)
  frame['safety'] = {'present': True, 'kind': 'fixed_camera', 'distanceM': distance, 'speedKph': 60}
  if revision is not None:
    frame['safety']['revision'] = revision
  frame['road'] = {'limitValid': True, 'limitKph': road_limit, 'categoryValid': False}
  return frame


def set_hda(serv, CS):
  serv.params.values.update(VehicleSpeedCameraControlMode='1', VehicleNaviCanControl='1', AutoNaviSpeedCtrlEnd='10')
  CS.speedLimit, CS.speedLimitDistance = 40, 10
  CS.vehicleNaviActive = CS.vehicleNaviAvailable = True
  CS.vehicleNaviSpeed = 40


@pytest.mark.parametrize('provider', ['naver_v1', 'tmap_legacy'])
def test_camera_time_follows_the_hazard_even_while_guidance_stays_connected(drive, provider):
  serv, CS, now, tick = drive
  set_hda(serv, CS)
  CS.speedLimit = CS.vehicleNaviSpeed = 60
  CS.speedLimitDistance = 180
  serv.params.values.update(AutoNaviSpeedCtrlEnd='3', VehicleNaviSpeedCtrlEnd='12')

  def camera(revision, distance):
    if provider == 'naver_v1':
      frame = camera_frame(sequence=revision, revision=revision, distance=distance)
      serv.accept_navigation_snapshot(parse_naver_navigation_v1(frame, now[0]))
    else:
      serv.update({'nRoadLimitSpeed': 80, 'roadcate': 8, 'nSdiType': 1, 'nSdiDist': distance, 'nSdiSpeedLimit': 60})

  # At 60 km/h the 12 s stock margin covers 200 m, the 3 s external margin only 50 m.
  camera(1, 180)
  result = tick()
  assert (result.desiredSource, result.decelProvider, result.desiredSpeed) == ('cam', provider, 90)
  result = tick(180)
  assert result.naviOwner == provider
  assert (result.desiredSource, result.decelProvider, result.desiredSpeed) == ('hda', 'hda', 60)
  serv.params.values['AutoNaviSpeedCtrlEnd'] = '5'
  assert tick(180).desiredSpeed == 60
  CS.speedLimitDistance = 0
  assert tick(180).desiredSource == 'road'
  CS.speedLimitDistance = 180
  serv.params.values['VehicleNaviSpeedCtrlEnd'] = '10'
  result = tick(180)
  assert (result.desiredSource, result.desiredSpeed) == ('hda', 63)

  now[0] += .2
  camera(2, 190)
  result = tick(180)
  assert (result.desiredSource, result.decelProvider, result.desiredSpeed) == ('cam', provider, 85)


def test_stock_camera_reloads_only_its_own_margin_after_pedal_release(drive):
  serv, CS, _, tick = drive
  set_hda(serv, CS)
  CS.speedLimit = CS.vehicleNaviSpeed = 60
  CS.speedLimitDistance = 180
  serv.params.values.update(VehicleSpeedCameraControlMode='3', AutoNaviSpeedCtrlEnd='3', VehicleNaviSpeedCtrlEnd='12')
  assert tick().desiredSpeed == 60
  CS.gasPressed = True
  assert tick().desiredSource != 'hda'
  serv.params.values.update(AutoNaviSpeedCtrlEnd='12', VehicleNaviSpeedCtrlEnd='3')
  CS.gasPressed = False
  result = tick()
  assert (result.desiredSource, result.desiredSpeed) == ('hda', 90)
  serv.params.values['VehicleSpeedCameraControlMode'] = '0'
  assert tick().desiredSource != 'hda'


@pytest.mark.parametrize('raw', [None, '', '2', '21', '9x', '3.5', '999999999999'])
def test_invalid_camera_time_only_defaults_its_own_source(drive, raw):
  serv, _, _, _ = drive
  serv.params.values.update(AutoNaviSpeedCtrlEnd='3', VehicleNaviSpeedCtrlEnd=raw)
  serv.update_params()
  assert (serv.autoNaviSpeedCtrlEnd, serv.vehicleNaviSpeedCtrlEnd) == (3, 7)
  serv.params.values.update(AutoNaviSpeedCtrlEnd=raw, VehicleNaviSpeedCtrlEnd='20')
  serv.update_params()
  assert (serv.autoNaviSpeedCtrlEnd, serv.vehicleNaviSpeedCtrlEnd) == (7, 20)


@pytest.mark.parametrize('provider', ['naver', 'tmap'])
def test_guidance_owner_survives_safety_fallback_to_hda(drive, provider):
  serv, CS, now, tick = drive
  set_hda(serv, CS)
  if provider == 'naver':
    frame = inactive_frame('idle')
    frame['lifecycle'] = 'guiding'
    serv.accept_navigation_snapshot(parse_naver_navigation_v1(frame, now[0]))
  else:
    serv.update({'nRoadLimitSpeed': 60, 'nTBTTurnType': 12, 'nTBTDist': 500})
  result = tick()
  assert result.naviOwner == ('naver_v1' if provider == 'naver' else 'tmap_legacy')
  assert result.activeCarrot >= 2
  assert (result.desiredSource, result.desiredSpeed, result.decelProvider) == ('hda', 40, 'hda')
  assert result.vehicleNaviActive and result.vehicleNaviSpeed == 40


@pytest.mark.parametrize('revision', [None, 1])
def test_identical_safety_heartbeat_cannot_restore_a_passed_camera(drive, revision):
  serv, CS, now, tick = drive
  serv.accept_navigation_snapshot(parse_naver_navigation_v1(camera_frame(revision=revision), now[0]))
  assert tick().desiredSource == 'cam'
  assert tick(30).desiredSource != 'cam'
  now[0] = 10.5
  serv.accept_navigation_snapshot(parse_naver_navigation_v1(camera_frame(sequence=2, revision=revision), now[0]))
  assert tick(30).desiredSource != 'cam'
  assert tick(30).xSpdType == -1


def test_road_limit_update_does_not_restore_camera_distance(drive):
  serv, CS, now, tick = drive
  serv.accept_navigation_snapshot(parse_naver_navigation_v1(camera_frame(), now[0]))
  assert tick().xSpdDist == 30
  assert tick(30).xSpdType == -1
  now[0] = 10.2
  serv.accept_navigation_snapshot(parse_naver_navigation_v1(camera_frame(sequence=2, road_limit=50), now[0]))
  result = tick(30)
  assert result.nRoadLimitSpeed == 50
  assert result.xSpdType == -1 and result.desiredSource != 'cam'


def test_fresh_camera_wins_then_stale_camera_falls_back_without_losing_owner(drive):
  serv, CS, now, tick = drive
  set_hda(serv, CS)
  serv.accept_navigation_snapshot(parse_naver_navigation_v1(camera_frame(), now[0]))
  result = tick()
  assert (result.desiredSource, result.decelProvider, result.desiredSpeed) == ('cam', 'naver_v1', 60)
  now[0] = 11.
  serv.accept_navigation_snapshot(parse_naver_navigation_v1(camera_frame(sequence=2), now[0]))
  now[0] = 12.01
  serv.accept_navigation_snapshot(parse_naver_navigation_v1(camera_frame(sequence=3), now[0]))
  result = tick()
  assert result.naviOwner == 'naver_v1'
  assert result.desiredSource == 'hda' and result.decelProvider == 'hda'
  assert result.naviSafetyRejection == 'safety_stale'


def test_category_only_update_does_not_restore_a_passed_camera(drive):
  serv, CS, now, tick = drive
  serv.accept_navigation_snapshot(parse_naver_navigation_v1(camera_frame(), now[0]))
  tick()
  assert tick(30).xSpdType == -1
  now[0] = 10.2
  frame = camera_frame(sequence=2)
  frame['road'].update(categoryValid=True, category=8)
  serv.accept_navigation_snapshot(parse_naver_navigation_v1(frame, now[0]))
  assert tick(30).xSpdType == -1


def test_new_revision_replaces_passed_camera_and_terminal_returns_to_hda(drive):
  serv, CS, now, tick = drive
  set_hda(serv, CS)
  serv.accept_navigation_snapshot(parse_naver_navigation_v1(camera_frame(), now[0]))
  tick()
  assert tick(30).desiredSource == 'hda'
  now[0] = 10.2
  serv.accept_navigation_snapshot(parse_naver_navigation_v1(camera_frame(sequence=2, revision=2), now[0]))
  assert tick(30).desiredSource == 'cam'
  stopped = inactive_frame('stopped')
  stopped['sequence'] = 3
  serv.accept_navigation_snapshot(parse_naver_navigation_v1(stopped, now[0]))
  result = tick(30)
  assert result.naviOwner == '' and result.desiredSource == 'hda'
