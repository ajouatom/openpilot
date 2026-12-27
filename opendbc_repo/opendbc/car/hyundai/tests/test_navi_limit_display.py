from types import SimpleNamespace as NS

import pytest

from opendbc.can import CANPacker
from opendbc.can.parser import get_raw_value
from opendbc.car import structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai import hyundaican


def make_carstate(*, limit=70, driver_set=82, speed=80, camera=True, radar_act=1, is_metric=True):
  out = NS(speedLimit=limit if camera else 0, speedLimitDistance=300 if camera else 0, vEgoCluster=speed * CV.KPH_TO_MS)
  return NS(navi_road_limit=limit, navi_limit_holding=False, is_metric=is_metric, scc11={"Navi_SCC_Camera_Act": radar_act},
            speedcam_v_cruise=float(driver_set), out=out)


def display(cs, shown, *, enabled=True, active_carrot=0):
  return hyundaican.navi_limit_display(enabled, cs, NS(activeCarrot=active_carrot), shown)


@pytest.mark.parametrize('limit', [70, 80, 100, 110])
def test_set_speed_at_limit_turns_both_green(limit):
  assert display(make_carstate(limit=limit, driver_set=limit, speed=limit - 20, camera=False), limit) == (limit, 1)


@pytest.mark.parametrize('driver_set', [79, 81, 82, 90])
def test_other_set_speed_without_camera_stays_white(driver_set):
  assert display(make_carstate(limit=80, driver_set=driver_set, speed=driver_set, camera=False), driver_set) == (0, 1)


def test_camera_slowdown_turns_only_auto_green_then_returns_to_white():
  # 코나EV 실차 로그: 설정 82, 제한 70 카메라에서 표시 속도가 82 -> 70 으로 내려갔다가 통과 후 82 로 돌아온다
  cs = make_carstate()
  assert display(cs, 82) == (0, 1)
  for shown, speed in ((81, 82), (77, 82), (73, 80), (70, 78), (70, 70)):
    cs.out.vEgoCluster = speed * CV.KPH_TO_MS
    assert display(cs, shown) == (0, 2)
  assert display(cs, 82) == (0, 1)


def test_slower_lead_during_camera_slowdown_is_white_with_hysteresis():
  cs = make_carstate(speed=67)
  assert display(cs, 70) == (0, 1)
  cs.out.vEgoCluster = 68.5 * CV.KPH_TO_MS
  assert display(cs, 70) == (0, 2)
  cs.out.vEgoCluster = 66 * CV.KPH_TO_MS
  assert display(cs, 70) == (0, 2)
  cs.out.vEgoCluster = 64 * CV.KPH_TO_MS
  assert display(cs, 70) == (0, 1)


@pytest.mark.parametrize('case', [
  {'limit': 0},  # 옵션 꺼짐이거나 내비 제한속도 없음
  {'radar_act': 0},  # 순정 레이더가 AUTO 를 띄우지 않음
  {'is_metric': False},
])
def test_radar_value_is_kept_when_not_applicable(case):
  cs = make_carstate(**({'driver_set': 70} | case))
  cs.navi_limit_holding = True
  assert display(cs, 70) == (0, None)
  assert not cs.navi_limit_holding


def test_radar_value_is_kept_when_disengaged_or_without_scc11():
  assert display(make_carstate(driver_set=70), 70, enabled=False) == (0, None)
  cs = make_carstate(driver_set=70)
  cs.scc11 = None
  assert display(cs, 70) == (0, None)


def test_lfahda_mfc_matches_stock_limit_frame_and_is_unchanged_by_default():
  packer = CANPacker('hyundai_kia_generic')
  cc = structs.CarControl()
  baseline = hyundaican.create_lfahda_mfc(packer, cc, False)
  assert hyundaican.create_lfahda_mfc(packer, cc, False, 0) == baseline

  sigs = packer.dbc.addr_to_msg[baseline[0]].sigs
  values = {key: get_raw_value(hyundaican.create_lfahda_mfc(packer, cc, False, 110)[1], sig) for key, sig in sigs.items()}
  expected = {key: get_raw_value(baseline[1], sig) for key, sig in sigs.items()}
  # 순정 로그 0x485 = 166e0012 (설정 110 = 제한속도 110)
  assert values == expected | {'HDA_Active': 1, 'HDA_Icon_State': 2, 'HDA_VSetReq': 110}
