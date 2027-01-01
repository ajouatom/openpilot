from types import SimpleNamespace as NS

import pytest

from opendbc.can import CANPacker
from opendbc.can.parser import get_raw_value
from opendbc.car import structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai import carstate, hyundaican, interface
from opendbc.car.hyundai.values import CAR, HyundaiExtFlags


def make_carstate(*, limit=70, driver_set=82, speed=80, camera=True, radar_act=1, is_metric=True):
  out = NS(canValid=True, canTimeout=False, cruiseState=NS(available=True),
           speedLimit=limit if camera else 0, speedLimitDistance=300 if camera else 0, vEgoCluster=speed * CV.KPH_TO_MS)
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

@pytest.mark.parametrize("model", [CAR.HYUNDAI_KONA_EV, CAR.KIA_NIRO_EV, CAR.HYUNDAI_SONATA, CAR.HYUNDAI_PALISADE])
@pytest.mark.parametrize("option,camera,nav,scc,lfa,expected", [
  (1, 1, 8, 8, 4, True), (0, 1, 8, 8, 4, False), (1, 0, 8, 8, 4, False),
  (1, 1, 8, 8, 8, False), (1, 1, 4, 8, 4, False), (1, 1, 8, 4, 4, False), (1, 1, 8, 8, 0, False),
])
def test_classic_profile(monkeypatch, model, option, camera, nav, scc, lfa, expected):
  values = {"HyundaiCameraSCC": camera, "NaviLimitDisplay": option}
  monkeypatch.setattr(interface, "Params", lambda: NS(get_int=lambda name: values.get(name, 0), get_bool=lambda name: False))
  fp = {0: {0x544: nav}, 1: {}, 2: {0x420: scc, **({0x485: lfa} if lfa else {})}}
  cp = interface.CarInterface.get_params(model, fp, [], False, False, False)
  assert bool(cp.extFlags & HyundaiExtFlags.NAVI_LIMIT_DISPLAY) == expected


@pytest.mark.parametrize("nav_age,scc_age,dlc,expected", [
  (0, 0, 8, 80), (1_999_999_999, 200_000_000, 8, 80), (2_000_000_000, 0, 8, 0),
  (-1, 0, 8, 0), (0, -1, 8, 0), (0, 200_000_001, 8, 0), (0, 0, 4, 0),
])
def test_only_fresh_display_inputs(nav_age, scc_age, dlc, expected):
  now = 5_000_000_000
  pt = NS(_last_update_nanos=now, dat={0x544: bytes(dlc)}, ts_nanos={"Navi_HU": {"SpeedLim_Nav_Clu": now - nav_age}})
  cam = NS(dat={0x420: bytes(8)}, ts_nanos={"SCC11": {"Navi_SCC_Camera_Act": now - scc_age}})
  assert carstate._cluster_road_limit(pt, cam, 80) == expected
  for value in (0, 255):
    assert carstate._cluster_road_limit(pt, cam, value) == 0
  cam.ts_nanos.clear()
  assert carstate._cluster_road_limit(pt, cam, 80) == 0


@pytest.mark.parametrize("blink", [False, True])
@pytest.mark.parametrize("active", range(7))
def test_matching_set_speed_stays_green_and_keeps_driver_warnings(packer_hda, blink, active):
  cc = structs.CarControl()
  cc.enabled = cc.latActive = True
  cc.hudControl.activeCarrot = active
  cc.hudControl.driverMonitoringAlert = 3
  base = hyundaican.create_lfahda_mfc(packer_hda, cc, blink)
  changed = hyundaican.create_lfahda_mfc(packer_hda, cc, blink, 80)
  assert base == hyundaican.create_lfahda_mfc(packer_hda, cc, blink, 0)
  sigs = packer_hda.dbc.addr_to_msg[base[0]].sigs
  for key, sig in sigs.items():
    if key not in ("HDA_VSetReq", "HDA_Active", "HDA_Icon_State"):
      assert get_raw_value(changed[1], sig) == get_raw_value(base[1], sig)
  # The camera blink (activeCarrot 3) must not turn the matching set speed white; without a match it is unchanged.
  assert get_raw_value(changed[1], sigs["HDA_Icon_State"]) == 2
  assert get_raw_value(base[1], sigs["HDA_Icon_State"]) == (0 if active == 0 or (active == 3 and blink) else 2)


@pytest.fixture(scope="module")
def packer_hda():
  return CANPacker("hyundai_kia_generic")


def test_camera_changes_only_display_bits(packer_hda):
  cc = structs.CarControl()
  cs = make_carstate()
  cs.scc12, cs.scc14, cs.fca11 = {}, {}, None
  cs.softHoldActive = cs.paddle_button_prev = 0
  cs.out.brakeHoldActive = cs.out.brakePressed = False
  jerk = NS(carrot_cruise=0, cb_upper=0, cb_lower=0, jerk_u=1, jerk_l=1)
  args = (packer_hda, True, -0.5, jerk, 3, cc.hudControl, 70, False, False, False, cs, 0)
  original = hyundaican.create_acc_commands_scc(*args)
  updated = hyundaican.create_acc_commands_scc(*args, camera_act=display(cs, 70)[1])
  assert original[1:] == updated[1:]  # SCC12 and SCC14 include acceleration, jerk and checksum
  assert original[0][0] == updated[0][0] == 0x420
  assert original[0][1][:7] == updated[0][1][:7]
  assert original[0][1][7] ^ updated[0][1][7] == 0x30
  assert cs.scc11 == {"Navi_SCC_Camera_Act": 1}


def test_invalid_or_reserved_status_returns_to_stock():
  cs = make_carstate(radar_act=3)
  assert display(cs, 70) == (0, None)
  cs.scc11["Navi_SCC_Camera_Act"] = 1
  assert display(cs, 70) == (0, 2)
  cs.out.canValid = False
  assert display(cs, 70) == (0, None)
  assert not cs.navi_limit_holding
