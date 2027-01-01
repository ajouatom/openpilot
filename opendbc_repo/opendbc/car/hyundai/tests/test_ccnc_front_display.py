from types import SimpleNamespace as NS

import pytest
from opendbc.can import CANPacker, CANParser
from opendbc.car import structs
from opendbc.car.hyundai import hyundaicanfd as fd
from opendbc.car.hyundai.tests.test_scc_lead import make_cs
from opendbc.car.hyundai.values import HyundaiExtFlags, HyundaiFlags
from openpilot.cereal import log


NOW = 10_000_000_000
DBC = "hyundai_canfd_generated"
NAMES = ("ADRV_0x1ea", "CCNC_0x162")


def camera():
  return CANParser(DBC, [(n, 20) for n in NAMES], 2)


def inputs():
  radar = log.RadarState.new_message()
  radar.carStateMonoTime = radar.mdMonoTime = NOW - 10_000_000
  for sign, lead in ((1, radar.leadLeft), (-1, radar.leadRight)):
    lead.radar = lead.status = True
    lead.radarTrackId = 1100 + sign
    lead.dRel, lead.yRel, lead.dPath, lead.vLead = 30. + sign, sign * 3.1, sign * 3., 12.
  cs = make_cs(radar)
  cs.out.canValid, cs.out.gearShifter = True, "drive"
  cs.out.leftBlinker = cs.out.rightBlinker = False
  cs.out.steeringAngleDeg = 0.
  cs.adrv_0x161 = cs.adrv_0x200 = cs.cruise_buttons_msg = cs.lfahda_cluster = cs.modelV2 = None
  cs.control_params = NS(get_int=lambda key: 0)
  cp = NS(flags=HyundaiFlags.CAMERA_SCC | HyundaiFlags.CANFD_HDA2, extFlags=HyundaiExtFlags.CORNER_RADAR_OBJECTS_235,
          notCar=False, openpilotLongitudinalControl=True)
  cs.cp_cam = camera()
  pack = CANPacker(DBC)
  stock = [pack.make_can_msg(n, 2, {"RR_DETECT": 3, "RR_DETECT_DISTANCE": 8.1}) for n in NAMES]
  assert cs.cp_cam.update([NOW, stock]) == {0x162, 0x1EA}
  cs.adrv_0x1ea, cs.ccnc_0x162 = (cs.cp_cam.vl[name] for name in NAMES)
  return cp, cs


def send(cp, cs, enabled=1):
  tx = fd.create_ccnc_messages(cp, CANPacker(DBC), NS(ECAN=0, CAM=2), 5,
                               NS(latActive=False, enabled=False), cs, structs.CarControl().hudControl,
                               0, False, False, enabled, False, 0, 0, now_nanos=NOW)
  assert [(a, b) for a, _, b in tx] == [(0x1EA, 0), (0x162, 0)]
  rx = CANParser(DBC, [(n, 20) for n in NAMES], 0)
  assert rx.update([NOW, tx]) == {0x162, 0x1EA}
  return [rx.vl[n] for n in NAMES]


@pytest.mark.parametrize("enabled", [1, 2])
def test_stock_return_keeps_existing_icon_conversion_and_releases_fallback(enabled):
  cp, cs = inputs()
  assert send(cp, cs, enabled)[0]["LF_DETECT_DISTANCE"] == 31
  # Geometry with a hidden type must still use the existing cluster icon policy.
  cs.adrv_0x1ea.update(LF_DETECT=4, LF_DETECT_DISTANCE=21., LF_DETECT_LATERAL=3.)
  cs.ccnc_0x162.update(LF_DETECT=0, LF_DETECT_DISTANCE=21., LF_DETECT_LATERAL=3.)
  stock = send(cp, cs, 0)
  for i, actual in enumerate(send(cp, cs, enabled)):
    assert actual["LF_DETECT"] == stock[i]["LF_DETECT"] == (1, 3)[i]
    assert actual["LF_DETECT_DISTANCE"] == stock[i]["LF_DETECT_DISTANCE"] == 21
    assert actual["LF_DETECT_LATERAL"] == stock[i]["LF_DETECT_LATERAL"] == 3
    assert actual["RF_DETECT_DISTANCE"] == 29
  cs.radarState.leadRight.status = False
  assert send(cp, cs, enabled) == stock


def test_front_display_only():
  cp, cs = inputs()
  stock = [dict(cs.adrv_0x1ea), dict(cs.ccnc_0x162)]
  baseline = send(cp, cs, 0)
  for i, values in enumerate(send(cp, cs)):
    for side, dist in (("LF", 31), ("RF", 29)):
      assert values[side + "_DETECT_DISTANCE"] == dist
      assert values[side + "_DETECT_LATERAL"] == pytest.approx(3.1)
      assert values[side + "_DETECT"] == (1, 3)[i]
    for key in values:
      if not key.startswith(("LF_", "RF_")) and key != "CHECKSUM":
        assert values[key] == baseline[i][key]
  assert stock == [cs.adrv_0x1ea, cs.ccnc_0x162]
  cs.radarState = None
  assert send(cp, cs) == baseline


@pytest.mark.parametrize("source", ("adrv_0x1ea", "ccnc_0x162"))
@pytest.mark.parametrize("field", ("LF_DETECT", "LF_DETECT_DISTANCE", "LF_DETECT_LATERAL"))
def test_either_template_reserves_side(source, field):
  cp, cs = inputs()
  getattr(cs, source)[field] = 1
  for expected, actual in zip(send(cp, cs, 0), send(cp, cs), strict=True):
    assert actual["RF_DETECT_DISTANCE"] == 29
    for k in actual:
      if k.startswith("LF_"):
        assert actual[k] == expected[k]


@pytest.mark.parametrize("key,value", [
  ("status", False), ("radar", False), ("radarTrackId", 22), ("radarTrackId", 1_000_000), ("dRel", float("nan")), ("dRel", 61.),
  ("yRel", -3.), ("yRel", 5.1), ("vLead", 0.), ("dPath", -3.), ("dPath", float("inf")),
])
def test_reject_unverified_side(key, value):
  cp, cs = inputs()
  setattr(cs.radarState.leadLeft, key, value)
  for values in send(cp, cs):
    assert values["LF_DETECT_DISTANCE"] == 0
    assert values["RF_DETECT_DISTANCE"] == 29


@pytest.mark.parametrize("reason", ["direct", "hda1", "mixed", "no_corner", "radar_fault", "stale", "future", "wrong_bus",
                                    "can_invalid", "park", "timeout", "bad_length", "counter", "old_camera"])
def test_skip_unusable_inputs(reason):
  cp, cs = inputs()
  if reason == "direct":
    cp.flags |= HyundaiFlags.CANFD_CLUSTER_DIRECT_TX
  elif reason == "hda1":
    cp.flags &= ~HyundaiFlags.CANFD_HDA2
  elif reason == "mixed":
    cp.extFlags |= HyundaiExtFlags.CORNER_RADAR_OBJECTS_180
  elif reason == "no_corner":
    cp.extFlags = 0
  elif reason == "radar_fault":
    cs.radarState.radarErrors.radarFault = True
  elif reason == "stale":
    cs.radarState.carStateMonoTime -= 200_000_000
  elif reason == "future":
    cs.radarState.mdMonoTime = NOW + 1
  elif reason == "can_invalid":
    cs.out.canValid = False
  elif reason == "park":
    cs.out.gearShifter = "park"
  elif reason == "wrong_bus":
    cs.cp_cam.bus = 1
  elif reason == "timeout":
    cs.cp_cam.update([NOW + 600_000_000, []])
  elif reason == "bad_length":
    cs.cp_cam.dat[0x162] = b""
  elif reason == "counter":
    cs.cp_cam.message_states[0x162].ignore_counter = True
  else:
    cs.cp_cam.message_states[0x162].timestamps[-1] -= 121_000_000
  assert send(cp, cs) == send(cp, cs, 0)


def test_center_lead_and_uninitialized_radar_time():
  cp, cs = inputs()
  cs.radarState.leadOne.status = True
  cs.radarState.leadOne.radarTrackId = cs.radarState.leadLeft.radarTrackId
  for values in send(cp, cs):
    assert values["LF_DETECT_DISTANCE"] == 0
    assert values["RF_DETECT_DISTANCE"] == 29
  now = 50_000_000
  for state in cs.cp_cam.message_states.values():
    state.timestamps[-1] = now
  cs.radarState.carStateMonoTime = cs.radarState.mdMonoTime = now
  assert len(fd._cluster_corner_leads(cp, cs, 2, now)) == 1
  cs.radarState.mdMonoTime = 0
  assert fd._cluster_corner_leads(cp, cs, 2, now) == ()
