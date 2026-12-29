"""Guards the fields the settings UI now reads straight from the catalogue.

Display units and control kinds used to live in hardcoded tables inside
web/js/pages/setting.js, so adding a parameter meant editing two places and
forgetting one was silent. They are declared per parameter now; these tests
keep the declarations well formed.
"""
import json
from pathlib import Path

import pytest

from openpilot.selfdrive.carrot.server.services.settings import (
  build_menu_categories,
  current_vehicle_brand,
  current_vehicle_settings_context,
  filter_settings_catalog_for_brand,
  group_index,
  with_vehicle_gap_limits,
)

SETTINGS_PATH = Path(__file__).resolve().parents[3] / "carrot_settings.json"
PARAMS_KEYS_PATH = Path(__file__).resolve().parents[4] / "common" / "params_keys.h"

# Mirrors SETTING_DISPLAY_UNIT_TYPES / SETTING_CONTROL_KINDS in setting.js.
KNOWN_DISPLAY_UNITS = {"raw", "speedKph", "speedSelected", "distanceM", "distanceCm", "timeSec", "timeMs", "timeMin", "percent", "degree"}
KNOWN_CONTROL_KINDS = {"toggle", "segmented", "select", "slider"}
KNOWN_RISK_LEVELS = {"high", "medium"}


@pytest.fixture(scope="module")
def settings():
  with SETTINGS_PATH.open(encoding="utf-8") as f:
    return json.load(f)


@pytest.fixture(scope="module")
def params(settings):
  return settings["params"]


def test_the_catalogue_is_readable_and_populated(params):
  assert len(params) > 100
  assert all(isinstance(p.get("name"), str) and p["name"] for p in params)


def test_localized_setting_summaries_and_related_controls(params):
  by_name = {p["name"]: p for p in params}
  for name, item in by_name.items():
    for key in ("descr", "edescr", "cdescr"):
      assert item[key].strip(), (name, key)
    assert not any(word in item["descr"] for word in ("니다.", "세요.")), name
    related = item.get("related", [])
    assert isinstance(related, list) and len(related) == len(set(related)), name
    assert all(target in by_name and target != name for target in related), name

  atc = by_name["AutoTurnControl"]
  distance = by_name["AutoTurnControlRightLaneChange"]
  for key in ("descr", "edescr", "cdescr"):
    assert [line.split(": ", 1)[0] for line in atc[key].splitlines()] == ["0", "1", "2", "3"]
    assert all(value in distance[key] for value in ("500", "30"))
  assert distance["name"] in atc["related"]
  assert {"AutoBlinkerControl", "LaneChangeNeedTorque"} <= set(distance["related"])
  assert all(term in distance["descr"] for term in ("0m", "500m", "30km/h", "안전 조건"))
  manual = by_name["ManualLaneChangeIndicator"]
  for key, side in (("descr", "우측"), ("edescr", "Right"), ("cdescr", "右侧")):
    assert side in manual[key] and "2.5" in manual[key]
  assert "AutoBlinkerControl" in manual["related"]


def test_model_v_signal_trial_is_an_opt_in_speed_switch(settings):
  from openpilot.selfdrive.carrot.server.services.params import filter_param_backup_values
  _, by_name, _ = group_index(settings)
  driving = next(c for c in build_menu_categories(settings, by_name) if c["id"] == "DRIVING")
  speed = next(g for g in driving["groups"] if g["id"] == "SPEED")
  traffic = next(s for s in speed["sections"] if s["id"] == "SPEED_TRAFFIC")
  name = "ModelVSignalDecel"
  item = by_name[name]
  assert (item["control"], item["default"], item["risk"]) == ("toggle", 0, "high")
  assert item["related"] == ["SignalAssistMode", "TrafficLightDetectMode"]
  assert {name, *item["related"]} <= set(traffic["items"])
  for prefix, warning, saved in (("", "폐쇄 코스", "직접 끌 때까지"), ("e", "Closed courses", "until switched off"), ("c", "封闭场地", "手动关闭")):
    assert item[prefix + "title"] and all(s in item[prefix + "descr"] for s in (warning, saved, "openpilot", "2", "3"))
  assert '{"ModelVSignalDecel", {PERSISTENT, BOOL, "0"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert name not in filter_param_backup_values({name: 1})


def test_navi_limit_display_is_opt_in(settings):
  _, by_name, _ = group_index(settings)
  item = by_name["NaviLimitDisplay"]
  assert (item["control"], item["default"], item["min"], item["max"]) == ("toggle", 0, 0, 1)
  assert item["related"] == ["HyundaiCameraSCC"]
  assert '{"NaviLimitDisplay", {PERSISTENT, INT, "0"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  for key in ("descr", "edescr", "cdescr"):
    assert "AUTO" in item[key] and "km/h" in item[key]
    assert [line.split(": ")[0] for line in item[key].splitlines()[-2:]] == ["0", "1"]


def test_tesla_switches_have_a_dedicated_browser_group(settings):
  _, by_name, _ = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  driving = next(category for category in categories if category["id"] == "DRIVING")
  tesla = next(group for group in driving["groups"] if group["id"] == "TESLA")
  expected = [
    "TeslaAutoTurnSignals", "TeslaCanTrafficStop", "TeslaManualLaneSignals",
    "TeslaModelDesireSignals", "TeslaModelPathSignals", "TeslaAutoSpeedLimit",
    "TeslaSpeedSync", "TeslaDashSpeed", "TeslaWheelHoldAction", "TeslaStalkHoldAction",
    "TeslaWheelLeftTap", "TeslaWheelRightTap", "TeslaWheelLeftHold", "TeslaWheelRightHold",
    "TeslaStalkHalfTap", "TeslaStalkFullTap", "TeslaBlindspotAlert", "TeslaBlindspotMuteStopped",
  ]
  assert tesla["count"] == len(expected)
  assert tesla["sections"][0]["items"] == expected
  for category in categories:
    for group in category["groups"]:
      if group["id"] != "TESLA":
        assert not set(expected).intersection(name for section in group["sections"] for name in section["items"])
  wheel = by_name["TeslaAutoSpeedLimit"]
  assert (wheel["control"], wheel["default"], wheel["min"], wheel["max"]) == ("toggle", 0, 0, 1)
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"TeslaAutoSpeedLimit", {PERSISTENT, BOOL, "0"}}' in params_keys
  assert by_name["TeslaSpeedSync"]["related"] == ["TeslaAutoSpeedLimit", "TeslaDashSpeed"]
  assert by_name["TeslaBlindspotAlert"]["related"] == ["TeslaBlindspotMuteStopped"]
  assert by_name["TeslaWheelHoldAction"]["related"] == ["TeslaWheelLeftHold", "TeslaWheelRightHold"]
  for key in [*expected[6:], "JetlinkTransport"]:
    entry = by_name[key]
    for locale, description in (("ko", "descr"), ("en", "edescr"), ("zh", "cdescr")):
      if entry["control"] == "select":
        assert entry[description].splitlines()[1:] == [f"{i}: {choice}" for i, choice in enumerate(entry["options"][locale])]
  for key in expected[6:]:
    kind = "BOOL" if by_name[key]["control"] == "toggle" else "INT"
    assert by_name[key]["default"] == 0
    assert f'{{"{key}", {{PERSISTENT, {kind}, "0"}}}}' in params_keys
  assert '{"TeslaSpeedSync", {PERSISTENT, BOOL, "0"}}' in params_keys
  assert '{"TeslaDashSpeed", {PERSISTENT, BOOL, "0"}}' in params_keys
  assert '{"TeslaWheelHoldAction", {PERSISTENT, INT, "0"}}' in params_keys
  assert '{"TeslaStalkHoldAction", {PERSISTENT, INT, "0"}}' in params_keys


@pytest.mark.parametrize("maximum", (3, 4))
def test_gap_cycle_catalog_uses_vehicle_maximum_without_mutating_cache(settings, maximum):
  groups, by_name, groups_list = group_index(settings)
  original = by_name["CruiseGapLevels"]
  data, adapted_groups, adapted_names, _ = with_vehicle_gap_limits((settings, groups, by_name, groups_list), maximum)
  selected = adapted_names["CruiseGapLevels"]
  assert (selected["min"], selected["max"], selected["default"]) == (2, maximum, maximum)
  assert all(len(options) == maximum - 1 for options in selected["options"].values())
  from openpilot.selfdrive.carrot.server.services.params import clamp_numeric
  assert clamp_numeric(4, selected) == maximum
  assert clamp_numeric(1, selected) == 2
  assert next(p for p in data["params"] if p["name"] == "CruiseGapLevels") is selected
  assert next(p for p in adapted_groups[selected["group"]] if p["name"] == "CruiseGapLevels") is selected
  assert (original["max"], original["default"]) == (4, 4)
  assert all(len(options) == 3 for options in original["options"].values())


@pytest.mark.parametrize("maximum,stored,expected", ((3, 4, 3), (4, 4, 4), (3, 2, 2), (4, 3, 3), (3, 0, 3)))
def test_gap_cycle_read_matches_vehicle_limit(monkeypatch, maximum, stored, expected):
  from openpilot.selfdrive.carrot.server.services import params as service
  class FakeParams:
    def get_int(self, key):
      return maximum
  monkeypatch.setattr(service, "HAS_PARAMS", True)
  monkeypatch.setattr(service, "Params", FakeParams)
  monkeypatch.setattr(service, "_read_param_value", lambda params, name, default: stored)
  assert service.get_param_values(["CruiseGapLevels"], {"CruiseGapLevels": maximum}) == {"CruiseGapLevels": expected}


def test_gap_cycle_setting_is_registered_and_in_gap_menu(settings):
  assert '{"CruiseGapLevels", {PERSISTENT, INT, "4"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  groups, by_name, _ = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  section = next(section for category in categories for group in category["groups"] for section in group["sections"]
                 if "TFollowGap1" in section["items"])
  assert section["items"].index("CruiseGapLevels") < section["items"].index("TFollowGap1")


def test_camera_completion_times_are_separate_and_linked(settings):
  _, by_name, _ = group_index(settings)
  driving = next(c for c in build_menu_categories(settings, by_name) if c["id"] == "DRIVING")
  sections = {section["id"]: section["items"] for group in driving["groups"] for section in group["sections"]}
  external, stock = "AutoNaviSpeedCtrlEnd", "VehicleNaviSpeedCtrlEnd"
  registry = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  for key, section, default in ((external, "SPEED_CAMERA", 6), (stock, "VNAVI_CAMERA", 7)):
    item = by_name[key]
    assert (item["min"], item["max"], item["unit"], item["display_unit"], item["default"]) == (3, 20, 1, "timeSec", default)
    assert sections[section].count(key) == 1
    assert f'{{"{key}", {{PERSISTENT, INT, "7"}}}}' in registry
  assert stock in by_name[external]["related"]
  assert {external, "VehicleSpeedCameraControlMode", "VehicleSpeedCameraDistanceTime"} <= set(by_name[stock]["related"])
  assert stock in by_name["VehicleSpeedCameraControlMode"]["related"]
  for prefix, title, app, alert in (("", "외부 내비", "티맵", "안전 경고"), ("e", "External", "TMAP", "safety alert"), ("c", "外部", "TMAP", "安全提醒")):
    assert title in by_name[external][prefix + "title"]
    assert app in by_name[external][prefix + "descr"]
    assert "vNAVI" in by_name[stock][prefix + "title"]
    assert "vNAVI" in by_name[stock][prefix + "descr"]
    for key in (stock, "VehicleNaviCanControl", "VehicleSpeedCameraControlMode"):
      assert alert in by_name[key][prefix + "descr"]


def test_rear_camera_hold_uses_meter_values_and_persistent_default(settings, params):
  hold = next(p for p in params if p["name"] == "AutoNaviRearCameraHoldDistance")
  assert (hold["min"], hold["max"], hold["default"], hold["unit"]) == (0, 300, 100, 10)
  assert '"AutoNaviRearCameraHoldDistance", {PERSISTENT, INT, "100"}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  speed = next(group for group in driving["groups"] if group["id"] == "SPEED")
  cameras = next(group for group in speed["groups"] if group["id"] == "SPEED_CAMERA")
  assert hold["name"] in cameras["params"]


def test_onnx_vision_toggle_uses_existing_runtime_flag_and_first_steering_section(settings, params):
  by_name = {p["name"]: p for p in params}
  vision = by_name["ShareData"]
  assert (vision["control"], vision["min"], vision["max"], vision["default"]) == ("toggle", 0, 1, 0)
  assert vision["risk"] == "high"
  assert '{"ShareData", {PERSISTENT, INT, "0"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  steering = next(group for group in driving["groups"] if group["id"] == "STEER")
  onnx = steering["groups"][0]
  lane_change = next(group for group in steering["groups"] if group["id"] == "STEER_LANECHANGE")
  assert onnx["id"] == "STEER_ONNX"
  detail_names = [
    "OnnxBsdEnabled",
    "OnnxLaneThreshold", "OnnxLaneIntervalMs", "OnnxBsdThreshold",
    "OnnxBsdSmoothingMs", "OnnxBsdIntervalMs",
  ]
  assert onnx["params"] == ["ShareData", *detail_names]
  assert "ShareData" not in lane_change["params"]
  for name in detail_names:
    assert by_name[name]["detail_parent"] == "ShareData"
    assert by_name[name]["detail_section"] in ("lane", "bsd")
    assert f'{{"{name}", {{PERSISTENT, INT,' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  bsd_enabled = by_name["OnnxBsdEnabled"]
  assert (bsd_enabled["control"], bsd_enabled["min"], bsd_enabled["max"], bsd_enabled["default"]) == ("toggle", 0, 1, 0)
  for title in ("title", "etitle", "ctitle"):
    assert "ONNX" in vision[title]


def test_obsolete_lead_response_settings_are_removed(settings, params):
  removed = {"JLeadFactor3", "RadarReactionFactor"}
  by_name = {p["name"] for p in params}
  assert removed.isdisjoint(by_name)
  assert all(
    removed.isdisjoint(group.get("params", []))
    for category in settings["menu"]
    for section in category.get("groups", [])
    for group in section.get("groups", [])
  )
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert all(name not in params_keys for name in removed)


def test_automatic_driving_mode_exposes_manual_normal_and_eco_choices(params):
  by_name = {p["name"]: p for p in params}
  automatic = by_name["MyDrivingModeAuto"]
  assert (automatic["min"], automatic["max"], automatic["default"]) == (0, 2, 0)
  assert "1: 일반 ↔ 안전" in automatic["descr"]
  assert "2: 에코 ↔ 안전" in automatic["descr"]


def test_longitudinal_comfort_settings_use_driver_facing_language(params):
  by_name = {p["name"]: p for p in params}

  assert "DynamicTFollow" not in by_name

  lead_accel_response = by_name["LeadAccelResponse"]
  assert (lead_accel_response["min"], lead_accel_response["max"], lead_accel_response["default"]) == (0, 5, 0)
  assert lead_accel_response["control"] == "select"
  assert all(lead_accel_response[key].strip() for key in ("descr", "edescr", "cdescr"))
  assert lead_accel_response["options"]["ko"][3] == "3 균형 추종"
  assert lead_accel_response["options"]["ko"][-1] == "5 최대 추종(시험)"

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"LeadAccelResponse", {PERSISTENT, INT, "0"}}' in params_keys
  assert '{"DynamicTFollow",' not in params_keys

  lane_change = by_name["DynamicTFollowLC"]
  assert lane_change["default"] == 100
  assert "100: 추가 완화 없음" in lane_change["descr"]

  driving_mode = by_name["MyDrivingMode"]
  assert "ComfortBrake" not in driving_mode["descr"]
  assert "멀리서부터 천천히 감속" in driving_mode["descr"]


def test_deceleration_gap_margin_defaults_match_registry(params):
  decel_margin = next(p for p in params if p["name"] == "TFollowDecelBoost")
  assert decel_margin["default"] == 0
  assert "목표 간격" in decel_margin["descr"]
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"TFollowDecelBoost", {PERSISTENT, INT, "0"}}' in params_keys


def test_longitudinal_pid_defaults_match_registry(params):
  by_name = {p["name"]: p for p in params}
  assert tuple(by_name[name]["default"] for name in (
    "LongTuningKpV", "LongTuningKiV", "LongTuningKf",
  )) == (100, 0, 100)
  for name in ("LongTuningKpV", "LongTuningKiV", "LongTuningKf"):
    assert by_name[name]["hidden_brands"] == ["hyundai", "toyota"]
    assert "Toyota/Lexus" in by_name[name]["edescr"]
    assert "현대·기아·제네시스" in by_name[name]["descr"]
    assert "hidden and ignored" in by_name[name]["edescr"].lower()

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  for name, default in (
    ("LongTuningKpV", 100),
    ("LongTuningKiV", 0),
    ("LongTuningKf", 100),
  ):
    assert f'{{"{name}", {{PERSISTENT, INT, "{default}"}}}}' in params_keys


@pytest.mark.parametrize("brand", ["hyundai", "toyota"])
def test_fixed_tuning_catalog_hides_longitudinal_pid_settings(settings, brand):
  groups, by_name, groups_list = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  hidden = {"LongTuningKpV", "LongTuningKiV", "LongTuningKf"}

  filtered_groups, filtered_groups_list, filtered_categories, hidden_names = filter_settings_catalog_for_brand(
    groups, groups_list, categories, brand, hda1_ccnc=True,  # HDA1 test visible: brand rule only
  )
  visible_names = {item["name"] for items in filtered_groups.values() for item in items}
  menu_names = {
    name
    for category in filtered_categories
    for group in category["groups"]
    for section in group["sections"]
    for name in section["items"]
  }

  assert hidden_names == hidden
  assert hidden.isdisjoint(visible_names)
  assert hidden.isdisjoint(menu_names)
  assert all(
    group["count"] == sum(1 for item in filtered_groups[group["group"]]
                          if not item.get("detail_parent") and not item.get("search_only"))
    for group in filtered_groups_list
  )


def test_other_brands_keep_longitudinal_pid_settings(settings):
  groups, by_name, groups_list = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  filtered_groups, _filtered_groups_list, _filtered_categories, hidden_names = filter_settings_catalog_for_brand(
    groups, groups_list, categories, "gm", hda1_ccnc=True,
  )
  visible_names = {item["name"] for items in filtered_groups.values() for item in items}

  assert hidden_names == set()
  assert {"LongTuningKpV", "LongTuningKiV", "LongTuningKf"} <= visible_names


@pytest.mark.parametrize("car_name", [
  b"HYUNDAI_IONIQ_5_PE",
  "KIA_EV6",
  "GENESIS_G80_2ND_GEN_FL",
])
def test_vehicle_brand_falls_back_to_hkg_car_name(car_name):
  class FakeParams:
    def get(self, name):
      return {"CarParamsPersistent": None, "CarName": car_name}.get(name)

  assert current_vehicle_brand(FakeParams()) == "hyundai"


def test_vehicle_brand_does_not_hide_settings_for_other_car_name():
  class FakeParams:
    def get(self, name):
      return {"CarParamsPersistent": None, "CarName": "TOYOTA_RAV4"}.get(name)

  assert current_vehicle_brand(FakeParams()) == ""


@pytest.mark.parametrize("fingerprint,pedal,longitudinal,expected", [
  ("KIA_RAY_EV", True, True, True),
  ("KIA_RAY_EV", False, True, False),
  ("KIA_RAY_EV", True, False, False),
  ("HYUNDAI_CASPER_EV", True, True, False),
])
def test_ray_pedal_catalog_uses_identified_capability(settings, fingerprint, pedal, longitudinal, expected):
  from openpilot.cereal import car
  from opendbc.car.hyundai.values import HyundaiFlags
  cp = car.CarParams.new_message(brand="hyundai", carFingerprint=fingerprint,
                                openpilotLongitudinalControl=longitudinal)
  cp.flags = int(HyundaiFlags.CC_ONLY_CAR | (HyundaiFlags.PEDAL_INTERCEPTOR if pedal else 0))
  class FakeParams:
    def get(self, name):
      return {"CarParamsPersistent": cp.to_bytes(), "CarName": fingerprint,
              "CommaPedalEnabled": b"1"}.get(name)
  brand, active_pedal = current_vehicle_settings_context(FakeParams())
  assert (brand, active_pedal) == ("hyundai", expected)
  groups, by_name, groups_list = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  filtered, counts, menu, hidden = filter_settings_catalog_for_brand(
    groups, groups_list, categories, brand, ray_pedal_control=active_pedal, hda1_ccnc=True)
  tuning = {"LongTuningKpV", "LongTuningKiV", "LongTuningKf"}
  visible = {item["name"] for items in filtered.values() for item in items}
  menu_names = {name for category in menu for group in category["groups"]
                for section in group["sections"] for name in section["items"]}
  assert (tuning <= visible) == expected
  assert (tuning <= menu_names) == expected
  assert tuning <= {item["name"] for items in groups.values() for item in items}
  assert all(group["count"] == sum(not item.get("detail_parent") and not item.get("search_only")
                                  for item in filtered[group["group"]]) for group in counts)
  assert hidden == (set() if expected else tuning)


@pytest.mark.parametrize("car_params", [None, b"invalid"])
def test_pending_pedal_toggle_alone_keeps_fixed_brand_catalog(car_params):
  class FakeParams:
    def get(self, name):
      return {"CarParamsPersistent": car_params, "CarName": "KIA_RAY_EV", "CommaPedalEnabled": b"1"}.get(name)
  assert current_vehicle_settings_context(FakeParams()) == ("hyundai", False)


def test_settings_catalog_and_snapshot_follow_ray_capability_changes(monkeypatch, settings):
  import importlib.util
  import sys
  import types
  # Load the real settings feature independently of unrelated device/IPC routes.
  package = "openpilot.selfdrive.carrot.server.features"
  directory = Path(__file__).resolve().parents[1] / "features"
  namespace = types.ModuleType(package)
  namespace.__path__ = [str(directory)]
  monkeypatch.setitem(sys.modules, package, namespace)
  spec = importlib.util.spec_from_file_location(package + ".settings", directory / "settings.py")
  feature = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(feature)
  groups, by_name, groups_list = group_index(settings)
  parts = settings, groups, by_name, groups_list
  monkeypatch.setattr(feature, "get_settings_cached", lambda: parts)
  monkeypatch.setitem(feature.settings_cache, "categories", build_menu_categories(settings, by_name))
  monkeypatch.setattr(feature, "HAS_PARAMS", False)
  for name, result in (
    ("get_ssh_key_status", {}), ("read_setting_favorites", {"favorites": ["LongTuningKiV"]}),
    ("read_setting_profiles", {}), ("read_popular_values_memory", {}), ("read_setting_unit_index", {}),
    ("get_device_network_snapshot", {}), ("get_device_setting_group_names", []),
  ):
    monkeypatch.setattr(feature, name, lambda result=result: result)
  monkeypatch.setattr(feature, "get_device_setting_values", lambda status: {})
  monkeypatch.setattr(feature, "observe_param_values", lambda values: None)
  monkeypatch.setattr(feature, "get_param_values", lambda names, defaults: {
    name: 50 if name == "LongTuningKiV" else defaults[name] for name in names})
  tuning = {"LongTuningKpV", "LongTuningKiV", "LongTuningKf"}
  for active in (True, False, True):
    monkeypatch.setattr(feature, "current_vehicle_settings_context", lambda active=active: ("hyundai", active))
    catalog = feature._settings_catalog_payload()
    snapshot = feature._settings_snapshot_payload()
    visible = {item["name"] for items in catalog["items_by_group"].values() for item in items}
    assert (tuning <= visible) == active
    assert (tuning <= snapshot["values"].keys()) == active
    assert snapshot["favorites"] == (["LongTuningKiV"] if active else [])
    if active:
      assert snapshot["values"]["LongTuningKiV"] == 50


def test_c3x_lite_hardware_setting_is_exposed(settings, params):
  by_name = {p["name"]: p for p in params}
  c3x_lite = by_name["HardwareC3xLite"]
  assert (c3x_lite["min"], c3x_lite["max"], c3x_lite["default"]) == (0, 1, 0)
  assert c3x_lite["control"] == "toggle"
  assert c3x_lite["risk"] == "high"

  jetlink = by_name["JetlinkTransport"]
  assert (jetlink["min"], jetlink["max"], jetlink["default"]) == (0, 3, 0)
  assert jetlink["control"] == "select"
  assert all(len(jetlink["options"][locale]) == 4 for locale in ("ko", "en", "zh"))
  assert '{"JetlinkTransport", {PERSISTENT, INT, "0"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")

  vehicle = next(category for category in settings["menu"] if category["id"] == "VEHICLE")
  device_hardware = next(group for group in vehicle["groups"] if group["id"] == "VEH_DEVICE")
  assert device_hardware["params"] == ["CommaPedalEnabled", "HardwareC3xLite", "JetlinkTransport"]


def test_comma_pedal_toggle_is_default_off_and_under_device_hardware(settings, params):
  by_name = {p["name"]: p for p in params}
  pedal = by_name["CommaPedalEnabled"]
  assert pedal["title"] == "Comma Pedal사용"
  assert pedal["descr"].startswith("ACC 미장착 차량(CC_ONLY_CAR)에서 Comma Pedal로 가감속을 제어함.")
  for key in ("descr", "edescr", "cdescr"):
    assert "CC_ONLY_CAR" in pedal[key] and "Cruise ready" in pedal[key]
    assert "HardwareC3xLite" not in pedal[key]
  assert "순정 크루즈 컨트롤이 우선" in pedal["descr"]
  assert (pedal["min"], pedal["max"], pedal["default"]) == (0, 1, 0)
  assert pedal["control"] == "toggle"
  assert pedal["risk"] == "high"
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"CommaPedalEnabled", {PERSISTENT, INT, "0"}}' in params_keys
  vehicle = next(category for category in settings["menu"] if category["id"] == "VEHICLE")
  device_hardware = next(group for group in vehicle["groups"] if group["id"] == "VEH_DEVICE")
  assert pedal["name"] in device_hardware["params"]


def test_wide_camera_fallback_setting_is_exposed(settings, params):
  by_name = {p["name"]: p for p in params}
  use_wide_camera = by_name["UseWideCamera"]
  assert (use_wide_camera["min"], use_wide_camera["max"], use_wide_camera["default"]) == (0, 1, 1)
  assert use_wide_camera["control"] == "toggle"
  assert use_wide_camera["risk"] == "high"
  assert "재부팅" in use_wide_camera["descr"]
  assert "Reboot" in use_wide_camera["edescr"]

  system = next(category for category in settings["menu"] if category["id"] == "SYSTEM")
  camera = next(group for group in system["groups"] if group["id"] == "SYS_CAMERA")
  assert camera["params"] == ["UseWideCamera"]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"UseWideCamera", {PERSISTENT, BOOL, "1"}}' in params_keys


def test_driver_monitoring_setting_is_default_on_search_only_and_session_state_is_internal(settings, params):
  by_name = {p["name"]: p for p in params}
  enabled = by_name["DriverMonitoringEnabled"]
  assert (enabled["min"], enabled["max"], enabled["default"]) == (0, 1, 1)
  assert enabled["control"] == "toggle"
  assert enabled["risk"] == "high"
  assert enabled["search_only"] is True
  assert "DM 카메라" in enabled["descr"] and "법규" in enabled["descr"]
  assert "DM camera" in enabled["edescr"] and "laws" in enabled["edescr"]
  assert "DriverMonitoringSessionDisabled" not in by_name

  vehicle = next(category for category in settings["menu"] if category["id"] == "VEHICLE")
  driver_monitoring = next(group for group in vehicle["groups"] if group["id"] == "VEH_DM")
  assert driver_monitoring["params"][:2] == ["DriverMonitoringEnabled", "DriverMonitoringMode"]

  groups, indexed, _ = group_index(settings)
  categories = build_menu_categories(settings, indexed)
  driver_monitoring_view = next(
    group for category in categories for group in category["groups"] if group["id"] == "VEH_DM"
  )
  assert "DriverMonitoringEnabled" in driver_monitoring_view["sections"][0]["items"]
  assert driver_monitoring_view["count"] == sum(
    1 for name in driver_monitoring["params"]
    if not indexed[name].get("detail_parent") and not indexed[name].get("search_only")
  )
  assert enabled in groups[enabled["group"]]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"DriverMonitoringEnabled", {PERSISTENT, BOOL, "1"}}' in params_keys
  assert '{"DriverMonitoringSessionDisabled", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, BOOL}}' in params_keys


def test_atc_is_directly_accessible_and_stock_settings_source_is_first(settings):
  _, by_name, _ = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  driving = next(category for category in categories if category["id"] == "DRIVING")
  [card] = [group for group in driving["groups"] if group["id"] == "VNAVI"]
  assert [section["id"] for section in card["sections"]] == ["VNAVI_CAMERA", "VNAVI_CURVE"]
  atc = categories[0]
  assert atc["id"] == "ATC"
  general, stock = atc["groups"]
  assert [group["id"] for group in atc["groups"]] == ["ATC_GENERAL", "ATC_VNAVI"]
  master, tbt = stock["sections"]
  assert [section["id"] for section in stock["sections"]] == ["VNAVI_SETTINGS", "VNAVI_TBT"]
  assert master["items"] == ["VehicleNaviAtcSeparateSettings"]
  assert by_name[master["items"][0]]["default"] == 0
  assert "VehicleNaviAtcPreLaneChange" not in by_name
  assert "AtcPreLaneChange" not in by_name
  assert "VehicleNaviAtcPreLaneChange" not in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert "AtcPreLaneChange" not in PARAMS_KEYS_PATH.read_text(encoding="utf-8")

  names = [name for group in (card, stock) for section in group["sections"] for name in section["items"]]
  assert len(names) == len(set(names))
  assert set(names) == {name for name in by_name if name == "UseHiPass" or name.startswith(("VehicleNavi", "VehicleSpeedCamera"))}
  elsewhere = {name for category in categories for group in category["groups"] if group is not card and group is not stock
               for section in group["sections"] for name in section["items"]}
  assert not elsewhere.intersection(names)
  steering = next(group for group in driving["groups"] if group["id"] == "STEER")
  lane_change = next(section for section in steering["sections"] if section["id"] == "STEER_LANECHANGE")
  assert lane_change["items"] == ["LaneChangeNeedTorque", "LaneChangeDelay", "LaneChangeBsd", "LaneLineCheck"]
  assert set(general["sections"][0]["items"]) == {
    "AutoTurnControl", "AutoTurnControlRightLaneChange", "AutoTurnControlSpeedTurn", "AutoTurnControlTurnEnd",
    "AutoTurnMapChange",
  }
  assert by_name["AutoTurnControlRightLaneChange"]["detail_parent"] == "AutoTurnControl"
  assert (general["count"], stock["count"]) == (4, 9)
  assert "UseHiPass" in tbt["items"]
  assert "UseHiPass" not in lane_change["items"]
  assert by_name["UseHiPass"]["default"] == 0
  assert by_name["UseHiPass"]["control"] == "toggle"
  assert '{"UseHiPass", {PERSISTENT, BOOL, "0"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert "AutoTurnControlRightLaneChange" in elsewhere


def test_vehicle_navi_can_control_exposes_route_filter_modes(settings, params):
  by_name = {p["name"]: p for p in params}
  control = by_name["VehicleNaviCanControl"]
  assert (control["min"], control["max"], control["default"]) == (0, 3, 0)
  assert control["control"] == "select"
  assert all(len(control["options"][locale]) == 4 for locale in ("ko", "en", "zh"))
  assert control["risk"] == "high"
  assert "calculated route" in control["edescr"]
  assert "VehicleSpeedCameraControlMode" in control["related"]

  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  vnavi = next(group for group in driving["groups"] if group["id"] == "VNAVI")
  camera = next(group for group in vnavi["groups"] if group["id"] == "VNAVI_CAMERA")
  assert "VehicleNaviCanControl" in camera["params"]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"VehicleNaviCanControl", {PERSISTENT, INT, "0"}}' in params_keys


def test_speed_bump_early_release_distance_is_exposed_in_centimeters(settings, params):
  by_name = {p["name"]: p for p in params}
  distance = by_name["AutoNaviSpeedBumpEndDistance"]
  assert (distance["min"], distance["max"], distance["default"], distance["unit"]) == (0, 5000, 200, 10)
  assert distance["display_unit"] == "distanceCm"
  assert distance["risk"] == "high"

  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  speed = next(group for group in driving["groups"] if group["id"] == "SPEED")
  bump = next(group for group in speed["groups"] if group["id"] == "SPEED_BUMP")
  assert "AutoNaviSpeedBumpEndDistance" in bump["params"]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"AutoNaviSpeedBumpEndDistance", {PERSISTENT, INT, "200"}}' in params_keys


def test_vehicle_navi_school_zone_control_is_opt_in(settings, params):
  by_name = {p["name"]: p for p in params}
  control = by_name["VehicleNaviSchoolZoneControl"]
  assert (control["min"], control["max"], control["default"]) == (0, 1, 0)
  assert control["control"] == "toggle"
  assert control["risk"] == "high"
  assert "PV5 미지원" in control["descr"]
  assert "Not yet supported on the PV5" in control["edescr"]

  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  vnavi = next(group for group in driving["groups"] if group["id"] == "VNAVI")
  camera = next(group for group in vnavi["groups"] if group["id"] == "VNAVI_CAMERA")
  assert "VehicleNaviSchoolZoneControl" in camera["params"]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"VehicleNaviSchoolZoneControl", {PERSISTENT, BOOL, "0"}}' in params_keys


def test_speedcam_decel_cancel_and_section_average_settings_are_opt_in(settings, params):
  by_name = {p["name"]: p for p in params}
  master, children = "VehicleNaviDecelCancel", ("VehicleNaviDecelCancelBox", "VehicleNaviDecelCancelMobileZone",
                                                 "VehicleNaviDecelCancelBump")
  defaults = {master: 0, "VehicleNaviSectionAvgControl": 0, **{name: 1 for name in children},
              "VehicleNaviDecelCancelUnknown": 0,  # experimental: kind unknown, opt-in
              "VehicleNaviDecelCancelEarlyWarning": 0}  # experimental: wider lead window, opt-in
  for name, default in defaults.items():
    control = by_name[name]
    assert (control["min"], control["max"], control["default"]) == (0, 1, default)
    assert control["control"] == "toggle"
    assert control["risk"] == "high"
  # Per-kind toggles live in the master's detail screen; only the master is opt-in.
  assert not by_name[master].get("detail_parent")
  assert all(by_name[name]["detail_parent"] == master and by_name[name]["group"] == by_name[master]["group"]
             for name in (*children, "VehicleNaviDecelCancelUnknown",
                          "VehicleNaviDecelCancelEarlyWarning"))

  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  vnavi = next(group for group in driving["groups"] if group["id"] == "VNAVI")
  camera = next(group for group in vnavi["groups"] if group["id"] == "VNAVI_CAMERA")
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  for name, default in defaults.items():
    assert name in camera["params"]
    assert f'{{"{name}", {{PERSISTENT, BOOL, "{default}"}}}}' in params_keys
  for removed in ("VehicleNaviSkipBoxCamera", "VehicleNaviSkipMobileZone", "VehicleNaviSectionAvgMargin"):
    assert removed not in by_name
    assert removed not in params_keys


def test_vehicle_navi_curve_control_settings_present(settings):
  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  vnavi = next(group for group in driving["groups"] if group["id"] == "VNAVI")
  curve = next(group for group in vnavi["groups"] if group["id"] == "VNAVI_CURVE")
  expected = [
    "VehicleNaviCurveControl",
    "VehicleNaviCurveMppControl",
    "VehicleNaviRampCurveControl",
    "VehicleNaviCurveSpeedFactor",
    "VehicleNaviCurveCtrlEnd",
    "VehicleNaviJunctionAssist",
  ]
  for name in expected:
    assert name in curve["params"]
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  for name in expected:
    assert name in params_keys


def test_vehicle_navi_route_drive_setting_defaults_off(settings, params):
  by_name = {p["name"]: p for p in params}
  atc = by_name["VehicleNaviRouteDrive"]
  assert (atc["control"], atc["min"], atc["max"], atc["default"]) == ("toggle", 0, 1, 0)
  category = next(category for category in settings["menu"] if category["id"] == "ATC")
  vnavi = next(group for group in category["groups"] if group["id"] == "ATC_VNAVI")
  tbt = next(group for group in vnavi["groups"] if group["id"] == "VNAVI_TBT")
  assert "VehicleNaviRouteDrive" in tbt["params"]
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"VehicleNaviRouteDrive", {PERSISTENT, BOOL, "0"}}' in params_keys
  assert params_keys.count('{"VehicleNaviRouteDrive",') == 1


def test_tpms_position_setting_matches_device_support(params):
  by_name = {p["name"]: p for p in params}
  show_tpms = by_name["ShowTpms"]
  assert (show_tpms["min"], show_tpms["max"], show_tpms["default"]) == (0, 3, 1)
  assert "C4(MICI)는 해당 없음" in show_tpms["descr"]
  assert "Not applicable to C4 (MICI)" in show_tpms["edescr"]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"ShowTpms", {PERSISTENT, INT, "1"}}' in params_keys


def test_external_hud_brightness_and_orientation_use_catalog_controls(settings, params):
  by_name = {p["name"]: p for p in params}
  brightness = by_name["ClusterHudBrightness"]
  assert (brightness["min"], brightness["max"], brightness["default"]) == (0, 100, 0)
  assert "live_update" not in brightness

  orientation = by_name["ClusterHudOrientation"]
  assert (orientation["min"], orientation["max"], orientation["default"]) == (0, 3, 0)
  assert orientation["control"] == "select"
  assert orientation["descr"].endswith("0: 0도\n1: 미지원\n2: 180도\n3: 미지원")
  assert orientation["options"]["en"] == [
    "0 degrees",
    "Unsupported",
    "180 degrees",
    "Unsupported",
  ]
  panel_layout = by_name["ClusterHudPanelLayout"]
  assert (panel_layout["min"], panel_layout["max"], panel_layout["default"]) == (0, 1, 0)
  assert panel_layout["control"] == "select"
  assert panel_layout["options"]["en"] == [
    "Driving left / info right",
    "Info left / driving right",
  ]
  screen_mode = by_name["ClusterHudScreenMode"]
  assert (screen_mode["min"], screen_mode["max"], screen_mode["default"]) == (-1, 7, 0)
  assert screen_mode["descr"].startswith("-1: 3D 전체화면\n0: 기본(내비/주행 리포트)")
  assert screen_mode["edescr"].startswith("-1: 3D fullscreen\n0: Default (navigation/driving report)")
  assert screen_mode["cdescr"].startswith("-1: 3D全屏\n0: 默认(导航/驾驶报告)")

  display = next(category for category in settings["menu"] if category["id"] == "DISPLAY")
  hud = next(group for group in display["groups"] if group["id"] == "DISP_HUD")
  basic = next(group for group in hud["groups"] if group["id"] == "HUD_BASIC")
  screen = next(group for group in hud["groups"] if group["id"] == "HUD_SCREEN")
  assert basic["params"][:3] == [
    "ClusterHud",
    "ClusterHudBrightness",
    "ClusterHudOrientation",
  ]
  assert screen["params"] == [
    "ClusterHudEncoder",
    "ClusterHudScreenMode",
    "ClusterHudPanelLayout",
    "ClusterHudCameraViewMode",
  ]
  camera_view = by_name["ClusterHudCameraViewMode"]
  assert (camera_view["min"], camera_view["max"], camera_view["default"]) == (0, 4, 0)
  assert camera_view["control"] == "select"
  assert camera_view["options"]["ko"][2:] == ["일반 카메라", "광각 카메라", "속도 자동"]
  assert camera_view["options"]["en"][2:] == ["Narrow camera", "Wide camera", "Speed automatic"]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"ClusterHudBrightness", {PERSISTENT, INT, "0"}}' in params_keys
  assert '{"ClusterHudOrientation", {PERSISTENT, INT, "0"}}' in params_keys
  assert '{"ClusterHudPanelLayout", {PERSISTENT, INT, "0"}}' in params_keys


def test_cluster_camera_preference_is_in_brightness_and_view(settings, params):
  by_name = {p["name"]: p for p in params}
  camera = by_name["ShowCameraWithCluster"]
  assert (camera["min"], camera["max"], camera["default"], camera["unit"]) == (0, 1, 0, 1)
  assert camera["descr"] == "0: 카메라 미표시(기본)\n1: 카메라 영상 표시"
  assert camera["edescr"] == "0: Hide camera (default)\n1: Show camera video"
  assert camera["cdescr"] == "0: 不显示摄像头（默认）\n1: 显示摄像头画面"

  display = next(category for category in settings["menu"] if category["id"] == "DISPLAY")
  brightness = next(group for group in display["groups"] if group["id"] == "DISP_BRIGHT")
  assert brightness["params"] == [
    "ShowCustomBrightness",
    "CarrotUiRenderer",
    "CarrotWebMode",
    "ShowModelView",
    "ShowCameraWithCluster",
  ]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"ShowCameraWithCluster", {PERSISTENT, INT, "0"}}' in params_keys


@pytest.mark.parametrize("name", ["CarrotWebMode", "CarrotUiRenderer"])
def test_modern_display_defaults_and_legacy_recovery(settings, name):
  item = next(p for p in settings["params"] if p["name"] == name)
  assert (item["min"], item["max"], item["default"]) == (0, 1, 1)
  assert '{"%s", {PERSISTENT, INT, "1"}}' % name in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  for prefix, recovery, default in (("", "복구", "기본"), ("e", "recovery", "default"), ("c", "恢复", "默认")):
    assert item[prefix + "title"].endswith("(1)")
    lines = item[prefix + "descr"].splitlines()
    assert lines[1].startswith("0:") and recovery in lines[1]
    assert lines[2].startswith("1:") and default in lines[2]


def test_carrot_radar_is_fixed_without_mode_or_sensitivity(settings, params):
  by_name = {p["name"]: p for p in params}
  for removed_name in (
    "RadarLeadModelMode",
    "RadarDPathMode",
    "RadarMotionMode",
    "CarrotRadarMode",
    "CarrotRadarCutInSensitivity",
  ):
    assert removed_name not in by_name
  vehicle = next(category for category in settings["menu"] if category["id"] == "VEHICLE")
  radar = next(group for group in vehicle["groups"] if group["id"] == "VEH_RADAR")
  assert radar["params"] == [
    "EnableRadarTracks",
    "RadarTrackFlip",
    "EnableCornerRadar",
  ]


def test_parameter_names_are_unique(params):
  names = [p["name"] for p in params]
  assert len(names) == len(set(names))


def test_every_declared_display_unit_is_one_the_ui_knows(params):
  declared = {p["name"]: p["display_unit"] for p in params if "display_unit" in p}
  assert declared, "the migration should have left declarations behind"
  unknown = {name: unit for name, unit in declared.items() if unit not in KNOWN_DISPLAY_UNITS}
  assert unknown == {}


def test_every_declared_control_is_one_the_ui_knows(params):
  declared = {p["name"]: p["control"] for p in params if "control" in p}
  assert declared
  unknown = {name: kind for name, kind in declared.items() if kind not in KNOWN_CONTROL_KINDS}
  assert unknown == {}


# "raw" is the absence of a unit, so declaring it only adds noise.
def test_no_parameter_declares_the_empty_unit(params):
  assert [p["name"] for p in params if p.get("display_unit") == "raw"] == []


def test_a_percent_parameter_still_carries_its_unit(params):
  by_name = {p["name"]: p for p in params}
  # The parameter behind the cruise-speed incident; its unit must survive.
  assert by_name["ApplyModelSpeed"]["display_unit"] == "percent"
  assert by_name["TFollowDecelBoost"]["display_unit"] == "percent"


def test_steer_ratio_rate_has_safe_catalog_and_registry_defaults(params):
  by_name = {p["name"]: p for p in params}
  steer_ratio_rate = by_name["SteerRatioRate"]
  assert (steer_ratio_rate["min"], steer_ratio_rate["max"], steer_ratio_rate["default"]) == (30, 200, 100)
  assert steer_ratio_rate["display_unit"] == "percent"

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"SteerRatioRate", {PERSISTENT, INT, "100"}}' in params_keys


def test_control_overrides_land_on_parameters_that_need_them(params):
  by_name = {p["name"]: p for p in params}
  # Range inference would make these sliders, which is why they are pinned.
  assert by_name["ShowPathMode"]["control"] == "select"
  assert by_name["SoundLanguageSetting"]["control"] == "select"


def test_declared_options_cover_every_value_in_range(params):
  """Labels are indexed from `min`, so a short list silently blanks a choice."""
  declared = {p["name"]: p for p in params if "options" in p}
  assert declared

  for name, p in declared.items():
    span = p["max"] - p["min"] + 1
    for language, labels in p["options"].items():
      assert language in {"ko", "en", "zh"}, f"{name}: unexpected language {language}"
      assert isinstance(labels, list), f"{name}.{language} must be a list"
      assert len(labels) == span, f"{name}.{language} has {len(labels)} labels for {span} values"
      assert all(isinstance(label, str) and label for label in labels), f"{name}.{language} has an empty label"


def test_option_labels_exist_in_every_supported_language(params):
  for p in (p for p in params if "options" in p):
    assert set(p["options"]) == {"ko", "en", "zh"}, p["name"]


def test_every_declared_risk_is_one_the_ui_knows(params):
  declared = {p["name"]: p["risk"] for p in params if "risk" in p}
  unknown = {name: level for name, level in declared.items() if level not in KNOWN_RISK_LEVELS}
  assert unknown == {}


def test_the_incident_parameter_is_flagged_risky(params):
  # ApplyModelSpeed at -1 pins cruise to 5 km/h — the parameter this whole
  # effort started from. It stays marked so its warning badge shows.
  by_name = {p["name"]: p for p in params}
  assert by_name["ApplyModelSpeed"].get("risk") == "high"


def test_declared_numeric_bounds_stay_intact(params):
  """The migration rewrote the whole file, so the values it did not touch
  have to be exactly what they were."""
  by_name = {p["name"]: p for p in params}
  assert (by_name["ApplyModelSpeed"]["min"], by_name["ApplyModelSpeed"]["max"]) == (-120, 120)
  assert by_name["ApplyModelSpeed"]["default"] == 0
  assert by_name["TFollowDecelBoost"]["unit"] == 10


def test_live_geometry_has_zero_default_and_no_enable_switch(settings, params):
  from openpilot.selfdrive.carrot.server.services.params import clamp_numeric
  by_name = {p['name']: p for p in params}
  assert 'CenterToFrontRatioEnabled' not in by_name
  ratio = by_name['CenterToFrontRatio']
  assert (ratio['min'], ratio['nonzero_min'], ratio['max'], ratio['default'], ratio['unit']) == (0, 31, 69, 0, 1)
  assert ratio['display_unit'] == 'percent'
  assert not ratio.get('detail_parent') and not ratio.get('hidden_brands')
  assert ratio['risk'] == 'high'
  keys = PARAMS_KEYS_PATH.read_text(encoding='utf-8')
  assert '{"CenterToFrontRatio", {PERSISTENT, INT, "0"}}' in keys
  assert '{"CenterToFrontRatioEnabled", {PERSISTENT, BOOL}}' in keys  # Migration only, no recreated default.
  categories = build_menu_categories(settings, by_name)
  section = next(section for category in categories for group in category['groups'] for section in group['sections']
                 if 'SteerActuatorDelay' in section['items'])
  assert section['items'].index(ratio['name']) == section['items'].index('SteerActuatorDelay') + 1
  for raw, expected in ((0, 0), (1, 31), (30, 31), (40, 40), (60, 60), (99, 69)):
    assert clamp_numeric(raw, ratio) == expected
  assert clamp_numeric(1, by_name['SteerActuatorDelay']) == 1
  assert '재시작 없이' in ratio['descr']
  assert 'without restarting' in ratio['edescr']
  assert set(ratio['zero_label']) == {'ko', 'en', 'zh'}


def test_declared_nonzero_min_and_zero_labels_are_well_formed(params):
  for item in params:
    if 'nonzero_min' in item:
      assert item['min'] == item['default'] == 0
      assert 0 < item['nonzero_min'] <= item['max']
      assert set(item['zero_label']) == {'ko', 'en', 'zh'}


@pytest.mark.parametrize("hda1, shown", [(True, True), (False, False)])
def test_visible_hda1_shows_only_on_hda1_ccnc(settings, hda1, shown):
  # CcncLaneTypeDetection carries visible_hda1: listed only when current_hda1_ccnc() is True (hidden while unknown)
  groups, by_name, groups_list = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  filtered_groups, _groups_list, filtered_categories, hidden_names = filter_settings_catalog_for_brand(
    groups, groups_list, categories, "hyundai", hda1_ccnc=hda1,
  )
  visible = {item["name"] for items in filtered_groups.values() for item in items}
  menu = {name for category in filtered_categories for group in category["groups"] for section in group["sections"]
          for name in section["items"]}
  assert ("CcncLaneTypeDetection" in visible) == shown and ("CcncLaneTypeDetection" in menu) == shown
  assert ("CcncLaneTypeDetection" in hidden_names) != shown


def test_current_hda1_ccnc_reads_car_params():
  from openpilot.cereal import car
  from opendbc.car.hyundai.values import HyundaiFlags
  from openpilot.selfdrive.carrot.server.services.settings import current_hda1_ccnc

  def params_for(brand, flags):
    cp = car.CarParams.new_message(brand=brand, flags=int(flags))
    return type("P", (), {"get": lambda self, key: cp.to_bytes() if key == "CarParamsPersistent" else None})()

  hda1 = HyundaiFlags.CANFD | HyundaiFlags.CAMERA_SCC
  assert current_hda1_ccnc(params_for("hyundai", hda1))
  assert not current_hda1_ccnc(params_for("hyundai", hda1 | HyundaiFlags.CANFD_HDA2))  # I5 PE / IONIQ 9 (CanfdHDA2=1)
  assert not current_hda1_ccnc(params_for("hyundai", HyundaiFlags.CANFD))  # radar SCC, no CCNC
  assert not current_hda1_ccnc(params_for("toyota", hda1))
  assert not current_hda1_ccnc(type("P", (), {"get": lambda self, key: None})())  # unknown car


def test_carrot_cruise_mode(params):
  assert all(p['name'] != 'CarrotParallaxV4' for p in params)
  item = next(p for p in params if p['name'] == 'CarrotCruiseMode')
  assert (item['min'], item['default'], item['max'], item['unit']) == (0, 0, 3, 1)
  assert item['related'] == ['LfaButtonMode', 'ParallaxLaneAssist', 'CarrotCruiseDecel', 'CarrotCruiseAtcDecel']
  assist = next(p for p in params if p['name'] == 'ParallaxLaneAssist')
  assert (assist['min'], assist['default'], assist['max'], assist['control']) == (0, 1, 1, 'toggle')
  assert assist['related'] == ['CarrotCruiseMode']
  assert '{"ParallaxLaneAssist", {PERSISTENT, BOOL, "1"}}' in PARAMS_KEYS_PATH.read_text(encoding='utf-8')
  button = next(p for p in params if p['name'] == 'LfaButtonMode')
  assert 'CarrotCruiseMode' in button['related']
  assert '일반 크루즈는 별도' in item['descr'] and '일반 크루즈는 별도' in button['descr']
  assert '부팅 시 꺼짐' in item['descr'] and '회색' in item['descr'] and '녹색' in item['descr']
  for key in ('descr', 'edescr', 'cdescr'):
    assert [line[:2] for line in item[key].splitlines()[1:5]] == ['0:', '1:', '2:', '3:']
    assert 'Jetson' in item[key] and 'Parallax' in item[key] and 'Carrot' in item[key]
