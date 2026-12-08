"""Device support services that are not plain Params reads."""
from __future__ import annotations

import math
import subprocess
import threading
import time
from datetime import datetime, timezone
from copy import deepcopy
from typing import Any, Dict, List

from .params import HAS_PARAMS, Params, get_param_value, get_param_values
from .ssh_keys import get_ssh_key_status


# ── calibration ──────────────────────────────────────────────
def get_calibration_status() -> Dict[str, Any]:
  """Parse CalibrationParams and return human-readable status."""
  if not HAS_PARAMS:
    return {"calibrated": False, "pitch": None, "yaw": None}

  params = Params()
  try:
    calib_bytes = params.get("CalibrationParams")
    if not calib_bytes:
      return {"calibrated": False, "pitch": None, "yaw": None}

    import openpilot.cereal.messaging as messaging
    from openpilot.cereal import log
    calib = messaging.log_from_bytes(calib_bytes, log.Event).liveCalibration

    uncal = 0  # cereal::LiveCalibrationData::Status::UNCALIBRATED
    try:
      uncal = log.LiveCalibrationData.Status.uncalibrated
    except Exception:
      pass

    if calib.calStatus == uncal:
      return {"calibrated": False, "pitch": None, "yaw": None}

    pitch = round(math.degrees(calib.rpyCalib[1]), 1)
    yaw = round(math.degrees(calib.rpyCalib[2]), 1)
    return {"calibrated": True, "pitch": pitch, "yaw": yaw}
  except Exception:
    return {"calibrated": False, "pitch": None, "yaw": None}

def get_gps_speed_calib_status() -> Dict[str, Any]:
  """GpsSpeedCalib learning state for the calibration popup (speed_calib.py writes these params every 60 s)."""
  empty = {"enabled": False, "ratio": 0.0, "samples": 0.0, "p10": None, "p90": None}
  if not HAS_PARAMS:
    return empty
  try:
    from openpilot.selfdrive.carrot.speed_calib import BIN_LO, BIN_STEP, MIN_SAMPLES
    params = Params()
    hist = params.get("GpsSpeedHist") or {}
    if isinstance(hist, (bytes, str)):
      import json
      hist = json.loads(hist or "{}")
    bins = sorted((int(i), float(c)) for i, c in hist.items() if float(c) > 0)
    total = sum(c for _, c in bins)

    def quantile(q):
      acc = 0.0
      for i, c in bins:
        acc += c
        if acc >= q * total:
          return round(BIN_LO + i * BIN_STEP, 4)
      return None
    return {"enabled": bool(params.get_bool("GpsSpeedCalib")), "ratio": float(params.get_float("GpsSpeedRatio") or 0.0),
            "samples": round(total), "min_samples": MIN_SAMPLES,
            "p10": quantile(0.1) if total else None, "p90": quantile(0.9) if total else None}
  except Exception:
    return empty


# Single source for the Device tab's parameters.
#
# The group -> parameter mapping used to exist twice: here as a flat default
# map, and again in web/js/pages/setting_device_config.js as four arrays. The
# two never disagreed, but nothing stopped them from doing so silently. The
# groups below are shipped to the browser in the settings snapshot so the web
# reads its parameter names from this list instead of restating them.
#
# Order matters: it is the order the rows are rendered in.
DEVICE_SETTING_GROUPS: tuple[tuple[str, tuple[tuple[str, Any], ...]], ...] = (
  ("Device", (
    ("DeviceType", "unknown"),
    ("DongleId", ""),
    ("HardwareSerial", ""),
    ("LanguageSetting", "main_en"),
    ("SoftwareMenu", 1),
  )),
  ("Software", (
    ("UpdaterCurrentDescription", ""),
    ("UpdaterState", ""),
    ("UpdateAvailable", False),
    ("UpdaterFetchAvailable", False),
    ("UpdateFailedCount", 0),
    ("UpdaterTargetBranch", ""),
    ("GitBranch", ""),
    ("UpdaterAvailableBranches", ""),
    ("LastUpdateTime", ""),
    ("UpdaterNewDescription", ""),
  )),
  ("Toggles", (
    ("OpenpilotEnabledToggle", False),
    ("ExperimentalMode", False),
    ("ExperimentalModeConfirmed", False),
    ("DisengageOnAccelerator", False),
    ("IsLdwEnabled", False),
    ("AlwaysOnDM", False),
    ("RecordFront", False),
    ("RecordAudio", False),
    ("IsMetric", False),
    ("LongitudinalPersonality", 1),
  )),
  ("Developer", (
    ("AdbEnabled", False),
    ("SshEnabled", False),
    ("JoystickDebugMode", False),
    ("LongitudinalManeuverMode", False),
    ("AlphaLongitudinalEnabled", False),
    ("GithubUsername", ""),
    ("GithubSshKeys", ""),
  )),
)

DEVICE_SETTING_DEFAULTS: Dict[str, Any] = {
  name: default
  for _group, entries in DEVICE_SETTING_GROUPS
  for name, default in entries
}


# The Tools > Info dialog is a read-only support snapshot, not a Params
# settings group.  Keep its data contract here so it can add hardware values
# (IMEI, modem status) without pretending they are writable Params.
TOOL_DEVICE_INFO_PARAM_DEFAULTS: Dict[str, Any] = {
  "DongleId": "",
  "HardwareSerial": "",
  "DevicePosition": "",
  "GitBranch": "",
  "GitCommit": "",
  "GitCommitDate": "",
  "GitPullTime": "",
}


def _text(value: Any) -> str:
  return str(value or "").strip()


def _first_text(value: Any) -> str:
  if isinstance(value, (list, tuple)):
    return next((_text(item) for item in value if _text(item)), "")
  return _text(value)


def _hardware_value(hardware: Any, method: str, default: Any = "") -> Any:
  try:
    return getattr(hardware, method)()
  except Exception:
    return default


def _boot_time() -> str:
  """Return the current OS boot timestamp without persisting device metadata."""
  try:
    with open("/proc/stat", encoding="utf-8") as stat_file:
      for line in stat_file:
        key, _, value = line.partition(" ")
        if key != "btime":
          continue
        timestamp = float(value.strip())
        return datetime.fromtimestamp(timestamp, tz=timezone.utc).isoformat().replace("+00:00", "Z")
  except (OSError, OverflowError, ValueError):
    pass
  return ""


def get_tools_device_info() -> Dict[str, Any]:
  """Return the compact, local-only device support snapshot for Tools.

  The IMEI deliberately comes from HARDWARE rather than Params: it is a modem
  identity, not a user setting, and should never enter setting history or a
  writable parameter endpoint.  Every field is best-effort so an unavailable
  modem leaves the rest of the support card usable.
  """
  values = get_param_values(list(TOOL_DEVICE_INFO_PARAM_DEFAULTS), TOOL_DEVICE_INFO_PARAM_DEFAULTS)
  device_type = "unknown"
  imei = ""
  hardware_serial = ""
  modem_version = ""
  network: Dict[str, Any] = {}
  sim: Dict[str, Any] = {}
  hardware = None
  try:
    from openpilot.system.hardware import HARDWARE
    hardware = HARDWARE
  except Exception:
    # Web info must remain available while hardware services are starting.
    pass
  if hardware is not None:
    device_type = _text(_hardware_value(hardware, "get_device_type", device_type)) or device_type
    try:
      imei = _text(hardware.get_imei(0))
    except Exception:
      pass
    hardware_serial = _text(_hardware_value(hardware, "get_serial"))
    modem_version = _text(_hardware_value(hardware, "get_modem_version"))
    network_value = _hardware_value(hardware, "get_network_info", {})
    sim_value = _hardware_value(hardware, "get_sim_info", {})
    network = network_value if isinstance(network_value, dict) else {}
    sim = sim_value if isinstance(sim_value, dict) else {}

  serial = _text(values.get("HardwareSerial")) or hardware_serial
  return {
    "identity": {
      "device_type": device_type,
      "imei": imei,
      "imei_available": bool(imei),
      "dongle_id": _text(values.get("DongleId")),
      "hardware_serial": serial,
      "position": _text(values.get("DevicePosition")),
    },
    "software": {
      "branch": _text(values.get("GitBranch")),
      "commit": _text(values.get("GitCommit")),
      "commit_date": _text(values.get("GitCommitDate")),
      "last_update": _text(values.get("GitPullTime")),
    },
    "connectivity": {
      "carrier": _text(network.get("operator")),
      "technology": _text(network.get("technology")),
      "state": _text(network.get("state")),
      "sim_state": _first_text(sim.get("sim_state")),
      "modem_version": modem_version,
    },
    "runtime": {
      "boot_time": _boot_time(),
    },
  }


def get_device_setting_group_names() -> Dict[str, list]:
  """Group -> parameter names, for the browser to read its groups from."""
  return {group: [name for name, _default in entries] for group, entries in DEVICE_SETTING_GROUPS}

DEVICE_NETWORK_REFRESH_INTERVAL_SEC = 15.0
_network_cache_lock = threading.Lock()
_network_cache: Dict[str, Any] = {
  "monotonic": 0.0,
  "data": None,
}


def get_device_setting_values(ssh_status: Dict[str, Any] | None = None) -> Dict[str, Any]:
  """Read every value needed to render the Device settings groups."""
  names = [
    name for name in DEVICE_SETTING_DEFAULTS
    if name not in ("DeviceType", "GithubUsername", "GithubSshKeys")
  ]
  values = get_param_values(names, DEVICE_SETTING_DEFAULTS)
  try:
    from openpilot.system.hardware import HARDWARE
    values["DeviceType"] = HARDWARE.get_device_type()
  except Exception:
    values["DeviceType"] = DEVICE_SETTING_DEFAULTS["DeviceType"]

  status = ssh_status if isinstance(ssh_status, dict) else get_ssh_key_status()
  values["GithubUsername"] = status.get("username", values.get("GithubUsername", ""))
  # The UI only needs presence, so the public snapshot never carries key bodies.
  values["GithubSshKeys"] = "1" if status.get("has_keys") else ""
  return values


# ── network viewer data ────────────────────────────────────
def _split_nmcli_line(line: str) -> List[str]:
  parts: List[str] = []
  buf: List[str] = []
  escaped = False
  for ch in line:
    if escaped:
      buf.append(ch)
      escaped = False
    elif ch == "\\":
      escaped = True
    elif ch == ":":
      parts.append("".join(buf))
      buf = []
    else:
      buf.append(ch)
  parts.append("".join(buf))
  return parts


def get_wifi_networks() -> List[Dict[str, Any]]:
  """Read visible Wi-Fi networks without connecting, forgetting, or editing."""
  from openpilot.common.wifi_coexistence import direct_ap_active
  # This is a read-only background viewer, not an explicit request to scan.
  # Query only the station cache while the other interface serves Jetson.
  discovery = ["ifname", "wlan0", "--rescan", "no"] if direct_ap_active() else ["--rescan", "auto"]
  try:
    proc = subprocess.run(
      ["nmcli", "-t", "-f", "ACTIVE,SSID,SECURITY,SIGNAL", "dev", "wifi", "list", *discovery],
      check=False,
      capture_output=True,
      encoding="utf-8",
      errors="replace",
      timeout=3,
    )
  except Exception:
    return []

  if proc.returncode != 0:
    return []

  seen: Dict[str, Dict[str, Any]] = {}
  for raw in proc.stdout.splitlines():
    parts = _split_nmcli_line(raw)
    if len(parts) < 4:
      continue
    active, ssid, security, signal = parts[:4]
    ssid = ssid.strip()
    if not ssid:
      continue
    try:
      signal_value = int(signal)
    except Exception:
      signal_value = None
    entry = {
      "ssid": ssid,
      "connected": active.strip().lower() == "yes",
      "security": security.strip(),
      "signal": signal_value,
      "secure": bool(security.strip() and security.strip() != "--"),
    }
    prev = seen.get(ssid)
    if prev is None or (entry["connected"] and not prev.get("connected")) or ((entry["signal"] or 0) > (prev.get("signal") or 0)):
      seen[ssid] = entry

  return sorted(seen.values(), key=lambda n: (not n.get("connected"), -(n.get("signal") or -1), n.get("ssid") or ""))


def get_wifi_ip_address() -> str:
  try:
    proc = subprocess.run(
      ["nmcli", "-t", "-f", "IP4.ADDRESS", "dev", "show", "wlan0"],
      check=False,
      capture_output=True,
      encoding="utf-8",
      errors="replace",
      timeout=2,
    )
  except Exception:
    return ""

  if proc.returncode != 0:
    return ""

  for raw in proc.stdout.splitlines():
    if ":" not in raw:
      continue
    value = raw.split(":", 1)[1].strip()
    if value:
      return value.split("/", 1)[0]
  return ""


def _network_param_values() -> Dict[str, Any]:
  return {
    "tethering_enabled": get_param_value("HotspotOnBoot", False),
    "roaming_enabled": get_param_value("GsmRoaming", False),
    "gsm_metered": get_param_value("GsmMetered", False),
    "apn": get_param_value("GsmApn", ""),
  }


def get_device_network_snapshot() -> Dict[str, Any]:
  """Return immediately without running NetworkManager commands."""
  with _network_cache_lock:
    cached = _network_cache.get("data")
    snapshot = deepcopy(cached) if isinstance(cached, dict) else None
  if snapshot is not None:
    snapshot.update(_network_param_values())
    return snapshot
  return {
    "wifi": [],
    "ip_address": "",
    **_network_param_values(),
  }


def refresh_device_network() -> Dict[str, Any]:
  """Refresh the slow NetworkManager data for future request snapshots."""
  data = {
    "wifi": get_wifi_networks(),
    "ip_address": get_wifi_ip_address(),
    **_network_param_values(),
  }
  with _network_cache_lock:
    _network_cache["monotonic"] = time.monotonic()
    _network_cache["data"] = deepcopy(data)
  return deepcopy(data)


def get_device_network(force: bool = False) -> Dict[str, Any]:
  """Compatibility entry point: only an explicit force may perform I/O."""
  return refresh_device_network() if force else get_device_network_snapshot()
