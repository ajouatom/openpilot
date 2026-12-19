EXTERNAL_NAVI_SOURCES = frozenset((
  "cam", "section", "bump", "police", "waze", "road", "atc", "atc2", "route",
))
VEHICLE_NAVI_SOURCES = frozenset(("hda", "hda_section", "hda_bump", "hda_curve", "hda_ramp", "hda_atc", "school"))

DECELERATION_SOURCE_LABELS = {
  "cam": "cam",
  "section": "section",
  "bump": "bump",
  "police": "police",
  "waze": "waze",
  "road": "road",
  "atc": "turn",
  "atc2": "turn",
  "route": "route",
  "hda": "cam",
  "hda_section": "section",
  "hda_bump": "bump",
  "hda_curve": "curve",
  "hda_ramp": "ramp",
  "hda_atc": "atc",
  "school": "school",
  "gas": "gas",
  "vturn": "vturn",
  "model": "model",
  "turn": "turn",
}


def is_vehicle_navigation_source(source: str | None) -> bool:
  normalized = str(source or "").strip().lower()
  return normalized in VEHICLE_NAVI_SOURCES or normalized in ("cam:v", "bump:v", "curve:v", "ramp:v", "school:v")


def deceleration_source_presentation(source: str | None, *, vehicle_navi_active: bool = False) -> tuple[str, int]:
  """Return the actual deceleration reason and its source color mode.

  Color mode 2 is the normal deceleration orange, mode 3 is vehicle CAN
  navigation lavender, and mode 4 is external-navigation orange.
  """
  normalized = str(source or "").strip().lower()
  if not normalized:
    return "apply", 2
  if normalized == "gas" and vehicle_navi_active:
    return "gas", 3
  if is_vehicle_navigation_source(normalized):
    base = normalized.removesuffix(":v")
    return DECELERATION_SOURCE_LABELS.get(base, base[:8]), 3
  if normalized in EXTERNAL_NAVI_SOURCES or normalized.endswith(":n"):
    base = normalized.removesuffix(":n")
    return DECELERATION_SOURCE_LABELS.get(base, base[:8]), 4
  if normalized.endswith(":v"):
    base = normalized.removesuffix(":v")
    mode = 3 if base in ("cam", "section", "bump", "curve", "ramp", "school") else 2
    return DECELERATION_SOURCE_LABELS.get(base, base[:8]), mode
  if normalized.endswith(":c"):
    base = normalized.removesuffix(":c")
    return DECELERATION_SOURCE_LABELS.get(base, base[:8]), 2
  return DECELERATION_SOURCE_LABELS.get(normalized, normalized[:8]), 2


def maneuver_presentation(source: str, turn_info: int | None, atc_type: str = "") -> tuple[str, int] | None:
  """Match the web HUD, using only the winning speed constraint for the reason."""
  source = source.strip().lower()
  base = source[:-2] if source.endswith((":n", ":v", ":c")) else source
  mode = 3 if source.endswith(":v") else 4 if source.endswith(":n") else 2
  if base in ("atc", "hda_atc"):
    label = {1: "turn", 2: "turn", 3: "fork", 4: "fork", 7: "uturn"}.get(turn_info, "atc")
    if turn_info is None:
      parts = str(atc_type or "").lower().split()
      if parts[:1] == ["uturn"]:
        label = "uturn"
      elif len(parts) >= 2 and parts[1] in ("left", "right"):
        label = {"turn": "turn", "atc": "turn", "fork": "fork"}.get(parts[0], "atc")
    return label, 3 if base == "hda_atc" else 4 if source == "atc" else mode
  if base == "atc2":  # xTurnInfo describes only the current maneuver.
    return "atc2", 4
  if base in ("stock_turn", "stock_ramp", "hda_curve", "hda_ramp"):
    return base.split("_", 1)[1], 3
  if base in ("vturn", "model"):
    return base, 2
  if base in ("curve", "ramp", "turn", "route"):
    return base, 4 if source == "route" else mode
  return None


def format_vehicle_navi_junction(junction_type: int, side: int, distance_m: int | float) -> str:
  """Return compact HUD/cluster label for stock-navi fork/merge guidance, or empty string."""
  jtype = int(junction_type or 0)
  if jtype == 1:
    kind = "FORK"
  elif jtype == 2:
    kind = "MERGE"
  else:
    return ""
  arrow = "<- " if int(side or 0) == 1 else (" ->" if int(side or 0) == 2 else "")
  dist = max(0, int(round(float(distance_m or 0))))
  dist_text = "NOW" if dist == 0 else f"{dist}m"
  if int(side or 0) == 1:
    return f"{arrow}{kind} {dist_text}"
  if int(side or 0) == 2:
    return f"{kind}{arrow} {dist_text}"
  return f"{kind} {dist_text}"


def navigation_status_presentation(vehicle_available: bool, external_active: bool) -> tuple[str, int] | None:
  """Return the navigation availability badge, independent of speed control."""
  if external_active:
    return "NAVI", 4
  if vehicle_available:
    return "vNAVI", 3
  return None


def external_navigation_connected(legacy_remote: str | None, carrot_navi_connected: bool) -> bool:
  """Return external-navigation connectivity without consulting speed-control state."""
  return bool(str(legacy_remote or "").strip()) or bool(carrot_navi_connected)
