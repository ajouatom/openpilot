"""Learn the small offset between Tesla's displayed speed and true vehicle speed.

Tesla's DI_uiSpeed (shown on the center screen) is typically ~1.2% higher than
DI_vehicleSpeed, so holding 100 km/h true speed can display 101 on the screen.
This module learns the steady-state offset across 10 speed bands and computes a
slightly lower cruise target without changing the native set speed.
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path

MPH = 0.44704
BAND_MPS = 4.0
BAND_STARTS = tuple(4.0 + i * BAND_MPS for i in range(10))  # 4..44 m/s (~14..158 km/h)
BAND_CENTERS = tuple(lo + BAND_MPS / 2.0 for lo in BAND_STARTS)
MIN_SAMPLES = 600          # 30 s at planner rate
STEADY_ACCEL_MPS2 = 0.15   # near-constant speed so smoothing lag washes out
MAX_SAMPLE_MPS = 3.0 * MPH
SAVE_INTERVAL_S = 120.0
SCHEMA_VERSION = 1
MIN_APPLY_MPS = 15.0 * MPH  # ~24 km/h


def default_path() -> Path:
  override = os.environ.get("CARROT_DASH_SPEED_PATH")
  if override:
    return Path(override)
  root = Path("/data") if Path("/data").is_dir() else Path.home() / ".comma"
  return root / "carrot" / "tesla_dash_speed.json"


def _max_overread_mps(true_mps: float) -> float:
  return min(MAX_SAMPLE_MPS, max(0.0, true_mps) * 0.03 + 1.0 * MPH)


class DashSpeed:
  def __init__(self, car: str, path: Path | None = None):
    self.path = default_path().with_name(f"{car}_dash_speed.json") if path is None else Path(path)
    self.means = [0.0] * len(BAND_STARTS)
    self.counts = [0] * len(BAND_STARTS)
    self._dirty = False
    self._last_save_s = 0.0
    self.defer_save = self.saved = None
    self._load()

  def learned(self) -> bool:
    return any(c >= MIN_SAMPLES for c in self.counts)

  def observe(self, v_ego: float, v_cluster: float, a_ego: float, *, standstill: bool = False) -> None:
    if standstill or not (math.isfinite(v_ego) and math.isfinite(v_cluster) and math.isfinite(a_ego)):
      return
    if not BAND_STARTS[0] <= v_ego < BAND_STARTS[-1] + BAND_MPS or v_cluster <= 0.0 or abs(a_ego) > STEADY_ACCEL_MPS2:
      return
    # Cars without DI_uiSpeed copy vEgo into vEgoCluster; skip exact copies.
    if v_cluster == v_ego:
      return
    over = v_cluster - v_ego
    if abs(over) > MAX_SAMPLE_MPS:
      return
    idx = min(len(BAND_STARTS) - 1, int((v_ego - BAND_STARTS[0]) // BAND_MPS))
    count = min(self.counts[idx] + 1, 6000)
    self.means[idx] += (over - self.means[idx]) / count
    self.counts[idx] = count
    self._dirty = True

  def overread_mps(self, true_mps: float) -> float:
    ready = [(BAND_CENTERS[i], self.means[i]) for i, c in enumerate(self.counts) if c >= MIN_SAMPLES]
    if not ready or not math.isfinite(true_mps) or true_mps <= 0.0:
      return 0.0
    if true_mps <= ready[0][0]:
      est = ready[0][1] * min(1.0, true_mps / ready[0][0])
    elif true_mps >= ready[-1][0]:
      x0, y0 = ready[-1]
      est = y0 * (true_mps / x0)
    else:
      est = ready[-1][1]
      for (x0, y0), (x1, y1) in zip(ready, ready[1:], strict=False):
        if x0 <= true_mps <= x1:
          t = (true_mps - x0) / (x1 - x0)
          est = y0 + t * (y1 - y0)
          break
    return max(0.0, min(est, _max_overread_mps(true_mps)))

  def planner_target(self, selected_mps: float) -> float:
    """True speed where true_speed + overread(true_speed) == selected_mps."""
    if not math.isfinite(selected_mps) or selected_mps < MIN_APPLY_MPS or not self.learned():
      return selected_mps
    target = selected_mps
    for _ in range(4):
      target = selected_mps - self.overread_mps(target)
    return max(0.0, min(selected_mps, target))

  def maybe_save(self, now_s: float) -> bool:
    if not self._dirty or now_s - self._last_save_s < SAVE_INTERVAL_S:
      return False
    self._last_save_s = now_s
    if self.defer_save is None:
      return self.save(now_s)
    data = self.snapshot()
    if self.saved == data:
      self._dirty = False
      return False
    self.defer_save(data)
    return True  # Submitted. A failed write remains eligible for retry.

  def snapshot(self):
    return {
      "version": SCHEMA_VERSION,
      "band_starts_mps": list(BAND_STARTS),
      "means_mps": [round(m, 5) for m in self.means],
      "counts": list(self.counts),
    }

  def write_snapshot(self, data):
    try:
      self.path.parent.mkdir(parents=True, exist_ok=True)
      tmp = self.path.with_name(f".{self.path.name}.{os.getpid()}.tmp")
      tmp.write_text(json.dumps(data, indent=2) + "\n")
      os.replace(tmp, self.path)
    except OSError:
      return False
    self.saved = data
    return True

  def save(self, now_s: float = 0.0) -> bool:
    if not self.write_snapshot(self.snapshot()):
      return False
    self._dirty = False
    self._last_save_s = now_s
    return True

  def _load(self) -> None:
    try:
      data = json.loads(self.path.read_text())
    except (OSError, ValueError, TypeError):
      return
    if not isinstance(data, dict) or data.get("version") != SCHEMA_VERSION:
      return
    starts = data.get("band_starts_mps")
    means = data.get("means_mps")
    counts = data.get("counts")
    if starts != list(BAND_STARTS) or not isinstance(means, list) or not isinstance(counts, list):
      return
    if len(means) != len(BAND_STARTS) or len(counts) != len(BAND_STARTS):
      return
    for i, (m, c) in enumerate(zip(means, counts, strict=True)):
      if isinstance(m, (int, float)) and isinstance(c, int) and math.isfinite(m) and abs(m) <= MAX_SAMPLE_MPS and c >= 0:
        self.means[i] = float(m)
        self.counts[i] = min(c, 6000)
