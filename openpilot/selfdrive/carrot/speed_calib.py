"""GPS speed calibration (GpsSpeedCalib).

Learns k = true speed / carState.vEgo from GPS Doppler speed, so the HUD can show the real speed and the
speed-camera decel can aim at the real speed (carrot_serv._camera_target_kph).

Why this shape (owner's car, 12-08 log, 108 segments, steady |a|<0.4):
- vEgo reads +2.2 % vs GPS, the cluster +6.3 %; the GPS speed lags vEgo by 0.35 s -> compare the GPS speed with
  the vEgo of 0.35 s earlier (ring buffer of carState samples keyed by logMonoTime).
- Only steady, straight, flat, good-fix samples: wheel speed vs ground speed differs in turns, on grades
  (GPS 3D vs 2D) and under slip.
- Cumulative (owner request 12-09): ONE histogram of the ratios over all drives, stored in GpsSpeedHist
  (sparse {bin: count}, fixed bins -> bounded size). k = median of all counts. A median of everything already
  resists an outlier drive, so there is no per-drive reject rule and short drives still add their samples.
- Adaptivity (tires, pressure): when the total passes W_CAP every count is scaled by W_CAP/total, so old drives
  fade and new samples keep moving the median (a step change crosses the median after ~W_CAP*ln2 new samples).
- Saved every SAVE_PERIOD_S while driving and at finish: the comma four loses power with the ignition, so an
  end-of-drive hook alone never ran (12-08: GpsSpeedRatio stayed 0 after several drives). The histogram is loaded
  once at drive start and only incremented in memory, so each save rewrites the whole state (no double count);
  a power cut loses at most the samples since the last save.
- Migration: GpsSpeedHist empty but GpsSpeedRatio > 0 (old per-drive merge) -> seed min(weight, W_CAP) counts at
  that ratio's bin.
- Learning always runs (the toggle only gates use), so the value is ready when the owner turns it on.
Invariants: GpsSpeedRatio is 0 (total < MIN_SAMPLES) or in [K_MIN, K_MAX]; GpsSpeedRatioWeight = total <= W_CAP (+ 2-decimal
rounding) after a save; nothing is written before the drive-start load (n > n_saved only while started).
"""
from collections import deque

from openpilot.common.swaglog import cloudlog

GPS_LAG_NS = int(0.35 * 1e9)
MATCH_TOL_NS = int(0.06 * 1e9)  # carrot_man loop is 20 Hz -> nearest carState sample within one loop
MIN_SPEED = 10.0  # m/s, both GPS and vEgo
MAX_ACCEL = 0.3
MAX_STEER_DEG = 5.0
MAX_GRADE = 0.02  # |vNED down| / speed
MAX_H_ACC = 5.0  # m
MAX_SPEED_ACC = 0.5  # m/s

BIN_LO, BIN_STEP, N_BINS = 0.90, 0.0005, 401  # 0.90 .. 1.10
MIN_SAMPLES = 300  # ~5 min of qualifying highway samples (~1/s pass the filters)
SAVE_PERIOD_S = 60.
W_CAP = 30000.0
K_MIN, K_MAX = 0.90, 1.05


def bin_of(ratio):
  return round((ratio - BIN_LO) / BIN_STEP)


def hist_median(hist):
  """Median ratio of a sparse {bin: count} histogram, 0.0 when empty."""
  half, acc = sum(hist.values()) / 2.0, 0.0
  for i in sorted(hist):
    acc += hist[i]
    if acc >= half > 0:
      return BIN_LO + i * BIN_STEP
  return 0.0


def camera_target_kph(target_kph, k, v_clu_ratio):
  """True-speed camera target -> cluster km/h for carrotMan.desiredSpeed.

  Unit chain: carrotMan.desiredSpeed is cluster km/h (min'd with v_cruise_kph in carrot_functions._update_carrot_man,
  then v_cruise = kph/3.6 * vCluRatio -> vEgo m/s; vCluRatio = vEgo / vEgoCluster). True speed = vEgo * k.
  For true speed == target: vEgo = target/k -> cluster = vEgo / vCluRatio = target / (k * vCluRatio).
  k <= 0 (not learned) or an implausible vCluRatio leaves the target unchanged.
  """
  if k <= 0 or v_clu_ratio <= 0.5 or target_kph >= 250:
    return target_kph
  return target_kph / (k * v_clu_ratio)


class GpsSpeedCalib:
  def __init__(self, params):
    self.params = params
    self.hist = {}  # bin -> count, all drives (loaded at drive start)
    self.n = self.n_saved = 0  # samples added this drive / at the last save
    self.cs_buf = deque(maxlen=32)  # (logMonoTime, ok, vEgo); 32 x 50 ms covers the 0.35 s lag
    self.started = False
    self.last_gps_ns = 0
    self.last_save_ns = 0

  def load(self):
    """Drive start: stored histogram, or a seed from the old single value (migration)."""
    raw = self.params.get("GpsSpeedHist")
    try:
      hist = {int(i): float(c) for i, c in (raw or {}).items()}
      hist = {i: c for i, c in hist.items() if 0 <= i < N_BINS and c > 0}
    except (AttributeError, TypeError, ValueError):
      cloudlog.warning(f"GpsSpeedCalib: bad GpsSpeedHist {raw!r:.80}, starting empty")
      hist = {}
    if not hist:
      k, w = self.params.get_float("GpsSpeedRatio"), self.params.get_float("GpsSpeedRatioWeight")
      if k > 0 and w > 0 and 0 <= bin_of(k) < N_BINS:
        hist = {bin_of(k): min(w, W_CAP)}
    self.hist, self.n, self.n_saved = hist, 0, 0

  def add_ratio(self, ratio):
    i = bin_of(ratio)
    if 0 <= i < N_BINS:
      self.hist[i] = self.hist.get(i, 0.0) + 1
      self.n += 1

  def median(self):
    return hist_median(self.hist)

  def update(self, sm, gps_service):
    started = sm.alive['deviceState'] and sm['deviceState'].started
    if self.started and not started:
      self.finish()
    if started and not self.started:
      self.load()
      self.last_save_ns = sm.logMonoTime['deviceState']
    self.started = started
    if not started:
      return
    now_ns = sm.logMonoTime['deviceState']
    if now_ns - self.last_save_ns > SAVE_PERIOD_S * 1e9 and self.save() is not None:
      self.last_save_ns = now_ns

    if sm.updated['carState']:
      cs = sm['carState']
      ok = (cs.vEgo > MIN_SPEED and abs(cs.aEgo) < MAX_ACCEL and abs(cs.steeringAngleDeg) < MAX_STEER_DEG and
            not cs.standstill)
      self.cs_buf.append((sm.logMonoTime['carState'], ok, cs.vEgo))

    gps_ns = sm.logMonoTime[gps_service]
    if not sm.updated[gps_service] or gps_ns == self.last_gps_ns:
      return
    self.last_gps_ns = gps_ns
    gps = sm[gps_service]
    if not (gps.hasFix and gps.horizontalAccuracy < MAX_H_ACC and gps.speedAccuracy < MAX_SPEED_ACC and
            gps.speed > MIN_SPEED and len(gps.vNED) == 3 and abs(gps.vNED[2]) < MAX_GRADE * gps.speed):
      return
    want = gps_ns - GPS_LAG_NS
    best = min(self.cs_buf, key=lambda s: abs(s[0] - want), default=None)
    if best is None or abs(best[0] - want) > MATCH_TOL_NS or not best[1]:
      return
    self.add_ratio(gps.speed / best[2])

  def save(self):
    """Write the cumulative state. Returns the stored (k, total), or None when no new sample since the last save."""
    if self.n <= self.n_saved:
      return None
    total = sum(self.hist.values())
    if total > W_CAP:  # fade old drives so new samples keep moving the median
      self.hist = {i: c * W_CAP / total for i, c in self.hist.items()}
    self.hist = {i: round(c, 2) for i, c in self.hist.items() if round(c, 2) > 0}  # 2 decimals: small JSON
    total = sum(self.hist.values())
    k = min(K_MAX, max(K_MIN, self.median())) if total >= MIN_SAMPLES else 0.0
    self.params.put("GpsSpeedHist", self.hist)
    self.params.put_float("GpsSpeedRatio", k)
    self.params.put_float("GpsSpeedRatioWeight", total)
    self.n_saved = self.n
    cloudlog.info(f"GpsSpeedCalib: +{self.n} this drive -> k {k:.4f} total {total:.0f}")
    return k, total

  def finish(self):
    """End of drive (offroad transition or process exit): final save, then reset for the next drive."""
    out = self.save()
    self.n = self.n_saved = 0
    self.cs_buf.clear()
    return out
