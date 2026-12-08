"""GPS speed calibration (GpsSpeedCalib).

Learns k = true speed / carState.vEgo from GPS Doppler speed, so the HUD can show the real speed and the
speed-camera decel can aim at the real speed (carrot_serv._camera_target_kph).

Why this shape (owner's car, 12-08 log, 108 segments, steady |a|<0.4):
- vEgo reads +2.2 % vs GPS, the cluster +6.3 %; the GPS speed lags vEgo by 0.35 s -> compare the GPS speed with
  the vEgo of 0.35 s earlier (ring buffer of carState samples keyed by logMonoTime).
- Only steady, straight, flat, good-fix samples: wheel speed vs ground speed differs in turns, on grades
  (GPS 3D vs 2D) and under slip.
- Per drive: median of the ratios in fixed bins (bounded memory). Saved once per drive (offroad transition or
  process exit) and merged into the stored value with a sample-weighted mean.
- Learning always runs (the toggle only gates use), so the value is ready when the owner turns it on.
Invariants: GpsSpeedRatio is 0 (not learned) or in [K_MIN, K_MAX]; GpsSpeedRatioWeight <= W_CAP.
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
MIN_SAMPLES = 600
W_CAP = 30000.0
K_MIN, K_MAX = 0.90, 1.05
REJECT_DEV = 0.03
REJECT_MIN_W = 3000.0


def combine(k_old, w_old, k_drive, n):
  """Merge one drive's median into the stored value. Returns (k, w)."""
  if k_old <= 0:
    k_old, w_old = 0.0, 0.0
  if w_old > REJECT_MIN_W and abs(k_drive - k_old) > REJECT_DEV * k_old:
    cloudlog.warning(f"GpsSpeedCalib: drive median {k_drive:.4f} rejected (stored {k_old:.4f}, w {w_old:.0f})")
    return k_old, w_old
  k = (k_old * w_old + k_drive * n) / (w_old + n)
  return min(K_MAX, max(K_MIN, k)), min(W_CAP, w_old + n)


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
    self.hist = [0] * N_BINS
    self.n = 0
    self.cs_buf = deque(maxlen=32)  # (logMonoTime, ok, vEgo); 32 x 50 ms covers the 0.35 s lag
    self.started = False
    self.last_gps_ns = 0

  def add_ratio(self, ratio):
    i = round((ratio - BIN_LO) / BIN_STEP)
    if 0 <= i < N_BINS:
      self.hist[i] += 1
      self.n += 1

  def median(self):
    half, acc = self.n / 2.0, 0
    for i, c in enumerate(self.hist):
      acc += c
      if acc >= half:
        return BIN_LO + i * BIN_STEP
    return 0.0

  def update(self, sm, gps_service):
    started = sm.alive['deviceState'] and sm['deviceState'].started
    if self.started and not started:
      self.finish()
    self.started = started
    if not started:
      return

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

  def finish(self):
    """End of drive: save if enough samples, always reset. Returns the stored (k, w) or None."""
    n, k_drive = self.n, self.median()
    self.hist, self.n = [0] * N_BINS, 0
    self.cs_buf.clear()
    if n < MIN_SAMPLES:
      return None
    k, w = combine(self.params.get_float("GpsSpeedRatio"), self.params.get_float("GpsSpeedRatioWeight"), k_drive, n)
    self.params.put_float("GpsSpeedRatio", k)
    self.params.put_float("GpsSpeedRatioWeight", w)
    cloudlog.info(f"GpsSpeedCalib: drive median {k_drive:.4f} n {n} -> k {k:.4f} w {w:.0f}")
    return k, w
