# GpsSpeedCalib learner (speed_calib.py) + camera target conversion used by carrot_serv.
import json
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.carrot import speed_calib as sc

NS = 10**9
GPS = "gpsLocationExternal"


class FakeParams:
  def __init__(self, **kv):
    self.d = dict(kv)

  def get_float(self, k):
    return float(self.d.get(k, 0.0))

  def put_float(self, k, v):
    self.d[k] = v

  def get(self, k):
    return self.d.get(k)

  def put(self, k, v):
    self.d[k] = json.loads(json.dumps(v))  # JSON param round trip: bin keys come back as str


class FakeSM:
  def __init__(self):
    self.data, self.mono, self.upd = {"deviceState": SimpleNamespace(started=True)}, {}, {}
    self.alive = {"deviceState": True}

  def __getitem__(self, k):
    return self.data[k]

  @property
  def updated(self):
    return self.upd

  @property
  def logMonoTime(self):
    return self.mono

  def step(self, t_ns, v_ego, gps_speed=None, a=0.0, steer=0.0, down=0.0, h_acc=1.0, s_acc=0.2, fix=True):
    self.data["carState"] = SimpleNamespace(vEgo=v_ego, aEgo=a, steeringAngleDeg=steer, standstill=False)
    self.mono["carState"] = self.mono["deviceState"] = t_ns
    self.upd = {"carState": True, GPS: gps_speed is not None}
    if gps_speed is not None:
      self.data[GPS] = SimpleNamespace(hasFix=fix, horizontalAccuracy=h_acc, speedAccuracy=s_acc, speed=gps_speed,
                                       vNED=[gps_speed, 0.0, down])
      self.mono[GPS] = t_ns
    self.mono.setdefault(GPS, 0)


def drive(cal, sm, n_gps, v_fn, k_true=0.978, **kw):
  """20 Hz loop; GPS (10 Hz) reports the true speed of 0.35 s ago."""
  for i in range(n_gps * 2):
    t = i * NS // 20
    gps = k_true * v_fn(t / NS - 0.35) if i % 2 == 0 and t / NS > 0.4 else None
    sm.step(t, v_fn(t / NS), gps, **kw)
    cal.update(sm, GPS)


def test_lag_compensation_learns_the_true_ratio_under_a_ramp():
  cal, sm = sc.GpsSpeedCalib(FakeParams()), FakeSM()
  drive(cal, sm, 1000, lambda t: 20.0 + 0.25 * (t % 20))  # |a| 0.25 < 0.3, speed keeps changing
  assert cal.n > 900
  assert cal.median() == pytest.approx(0.978, abs=0.001)


@pytest.mark.parametrize("kw", ({"a": 0.5}, {"steer": 8.0}, {"down": 1.0}, {"h_acc": 6.0}, {"s_acc": 0.8}, {"fix": False}))
def test_filters_drop_bad_samples(kw):
  cal, sm = sc.GpsSpeedCalib(FakeParams()), FakeSM()
  drive(cal, sm, 50, lambda t: 25.0, **kw)
  assert cal.n == 0


def test_slow_speed_dropped():
  cal, sm = sc.GpsSpeedCalib(FakeParams()), FakeSM()
  drive(cal, sm, 50, lambda t: 9.0)
  assert cal.n == 0


def offroad(cal, sm):
  sm.data["deviceState"] = SimpleNamespace(started=False)
  cal.update(sm, GPS)  # offroad transition: final save
  sm.data["deviceState"] = SimpleNamespace(started=True)


def total(p):
  return sum(p.d["GpsSpeedHist"].values())


def test_short_drives_accumulate_and_offroad_saves():
  p = FakeParams()
  cal, sm = sc.GpsSpeedCalib(p), FakeSM()
  drive(cal, sm, 100, lambda t: 25.0)
  n1 = cal.n
  offroad(cal, sm)
  assert p.d["GpsSpeedRatio"] == 0.0 and total(p) == n1 < sc.MIN_SAMPLES  # kept, not published yet
  drive(cal, sm, 800, lambda t: 25.0)
  n2 = cal.n
  offroad(cal, sm)
  assert total(p) == p.d["GpsSpeedRatioWeight"] == n1 + n2 and cal.n == 0
  assert p.d["GpsSpeedRatio"] == pytest.approx(0.978, abs=0.001)


def test_periodic_save_and_two_drives_without_double_count():
  # comma four loses power with the ignition: the value must already be stored mid-drive
  p = FakeParams(GpsSpeedHist={str(sc.bin_of(0.97)): 1000.0})
  cal, sm = sc.GpsSpeedCalib(p), FakeSM()
  drive(cal, sm, 2000, lambda t: 25.0)  # 200 s: several 60 s saves, no offroad transition
  assert cal.started and 1000 + sc.MIN_SAMPLES < total(p) <= 1000 + cal.n
  assert total(p) == p.d["GpsSpeedRatioWeight"]
  n1 = cal.n
  offroad(cal, sm)
  assert total(p) == 1000 + n1  # rewritten whole each save, never re-added
  drive(cal, sm, 600, lambda t: 25.0, k_true=0.99)
  n2 = cal.n
  offroad(cal, sm)
  assert total(p) == 1000 + n1 + n2
  # median of ALL counts (bin of 0.978); a weighted mean of the drives would be ~0.9778
  assert p.d["GpsSpeedRatio"] == pytest.approx(sc.BIN_LO + sc.bin_of(0.978) * sc.BIN_STEP)


def test_cap_scaling_keeps_the_median_moving():
  p = FakeParams(GpsSpeedHist={str(sc.bin_of(0.98)): sc.W_CAP})
  cal = sc.GpsSpeedCalib(p)
  cal.load()
  ks = []
  for _ in range(10):  # tires changed: 0.98 -> 0.97, 3000 samples per drive
    for _ in range(3000):
      cal.add_ratio(0.97)
    k, w = cal.save()
    ks.append(round(k, 4))
    assert w == pytest.approx(sc.W_CAP, abs=1)
  assert ks[0] == 0.98 and ks[-1] == 0.97  # without the cap 30000 old vs 30000 new would never cross


def test_migration_seed_bad_hist_and_clamp():
  p = FakeParams(GpsSpeedRatio=0.985, GpsSpeedRatioWeight=50000.0)
  cal = sc.GpsSpeedCalib(p)
  cal.load()
  assert cal.hist == {sc.bin_of(0.985): sc.W_CAP}
  p.d["GpsSpeedHist"] = "garbage"
  cal.load()
  assert cal.hist == {sc.bin_of(0.985): sc.W_CAP}
  p.d["GpsSpeedHist"] = {str(sc.bin_of(0.97)): 500.0}  # a stored histogram wins over the old value
  cal.load()
  assert cal.hist == {sc.bin_of(0.97): 500.0}
  assert cal.finish() is None  # no new sample: nothing written
  p.d["GpsSpeedHist"] = {str(sc.bin_of(1.08)): 1000.0}
  cal.load()
  cal.add_ratio(1.08)
  assert cal.save() == (sc.K_MAX, 1001.0)


def test_camera_target_means_true_speed():
  # owner's car: vEgo +2.2 % vs GPS, cluster +6.3 % -> k = 1/1.022, vCluRatio = 1.022/1.063
  k, r = 1 / 1.022, 1.022 / 1.063
  clu = sc.camera_target_kph(100.0, k, r)
  assert clu == pytest.approx(106.3)
  v_ego = clu / 3.6 * r  # carrot_functions: v_cruise = desiredSpeed/3.6 * vCluRatio
  assert v_ego * k * 3.6 == pytest.approx(100.0)
  for k_, r_, t in ((0.0, r, 100.0), (k, 0.0, 100.0), (k, r, 250.0)):
    assert sc.camera_target_kph(t, k_, r_) == t


def test_carrot_serv_routes_only_camera_paths_through_the_conversion():
  import ast
  from pathlib import Path
  src = (Path(sc.__file__).parent / "carrot_serv.py").read_text(encoding="utf-8")
  navi = next(n for n in ast.walk(ast.parse(src)) if isinstance(n, ast.FunctionDef) and n.name == "update_navi")
  body = ast.unparse(navi)
  for needle in ("self._camera_target_kph(rear_camera_speed, CS)",
                 "self._camera_target_kph(CS.speedLimit * self.autoNaviSpeedSafetyFactor, CS)",
                 "self._camera_target_kph(CS.vehicleNaviSpeed * self.autoNaviSpeedSafetyFactor, CS)",
                 "self.xSpdLimit if self.xSpdType == 22 else self._camera_target_kph(self.xSpdLimit, CS)"):
    assert needle in body, needle
  assert body.count("_camera_target_kph") == 4
