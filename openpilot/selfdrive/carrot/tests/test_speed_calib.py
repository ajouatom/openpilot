# GpsSpeedCalib learner (speed_calib.py) + camera target conversion used by carrot_serv.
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
    self.mono["carState"] = t_ns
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


def test_save_gating_and_offroad_transition():
  p = FakeParams()
  cal, sm = sc.GpsSpeedCalib(p), FakeSM()
  drive(cal, sm, 300, lambda t: 25.0)
  assert cal.finish() is None and "GpsSpeedRatio" not in p.d  # < 600 samples: not saved, but reset
  assert cal.n == 0
  drive(cal, sm, 800, lambda t: 25.0)
  sm.data["deviceState"] = SimpleNamespace(started=False)
  cal.update(sm, GPS)  # offroad transition saves
  assert p.d["GpsSpeedRatio"] == pytest.approx(0.978, abs=0.001)
  assert p.d["GpsSpeedRatioWeight"] > 600 and cal.n == 0


def test_combine_weighted_cap_clamp_reject():
  assert sc.combine(0.0, 0.0, 0.98, 1000) == (0.98, 1000)
  k, w = sc.combine(1.00, 1000, 0.98, 1000)
  assert k == pytest.approx(0.99) and w == 2000
  assert sc.combine(0.99, 29900, 0.99, 1000)[1] == sc.W_CAP
  assert sc.combine(0.0, 0.0, 1.08, 1000)[0] == sc.K_MAX
  assert sc.combine(0.0, 0.0, 0.85, 1000)[0] == sc.K_MIN
  assert sc.combine(0.98, 5000, 1.02, 1000) == (0.98, 5000)  # > 3 % off a trusted value: rejected
  assert sc.combine(0.98, 2000, 1.02, 1000)[1] == 3000  # not trusted yet: merged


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
