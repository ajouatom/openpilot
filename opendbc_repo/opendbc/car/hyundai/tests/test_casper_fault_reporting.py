import ast
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from opendbc.car import structs
from opendbc.car.hyundai.casper_scc import CasperSccMonitor
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.car.hyundai.hyundaican import suppress_casper_ev_fca11_fault


def load_stock_aeb_boundary():
  path = Path(__file__).parents[1] / "carstate.py"
  tree = ast.parse(path.read_text(encoding="utf8"))
  cls = next(x for x in tree.body if isinstance(x, ast.ClassDef) and x.name == "CarState")
  update = next(x for x in cls.body if isinstance(x, ast.FunctionDef) and x.name == "update")
  node = next(
    x for x in update.body if isinstance(x, ast.If) and "not self.CP.flags & HyundaiFlags.CC_ONLY_CAR" in ast.unparse(x.test) and "aeb_src" in ast.unparse(x)
  )
  wrapper = ast.parse("def check(self, cp_cruise, ret): pass")
  wrapper.body[0].body = [node]
  env = {"CAR": CAR, "HyundaiFlags": HyundaiFlags}
  exec(compile(ast.fix_missing_locations(wrapper), str(path), "exec"), env)
  return env["check"]


def sample(monitor, ms, *, state="lead", speed=14.0, distance=24.0, relative=-1.5, lateral=0.0, counter=None,
           status=2, fail=0, scc_error=0, mode=0, aeb_error=0, age=0, camera_off=False, warning=0, boundary=None):
  now = 1_000_000_000 + ms * 1_000_000
  obj, distance, relative = {"lead": (1, distance, relative), "empty": (0, 204.6, 239.4), "missing": (2, 204.7, 239.5)}[state]
  vl = {"SCC11": {"ACC_ObjStatus": obj, "ObjValid": int(obj == 1), "ACC_ObjDist": distance, "ACC_ObjRelSpd": relative,
                  "ACC_ObjLatPos": lateral, "AliveCounterACC": (ms // 20) % 16 if counter is None else counter},
        "SCC12": {"ACCFailInfo": scc_error, "ACCMode": mode, "AEB_Failinfo": aeb_error, "AEB_CmdAct": 0, "TakeOverReq": 0},
        "FCA11": {"FCA_Status": status, "FCA_Failinfo": fail, "CF_VSM_Warn": warning, "CF_VSM_DecCmdAct": 0, "FCA_CmdAct": 0}}
  stamp = now - age * 1_000_000
  stamps = {"SCC11": {"ACC_ObjStatus": stamp}, "SCC12": {"ACCFailInfo": stamp if camera_off else now},
            "FCA11": {"FCA_Status": stamp if camera_off else now}}
  parser = NS(vl=vl, ts_nanos=stamps, _last_update_nanos=now)
  ret = structs.CarState.new_message()
  ret.vEgo = speed
  if boundary:
    cp = NS(carFingerprint=CAR.HYUNDAI_CASPER_EV, flags=int(HyundaiFlags.CAMERA_SCC | HyundaiFlags.USE_FCA), openpilotLongitudinalControl=True)
    boundary(NS(CP=cp, casper_scc_monitor=monitor), parser, ret)
  else:
    monitor.update(parser, ret)
  return ret


@pytest.mark.parametrize("status,fail,expected", [(2, 0, False), (3, 0, True), (2, 3, True), (3, 3, True)])
def test_received_fca_fault_is_separate_from_controller_failure(status, fail, expected):
  ret = sample(CasperSccMonitor(), 0, status=status, fail=fail, boundary=load_stock_aeb_boundary())
  assert ret.stockFcaFault == expected
  assert not ret.stockSccFault and not ret.stockFcaFaultConfirmed
  outgoing = suppress_casper_ev_fca11_fault({"FCA_Status": status, "FCA_Failinfo": fail})
  assert outgoing["FCA_Failinfo"] == 0
  assert ret.stockFcaFault == expected


@pytest.mark.parametrize("mode,fail", [(0, 1), (1, 2), (0, 3), (3, 0)])
def test_scc_fault_is_seen_even_with_normal_fca(mode, fail):
  ret = sample(CasperSccMonitor(), 0, mode=mode, scc_error=fail, boundary=load_stock_aeb_boundary())
  assert ret.stockSccFault and not ret.stockFcaFault


def test_persistent_unpaired_fca_and_explicit_aeb_failure():
  m = CasperSccMonitor()
  for ms in range(0, 121, 20):
    ret = sample(m, ms, fail=3)
    assert ret.stockFcaFaultConfirmed == (ms >= 100)
    assert not ret.stockSccFault
  assert sample(m, 140, aeb_error=1).stockFcaFaultConfirmed


@pytest.mark.parametrize("prior, duration", [("empty", 140), ("lead", 80)])
def test_fca_tail_after_recovery_does_not_extend_lead_loss(prior, duration):
  m = CasperSccMonitor()
  for ms in range(0, 600, 20):
    sample(m, ms, state=prior)
  for ms in range(600, 600 + duration + 60, 20):
    offset = ms - 600
    ret = sample(m, ms, state="missing" if offset < duration else prior, fail=3 if offset < duration else 0,
                 status=3 if offset <= duration else 2)
    assert not ret.stockSccFault and not ret.stockSccLeadUnavailable and not ret.stockFcaFaultConfirmed


@pytest.mark.parametrize("prior, limit", [("empty", 200), ("lead", 100)])
def test_persistent_scc_loss_even_without_fca(prior, limit):
  m = CasperSccMonitor()
  sample(m, 0, state=prior)
  for ms in range(20, 240, 20):
    assert sample(m, ms, state="missing").stockSccLeadUnavailable == (ms >= limit + 20)


def test_rolling_limit_counts_only_scc11_invalid_intervals():
  m = CasperSccMonitor()
  for ms in range(0, 920, 20):
    missing = ms < 60 or 300 <= ms < 360 or 800 <= ms < 900
    ret = sample(m, ms, state="missing" if missing else "empty")
    assert ret.stockSccLeadUnavailable == (ms >= 880)


def test_scc11_recovery_requires_valid_data_not_just_absence_of_confirmed_loss():
  m = CasperSccMonitor()
  assert not sample(m, 0, state="empty").stockSccLeadInvalid
  assert not sample(m, 20, state="lead", status=3).stockSccLeadInvalid
  ret = sample(m, 40, state="missing")
  assert ret.stockSccLeadInvalid and not ret.stockSccLeadUnavailable
  assert not sample(m, 60, state="empty").stockSccLeadInvalid
  assert sample(m, 80, state="empty", counter=3).stockSccLeadInvalid
  assert sample(m, 140, state="empty", age=60).stockSccLeadInvalid
  assert not sample(m, 160, state="lead").stockSccLeadInvalid


def test_recovered_empty_interruptions_do_not_combine():
  # Two all-ones bursts with a one-frame FCA tail and 560 ms of no target between them.
  m = CasperSccMonitor()
  for ms in range(0, 1800, 20):
    missing = 600 <= ms < 700 or 1260 <= ms < 1380
    ret = sample(m, ms, state="missing" if missing else "empty", fail=3 if missing else 0,
                 status=3 if missing or ms in (700, 1380) else 2)
    assert not ret.stockSccLeadUnavailable and not ret.stockFcaFaultConfirmed
    assert ret.stockFcaFault == (missing or ms in (700, 1380))


@pytest.mark.parametrize("case", ["lead", "short_gap", "counter", "unpaired", "scc_error", "startup", "stale", "warning", "fca", "aeb"])
def test_loss_history_requires_clean_no_target_evidence(case):
  m = CasperSccMonitor()
  second = 1000 if case == "short_gap" else 1260
  for ms in range(600 if case == "startup" else 0, second + 120, 20):
    missing = 600 <= ms < 700 or ms >= second
    state = "missing" if missing else ("lead" if case == "lead" and ms < 600 else "empty")
    ret = sample(m, ms, state=state, fail=3 if missing and case != "unpaired" else 0,
                 scc_error=int(case == "scc_error" and ms == 900), age=80 if case == "stale" and ms == 900 else 0,
                 counter=(ms // 20 - 1) % 16 if case == "counter" and ms == 900 else None,
                 warning=int(case == "warning" and ms == 660), aeb_error=int(case == "aeb" and ms == 900),
                 status=3 if case == "fca" and ms == 900 else 2)
  assert ret.stockSccLeadUnavailable


@pytest.mark.parametrize("empty_ms,limit", [(20, 100), (380, 200)])
def test_track_loss_uses_last_fresh_lead_not_an_old_track(empty_ms, limit):
  m = CasperSccMonitor()
  sample(m, 0)
  start = empty_ms + 20
  for ms in range(20, start, 20):
    sample(m, ms, state="empty")
  for ms in range(start, start + limit + 20, 20):
    assert sample(m, ms, state="missing", fail=3).stockSccLeadUnavailable == (ms >= start + limit)


def test_recovery_does_not_clear_confirmed_loss():
  m = CasperSccMonitor()
  for ms in range(0, 1400, 20):
    missing = 600 <= ms < 820
    ret = sample(m, ms, state="missing" if missing else "empty", fail=3 if missing else 0)
    assert ret.stockSccLeadUnavailable == (ms >= 800)


def test_rolling_window_expires_only_elapsed_part_of_old_loss():
  m = CasperSccMonitor()
  for ms in range(0, 1140, 20):
    missing = ms < 120 or ms >= 940
    ret = sample(m, ms, state="missing" if missing else "empty")
    assert not ret.stockSccLeadUnavailable  # at most 180 ms within any one second
  assert sample(m, 1140, state="missing").stockSccLeadUnavailable


@pytest.mark.parametrize("speed, off, expected", [(0, True, False), (10, True, True), (0, False, True)])
def test_stale_scc11_and_stationary_camera_shutdown(speed, off, expected):
  m = CasperSccMonitor()
  sample(m, 0, speed=speed)
  ret = sample(m, 120, speed=speed, age=120, camera_off=off)
  assert ret.stockSccLeadUnavailable == expected


def test_changed_track_and_clock_restart_clear_stale_evidence():
  m = CasperSccMonitor()
  for ms in range(0, 1600, 20):
    ret = sample(m, ms)
  assert ret.stockSccLeadFrozen
  assert not sample(m, 0).stockSccLeadFrozen
  assert not sample(m, 20).stockSccLeadUnavailable


@pytest.mark.parametrize("gap", [False, True])
def test_unchanged_moving_object_across_short_interruptions(gap):
  m = CasperSccMonitor()
  for ms in range(0, 1800, 20):
    state = "missing" if gap and 400 <= ms < 460 else "lead"
    ret = sample(m, ms, state=state, distance=37.1, relative=0.3)
    assert ret.stockSccLeadFrozen == (ms >= 1500)
    assert not ret.stockSccFault
  assert not sample(m, 1800, distance=37.2, relative=0.3).stockSccLeadFrozen


@pytest.mark.parametrize("case", ["stopped", "same_speed", "changed", "empty", "counter", "duplicate", "long_gap"])
def test_no_freeze_on_stationary_or_changing_data_or_stale_reads(case):
  m = CasperSccMonitor()
  for ms in range(0, 2600, 20):
    ret = sample(m, 0 if case == "duplicate" else ms, speed=0 if case == "stopped" else 15,
                 relative=0 if case == "same_speed" else 1, lateral=ms // 500 if case == "changed" else 0,
                 state="empty" if case == "empty" or (case == "long_gap" and 800 <= ms < 1400) else "lead",
                 counter=1 if case == "counter" else None)
    assert not ret.stockSccLeadFrozen
    if case == "counter" and ms >= 100:
      assert ret.stockSccLeadUnavailable
