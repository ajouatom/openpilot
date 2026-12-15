import ast
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from opendbc.car import structs
from opendbc.car.hyundai.casper_scc import CasperSccRecovery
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


@pytest.mark.parametrize("status,fail,expected", [(2, 0, False), (3, 0, True), (2, 3, True), (3, 3, True)])
def test_received_fault_is_reported_before_outgoing_fca_suppression(status, fail, expected):
  received = {"FCA_Status": status, "FCA_Failinfo": fail, "CF_VSM_Warn": 0, "CF_VSM_DecCmdAct": 0, "FCA_CmdAct": 0}
  cp = NS(carFingerprint=CAR.HYUNDAI_CASPER_EV, flags=int(HyundaiFlags.CAMERA_SCC | HyundaiFlags.USE_FCA), openpilotLongitudinalControl=True)
  ret = structs.CarState.new_message()
  parser = NS(vl={"FCA11": received, "SCC12": {"TakeOverReq": 0}}, ts_nanos={}, _last_update_nanos=0)
  load_stock_aeb_boundary()(NS(CP=cp, casper_scc_recovery=CasperSccRecovery()), parser, ret)
  assert ret.stockSccFault == expected
  assert not ret.stockSccNoLeadRecovery
  assert not ret.stockSccNoLeadInterruption
  outgoing = suppress_casper_ev_fca11_fault(dict(received))
  assert outgoing["FCA_Failinfo"] == 0
  assert received["FCA_Failinfo"] == fail  # keep RX evidence separate


def sample(tracker, ms, state, *, fail=0, stale=False, scc_error=False):
  now = 1_000_000_000 + ms * 1_000_000
  status, distance, speed = {"empty": (0, 204.6, 239.4), "missing": (2, 204.7, 239.5),
                             "lead": (1, 10.4, 0.2), "other": (2, 204.6, 239.4)}[state]
  vl = {"SCC11": {"ACC_ObjStatus": status, "ObjValid": status == 1, "ACC_ObjDist": distance, "ACC_ObjRelSpd": speed},
        "SCC12": {"ACCFailInfo": int(scc_error), "AEB_Failinfo": 0, "AEB_CmdAct": 0, "TakeOverReq": 0},
        "FCA11": {"FCA_Status": 3 if fail else 2, "FCA_Failinfo": fail, "CF_VSM_Warn": 0, "CF_VSM_DecCmdAct": 0, "FCA_CmdAct": 0}}
  stamps = {"SCC11": {"ACC_ObjStatus": now}, "SCC12": {"ACCFailInfo": now}, "FCA11": {"FCA_Status": 0 if stale else now}}
  return tracker.update(NS(vl=vl, ts_nanos=stamps, _last_update_nanos=now), bool(fail))


@pytest.mark.parametrize("case", ["paired", "lead", "stale", "other", "scc_error", "other_fail", "no_fault", "gap", "short"])
def test_only_paired_no_target_interruption_can_recover(case):
  tracker = CasperSccRecovery()
  for ms in range(560 if case == "short" else 0, 620, 20):
    assert not sample(tracker, ms, "lead" if case == "lead" else "empty")
  # SCC11 can change one frame before the FCA flag.
  state = "other" if case == "other" else "missing"
  assert not sample(tracker, 620, state)
  for ms in (640, 660, 680):
    assert not sample(tracker, ms, state, fail={"other_fail": 1, "no_fault": 0}.get(case, 3),
                      stale=case == "stale", scc_error=case == "scc_error")
  assert sample(tracker, 800 if case == "gap" else 700, "empty") == (case == "paired")
  if case == "paired":
    assert sample(tracker, 720, "lead")
    assert not sample(tracker, 740, "lead", stale=True)


def test_long_unavailability_and_direct_reacquisition_do_not_qualify():
  for duration, after in ((200, "empty"), (60, "lead")):
    tracker = CasperSccRecovery()
    for ms in range(0, 620, 20):
      sample(tracker, ms, "empty")
    for ms in range(620, 620 + duration, 20):
      assert not sample(tracker, ms, "missing", fail=3)
    assert not sample(tracker, 620 + duration, after)
    assert not sample(tracker, 640 + duration, "empty")


@pytest.mark.parametrize("before, duration, extended", [(120, 80, False), (460, 160, True), (1000, 140, True)])
def test_empty_track_history_for_active_and_recovered_interruptions(before, duration, extended):
  tracker = CasperSccRecovery()
  for ms in range(0, before, 20):
    sample(tracker, ms, "empty")
  for ms in range(before, before + duration, 20):
    assert not sample(tracker, ms, "missing", fail=3)
    assert tracker.interrupted == extended
  assert sample(tracker, before + duration, "empty")
  assert not tracker.interrupted


@pytest.mark.parametrize("problem", ["lead", "stale", "scc_error", "other_fail", "tail"])
def test_losing_matching_evidence_ends_the_interruption(problem):
  tracker = CasperSccRecovery()
  for ms in range(0, 600, 20):
    sample(tracker, ms, "empty")
  sample(tracker, 600, "missing", fail=3)
  assert tracker.interrupted
  for ms in (620, 640, 660):
    state = {"lead": "lead", "tail": "empty"}.get(problem, "missing")
    sample(tracker, ms, state, fail=1 if problem == "other_fail" else 3, stale=problem == "stale", scc_error=problem == "scc_error")
  assert not tracker.interrupted
  assert not sample(tracker, 680, "empty")


def test_skew_ends_at_last_faulted_frame_before_clean_sample():
  tracker = CasperSccRecovery()
  for ms in range(0, 600, 20):
    sample(tracker, ms, "empty")
  for ms in range(600, 720, 20):
    sample(tracker, ms, "missing", fail=3)
  for ms in (720, 740):
    sample(tracker, ms, "empty", fail=3)
    assert tracker.interrupted
  assert sample(tracker, 760, "empty")
