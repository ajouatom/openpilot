from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.controls.lib.queue_follow import QueueFollow


def sample(state, tick, **updates):
  cs = NS(vEgo=.7, aEgo=0., standstill=False, brakePressed=False, gasPressed=False, softHoldActive=0,
          brakeHoldActive=False, parkingBrake=False, canValid=True)
  lead = NS(status=True, radar=True, radarTrackId=3, dRel=6., vLead=.7, vRel=0., aLeadK=0.)
  args = {"enabled": True, "stopping": False, "stop_distance": 5.3}
  for k, value in updates.items():
    if k in args:
      args[k] = value
    elif hasattr(cs, k):
      setattr(cs, k, value)
    else:
      assert hasattr(lead, k)
      setattr(lead, k, value)
  return state.update(cs, lead, 1. + tick * .05, **args)


@pytest.mark.parametrize("change", [
  {"enabled": False}, {"stopping": True}, {"standstill": True}, {"gasPressed": True},
  {"brakePressed": True}, {"softHoldActive": 1}, {"brakeHoldActive": True}, {"parkingBrake": True},
  {"canValid": False}, {"status": False}, {"radar": False}, {"radarTrackId": 5}, {"dRel": 4.},
  {"vRel": -.5}, {"aLeadK": -.6}, {"vLead": 0.}, {"vEgo": 5.}, {"aEgo": -1.},
  {"stop_distance": 4.4}, {"vRel": float('nan')}, {"dRel": float('inf')},
])
def test_crawl_withdrawal(change):
  state = QueueFollow()
  for i in range(90):
    amount = sample(state, i)
  assert amount == .5
  assert sample(state, 90, **change) == 0.


def test_fast_approach_and_distinct_timestamps():
  state = QueueFollow()
  for i in range(80):
    assert sample(state, i, vEgo=5. if i < 42 else .7) == 0.
  for i in range(80, 85):
    sample(state, i)
  assert 0. < sample(state, 85) < .1
  assert sample(state, 85) == 0.
  assert sample(state, 86) == 0.


def test_opening_range_can_never_move_standstill_reference():
  state = QueueFollow()
  for i in range(80):
    assert sample(state, i, standstill=True, stopping=i < 60, vEgo=0., vLead=.6,
                  vRel=.6, aLeadK=.4, dRel=5.4 + .03*i) == 0.
