from types import SimpleNamespace
from unittest.mock import patch

import pytest

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.tesla.dash_speed import DashSpeed
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.speed_sync import MS, SpeedSynchronizer, selected
from opendbc.car.tesla.tesla_controls import TeslaControls
from opendbc.car.tesla.values import CAR, TeslaFlags

N = 10_000 * MS
WHEEL = bytes.fromhex("295500c000000000")
UI = bytes.fromhex("08102d")


def feedback(speed, counter):
  data = bytes((0x20 | counter, speed, 1, 0, 0, 0, 0))
  return (0x286, bytes(((0x88 + sum(data)) & 255,)) + data, 0)


def test_opt_in_requires_bus_and_long_and_excludes_das_sender():
  fp = gen_empty_fingerprint()
  fp[1][0x3DF] = 8
  with patch("opendbc.car.tesla.interface.Params") as params:
    params.return_value.get_bool.return_value = True
    assert not selected(CarInterface.get_params(CAR.TESLA_MODEL_Y, fp, [], True, False, False))
    fp[1][0x3C2] = 8
    assert not selected(CarInterface.get_params(CAR.TESLA_MODEL_Y, fp, [], False, False, False))
    cp = CarInterface.get_params(CAR.TESLA_MODEL_Y, fp, [], True, False, False)
    assert selected(cp) and not cp.flags & TeslaFlags.AUTO_SPEED_LIMIT
    assert not cp.dashcamOnly and cp.flags & TeslaFlags.AUTO_TURN_SIGNALS


def ready():
  cc = structs.CarControl(enabled=True, longActive=True)
  out = structs.CarState(canValid=True, gearShifter="drive")
  out.cruiseState.enabled = True
  cs = SimpleNamespace(out=out, summon=False)
  sync = SpeedSynchronizer()
  sync.observe([(N, [(0x3C2, WHEEL, 1), (0x213, UI, 1), feedback(80, 1)])])
  return sync, cc, cs


@pytest.mark.parametrize("button,step", [("accelCruise", 1), ("decelCruise", 3), ("accelCruiseLong", 2), ("decelCruiseLong", 4)])
def test_explicit_request_release_and_feedback(button, step):
  sync, cc, cs = ready()
  sync.submit(button, N, True, 30, 140)
  assert not sync.update(cc, cs, N)
  addr, data, bus = sync.update(cc, cs, N + 30 * MS)[0]
  assert (addr, bus, data[0] & 7, data[2]) == (0x213, 1, step, (sum(data[:2]) + 21) & 255)
  assert sync.update(cc, cs, N + 40 * MS)[0][1][0] & 7 == 0
  sync.observe([(N + 100 * MS, [feedback(81, 2)])])
  assert sync.pending is None and not sync.update(cc, cs, N + 100 * MS)


@pytest.mark.parametrize("reason", ["brakePressed", "gasPressed", "stockAeb", "vehicleSensorsInvalid", "standstill", "doorOpen"])
def test_no_replay_after_interruption(reason):
  sync, cc, cs = ready()
  sync.submit("accelCruise", N, True, 30, 140)
  setattr(cs.out, reason, True)
  assert not sync.update(cc, cs, N + 30 * MS)
  setattr(cs.out, reason, False)
  assert not sync.update(cc, cs, N + 40 * MS) and sync.request is None


def test_manual_priority_and_fallback():
  sync, cc, cs = ready()
  sync.submit("decelCruise", N, True, 30, 140)
  sync.observe([(N + MS, [(0x3C2, WHEEL[:3] + b"\xc1" + WHEEL[4:], 1)])])
  assert not sync.update(cc, cs, N + 30 * MS) and sync.request is None
  assert sync.status == "wheel busy/invalid"
  sync, cc, cs = ready()
  sync.submit("decelCruise", N, True, 30, 140)
  assert sync.update(cc, cs, N + 30 * MS)[0][0] == 0x213
  sync.update(cc, cs, N + 40 * MS)
  for i in range(1, 12):
    now = N + i * 100 * MS
    sync.observe([(now, [feedback(80, i + 1), (0x3C2, WHEEL, 1)])])
    frames = sync.update(cc, cs, now)
    if i < 11:
      assert not frames
  assert frames == [(0x3C2, WHEEL[:3] + b"\xff" + WHEEL[4:], 1)]
  assert sync.status == "wheel fallback: waiting for DI"


def test_sync_status_only_reports_observed_change():
  sync, cc, cs = ready()
  sync.submit("accelCruise", N, False, 30, 140)
  assert sync.status == "units mismatch" and not sync.request
  sync.submit("accelCruise", N, True, 30, 140)
  assert sync.status == "queued"
  sync.update(cc, cs, N + 30 * MS)
  assert sync.status == "UI: waiting for DI"
  sync.observe([(N + 60 * MS, [feedback(79, 2)])])
  assert sync.status == "DI changed: 79 km/h"


@pytest.mark.parametrize("pressed,count,expected", [(86, 2, "laneLeft"), (89, 1, "gapAdjustCruise"),
                                                   (86, 8, None), (89, 8, "carrotCruise"), (86, 6, None)])
def test_independent_wheel_actions(pressed, count, expected):
  controls = TeslaControls(1, 0, (1, 2, 1, 4, 0, 0))
  events = []
  for i, position in enumerate([85] + [pressed] * count + [85]):
    stamp = N + i * 100 * MS
    data = bytes((41, position)) + WHEEL[2:]
    if event := controls.observe([(stamp, [(0x3C2, data, 1)])], stamp):
      events.append(event)
  assert events == ([expected] if expected else [])


@pytest.mark.parametrize("positions,engaged_at,expected", [
  ([3], 0, "gapAdjustCruise"), ([3, 4, 3], 0, "carrotCruise"), ([4], 5, None),
  ([3] * 8, 0, "AlwaysLateral"), ([3, 4] + [3] * 6, 0, None), ([3, 1], 0, None),
])
def test_stalk_tap_requires_prior_engagement_and_uses_deepest_detent(positions, engaged_at, expected):
  controls = TeslaControls(0, 1, (0, 0, 0, 0, 1, 2))
  events = []
  for i, position in enumerate([0] * 6 + positions + [0]):
    stamp = N + i * 100 * MS
    data = bytes((0, position << 4 | i, 0))
    if event := controls.observe([(stamp, [(0x229, data, 1)])], stamp, engaged=i >= engaged_at):
      events.append(event)
  assert events == ([expected] if expected else [])


def test_stale_or_reversed_tap_not_replayed():
  controls = TeslaControls(0, 0, (1, 1, 0, 0, 0, 0))
  for i, position in [(0, 85), (1, 86), (4, 85), (5, 86), (6, 89), (7, 85)]:
    stamp = N + i * 100 * MS
    assert not controls.observe([(stamp, [(0x3C2, bytes((41, position)) + WHEEL[2:], 1)])], stamp)


@pytest.mark.parametrize("addr,action", [(0x3C2, "laneLeft"), (0x229, "carrotCruise")])
def test_hold_needs_neutral_and_fires_once(addr, action):
  controls = TeslaControls(1, 3)
  events = []
  for i in range(12):
    stamp = N + i * 100 * MS
    pressed = i not in (1, 11)
    data = (bytes([41, 86 if pressed else 85]) + bytes(6) if addr == 0x3C2
            else bytes([0, i | (48 if pressed else 0), 0]))
    event = controls.observe([(stamp, [(addr, data, 1)])], stamp)
    if event:
      events.append((i, event))
  assert events == [(8, action)]


def test_stale_feedback_and_duplicate_requests_do_not_replay():
  sync, cc, cs = ready()
  sync.submit("accelCruise", N + 251 * MS, True, 30, 140)
  assert sync.request is None
  sync.submit("decelCruise", N, True, 30, 140)
  sync.submit("accelCruise", N + MS, True, 30, 140)
  assert sync.update(cc, cs, N + 30 * MS)[0][1][0] & 7 == 3
  assert not sync.update(cc, cs, N + 200 * MS)


def test_wheel_rejects_simultaneous_left_input():
  controls = TeslaControls(1, 0)
  for i in range(10):
    stamp = N + i * 100 * MS
    data = WHEEL if not i else bytes.fromhex("2996000000000000")
    assert controls.observe([(stamp, [(0x3C2, data, 1)])], stamp) is None


def test_dash_only_lowers_learned_speed(tmp_path):
  path = tmp_path / "dash.json"
  dash = DashSpeed("TESLA_MODEL_3", path)
  for _ in range(599):
    dash.observe(26, 26.31, 0)
  assert dash.planner_target(26) == 26
  dash.observe(26, 26.31, 0)
  assert dash.maybe_save(120)
  assert 25.68 < DashSpeed("TESLA_MODEL_3", path).planner_target(26) < 25.71
