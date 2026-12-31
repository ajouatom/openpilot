import pytest
from types import SimpleNamespace

from opendbc.can import CANPacker
from opendbc.can.parser import get_raw_value
from opendbc.car import DT_CTRL, structs
from opendbc.car.hyundai import carcontroller, hyundaicanfd
from opendbc.car.hyundai.carcontroller import CarController

D, P = structs.CarState.GearShifter.drive, structs.CarState.GearShifter.park
EXT, QUIET, DEFAULT = carcontroller.APRK_EXT_SESSION, carcontroller.APRK_COM_DISABLE, carcontroller.APRK_DEFAULT_SESSION
TICK = 10_000_000  # one controls frame in CAN nanos


class Crossing:
  """LaneCrossing stand-in: reports `side` once, on the first allowed call after it is set."""
  def __init__(self):
    self.side = 0

  def update(self, md, t, allowed, torque=None, torque_min=250):
    side, self.side = (self.side, 0) if allowed else (0, self.side)
    return side


class Ecu:
  """Parking ECU stand-in: own SPAS frames every 20 ms; answers 10 03 one frame later if `answers`, stops its frames
  after 28 83 01 if `obeys`, resumes on 10 01."""
  def __init__(self, answers=True, obeys=True):
    self.answers, self.obeys = answers, obeys
    self.quiet, self.stock, self.ack = False, 0, 0

  def tick(self, now, sent):
    for addr, dat, _ in sent:
      if addr == carcontroller.APRK_ADDR:
        if dat == EXT and self.answers:
          self.ack = now
        elif dat == QUIET:
          self.quiet = self.obeys
        elif dat == DEFAULT:
          self.quiet = False
    if not self.quiet and now % (2 * TICK) == 0:
      self.stock = now


def make_cc(control=True, test=0, spas=0, ecu=None, mode=1, model=True, spas2_only=0):
  # kick_output_ready as on this branch's cars (CANFD_BLINKER_KICK = 0): carrot-wip's probe cache stays cleared
  cc = SimpleNamespace(blinker_control=control, blinker_test=test, blinker_kick_mode=mode, spas2_only=spas2_only, aprk_spas2_only=0, spas2_sent=-100, aprk_state=0, aprk_frame=0, aprk_nanos=0, aprk_acked=False,
                         lane_crossing=Crossing(), blinker_side=0, blinker_pulse_end=0, frame=0, yellow_until=[0, 0],
                         blinker_kick_model=model, lane_change_prev="off", model_pulse=False, blinker_pulse_start=0, model_hold={}, model_flashes=0, cgw_kick=False, cgw_trial=0, cgw_last_tx=-carcontroller.CGW_REARM_FRAMES,
                         remote_blinker=0, remote_pulse=False, nav_turn=0, nav_side=0, nav_wait=False, nav_on=False, hazard_test=False, hazard_shot_sent=False, hazard_shot_frame=0,
                         CAN=SimpleNamespace(ECAN=0, ACAN=1), packer=CANPacker('hyundai_canfd_generated'), params=SimpleNamespace(STEER_THRESHOLD=250),
                         spas_steer_test=spas, spas_angle=0., aprk_buses=(), kick_output_ready=False, aprk_no_reply_at=0, aprk_refused=False,
                         ecu=ecu or Ecu())
  cc.kick_pulse = lambda CS: CarController.kick_pulse(cc, CS)
  cc.restart_pulse = lambda: CarController.restart_pulse(cc)
  return cc


def run(cc, frames, out):
  sent = []
  for _ in range(frames):
    now = (cc.frame + 1) * TICK
    CS = out()
    CS.can_nanos, CS.aprk_stock_nanos, CS.aprk_ack_nanos = now, cc.ecu.stock, cc.ecu.ack
    msgs = CarController.aprk_blinkers(cc, None, CS)
    sent += msgs
    cc.frame += 1
    cc.ecu.tick((cc.frame + 1) * TICK, msgs)
  return sent


def step(cc, frames, gear, kph, cross=0, lamp=False, tunnel=0, roundabout=False, left_line=10, right_line=10):
  cc.lane_crossing.side = cross or cc.lane_crossing.side
  return run(cc, frames, lambda: SimpleNamespace(controls_ready_count=200, out=SimpleNamespace(
    gearShifter=gear, vEgo=kph / 3.6, leftBlinker=lamp, rightBlinker=False, steeringTorque=0, naviTunnel=bool(tunnel),
    naviRoundabout=roundabout, leftLaneLine=left_line, rightLaneLine=right_line)))


def spas2(cc, sent):
  sig = cc.packer.dbc.name_to_msg['SPAS2'].sigs['BLINKER_CONTROL']
  return [get_raw_value(m[1], sig) for m in sent if m[0] == 0x16A]


def uds(sent):
  return [(m[1], m[2]) for m in sent if m[0] == carcontroller.APRK_ADDR]


def test_aprk_paused_only_around_a_crossing_kick():
  cc = make_cc()
  assert step(cc, 50, D, 60) == [] and cc.aprk_state == carcontroller.APRK_IDLE  # nobody crossing: ECU untouched
  sent = step(cc, 30, D, 5, cross=3)  # any speed in D
  assert uds(sent)[:4] == [(EXT, 0), (EXT, 1), (QUIET, 0), (QUIET, 1)] and cc.aprk_state == carcontroller.APRK_ACTIVE
  assert set(spas2(cc, step(cc, 10, D, 0))) == {3}
  sent = step(cc, carcontroller.BLINKER_PULSE_FRAMES, D, 60)
  assert uds(sent)[-2:] == [(DEFAULT, 0), (DEFAULT, 1)]
  assert cc.aprk_state == carcontroller.APRK_IDLE and step(cc, 100, D, 60) == []  # restored after the kick
  step(cc, 30, D, 60, cross=4)
  assert uds(step(cc, 1, P, 60)) == [(DEFAULT, 0), (DEFAULT, 1)]  # out of D: restored


def test_frames_only_after_the_ecu_answered_and_went_quiet():
  cc = make_cc()
  sent = step(cc, 30, D, 60, cross=3)
  first = next(i for i, m in enumerate(sent) if m[0] == 0x16A)
  assert any(m[0] == carcontroller.APRK_ADDR and m[1] == QUIET for m in sent[:first])
  # 10-30: the stock stream never stopped, every kick collided -> now no frame while it is on the bus
  assert cc.ecu.quiet


def test_no_answer_still_blinks_behind_the_stock_frames():
  cc = make_cc(ecu=Ecu(answers=False))  # 10-24..11-05: no 0x7B9 reply to ~180 requests, stock stream stays on
  sent = step(cc, carcontroller.APRK_REPLY_FRAMES, D, 60, cross=3)
  assert spas2(cc, sent) == [] and uds(sent) == [(EXT, 0), (EXT, 1)]  # the reply window: nothing yet
  sent = step(cc, carcontroller.BLINKER_PULSE_FRAMES, D, 60)
  # a full pulse after the window, next to the stock frames (panda sends each frame right behind a stock one)
  assert set(spas2(cc, sent)) == {3} and len(spas2(cc, sent)) == carcontroller.BLINKER_PULSE_FRAMES - 1  # none on the switch frame
  assert cc.aprk_state == carcontroller.APRK_ACTIVE and not cc.aprk_acked
  assert uds(step(cc, 1, D, 60)) == [(DEFAULT, 0), (DEFAULT, 1)] and cc.aprk_state == carcontroller.APRK_IDLE


def test_kick_mode_picks_the_send_pattern_without_an_ack():
  # 0: as before fcd251a2 - one try, then given back for this kick
  cc = make_cc(ecu=Ecu(answers=False), mode=0)
  sent = step(cc, carcontroller.BLINKER_PULSE_FRAMES, D, 60, cross=3)
  assert spas2(cc, sent) == [] and uds(sent) == [(EXT, 0), (EXT, 1), (DEFAULT, 0), (DEFAULT, 1)]
  assert cc.aprk_state == carcontroller.APRK_FAILED
  # 2: direct at a quarter rate; 3: direct at full rate (panda decides piggyback vs direct from the safety flag)
  for mode, frames in ((2, carcontroller.BLINKER_PULSE_FRAMES // 4), (3, carcontroller.BLINKER_PULSE_FRAMES - 1)):
    cc = make_cc(ecu=Ecu(answers=False), mode=mode)
    step(cc, carcontroller.APRK_REPLY_FRAMES, D, 60, cross=4)
    n = len(spas2(cc, step(cc, carcontroller.BLINKER_PULSE_FRAMES, D, 60)))
    assert abs(n - frames) <= 1 and cc.aprk_state == carcontroller.APRK_ACTIVE
  # an ECU that answered and went quiet is never rate-limited
  cc = make_cc(mode=2)
  step(cc, 30, D, 60, cross=3)
  assert len(spas2(cc, step(cc, 20, D, 60))) == 20


def nav_step(cc, frames, turn, mask=0, gear=D, lever=0, right=False, state="off", cross=0, roundabout=False, paused=False):
  """A navigation turn as card (nav_turn) and DesireHelper (mask) hand it over."""
  cc.nav_turn = turn
  cc.lane_crossing.side = cross
  md = SimpleNamespace(meta=SimpleNamespace(laneChangeState=state, laneChangeDirection="right", indicatorIsolationMask=mask))
  return run(cc, frames, lambda: SimpleNamespace(controls_ready_count=200, modelV2=md, out=SimpleNamespace(
    gearShifter=gear, vEgo=5., leftBlinker=False, rightBlinker=right, steeringTorque=0, naviTunnel=False, blinkerLever=lever,
    naviRoundabout=roundabout, leftLaneLine=10, rightLaneLine=10, autoBlinkerPaused=paused, cruiseCancelState=False, trailerConnected=False)))


def test_navigation_turn_is_held_until_card_ends_it():
  for turn, mask in ((3, 1), (4, 2)):
    cc = make_cc(ecu=Ecu(answers=False))
    assert nav_step(cc, 100, turn) == []  # DesireHelper does not own the lamp yet: it could read back as the driver's
    nav_step(cc, 60, turn, mask)
    # a 60 s red light, well past every pulse length; a lane line crossed inside the junction does not touch it
    assert set(spas2(cc, nav_step(cc, 6000, turn, mask, cross=7 - turn))) == {turn} and cc.nav_on
    tail = nav_step(cc, 100, 0, mask)
    assert len(spas2(cc, tail)) <= carcontroller.MODEL_HOLD_GAP_FRAMES and cc.aprk_state == carcontroller.APRK_IDLE


def test_navigation_turn_on_a_sorento_goes_out_in_bursts():
  # MQ4: 0.51 s of uninterrupted SPAS2 trips its ESC (s70); 0.35 s on / 0.1 s off lit without a fault (s73, s77)
  cc = make_cc(ecu=Ecu(answers=False), spas2_only=3)
  got = []
  for _ in range(1500):
    got.append(bool(spas2(cc, nav_step(cc, 1, 4, 2))))
  longest = max(len(r) for r in ''.join('x' if g else ' ' for g in got).split())
  assert longest == carcontroller.SPAS2_BURST_ON[3] and sum(got) > 1100
  assert uds(nav_step(cc, 50, 4, 2)) == []  # and its parking ECU is never silenced


def test_navigation_turn_yields_to_the_driver_and_does_not_come_back():
  for stop in ({"lever": 1}, {"gear": P}, {"paused": True}):
    cc = make_cc(ecu=Ecu(answers=False))
    nav_step(cc, 100, 4, 2)
    assert spas2(cc, nav_step(cc, 5, 4, 2))
    nav_step(cc, 2, 4, 2, **stop)
    assert spas2(cc, nav_step(cc, 300, 4, 2)) == [], stop
    nav_step(cc, 5, 0)  # that turn is over: the next one lights again
    nav_step(cc, 60, 3, 1)
    assert set(spas2(cc, nav_step(cc, 50, 3, 1))) == {3}


def test_navigation_turn_and_lane_changes():
  cc = make_cc(ecu=Ecu(answers=False))
  nav_step(cc, 100, 4, 2)
  # the route's own right lane change starts and ends during the approach: the turn keeps the lamp
  nav_step(cc, 50, 4, 2, state="laneChangeStarting")
  nav_step(cc, 50, 4, 2, state="laneChangeFinishing")
  assert set(spas2(cc, nav_step(cc, 500, 4, 2))) == {4}
  # a remote press to the other side is the driver's: it takes the lamp and the turn does not take it back
  cc.remote_blinker = 3
  assert set(spas2(cc, nav_step(cc, 100, 4, 2))) == {3}
  nav_step(cc, 400, 4, 2)
  assert spas2(cc, nav_step(cc, 100, 4, 2)) == []


def test_navigation_turn_switches():
  for kw, cgw in (({"control": False}, False), ({"model": False}, False), ({}, True)):  # Kick off, ModelMode 1, classic CAN
    cc = make_cc(ecu=Ecu(answers=False), **kw)
    cc.cgw_kick = cgw
    assert spas2(cc, nav_step(cc, 200, 4, 2)) == [] and not cc.nav_on
  cc = make_cc(ecu=Ecu(answers=False))
  assert spas2(cc, nav_step(cc, 200, 4, 2, roundabout=True)) == []  # same ban as every other kick


STOCK_CGW1 = bytes([0x01, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00])  # ignition on, nothing else


def cgw_step(cc, frames, gear=D, cross=0, raw=STOCK_CGW1, lamp=False, md=None):
  """-> [(frame, addr, dat, bus)] sent"""
  cc.lane_crossing.side = cross or cc.lane_crossing.side
  sent = []
  for _ in range(frames):
    CS = SimpleNamespace(cgw_test_raw=raw, modelV2=md, out=SimpleNamespace(
      gearShifter=gear, vEgo=15., leftBlinker=lamp, rightBlinker=False, steeringTorque=0, naviTunnel=False,
      naviRoundabout=False, leftLaneLine=0, rightLaneLine=0))
    sent += [(cc.frame, *m) for m in CarController.cgw_blinkers(cc, CS)]
    cc.frame += 1
  return sent


def test_palisade_kick_forges_cgw1_like_the_parked_test():
  cc = make_cc()
  assert cgw_step(cc, 50) == []  # nobody crossing
  start = cc.frame
  sent = cgw_step(cc, carcontroller.BLINKER_PULSE_FRAMES + 20, cross=3)
  pulse = range(start, start + carcontroller.BLINKER_PULSE_FRAMES)
  assert [f for f, *_ in sent] == [f for f in pulse if f % carcontroller.CGW_TX_FRAMES == 0]  # 60 ms for the 1 s pulse
  assert all(addr == 0x541 and bus == 0 and len(dat) == 8 for _, addr, dat, bus in sent)
  assert all((dat[5] >> 1) & 3 == 2 and dat[7] >> 6 == 0 for _, _, dat, _ in sent)  # left lever, right lamp untouched
  # 0.35 s on / 0.35 s off from the kick
  assert [(dat[2] >> 3) & 3 for _, _, dat, _ in sent] == [int((f - start) // carcontroller.CGW_FLASH_HALF_FRAMES % 2 == 0) for f, *_ in sent]
  assert all(bytes(dat[i] for i in (0, 1, 3, 4, 6)) == bytes(STOCK_CGW1[i] for i in (0, 1, 3, 4, 6)) for _, _, dat, _ in sent)
  cc = make_cc()
  sent = cgw_step(cc, 30, cross=4)
  assert sent and all(dat[7] >> 6 in (0, 1) and (dat[5] >> 1) & 3 == 1 and dat[2] & 0x18 == 0 for _, _, dat, _ in sent)  # right


def test_palisade_kick_yields_to_the_driver_and_needs_d():
  cc = make_cc()
  assert cgw_step(cc, 30, gear=P, cross=3) == []  # not in D: no pulse
  cc = make_cc()
  cgw_step(cc, 10, cross=3)
  assert cgw_step(cc, 20, gear=P) == []  # out of D mid-pulse: nothing goes to the parked direct path
  cc = make_cc()
  cgw_step(cc, 10, cross=3)
  assert cgw_step(cc, 10, raw=bytes([0, 0, 0, 0, 0x02, 0, 0, 0])) == [] and cc.blinker_pulse_end == 0  # hazard: pulse over
  cc = make_cc()
  cgw_step(cc, 10, cross=4)
  assert cgw_step(cc, 10, raw=bytes([0, 0, 0, 0, 0, 0x04, 0, 0])) == []  # the driver's own lever
  cc = make_cc()
  cgw_step(cc, 10, cross=3)
  assert cgw_step(cc, 10, raw=b"") == []  # no fresh stock frame to copy: nothing sent


def test_no_answer_never_steers():
  cc = make_cc(spas=30, ecu=Ecu(answers=False))
  parked = lambda: SimpleNamespace(out=SimpleNamespace(
    gearShifter=P, standstill=True, steeringPressed=False, steeringAngleDeg=-10., leftBlinker=False, rightBlinker=False,
    steeringTorque=0, leftLaneLine=0, rightLaneLine=0))
  sent = run(cc, carcontroller.APRK_REPLY_FRAMES + 1, parked)
  assert not any(m[0] == 0x165 for m in sent) and cc.aprk_state == carcontroller.APRK_FAILED


def test_refusing_ecu_is_restored_then_blinks_behind_the_stock_frames():
  # EV6 2022 type: answers 10 03 but refuses 28 83 01, so its frames continue (pin 2e1c2ac0a)
  cc = make_cc(ecu=Ecu(obeys=False))
  sent = step(cc, 2 + carcontroller.APRK_REPLY_FRAMES, D, 60, cross=4)  # ask, ack, then the quiet window runs out
  assert uds(sent) == [(EXT, 0), (EXT, 1), (QUIET, 0), (QUIET, 1), (DEFAULT, 0), (DEFAULT, 1)] and spas2(cc, sent) == []
  assert cc.aprk_state == carcontroller.APRK_ACTIVE and not cc.aprk_acked and not cc.ecu.quiet
  sent = step(cc, carcontroller.BLINKER_PULSE_FRAMES, D, 60)
  # a full pulse behind the stock frames, SPAS2 only, no tester present and no second 10 01 at the end
  assert set(spas2(cc, sent)) == {4} and len(spas2(cc, sent)) >= carcontroller.BLINKER_PULSE_FRAMES - 2
  assert not any(m[0] == 0x165 for m in sent) and uds(sent) == [] and cc.aprk_state == carcontroller.APRK_IDLE
  # the next kick asks again and its frames carry no leftover from the refused session
  assert uds(step(cc, 2, D, 60, cross=3))[:2] == [(EXT, 0), (EXT, 1)] and not cc.aprk_refused


def parked(angle=-10.):
  return lambda: SimpleNamespace(out=SimpleNamespace(
    gearShifter=P, standstill=True, steeringPressed=False, steeringAngleDeg=angle, leftBlinker=False, rightBlinker=False,
    steeringTorque=0, leftLaneLine=0, rightLaneLine=0))


def test_refusal_still_gives_up_in_kick_mode_0_and_for_spas_steer_test():
  cc = make_cc(ecu=Ecu(obeys=False), mode=0)
  sent = step(cc, carcontroller.BLINKER_PULSE_FRAMES, D, 60, cross=4)
  assert spas2(cc, sent) == [] and uds(sent)[-2:] == [(DEFAULT, 0), (DEFAULT, 1)]
  assert cc.aprk_state == carcontroller.APRK_FAILED
  cc = make_cc(spas=30, ecu=Ecu(obeys=False))
  sent = run(cc, 2 + carcontroller.APRK_REPLY_FRAMES + 20, parked())
  assert not any(m[0] in (0x165, 0x16A) for m in sent) and cc.aprk_state == carcontroller.APRK_FAILED


@pytest.mark.parametrize("obeys,answers", [(False, True), (True, False)])  # refused, no reply
def test_spas_steer_test_joining_an_unacked_session_never_steers(obeys, answers):
  cc = make_cc(test=1, ecu=Ecu(obeys=obeys, answers=answers))
  run(cc, 2 + carcontroller.APRK_REPLY_FRAMES + 5, parked())
  assert cc.aprk_state == carcontroller.APRK_ACTIVE and not cc.aprk_acked  # menu test blinking behind the stock frames
  cc.spas_steer_test = 30
  sent = run(cc, 20, parked())
  assert not any(m[0] == 0x165 for m in sent) and cc.aprk_state == carcontroller.APRK_FAILED


def test_ecu_that_answers_and_goes_quiet_still_gets_spas1():
  cc = make_cc()
  sent = step(cc, 30, D, 60, cross=4)
  assert any(m[0] == 0x165 for m in sent) and cc.aprk_acked and not cc.aprk_refused


def test_stock_frames_coming_back_stop_the_kick_at_once():
  cc = make_cc()
  step(cc, 30, D, 60, cross=4)
  assert cc.aprk_state == carcontroller.APRK_ACTIVE
  cc.ecu.quiet = False  # the ECU resumes on its own
  cc.ecu.stock = (cc.frame + 1) * TICK
  sent = step(cc, 1, D, 60)
  assert spas2(cc, sent) == [] and uds(sent) == [(DEFAULT, 0), (DEFAULT, 1)]


def test_kick_is_short_and_follows_the_crossing_side():
  cc = make_cc()
  kick = spas2(cc, step(cc, carcontroller.BLINKER_PULSE_FRAMES + 30, D, 60, cross=4))
  assert kick and set(kick) == {4}
  assert spas2(cc, step(cc, 300, D, 60)) == []
  assert set(spas2(cc, step(cc, 30, D, 60, cross=3))) == {3}


def test_no_kick_while_the_lamp_is_on_or_setting_off():
  cc = make_cc()
  assert step(cc, 100, D, 60, cross=3, lamp=True) == []  # the driver already signalled
  cc = make_cc(control=False)
  assert step(cc, 100, D, 60, cross=3) == []


def test_menu_test_blinks_at_standstill_in_p():
  cc = make_cc(control=False, test=2)
  sent = step(cc, 30, P, 0)
  assert cc.aprk_state == carcontroller.APRK_ACTIVE and set(spas2(cc, sent)) == {4}
  cc.blinker_test = 0
  assert uds(step(cc, 1, P, 0)) == [(DEFAULT, 0), (DEFAULT, 1)] and cc.aprk_state == carcontroller.APRK_IDLE


def test_no_kick_in_a_tunnel():
  # CarState.naviTunnel: lane changes are banned there; the crossing stays pending until out of the tunnel
  cc = make_cc()
  assert 3 not in spas2(cc, step(cc, 50, D, 80, cross=3, tunnel=1))
  assert 3 in spas2(cc, step(cc, 50, D, 80, tunnel=0))


def test_no_kick_across_a_yellow_line():
  # 10-30 seg 1: kicked left over a yellow dashed centre line (20); the color drops to 0 while crossing
  cc = make_cc()
  step(cc, 50, D, 30, left_line=20)
  assert 3 not in spas2(cc, step(cc, 50, D, 30, cross=3, left_line=0))   # yellow 0.5 s ago: no kick, crossing consumed
  assert 4 in spas2(cc, step(cc, 50, D, 30, cross=4, left_line=20))      # the white right line still kicks
  step(cc, 300, D, 30, left_line=0)
  assert 3 in spas2(cc, step(cc, 50, D, 30, cross=3, left_line=0))       # yellow over 2 s ago


def test_no_kick_after_a_roundabout_sign():
  # CarState.naviRoundabout (0x162 SIGNS=24, 20 s, < 60 km/h): same ban as a tunnel
  cc = make_cc()
  assert 4 not in spas2(cc, step(cc, 50, D, 30, cross=4, roundabout=True))
  assert 4 in spas2(cc, step(cc, 50, D, 30))


def test_spas_steer_test_parked_only():
  cc = make_cc(control=False, spas=90)
  out = lambda held=False, gear=P: lambda: SimpleNamespace(out=SimpleNamespace(
    gearShifter=gear, standstill=True, steeringPressed=held, steeringAngleDeg=-10., leftBlinker=False,
    rightBlinker=False, steeringTorque=0, leftLaneLine=0, rightLaneLine=0))
  sent = run(cc, 130, out())
  assert uds(sent)[:4] == [(EXT, 0), (EXT, 1), (QUIET, 0), (QUIET, 1)]  # APRK asked on both buses
  msg = cc.packer.dbc.name_to_msg['SPAS1']
  spas1 = [m[1] for m in sent if m[0] == 0x165]
  modes = [get_raw_value(d, msg.sigs['NEW_SIGNAL_2']) for d in spas1]
  assert modes[:carcontroller.SPAS_STEER_ASK_FRAMES] == [4] * carcontroller.SPAS_STEER_ASK_FRAMES and set(modes[10:]) == {5}
  angles = [int.from_bytes(d[12:14], 'little', signed=True) * 0.1 for d in spas1]
  assert abs(angles[0] - -9.) < 0.11 and abs(angles[-1] - 90.) < 0.11  # ramps from the wheel at 100 deg/s
  assert all(d[3] == 0x4b and d[11] in (0x10, 0x14) and not any(d[4:11]) and not any(d[14:]) for d in spas1)
  # hands on the wheel: APRK back on both buses, no more SPAS1
  assert uds(run(cc, 1, out(held=True))) == [(DEFAULT, 0), (DEFAULT, 1)]
  assert run(cc, 1, out(gear=D)) == []



def spas1(sent):
  return [m for m in sent if m[0] == 0x165]


def test_spas2_only_1_leaves_the_parking_ecu_on():
  # CanfdBlinkerSpas2Only 1 (Sorento HEV 11-19, 02_logs s70): no 0x7B1 at all, the ECU keeps its own SPAS1, ours is SPAS2 only
  cc = make_cc(control=False, test=1, spas2_only=1)
  sent = step(cc, 20, P, 0)
  assert uds(sent) == [] and spas1(sent) == [] and not cc.ecu.quiet and cc.ecu.stock > 0
  assert spas2(cc, sent) == [3] * 19  # none on the switch frame; the stock stream does not end it
  cc.blinker_test = 0
  assert step(cc, 1, P, 0) == [] and cc.aprk_state == carcontroller.APRK_IDLE  # nothing to give back
  # a driving kick: the whole pulse, no handshake wait
  cc = make_cc(spas2_only=1)
  sent = step(cc, carcontroller.BLINKER_PULSE_FRAMES + 10, D, 60, cross=3)
  assert uds(sent) == [] and spas1(sent) == [] and set(spas2(cc, sent)) == {3}
  assert abs(len(spas2(cc, sent)) - (carcontroller.BLINKER_PULSE_FRAMES - 1)) <= 1


@pytest.mark.parametrize("value", [3, 4])
def test_spas2_only_3_4_send_spas2_in_bursts(value):
  # CanfdBlinkerSpas2Only 3/4 (Sorento 11-20, s71): as 1, but SPAS2 in 0.35 / 0.45 s bursts with 0.1 s gaps, never 0.5 s in a row
  on_frames = carcontroller.SPAS2_BURST_ON[value]
  cc = make_cc(control=False, test=1, spas2_only=value)
  per = [step(cc, 1, P, 0) for _ in range(3 * (on_frames + carcontroller.SPAS2_BURST_OFF))]
  assert all(uds(f) == [] and spas1(f) == [] for f in per) and not cc.ecu.quiet
  on = [bool(spas2(cc, f)) for f in per]
  runs = [(k, len(list(g))) for k, g in __import__("itertools").groupby(on)]
  assert max(n for k, n in runs if k) <= on_frames < int(0.5 / carcontroller.DT_CTRL)
  assert all(n == on_frames for n in [n for k, n in runs if k][1:])  # the first is one short: the session-start frame sends none
  assert all(n == carcontroller.SPAS2_BURST_OFF for k, n in runs[1:-1] if not k)
  assert {v for f in per for v in spas2(cc, f)} == {3}


@pytest.mark.parametrize("restart", ["value", "test"])
def test_spas2_only_burst_restart_keeps_the_gap(restart):
  # 11-20 car test (s73): switching 3 -> 4 mid-burst restarted after 2 frames, the ESC saw 0.66 s in a row and tripped.
  # A restart - value change, or the test/kick ending for a frame and coming back - still waits SPAS2_BURST_OFF.
  cc = make_cc(control=False, test=1, spas2_only=3)
  per = [step(cc, 1, P, 0) for _ in range(20)]  # 19 frames into the first burst
  if restart == "value":
    cc.spas2_only = 4
  else:
    cc.blinker_test = 0
    per.append(step(cc, 1, P, 0))
    cc.blinker_test = 1
  per += [step(cc, 1, P, 0) for _ in range(200)]
  runs = [(k, len(list(g))) for k, g in __import__("itertools").groupby(bool(spas2(cc, f)) for f in per)]
  assert max(n for k, n in runs if k) <= carcontroller.SPAS2_BURST_ON[4]
  assert min(n for k, n in runs[1:-1] if not k) >= carcontroller.SPAS2_BURST_OFF


def test_spas2_only_2_silences_the_ecu_and_sends_spas2_only():
  cc = make_cc(control=False, test=2, spas2_only=2)
  sent = step(cc, 30, P, 0)
  assert uds(sent)[:4] == [(EXT, 0), (EXT, 1), (QUIET, 0), (QUIET, 1)] and cc.ecu.quiet
  assert spas1(sent) == [] and set(spas2(cc, sent)) == {4}
  cc.blinker_test = 0
  assert uds(step(cc, 1, P, 0)) == [(DEFAULT, 0), (DEFAULT, 1)]
  # 0 (default): SPAS1 and SPAS2 together, as before
  cc = make_cc(control=False, test=2)
  sent = step(cc, 30, P, 0)
  assert len(spas1(sent)) == len(spas2(cc, sent)) > 0


def test_spas2_only_leaves_spas_steer_test_alone():
  cc = make_cc(control=False, spas=90, spas2_only=1)
  out = lambda: SimpleNamespace(out=SimpleNamespace(
    gearShifter=P, standstill=True, steeringPressed=False, steeringAngleDeg=0., leftBlinker=False,
    rightBlinker=False, steeringTorque=0, leftLaneLine=0, rightLaneLine=0))
  sent = run(cc, 40, out)
  assert uds(sent)[:4] == [(EXT, 0), (EXT, 1), (QUIET, 0), (QUIET, 1)] and spas1(sent) and spas2(cc, sent) == []
  # joining a running SPAS2-only session (MenuTest, value 1): that session ends and the steering test takes the handshake
  cc = make_cc(control=False, test=1, spas2_only=1)
  assert uds(step(cc, 30, P, 0)) == []
  cc.spas_steer_test = 90
  sent = run(cc, 40, out)
  first = next(i for i, m in enumerate(sent) if m[0] == 0x165)
  assert uds(sent[:first])[:4] == [(EXT, 0), (EXT, 1), (QUIET, 0), (QUIET, 1)] and cc.ecu.quiet


def test_spas2_only_change_mid_session_starts_over():
  # 1 -> 2: the ECU gets silenced; 2 -> 1: given back once (10 01), then no 0x7B1; 1 -> 0: handshake before any SPAS1
  cc = make_cc(control=False, test=1, spas2_only=1)
  step(cc, 30, P, 0)
  cc.spas2_only = 2
  sent = step(cc, 30, P, 0)
  assert uds(sent)[:4] == [(EXT, 0), (EXT, 1), (QUIET, 0), (QUIET, 1)] and cc.ecu.quiet and spas1(sent) == []
  cc.spas2_only = 1
  sent = step(cc, 30, P, 0)
  assert uds(sent) == [(DEFAULT, 0), (DEFAULT, 1)] and not cc.ecu.quiet and spas1(sent) == [] and spas2(cc, sent)
  cc.spas2_only = 0
  sent = step(cc, 30, P, 0)
  first = next(i for i, m in enumerate(sent) if m[0] == 0x165)
  assert uds(sent[:first])[:4] == [(EXT, 0), (EXT, 1), (QUIET, 0), (QUIET, 1)]

def test_carstate_sees_stock_frames_and_replies_without_touching_can_validity():
  from opendbc.can import CANParser
  from opendbc.car.hyundai.carstate import CarState
  cp, alt = CANParser('hyundai_canfd_generated', [], 0), CANParser('hyundai_canfd_generated', [], 1)
  cs = SimpleNamespace(aprk_watch=False, can_nanos=0, aprk_stock_nanos=0, aprk_ack_nanos=0)
  def feed(t, frames):
    for parser in (cp, alt):
      parser.update([(t, frames)])
    CarState._update_aprk(cs, cp, alt)
  feed(1 * TICK, [])
  # stock SPAS2 with a garbage checksum and jumping counter: still counts as "the ECU is sending"
  feed(2 * TICK, [(0x16A, bytes([1, 2, 7]) + bytes(29), 0)])
  feed(3 * TICK, [(0x16A, bytes([9, 9, 200]) + bytes(29), 0)])
  assert cs.aprk_stock_nanos == 3 * TICK and cs.aprk_ack_nanos == 0 and cp.can_valid
  feed(4 * TICK, [(0x7B9, bytes([0x06, 0x50, 0x03, 0, 0x32, 1, 0xF4, 0]), 1)])  # positive reply on ACAN
  assert cs.aprk_ack_nanos == 4 * TICK
  feed(5 * TICK, [(0x7B9, bytes([0x03, 0x7F, 0x10, 0x22, 0, 0, 0, 0]), 0)])  # a refusal is not an answer
  assert cs.aprk_ack_nanos == 4 * TICK


# CanfdBlinkerKickModelMode (not 1): a model lane change (remote, app, voice, navigation) kicks on its laneChangeStarting edge, only
# with DesireHelper's lamp ownership (indicatorIsolationMask, 1 left 2 right) in the same modelV2
def lc(state="off", direction="none", mask=0):
  return SimpleNamespace(meta=SimpleNamespace(laneChangeState=state, laneChangeDirection=direction, indicatorIsolationMask=mask))


OFF, LEFT, RIGHT = lc(), lc("laneChangeStarting", "left", 1), lc("laneChangeStarting", "right", 2)


def model_step(cc, frames, md, gear=D, lamp=False, cancel=False, tunnel=False, cross=0, left_line=10):
  cc.lane_crossing.side = cross or cc.lane_crossing.side
  return run(cc, frames, lambda: SimpleNamespace(modelV2=md, out=SimpleNamespace(
    gearShifter=gear, vEgo=20., leftBlinker=lamp, rightBlinker=False, steeringTorque=0, naviTunnel=tunnel,
    naviRoundabout=False, leftLaneLine=left_line, rightLaneLine=10, cruiseCancelState=cancel)))


def test_model_lane_change_start_kicks_with_the_mask():
  for md, side in ((LEFT, 3), (RIGHT, 4)):
    cc = make_cc()
    assert model_step(cc, 50, OFF) == []
    # the model decided: no yellow-line guard (that one is for the driver's own crossing)
    sent = model_step(cc, 30, md, left_line=20)
    assert set(spas2(cc, sent)) == {side} and cc.aprk_state == carcontroller.APRK_ACTIVE
    # held through Starting and Finishing (no lane lines here: no crossing seen), off with the change
    assert set(spas2(cc, model_step(cc, 200, md))) == {side}
    fin = lc("laneChangeFinishing", md.meta.laneChangeDirection, md.meta.indicatorIsolationMask)
    sent = model_step(cc, 100, fin)
    assert set(spas2(cc, sent)) == {side} and (DEFAULT, 0) not in uds(sent)
    sent = model_step(cc, 1, OFF)
    assert spas2(cc, sent) == [] and uds(sent) == [(DEFAULT, 0), (DEFAULT, 1)] and cc.aprk_state == carcontroller.APRK_IDLE
    assert model_step(cc, 100, OFF) == []


def lines(target, other):
  """modelV2 with lane lines for a left change: line 1 (left, the target) and line 2 (right) at the car, m"""
  md = lc("laneChangeStarting", "left", 1)
  md.laneLines = [SimpleNamespace(y=[y]) for y in (-5.4, -target, other, 5.4)]
  return md


def test_model_kick_released_once_the_car_is_across():
  cc = make_cc()
  model_step(cc, 10, OFF)
  assert set(spas2(cc, model_step(cc, 150, lines(1.8, 1.8)))) == {3}  # past the 1 s minimum: still held
  assert set(spas2(cc, model_step(cc, 10, lines(0.5, 3.1)))) == {3}  # at the line
  assert set(spas2(cc, model_step(cc, 10, lines(3.5, 0.3)))) == {3}  # relabelled: across, not 60 % in yet
  sent = model_step(cc, 40, lines(3.3, 0.5))  # 60 % in: released, the gap runs out
  assert 0 < len(spas2(cc, sent)) <= carcontroller.MODEL_HOLD_GAP_FRAMES + 1 and uds(sent)[-2:] == [(DEFAULT, 0), (DEFAULT, 1)]
  assert model_step(cc, 100, lines(3.3, 0.5)) == []  # Starting goes on: no new kick, no new hold


def test_model_kick_hold_has_a_ceiling():
  cc = make_cc()
  model_step(cc, 10, OFF)
  sent = model_step(cc, carcontroller.MODEL_HOLD_MAX_FRAMES + 200, LEFT)
  n = len(spas2(cc, sent))
  assert carcontroller.MODEL_HOLD_MAX_FRAMES - 60 < n <= carcontroller.MODEL_HOLD_MAX_FRAMES + carcontroller.MODEL_HOLD_GAP_FRAMES


@pytest.mark.parametrize("mode", [2, 3, 4])
def test_model_kick_counted_flashes_outlast_a_completed_change(mode):
  # CanfdBlinkerKickModelMode 2/3/4: 3/5/7 stock flash cycles, finished even after a short change, like the stock one-touch
  cc = make_cc()
  cc.model_flashes = carcontroller.MODEL_FLASH_COUNTS[mode]
  model_step(cc, 10, OFF)
  start = cc.frame
  fin = lc("laneChangeFinishing", "left", 1)
  sent = model_step(cc, 50, LEFT) + model_step(cc, 50, fin)
  # no hold, a fixed length counted from the end of the APRK handshake (the lamp cannot start before it)
  assert cc.blinker_pulse_end - cc.blinker_pulse_start == cc.model_flashes * carcontroller.MODEL_FLASH_FRAMES
  assert start < cc.blinker_pulse_start <= start + carcontroller.APRK_REPLY_FRAMES + 1
  after = model_step(cc, cc.blinker_pulse_end - cc.frame, OFF)  # the change is over, the flashes are not
  assert set(spas2(cc, sent + after)) == {3} and len(spas2(cc, after)) > 0 and not cc.model_pulse
  assert spas2(cc, model_step(cc, 50, OFF)) == []


def test_model_kick_counted_flashes_outlast_a_change_that_queues_the_next():
  # a queued next change (navigation ATC, a second one-touch) leaves Finishing through preLaneChange, not off
  cc = make_cc()
  cc.model_flashes = 7
  model_step(cc, 10, OFF)
  fin, pre = lc("laneChangeFinishing", "left", 1), lc("preLaneChange", "left", 1)
  model_step(cc, 50, LEFT)
  model_step(cc, 50, fin)
  assert len(spas2(cc, model_step(cc, 20, pre) + model_step(cc, 20, OFF))) == 40 and not cc.model_pulse


def test_model_kick_counted_flashes_cut_when_cancelled():
  cc = make_cc()
  cc.model_flashes = 7
  model_step(cc, 10, OFF)
  assert set(spas2(cc, model_step(cc, 30, LEFT))) == {3}
  assert spas2(cc, model_step(cc, 1, OFF)) == []  # Starting -> off: cancelled, not completed
  assert model_step(cc, 50, OFF) == []


def test_palisade_counted_flashes_on_cgw1():
  cc = make_cc()
  cc.model_flashes = 3
  cgw_step(cc, 20, md=OFF)
  fin = lc("laneChangeFinishing", "right", 2)
  sent = cgw_step(cc, 60, md=RIGHT) + cgw_step(cc, 40, md=fin) + cgw_step(cc, 200, md=OFF)
  lamp = [bool(dat[7] & 0x40) for _, _, dat, _ in sent]  # right lamp bit (cgw_frame)
  assert sum(1 for was, now in zip([False] + lamp, lamp) if now and not was) == 3


@pytest.mark.parametrize("flashes", [0, 3, 5, 7])
def test_driver_crossing_counted_on_classic_only(flashes):
  # classic: carState reads the stock CGW1, never our lamp -> the driver-crossing pulse may count like a one-touch
  cc = make_cc()
  cc.model_flashes, cc.cgw_kick = flashes, True
  start = cc.frame
  sent = cgw_step(cc, 800, cross=3)
  lamp = [bool(dat[2] & 0x08) for _, _, dat, _ in sent]  # left lamp bit (cgw_frame)
  assert sum(1 for was, now in zip([False] + lamp, lamp) if now and not was) == (flashes or 2)
  assert cc.blinker_pulse_end - start == (flashes * carcontroller.MODEL_FLASH_FRAMES or carcontroller.BLINKER_PULSE_FRAMES)
  assert panda_accepts([f for f, *_ in sent])
  # CAN-FD reads the real lamp back as the driver's blinker: the unowned driver pulse stays 1 s
  cc = make_cc()
  cc.model_flashes = flashes
  step(cc, 5, D, 60, cross=3)
  assert cc.blinker_pulse_end - cc.blinker_pulse_start == carcontroller.BLINKER_PULSE_FRAMES


def panda_accepts(frames, trial_s=5.0):
  """safety_hyundai.h hyundai_cgw_test_tx timing for the driving kick: a trial runs trial_s from its first frame and
  rearms only after 1 s without any request. True if panda takes every frame."""
  trial = last = None
  for t in (f * DT_CTRL for f in frames):
    if last is not None and t - last >= 1.0:
      trial = None
    last = t
    if trial is not None and t - trial >= trial_s:
      return False
    trial = t if trial is None else trial
  return True


def lamp_edges(sent, byte=2, bit=0x08):
  lamp = [bool(dat[byte] & bit) for _, _, dat, _ in sent]
  return sum(1 for was, now in zip([False] + lamp, lamp) if now and not was)


def test_classic_back_to_back_kicks_wait_for_panda_to_rearm():
  # mode 4 (4.9 s) and the 5 s crossing cooldown: the 2nd kick would land < 1 s after the 1st, inside a spent trial
  cc = make_cc()
  cc.model_flashes, cc.cgw_kick = 7, True
  first = cgw_step(cc, 500, cross=3)
  second = cgw_step(cc, 700, cross=3)
  assert lamp_edges(first) == 7 and lamp_edges(second) == 7  # paused, then in full
  assert second[0][0] - first[-1][0] >= int(1.0 / DT_CTRL)  # quiet long enough for panda to rearm
  assert panda_accepts([f for f, *_ in first + second])
  # without the host rule every frame of the 2nd pulse is refused
  assert not panda_accepts([f for f, *_ in first] + [500 + f for f in range(0, 490, carcontroller.CGW_TX_FRAMES)])


def runs(sent):
  """[(first, last)] frames of each TX run (a gap over 2 TX periods splits runs)"""
  out = []
  for f, *_ in sent:
    if out and f - out[-1][1] <= 2 * carcontroller.CGW_TX_FRAMES:
      out[-1][1] = f
    else:
      out.append([f, f])
  return out


def test_classic_kick_inside_a_running_trial_is_never_split():
  # mode 3: the 2nd change starts 4.3 s into the 1st one's trial; it would not end inside it -> waits, then whole
  cc = make_cc()
  cc.model_flashes, cc.cgw_kick = 5, True
  cgw_step(cc, 20, md=OFF)
  first = cgw_step(cc, 430, md=RIGHT)
  assert cgw_step(cc, 1, md=OFF) == []
  second = cgw_step(cc, 600, md=lc("laneChangeStarting", "left", 1))
  assert second and len(runs(second)) == 1 and lamp_edges(second) == 5
  assert panda_accepts([f for f, *_ in first + second])
  # a short pulse that fits in the rest of the trial rides along at once
  cc = make_cc()
  cc.model_flashes, cc.cgw_kick = 3, True
  a = cgw_step(cc, 50, cross=3)
  b = cgw_step(cc, 300, cross=4)  # 2.1 s from 0.5 s: ends inside the trial
  assert b and b[0][0] - a[-1][0] <= carcontroller.CGW_TX_FRAMES and len(runs(b)) == 1 and lamp_edges(b, 7, 0x40) == 3


def test_classic_mode0_hold_inside_a_running_trial():
  # driver kick, then a model hold 1.5 s later: waits for its own trial, stays within 5 s and in one piece
  cc = make_cc()
  cc.cgw_kick = True
  a = cgw_step(cc, 150, cross=3, md=OFF)
  hold = cgw_step(cc, 900, md=RIGHT)
  assert len(runs(hold)) == 1 and hold[-1][0] - hold[0][0] < int(5.0 / DT_CTRL)
  assert panda_accepts([f for f, *_ in a + hold])
  # the change ends while the hold still waits: nothing is sent late
  cc = make_cc()
  cc.cgw_kick = True
  cgw_step(cc, 100, cross=3, md=OFF)
  assert cgw_step(cc, 50, md=RIGHT) == [] and cgw_step(cc, 300, md=OFF) == []
  # ... or the car gets 60 % into the new lane while it waits (Starting goes on): no late flash either
  cc = make_cc()
  cc.cgw_kick = True
  cgw_step(cc, 100, cross=3, md=OFF)
  waiting = [cgw_step(cc, n, md=lines(*y)) for n, y in ((20, (1.8, 1.8)), (10, (0.5, 3.1)), (10, (3.5, 0.3)))]  # crossing
  assert waiting == [[], [], []] and cgw_step(cc, 300, md=lines(3.3, 0.5)) == []  # 60 % in before panda rearmed


def test_classic_mode0_hold_ends_with_its_panda_trial():
  cc = make_cc()
  cc.cgw_kick = True
  cgw_step(cc, 20, md=OFF)
  sent = cgw_step(cc, 900, md=RIGHT)  # 9 s of Starting: the hold would run 10 s
  assert sent[-1][0] - sent[0][0] < int(5.0 / DT_CTRL) and panda_accepts([f for f, *_ in sent])
  assert cgw_step(cc, 100, md=OFF) == []


def test_palisade_model_lane_change_kick_on_cgw1():
  cc = make_cc()
  assert cgw_step(cc, 20, md=OFF) == []
  sent = cgw_step(cc, 400, md=RIGHT)  # 4 s of Starting: held, flashing on the stock 0.35 s rhythm the whole time
  assert len(sent) == 400 // carcontroller.CGW_TX_FRAMES
  assert all(addr == 0x541 and (dat[5] >> 1) & 3 == 1 for _, addr, dat, _ in sent)  # right lever
  lamp = [bool(dat[7] & 0x40) for _, _, dat, _ in sent]  # right lamp bit (cgw_frame)
  assert True in lamp and False in lamp and sum(a != b for a, b in zip(lamp, lamp[1:])) >= 8
  assert cgw_step(cc, 50, md=OFF) == []  # the change is over


def test_no_model_kick_without_ownership_or_outside_the_rules():
  cases = {
    "mask of the other side": dict(md=lc("laneChangeStarting", "left", 2)),
    "no mask": dict(md=lc("laneChangeStarting", "right", 0)),
    "no direction": dict(md=lc("laneChangeStarting", "none", 3)),
    "lamp on": dict(lamp=True),
    "cruise CANCEL latch": dict(cancel=True),
    "in P": dict(gear=P),
    "tunnel": dict(tunnel=True),
    "KickModel 0": dict(model=False),
    "Kick 0": dict(control=False),
  }
  for name, case in cases.items():
    cc = make_cc(control=case.pop("control", True), model=case.pop("model", True))
    model_step(cc, 10, OFF)
    assert model_step(cc, 50, case.pop("md", LEFT), **case) == [] and cc.blinker_pulse_end == 0, name


def test_model_kick_only_on_the_edge():
  cc = make_cc()
  assert set(spas2(cc, model_step(cc, 30, LEFT))) == {3} and cc.model_pulse  # Starting when first seen: one kick
  model_step(cc, carcontroller.MODEL_HOLD_MAX_FRAMES + 50, LEFT)  # held up to the ceiling
  assert model_step(cc, 50, LEFT) == []  # repeated Starting frames: no second kick
  # modelV2 None (not alive / invalid) is no transition: Starting -> None -> Starting does not kick again
  assert model_step(cc, 20, None) == [] and cc.lane_change_prev == "laneChangeStarting"
  assert model_step(cc, 50, LEFT) == []
  # off -> None -> Starting still kicks once
  cc = make_cc()
  model_step(cc, 10, OFF)
  model_step(cc, 10, None)
  assert set(spas2(cc, model_step(cc, 30, LEFT))) == {3}


def test_model_kick_cut_when_the_change_is_cancelled():
  cc = make_cc()
  model_step(cc, 10, OFF)
  assert set(spas2(cc, model_step(cc, 30, LEFT))) == {3}
  sent = model_step(cc, 1, OFF)  # cancelled: the lamp stops with it
  assert spas2(cc, sent) == [] and uds(sent) == [(DEFAULT, 0), (DEFAULT, 1)]
  assert model_step(cc, 50, OFF) == []
  # Palisade: same cut
  cc = make_cc()
  cgw_step(cc, 10, md=OFF)
  assert cgw_step(cc, 10, md=LEFT)
  assert cgw_step(cc, 50, md=OFF) == []
  # a cut never ends the driver's own crossing kick
  cc = make_cc()
  model_step(cc, 10, OFF, cross=4)
  assert not cc.model_pulse and set(spas2(cc, model_step(cc, 30, OFF))) == {4}


def test_crossing_kick_waits_out_a_model_lane_change():
  # no ownership for the driver-crossing kick: it must not light up a change DesireHelper is running
  cc = make_cc(model=False)
  for state in ("laneChangeStarting", "laneChangeFinishing"):
    assert model_step(cc, 50, lc(state, "left", 0), cross=3) == []
  assert cc.lane_crossing.side == 3  # still pending in the stand-in
  assert set(spas2(cc, model_step(cc, 30, lc("preLaneChange", "left")))) == {3}
  cc = make_cc()
  assert set(spas2(cc, model_step(cc, 30, None, cross=4))) == {4}  # no modelV2: as before


@pytest.mark.parametrize("flashes", [0, 3, 5, 7])
def test_driver_crossing_pulse_is_never_counted(flashes):
  # carState reads the real lamp back as the driver's blinker: the unowned driver pulse stays 1 s in every model mode
  cc = make_cc()
  cc.model_flashes = flashes
  step(cc, 5, D, 60, cross=3)
  assert cc.blinker_pulse_end - cc.blinker_pulse_start == carcontroller.BLINKER_PULSE_FRAMES


def test_remote_blinker_press_blinks_in_park_without_kick():
  # Bluetooth remote blinkerLeft (card -> remote_blinker 3) with CanfdBlinkerKick off, parked: one stock one-touch
  cc = make_cc(control=False)
  cc.remote_blinker = 3
  length = carcontroller.REMOTE_FLASHES * carcontroller.MODEL_FLASH_FRAMES
  sent = step(cc, length + 100, P, 0)
  assert set(spas2(cc, sent)) == {3} and length - 5 <= len(spas2(cc, sent)) <= length
  assert uds(sent)[-2:] == [(DEFAULT, 0), (DEFAULT, 1)] and cc.aprk_state == carcontroller.APRK_IDLE
  assert not cc.remote_pulse and cc.remote_blinker == 0
  assert step(cc, 100, P, 0) == []  # nothing more without another press


def test_remote_blinker_press_on_classic_cgw1_in_park():
  cc = make_cc(control=False)
  cc.cgw_kick, cc.remote_blinker = True, 4
  sent = cgw_step(cc, carcontroller.REMOTE_FLASHES * carcontroller.MODEL_FLASH_FRAMES + 20, gear=P)
  assert sent and all(addr == 0x541 for _, addr, _, _ in sent)
  assert cgw_step(cc, 50, gear=P) == []


def test_crossing_kick_still_needs_drive_and_the_key():
  cc = make_cc(control=False)
  assert step(cc, 50, D, 60, cross=3) == []  # no remote press, Kick off: nothing
  cc = make_cc()
  assert step(cc, 50, P, 0, cross=3) == []  # Kick on but parked: a crossing never kicks


def test_hazard_without_camera_0x1ea_uses_spas2_hazards():
  # CanfdHazardTest on a car whose camera sends no 0x1ea (Tucson HDA1): SPAS2 BLINKER_CONTROL 1, any gear, until turned off
  cc = make_cc(control=False, ecu=Ecu(answers=False))
  cc.hazard_test = True
  sent = step(cc, carcontroller.APRK_REPLY_FRAMES + 30, P, 0)
  assert cc.aprk_state == carcontroller.APRK_ACTIVE and set(spas2(cc, sent)) == {1}
  cc.hazard_test = False
  assert uds(step(cc, 1, P, 0)) == [(DEFAULT, 0), (DEFAULT, 1)] and cc.aprk_state == carcontroller.APRK_IDLE


def test_hazard_with_camera_0x1ea_leaves_spas2_alone():
  # Ioniq 5 PE: bit 104 of the camera's 0x1ea carries it (hyundaicanfd), nothing on SPAS2
  for mode in (1, 2, 3, 4, 12, 17):  # 3/4/10-17 are SPAS2-only tests: nothing here either
    cc = make_cc(control=False, ecu=Ecu(answers=False))
    cc.hazard_test = mode
    sent = run(cc, 50, lambda: SimpleNamespace(adrv_0x1ea={}, out=SimpleNamespace(
      gearShifter=P, vEgo=0., leftBlinker=False, rightBlinker=False, steeringTorque=0, naviTunnel=False,
      naviRoundabout=False, leftLaneLine=10, rightLaneLine=10)))
    assert sent == [] and cc.aprk_state == carcontroller.APRK_IDLE



def test_hazard_one_shot_sends_a_single_value_1_frame():
  # CanfdHazardTest 3 (Tucson, user 11-19): one value-1 frame, then the session is given back; 0 then 3 sends it again
  cc = make_cc(control=False, ecu=Ecu(answers=False))
  cc.hazard_test = 3
  sent = step(cc, carcontroller.APRK_REPLY_FRAMES + 30, P, 0)
  assert spas2(cc, sent).count(1) == 1 and set(spas2(cc, sent)) == {1}
  assert uds(sent)[-2:] == [(DEFAULT, 0), (DEFAULT, 1)] and cc.aprk_state == carcontroller.APRK_IDLE
  assert step(cc, 100, P, 0) == []  # held at 3: nothing more
  cc.hazard_test = 0
  step(cc, 1, P, 0)
  cc.hazard_test = 3
  assert spas2(cc, step(cc, carcontroller.APRK_REPLY_FRAMES + 30, P, 0)).count(1) == 1


def test_hazard_alternate_asks_left_and_right_in_turn():
  # CanfdHazardTest 4: BLINKER_CONTROL 3 and 4 in 0.4 s turns, never 1
  cc = make_cc(control=False, ecu=Ecu(answers=False))
  cc.hazard_test = 4
  step(cc, carcontroller.APRK_REPLY_FRAMES + 1, P, 0)
  values = spas2(cc, step(cc, 4 * carcontroller.HAZARD_ALT_FRAMES, P, 0))
  runs = [len(list(g)) for _, g in __import__("itertools").groupby(values)]
  assert set(values) == {3, 4} and all(r == carcontroller.HAZARD_ALT_FRAMES for r in runs[1:-1])
  cc.hazard_test = 0
  assert uds(step(cc, 1, P, 0)) == [(DEFAULT, 0), (DEFAULT, 1)]


def test_hazard_stock_rhythm_sends_2_and_1_in_turn():
  # CanfdHazardTest 5: the stock remote-parking hazard pattern, BLINKER_CONTROL 2 and 1 in 0.35 s turns, 2 first
  cc = make_cc(control=False, ecu=Ecu(answers=False))
  cc.hazard_test = 5
  step(cc, carcontroller.APRK_REPLY_FRAMES + 1, P, 0)
  values = spas2(cc, step(cc, 4 * carcontroller.HAZARD_STOCK_FRAMES, P, 0))
  runs = [len(list(g)) for _, g in __import__("itertools").groupby(values)]
  assert set(values) == {1, 2} and all(r == carcontroller.HAZARD_STOCK_FRAMES for r in runs[1:-1])
  assert values[0] == 2 and runs[0] >= carcontroller.HAZARD_STOCK_FRAMES - 1  # a full 2 first, phased on the session start
  cc.hazard_test = 0
  assert uds(step(cc, 1, P, 0)) == [(DEFAULT, 0), (DEFAULT, 1)]


def test_hazard_one_shot_survives_another_running_test():
  # review 11-19: with MenuTest running too, the frame after the shot must not replace it in panda's hold (KickMode 1)
  cc = make_cc(control=False, test=1, ecu=Ecu(answers=False))
  cc.hazard_test = 3
  sent = step(cc, carcontroller.APRK_REPLY_FRAMES + 30, P, 0)
  assert spas2(cc, sent).count(1) == 1
  # host frames after the shot: nothing on SPAS1/SPAS2 for the hold, then MenuTest's value 3 again
  cc = make_cc(control=False, test=1, ecu=Ecu(answers=False))
  cc.hazard_test = 3
  per_frame = [step(cc, 1, P, 0) for _ in range(carcontroller.APRK_REPLY_FRAMES + 30)]
  shot = next(i for i, f in enumerate(per_frame) if 1 in spas2(cc, f))
  hold = per_frame[shot + 1:shot + carcontroller.HAZARD_SHOT_HOLD_FRAMES]
  assert all(not [m for m in f if m[0] in (0x165, 0x16A)] for f in hold)
  assert spas2(cc, per_frame[shot + carcontroller.HAZARD_SHOT_HOLD_FRAMES]) == [3]


def test_trial_values_wait_for_the_0x1ea_decision():
  # review 11-19: before carstate could adopt ADRV_0x1ea (ready count 122), or once the camera bus has shown 0x1EA,
  # 3/4/10-17 send nothing; 1 keeps its old behaviour
  for mode in (3, 4, 5, 12):
    cc = make_cc(control=False, ecu=Ecu(answers=False))
    cc.hazard_test = mode
    early = run(cc, 60, lambda: SimpleNamespace(controls_ready_count=0, out=SimpleNamespace(
      gearShifter=P, vEgo=0., leftBlinker=False, rightBlinker=False, steeringTorque=0, naviTunnel=False,
      naviRoundabout=False, leftLaneLine=10, rightLaneLine=10)))
    seen = run(cc, 60, lambda: SimpleNamespace(controls_ready_count=200, cp_cam=SimpleNamespace(seen_addresses={0x1EA}),
      out=SimpleNamespace(gearShifter=P, vEgo=0., leftBlinker=False, rightBlinker=False, steeringTorque=0,
                          naviTunnel=False, naviRoundabout=False, leftLaneLine=10, rightLaneLine=10)))
    assert early == [] and seen == []


@pytest.mark.parametrize("value", range(8))
def test_hazard_raw_values_hold_blinker_control_as_is(value):
  # CanfdHazardTest 10-17: BLINKER_CONTROL 0-7 held (2 "hazards button backlight", 5-7 unnamed, 11-19 Tucson trial)
  cc = make_cc(control=False, ecu=Ecu(answers=False))
  cc.hazard_test = carcontroller.HAZARD_RAW_FIRST + value
  sent = step(cc, carcontroller.APRK_REPLY_FRAMES + 30, P, 0)
  assert len(spas2(cc, sent)) == 29 and set(spas2(cc, sent)) == {value}
  cc.hazard_test = 9  # not a test value: given back, nothing sent
  assert uds(step(cc, 1, P, 0)) == [(DEFAULT, 0), (DEFAULT, 1)] and step(cc, 10, P, 0) == []


def test_fast_hazard_switches_spas2_between_hazards_and_off():
  # CanfdHazardTest 2 (remote "hazardFast"): the same SPAS2 hazard request, on 0.2 s / off 0.1 s, APRK kept the whole time
  cc = make_cc(control=False, ecu=Ecu(answers=False))
  cc.hazard_test = 2
  step(cc, carcontroller.APRK_REPLY_FRAMES + 30, P, 0)
  sent = step(cc, 3 * hyundaicanfd.HAZARD_FAST_PERIOD, P, 0)
  values = spas2(cc, sent)
  assert set(values) == {0, 1} and cc.aprk_state == carcontroller.APRK_ACTIVE
  assert 0.5 < values.count(1) / len(values) < 0.8


def test_hazard_one_shot_rearms_through_update_after_0(monkeypatch):
  # review 11-19: at 0 the update() gate never calls aprk_blinkers, so the one-shot flag is cleared where the param is read
  from opendbc.car import Bus
  from opendbc.car.hyundai.values import CAR, HyundaiFlags
  value = {"CanfdHazardTest": 3, "CanfdBlinkerKickMode": 1}  # KickMode default 1 (0 would give up without an ack)
  monkeypatch.setattr(carcontroller, "Params", lambda: SimpleNamespace(get_int=lambda key: value.get(key, 0),
                                                                        get_bool=lambda key: False))
  for name in ("create_steering_messages_camera_scc", "create_steering_messages", "create_lfa_icon_non_camera_scc"):
    monkeypatch.setattr(hyundaicanfd, name, lambda *a, **kw: [])
  monkeypatch.setattr(carcontroller.CarController, "create_button_messages", lambda *a, **kw: [])
  cp = structs.CarParams(carFingerprint=CAR.HYUNDAI_TUCSON_4TH_GEN, flags=int(HyundaiFlags.CANFD | HyundaiFlags.CAMERA_SCC),
                         wheelbase=2.7, steerRatio=14.0,
                         safetyConfigs=[structs.CarParams.SafetyConfig(safetyModel=structs.CarParams.SafetyModel.hyundaiCanfd)])
  controller = carcontroller.CarController({Bus.pt: "hyundai_canfd_generated"}, cp)
  cs = SimpleNamespace(out=structs.CarState(canValid=True, gearShifter=P), modelV2=None, is_metric=True, adrv_0x161=None,
                       controls_ready_count=200, lfahda_cluster=None, lfa=None, mdps=None, scc_control=None)
  cc = structs.CarControl().as_reader()
  sig = controller.packer.dbc.name_to_msg['SPAS2'].sigs['BLINKER_CONTROL']

  def ones(frames):
    n = 0
    for _ in range(frames):
      _, msgs = controller.update(cc, cs, 0)
      n += sum(1 for addr, dat, _ in msgs if addr == 0x16A and get_raw_value(dat, sig) == 1)
    return n
  assert ones(100) == 1
  value["CanfdHazardTest"] = 0
  assert ones(100) == 0 and not controller.hazard_shot_sent
  value["CanfdHazardTest"] = 3
  assert ones(100) == 1
