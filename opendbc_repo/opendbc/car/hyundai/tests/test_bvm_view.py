from types import SimpleNamespace

import pytest

from opendbc.car.hyundai.carcontroller import BVM_STOCK_HOLD_NANOS, CarController, stock_bvm_active


def views(mode, tenths=10, frames=600, reverse_side=0):
  cc = SimpleNamespace(bvm_view=mode, bvm_alt_time=tenths, bvm_reverse=reverse_side, CAN=SimpleNamespace(ECAN=0), frame=0)
  out = []
  for cc.frame in range(frames):
    for addr, dat, bus in CarController.bvm_view_msg(cc, reverse=bool(reverse_side)):
      assert (addr, bus) == (0x400, 0) and dat[:4] == bytes(4) and dat[5:] == bytes(3)
      out.append((cc.frame, dat[4]))
  return out


def test_single_side_at_stock_5hz():
  assert views(1, frames=100) == [(f, 3) for f in range(0, 100, 20)]
  assert {v for _, v in views(2, frames=100)} == {6}


@pytest.mark.parametrize('tenths', [2, 5, 10, 30])
def test_alternate_uses_the_set_interval(tenths):
  period = tenths * 10
  assert all(v == (3 if (f // period) % 2 == 0 else 6) for f, v in views(4, tenths, frames=4 * period))


@pytest.mark.parametrize('tenths', [0, 1, 2])
def test_fastest_is_every_5hz_frame(tenths):
  # never faster than one stock-rate frame per side, whatever the setting
  assert [v for _, v in views(4, tenths, frames=200)] == [3, 6] * 5


@pytest.mark.parametrize('mode', range(11, 17))
def test_direct_values_11_to_16_send_byte4_1_to_6(mode):
  # CanfdBvmRaw merged into CanfdBvmView 11..16 (11-19)
  assert views(mode, frames=100) == [(f, mode - 10) for f in range(0, 100, 20)]


@pytest.mark.parametrize('mode', [0, 1, 4, 12])
def test_reverse_owns_the_view_at_stock_5hz(mode):
  # CanfdBvmReverse (11-19): in R the chosen side wins over every CanfdBvmView value, still one frame per 0.2 s
  assert views(mode, frames=100, reverse_side=1) == [(f, 3) for f in range(0, 100, 20)]
  assert {v for _, v in views(mode, frames=100, reverse_side=2)} == {6}


S = 1_000_000_000  # CAN nanos per second


def test_carstate_reads_the_stock_view_and_ignores_other_0x400_frames():
  from opendbc.can import CANParser
  from opendbc.car.hyundai.carstate import CarState
  cp = CANParser('hyundai_canfd_generated', [], 0)
  cs = SimpleNamespace(aprk_watch=False, can_nanos=0, aprk_stock_nanos=0, aprk_ack_nanos=0, bvm_stock_nanos=0)
  def feed(t, frames):
    cp.update([(t, frames)])
    CarState._update_aprk(cs, cp, None)
  feed(1 * S, [])
  feed(2 * S, [(0x400, bytes.fromhex('0000000000000000'), 0)])  # stock idle frame (5 Hz, byte 4 = 0)
  feed(3 * S, [(0x400, bytes(4) + b'\x04' + bytes(27), 0)])  # a 32-byte frame on the same id is not BVM_VIEW
  assert cs.bvm_stock_nanos == 0 and cp.can_valid
  feed(4 * S, [(0x400, bytes.fromhex('0000000004000000'), 0)])  # logged right view, 12-09 route 17 seg13
  assert cs.bvm_stock_nanos == 4 * S
  feed(5 * S, [(0x400, bytes.fromhex('0000000000000000'), 0)])
  assert cs.bvm_stock_nanos == 4 * S


def test_stock_view_holds_ours_off_for_one_second():
  assert not stock_bvm_active(SimpleNamespace(can_nanos=10 * S, bvm_stock_nanos=0))
  assert stock_bvm_active(SimpleNamespace(can_nanos=10 * S, bvm_stock_nanos=10 * S))
  assert stock_bvm_active(SimpleNamespace(can_nanos=10 * S + BVM_STOCK_HOLD_NANOS - 1, bvm_stock_nanos=10 * S))
  assert not stock_bvm_active(SimpleNamespace(can_nanos=10 * S + BVM_STOCK_HOLD_NANOS, bvm_stock_nanos=10 * S))


def test_reverse_left_steps_aside_for_the_right_blinker_view():
  # 12-09 route 17 seg13, CanfdBvmReverse 1 in R: stock 0x400 byte 4 was 0 at 5 Hz, then 4 from 812.344 s and 6 from
  # 814.211 s while the right blinker ran (812.218-815.510 s), back to 0 after 815.781 s. We used to send 3 throughout.
  def stock(t):
    return 4 if 812.344 <= t < 814.211 else 6 if 814.211 <= t <= 815.781 else 0
  cc = SimpleNamespace(bvm_view=0, bvm_alt_time=10, bvm_reverse=1, CAN=SimpleNamespace(ECAN=0), frame=0)
  cs = SimpleNamespace(can_nanos=0, bvm_stock_nanos=0)
  ours, seen = [], []
  for cc.frame in range(int(804.0 * 100), int(825.0 * 100)):
    t = cc.frame / 100
    cs.can_nanos = cc.frame * 10_000_000
    if cc.frame % 20 == 5 and stock(t):  # stock frame at 5 Hz on its own phase
      cs.bvm_stock_nanos = cs.can_nanos
      seen.append(t)
    if not stock_bvm_active(cs):
      ours += [(t, dat[4]) for _, dat, _ in CarController.bvm_view_msg(cc, reverse=True)]
  assert all(v == 3 for _, v in ours)
  # from the first stock right-view frame we can see until 1 s after its last one: none of ours next to it
  # (before that first frame the car has not said anything yet, so one 0.2 s slot can still carry ours)
  assert not [t for t, _ in ours if seen[0] <= t < seen[-1] + 1.0]
  assert any(t < 812.3 for t, _ in ours) and any(t > 817.0 for t, _ in ours)  # R-left before and after


@pytest.mark.parametrize('menu', [0, 1, 4, 12])
def test_remote_view_wins_over_reverse_and_the_menu(menu):
  # Bluetooth remote bvmLeft/Right (12-10): the side the driver just asked for, R included, at stock 5 Hz
  for remote, side in ((1, 3), (2, 6)):
    for reverse_side in (0, 1, 2):
      cc = SimpleNamespace(bvm_view=menu, bvm_alt_time=10, bvm_reverse=reverse_side, remote_bvm=remote,
                           CAN=SimpleNamespace(ECAN=0), frame=0)
      out = []
      for cc.frame in range(100):
        out += [(cc.frame, dat[4]) for _, dat, _ in CarController.bvm_view_msg(cc, reverse=bool(reverse_side))]
      assert out == [(f, side) for f in range(0, 100, 20)]
