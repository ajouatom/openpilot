#!/usr/bin/env python3
import unittest

from opendbc.car.structs import CarParams
from opendbc.car.tesla.values import TeslaSafetyFlags
from opendbc.safety.tests.common import CANPackerPanda
from opendbc.safety.tests.libsafety import libsafety_py

MSG_UI_CRUISE = 0x213
MSG_WHEEL = 0x3C2
MSG_TURN = 0x3E9

NEUTRAL_WHEEL = bytes.fromhex("2955000000000000")
UI_IDLE_BASE = bytes((0xA8, 0x50, 0x00))


def make_ui_frame(command: int = 0, counter: int = 0, template: bytes = UI_IDLE_BASE) -> bytes:
  b0 = (template[0] & 0xF8) | (command & 0x07)
  b1 = (template[1] & 0xF0) | (counter & 0x0F)
  b2 = (b0 + b1 + 0x15) & 0xFF
  return bytes((b0, b1, b2))


def make_wheel_frame(ticks: int = 0, template: bytes = NEUTRAL_WHEEL) -> bytes:
  data = bytearray(template)
  data[3] = (data[3] & 0xC0) | (ticks & 0x3F)
  return bytes(data)


def make_turn_idle(counter: int = 4) -> bytearray:
  data = bytearray([0xA5, 0x8C, 0x61, 0xB4, 0x5A, 0xC3, (counter << 4) | 7, 0])
  data[7] = (0xEC + sum(data[:7])) & 0xFF
  return data


def make_turn_request(direction: int = 1, original: bytes | bytearray | None = None) -> bytearray:
  data = bytearray(make_turn_idle() if original is None else original)
  data[1] = (data[1] & 0xFC) | direction
  data[2] = (data[2] & 0xE1) | ((4 if direction == 3 else 8) << 1)
  data[6] = (data[6] & 15) | ((((data[6] >> 4) + 1) & 15) << 4)
  data[7] = (0xEC + sum(data[:7])) & 0xFF
  return data


class TestTeslaSpeedSyncGate(unittest.TestCase):
  TX_MSGS = None

  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.packer = CANPackerPanda("tesla_model3_party")
    self.now = 0
    self.di_counter = 0
    self.ui_counter = 0
    self.reset(TeslaSafetyFlags.LONG_CONTROL | TeslaSafetyFlags.SPEED_SYNC)

  def tearDown(self):
    self.safety.init_tests()
    self.safety.set_safety_hooks(CarParams.SafetyModel.noOutput, 0)

  def reset(self, flags: int, ready: bool = True):
    self.now = 0
    self.di_counter = 0
    self.ui_counter = 0
    self.gen2 = bool(flags & TeslaSafetyFlags.HW4_GEN2)
    self.assertEqual(self.safety.set_safety_hooks(CarParams.SafetyModel.tesla, flags), 0)
    self.safety.init_tests()
    self.safety.set_timer(0)
    if ready:
      self.feed_ready()

  def advance(self, us: int):
    self.now += us
    self.safety.set_timer(self.now & 0xFFFFFFFF)

  def rx_raw(self, addr: int, bus: int, data: bytes | bytearray) -> bool:
    return bool(self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, bytes(data))))

  def tx_raw(self, addr: int, bus: int, data: bytes | bytearray) -> bool:
    return bool(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, bytes(data))))

  def rx_party(self, name: str, bus: int, values: dict) -> bool:
    return bool(self.safety.safety_rx_hook(self.packer.make_can_msg_panda(name, bus, values)))

  def rx_di(self, state: int = 2, half_speed: int = 120, units: int = 1, autopark: int = 0, counter: int | None = None):
    self.di_counter = (self.di_counter + 1) & 0x0F if counter is None else (counter & 0x0F)
    return self.rx_party("DI_state", 0, {
      "DI_cruiseState": state,
      "DI_autoparkState": autopark,
      "DI_digitalSpeed": half_speed * 0.5,
      "DI_speedUnits": units,
      "DI_locStatusCounter": self.di_counter,
    })

  def rx_ui(self, command: int = 0, bus: int = 1):
    self.ui_counter = (self.ui_counter + 1) & 0x0F
    return self.rx_raw(MSG_UI_CRUISE, bus, make_ui_frame(command, self.ui_counter))

  def tx_ui(self, command: int = 1, counter: int | None = None, bus: int = 1) -> bool:
    cnt = (self.ui_counter + 1) & 0x0F if counter is None else counter
    return self.tx_raw(MSG_UI_CRUISE, bus, make_ui_frame(command, cnt))

  def rx_wheel(self, ticks: int = 0, template: bytes = NEUTRAL_WHEEL, bus: int = 1):
    return self.rx_raw(MSG_WHEEL, bus, make_wheel_frame(ticks, template))

  def tx_wheel(self, ticks: int = 1, template: bytes = NEUTRAL_WHEEL, bus: int = 1) -> bool:
    return self.tx_raw(MSG_WHEEL, bus, make_wheel_frame(ticks, template))

  def feed_ready(self, *, gear: int = 4, door_open: bool = False, belt: bool = True, brake: bool = False,
                 aeb: int = 0, stock_steer: int = 0, cruise_state: int = 2, half_speed: int = 120,
                 units: int = 1, autopark: int = 0):
    self.rx_party("DAS_control", 2, {"DAS_aebEvent": aeb})
    self.rx_party("DAS_steeringControl", 2, {"DAS_steeringControlType": stock_steer})
    self.rx_party("DI_speed", 0, {"DI_vehicleSpeed": 80.0})
    self.rx_party("EPAS3S_sysStatus", 0, {"EPAS3S_internalSAS": 0.0})
    self.rx_party("DI_systemStatus", 0, {"DI_gear": gear, "DI_accelPedalPos": 0.0})
    self.rx_party("ESP_status", 0, {"ESP_driverBrakeApply": 2 if brake else 1})
    if self.gen2:
      self.rx_party("VehicleStatus", 0, {"allDoorsClosed": int(not door_open)})
    else:
      self.rx_party("UI_warning", 0, {"anyDoorOpen": int(door_open), "buckleStatus": int(belt)})
    self.rx_di(state=cruise_state, half_speed=half_speed, units=units, autopark=autopark)
    self.rx_wheel(0)
    self.rx_ui(0)

  def test_invalid_feedback_or_driver_ui_owns_both_paths(self):
    self.rx_raw(0x286, 0, bytes.fromhex("00223c0100000000"))
    self.assertFalse(self.tx_ui())
    self.assertFalse(self.tx_wheel())
    self.rx_di()
    self.rx_ui(1)
    self.assertFalse(self.tx_ui(0))
    self.assertFalse(self.tx_ui())
    self.assertFalse(self.tx_wheel())

  def test_requires_both_long_control_and_speed_sync_flags(self):
    for flags in (0, int(TeslaSafetyFlags.LONG_CONTROL), int(TeslaSafetyFlags.SPEED_SYNC)):
      with self.subTest(flags=flags):
        self.reset(flags, ready=True)
        self.safety.set_controls_allowed(True)
        self.assertFalse(self.tx_ui(1))
        self.assertFalse(self.tx_wheel(1))

  def test_ui_cruise_control_commands_spacing_checksum_and_feedback(self):
    for cmd in (1, 2, 3, 4):
      self.reset(TeslaSafetyFlags.LONG_CONTROL | TeslaSafetyFlags.SPEED_SYNC)
      self.assertTrue(self.tx_ui(cmd))
      # Cannot send another non-idle step before releasing the asserted step to idle (0)
      self.advance(20_000)
      self.assertFalse(self.tx_ui(cmd))
      # Neutral release (command 0) clears asserted state without consuming a step slot
      self.reset(TeslaSafetyFlags.LONG_CONTROL | TeslaSafetyFlags.SPEED_SYNC)
      self.assertTrue(self.tx_ui(cmd))
      self.assertTrue(self.tx_ui(0))
      # A second neutral release when nothing is asserted is denied
      self.assertFalse(self.tx_ui(0))
      # 15ms minimum spacing enforced even starting from timer == 0
      self.rx_di(half_speed=122)
      self.advance(14_999)
      self.assertFalse(self.tx_ui(cmd))
      self.advance(1)
      self.assertTrue(self.tx_ui(cmd))
      self.assertTrue(self.tx_ui(0))

    # Commands 5..7 are invalid
    self.reset(TeslaSafetyFlags.LONG_CONTROL | TeslaSafetyFlags.SPEED_SYNC)
    for bad_cmd in (5, 6, 7):
      self.assertFalse(self.tx_ui(bad_cmd))

    # Bad checksum, wrong bus, wrong length, or mutated upper bits are denied
    good = bytearray(make_ui_frame(1, (self.ui_counter + 1) & 0x0F))
    bad_crc = bytearray(good)
    bad_crc[2] ^= 0x01
    self.assertFalse(self.tx_raw(MSG_UI_CRUISE, 1, bad_crc))
    self.assertFalse(self.tx_raw(MSG_UI_CRUISE, 0, good))
    self.assertFalse(self.tx_raw(MSG_UI_CRUISE, 1, good + b"\x00"))
    bad_upper = make_ui_frame(1, (self.ui_counter + 1) & 0x0F, template=bytes((UI_IDLE_BASE[0] ^ 0x08, UI_IDLE_BASE[1], 0)))
    self.assertFalse(self.tx_raw(MSG_UI_CRUISE, 1, bad_upper))

  def test_ui_and_wheel_share_one_pending_request(self):
    self.assertTrue(self.tx_ui())
    self.assertTrue(self.tx_ui(0))
    self.advance(20_000)
    self.feed_ready()
    self.assertFalse(self.tx_ui())
    self.assertFalse(self.tx_wheel())
    self.rx_di(half_speed=122)
    self.assertTrue(self.tx_ui())
    self.assertTrue(self.tx_ui(0))
    self.advance(800_000)
    self.feed_ready(half_speed=122)
    self.assertFalse(self.tx_wheel())
    self.advance(200_000)
    self.feed_ready(half_speed=122)
    self.assertTrue(self.tx_wheel())

  def test_stale_gear_or_occupant_blocks_both_paths(self):
    for variant in (0, TeslaSafetyFlags.HW4_GEN2):
      for gear_stale in (True, False):
        self.reset(TeslaSafetyFlags.LONG_CONTROL | TeslaSafetyFlags.SPEED_SYNC | variant)
        self.advance(250_001 if gear_stale else 500_001)
        if not gear_stale:
          self.rx_party("DI_systemStatus", 0, {"DI_gear": 4})
        self.rx_di()
        self.rx_wheel()
        self.rx_ui()
        self.assertFalse(self.tx_ui())
        self.assertFalse(self.tx_wheel())
        self.feed_ready()
        self.assertTrue(self.tx_ui())

  def test_ui_unit_change_while_pending_blocks_wheel(self):
    self.assertTrue(self.tx_ui())
    self.assertTrue(self.tx_ui(0))
    self.advance(20_000)
    self.feed_ready(units=0, half_speed=100)
    self.assertFalse(self.tx_ui())
    self.assertFalse(self.tx_wheel())

  def test_driver_wheel_scroll_quiets_ui_commands_for_300ms(self):
    self.rx_wheel(1)  # Driver scrolls wheel
    self.rx_wheel(0)  # Wheel returns to neutral
    self.assertFalse(self.tx_ui(1))
    self.advance(300_000)
    self.rx_party("DI_systemStatus", 0, {"DI_gear": 4})
    self.rx_di(state=2, half_speed=122)
    self.rx_wheel(0)
    self.assertFalse(self.tx_ui(1))
    self.advance(1)
    self.rx_di(state=2, half_speed=122)
    self.rx_wheel(0)
    self.assertTrue(self.tx_ui(1))

  def test_wheel_fallback_steps_template_consumption_and_unit_change_lock(self):
    for step in (1, -1, 5, -5):
      self.reset(TeslaSafetyFlags.LONG_CONTROL | TeslaSafetyFlags.SPEED_SYNC)
      self.assertTrue(self.tx_wheel(step))
      # Cannot reuse same template or send while pending before DI speed moves
      self.assertFalse(self.tx_wheel(step))
      self.advance(20_000)
      self.rx_wheel(0)
      self.assertFalse(self.tx_wheel(step))
      # DI speed moves -> pending clears
      self.rx_di(state=2, half_speed=120 + 2 * step)
      self.assertTrue(self.tx_wheel(step))

    # Ticks outside {1, -1, 5, -5} and any non-tick bit modifications are denied
    self.reset(TeslaSafetyFlags.LONG_CONTROL | TeslaSafetyFlags.SPEED_SYNC)
    for bad_tick in (0, 2, -2, 4, 6, -6, 31, -32):
      self.assertFalse(self.tx_wheel(bad_tick))
    mutated = bytearray(make_wheel_frame(1))
    mutated[0] ^= 0x08
    self.assertFalse(self.tx_raw(MSG_WHEEL, 1, mutated))

    # Unit change while pending latches blocked until cruise disengages
    self.assertTrue(self.tx_wheel(1))
    self.advance(20_000)
    self.rx_di(state=2, half_speed=122, units=0)
    self.rx_wheel(0)
    self.assertFalse(self.tx_wheel(1))
    self.rx_di(state=0, half_speed=122, units=0)
    self.advance(20_000)
    self.feed_ready(units=0, half_speed=122)
    self.assertTrue(self.tx_wheel(1))

  def test_token_bucket_exhaustion_and_refill(self):
    # Drain all 30 tokens using UI commands with DI speed answering every step
    speed = 100
    for i in range(30):
      self.advance(20_000)
      speed += 2
      self.feed_ready(half_speed=speed)
      self.assertTrue(self.tx_ui(1), f"step {i}")
      self.assertTrue(self.tx_ui(0), f"release {i}")
    # 31st step within < 1.0s of start has 0 tokens
    self.advance(20_000)
    self.feed_ready(half_speed=speed + 2)
    self.assertFalse(self.tx_ui(1))
    self.assertFalse(self.tx_wheel(1))
    # Advance 1 second -> 1 token refills
    self.advance(1_000_000)
    self.feed_ready(half_speed=speed + 4)
    self.assertTrue(self.tx_ui(1))
    self.assertTrue(self.tx_ui(0))
    self.advance(20_000)
    self.feed_ready(half_speed=speed + 6)
    self.assertFalse(self.tx_ui(1))

  def test_vehicle_safety_preconditions_and_gen2_coexistence(self):
    bad_conditions = [
      {"gear": 2},
      {"door_open": True},
      {"belt": False},
      {"brake": True},
      {"autopark": 3},
      {"aeb": 1},
      {"stock_steer": 1},
      {"cruise_state": 3},  # STANDSTILL
      {"cruise_state": 1},  # STANDBY
      {"half_speed": 2},    # Below minimum valid half-speed
      {"half_speed": 508},  # At/above SNA half-speed
    ]
    for cond in bad_conditions:
      with self.subTest(cond=cond):
        self.reset(TeslaSafetyFlags.LONG_CONTROL | TeslaSafetyFlags.SPEED_SYNC, ready=False)
        self.safety.set_controls_allowed(True)
        self.feed_ready(**cond)
        self.assertFalse(self.tx_ui(1))
        self.assertFalse(self.tx_wheel(1))

    # Coexistence with HW4_GEN2 + AUTO_TURN_SIGNALS + FSD_14
    combo = (TeslaSafetyFlags.LONG_CONTROL | TeslaSafetyFlags.SPEED_SYNC |
             TeslaSafetyFlags.HW4_GEN2 | TeslaSafetyFlags.AUTO_TURN_SIGNALS | TeslaSafetyFlags.FSD_14)
    self.reset(combo)
    self.rx_raw(MSG_TURN, 1, make_turn_idle())
    self.assertTrue(self.tx_raw(MSG_TURN, 1, make_turn_request(1)))
    self.assertTrue(self.tx_ui(2))
    # Gen2 door open via 0x1E5 VehicleStatus blocks speed sync
    self.advance(20_000)
    self.feed_ready(door_open=True)
    self.assertFalse(self.tx_ui(1))


if __name__ == "__main__":
  unittest.main()
