import asyncio
import json
from pathlib import Path

import pytest

from openpilot.selfdrive.carrot.bluetooth.model import Clicks, CommandReader, CommandWriter, Decoder, DEFAULT_MAPPING, atomic_json, validate_config
from openpilot.selfdrive.carrot.bluetooth.bluez import Bluez


def test_recorded_seven_yiser_buttons():
  decoder = Decoder('yiser-j6')
  tokens = []
  for stamp, kind, code, value in json.loads(Path(__file__).with_name('yiser_j6.json').read_text()):
    tokens.extend(decoder.feed(kind, code, value, stamp))
  assert tokens == ['up', 'down', 'left', 'right', 'center', '1', '2']
  assert [DEFAULT_MAPPING[t] for t in tokens] == ['accelCruise', 'decelCruise', 'laneLeft', 'laneRight', 'paddleDecel', 'gapAdjustCruise', 'none']


def test_key_repeat_release_and_dropped_events():
  decoder = Decoder()
  assert decoder.feed(1, 30, 1, 0) == []
  assert decoder.feed(1, 30, 2, .1) == []
  assert decoder.feed(0, 0, 0, .1) == []
  assert decoder.feed(1, 30, 0, .2) == []
  assert decoder.feed(0, 0, 0, .2) == ['key:30']
  assert decoder.feed(1, 30, 0, .3) == []
  assert decoder.feed(0, 0, 0, .3) == []
  decoder.feed(1, 30, 1, 1)
  decoder.feed(0, 3, 0, 1)
  decoder.feed(1, 30, 0, 1.1)
  assert decoder.feed(0, 0, 0, 1.1) == []


def test_stale_incomplete_gestures_do_not_fire():
  decoder = Decoder('yiser-j6')
  for event in [(3, 0, 300), (3, 1, 500), (1, 330, 1), (0, 0, 0)]:
    decoder.feed(*event, 1)
  decoder.feed(1, 330, 0, 3)
  assert decoder.feed(0, 0, 0, 3) == []
  decoder = Decoder('yiser-j6')
  decoder.feed(1, 330, 0, 4)
  assert decoder.feed(0, 0, 0, 4) == []


def test_commands_reject_replay_startup_stale_and_disallowed(tmp_path):
  reader = CommandReader('cruise', tmp_path)
  reader.started = 10
  for number, (created, now, allowed, expected) in enumerate([
    (9.9, 10, True, None), (10.1, 10.2, True, 'accelCruise'), (10.3, 10.9, True, None),
    (12, 11, True, None), (11.1, 11.2, False, None), (11.3, 11.4, True, 'accelCruise'),
  ]):
    atomic_json(reader.path, {'id': str(number), 'time': created, 'action': 'accelCruise'})
    assert reader.read(allowed=allowed, now=now) == expected
    assert reader.read(now=now + .03) is None


def test_entering_test_mode_cancels_pending_action(tmp_path):
  reader = CommandReader('cruise', tmp_path)
  reader.started = 10
  mac = '66:C0:0C:7B:6E:71'
  atomic_json(reader.path, {'id': 'pending', 'time': 11, 'action': 'accelCruise', 'address': mac})
  atomic_json(tmp_path / 'learn.json', {'address': mac, 'until': 120})
  assert reader.read(now=11.1) is None
  atomic_json(tmp_path / 'learn.json', {})
  assert reader.read(now=11.2) is None


def test_idle_polls_skip_auxiliary_reads_but_fresh_commands_recheck(tmp_path, monkeypatch):
  from openpilot.selfdrive.carrot.bluetooth import model
  reads = []
  original = model.read_json

  def read(path, default=None):
    reads.append(path.name)
    return original(path, default)

  monkeypatch.setattr(model, 'read_json', read)
  reader = CommandReader('cruise', tmp_path)
  reader.started = 10.
  writer = CommandWriter(tmp_path)
  writer.publish('cruise')
  assert reader.read(now=10.) is None
  writer.send('pad', 'accelCruise', 10.)
  assert reader.read(now=10.5) is None
  assert reads == ['cruise.json']*2
  writer.send('pad', 'accelCruise', 11.)
  assert reader.read(now=11.1) == 'accelCruise'
  assert reads[-3:] == ['cruise.json', 'learn.json', 'cancelled.json']
  reads.clear()
  assert reader.read(now=11.15) is None
  assert reads == ['cruise.json']
  writer.send('pad', 'decelCruise', 11.2)
  atomic_json(tmp_path / 'cancelled.json', {'pad': 11.21})
  assert reader.read(now=11.25) is None
  assert reads[-3:] == ['cruise.json', 'learn.json', 'cancelled.json']
  atomic_json(tmp_path / 'cancelled.json', {})
  assert reader.read(now=11.3) is None


@pytest.mark.parametrize('device', [
  {'profile': 'shell'}, {'profile': 'generic', 'enabled': 'true'},
  {'profile': 'generic', 'mapping': {'key:999': 'accelCruise'}},
  {'profile': 'generic', 'mapping': {'key:30': 'systemctl reboot'}},
])
def test_invalid_mapping(device):
  with pytest.raises(ValueError):
    validate_config({'devices': {'66:C0:0C:7B:6E:71': device}})


def test_pairing_prompt_validation():
  async def run():
    client = Bluez()
    client.prompt = {'id': 'current', 'kind': 'RequestPasskey'}
    client.answer = asyncio.get_running_loop().create_future()
    with pytest.raises(ValueError):
      client.respond('old', '123456')
    with pytest.raises(ValueError):
      client.respond('current', 'not a number')
    client.respond('current', '123456')
    assert await client.answer == '123456'
  asyncio.run(run())


def press(decoder, code, start, duration=.05):
  decoder.feed(1, code, 1, start)
  decoder.feed(0, 0, 0, start)
  decoder.feed(1, code, 0, start + duration)
  return decoder.feed(0, 0, 0, start + duration)


def test_single_has_no_new_delay_without_double_mapping():
  decoder = Decoder(mapping={'key:30': 'accelCruise', 'key:30@double': 'none'})
  assert press(decoder, 30, 1) == ['key:30']
  assert press(decoder, 30, 1.1) == ['key:30']


def test_double_replaces_both_single_actions_and_single_waits():
  decoder = Decoder(mapping={'key:30': 'accelCruise', 'key:30@double': 'carrotCruise'})
  assert press(decoder, 30, 1) == []
  assert press(decoder, 30, 1.2) == ['key:30@double']
  assert decoder.flush(1.7) == []
  assert press(decoder, 30, 2) == []
  assert decoder.flush(2.39) == []
  assert decoder.flush(2.41) == ['key:30']
  assert decoder.flush(2.42) == []


def test_mode_long_fires_while_held_once_and_never_from_keyboard_repeat():
  decoder = Decoder(mapping={'key:115': 'accelCruise', 'key:115@long': 'carrotCruise'})
  decoder.feed(1, 115, 1, 1)
  for stamp in (1.3, 1.6, 1.9, 2.1):
    decoder.feed(1, 115, 2, stamp)
    assert decoder.feed(0, 0, 0, stamp) == []
    assert decoder.flush(stamp) == (['key:115@long'] if stamp == 1.9 else [])
  decoder.feed(1, 115, 0, 2.2)
  assert decoder.feed(0, 0, 0, 2.2) == []
  assert decoder.flush(2.6) == []


@pytest.mark.parametrize('action', ['accelCruise', 'decelCruise', 'accelCruiseLong', 'decelCruiseLong'])
def test_speed_long_repeats_on_timer_then_release_stops_without_an_extra_click(action):
  decoder = Decoder(mapping={'key:115': 'gapAdjustCruise', 'key:115@long': action})
  decoder.feed(1, 115, 1, 1)
  decoder.feed(0, 0, 0, 1)
  assert decoder.flush(1.69) == []
  assert decoder.flush(1.71) == ['key:115@long']
  assert not decoder.repeated
  assert decoder.flush(2.20) == []
  assert decoder.flush(2.22) == ['key:115@long']
  assert decoder.repeated == {'key:115@long'}
  assert decoder.flush(4) == ['key:115@long']  # One tick, no catch-up burst.
  assert decoder.flush(4.01) == []
  decoder.feed(1, 115, 0, 4.1)
  assert decoder.feed(0, 0, 0, 4.1) == []
  assert not decoder.active_longs
  assert decoder.flush(5) == []


def test_long_does_not_repeat_without_a_long_mapping():
  decoder = Decoder(mapping={'key:115': 'accelCruise'})
  decoder.feed(1, 115, 1, 1)
  decoder.feed(0, 0, 0, 1)
  assert decoder.flush(2) == []
  decoder.feed(1, 115, 0, 2.1)
  assert decoder.feed(0, 0, 0, 2.1) == ['key:115']


@pytest.mark.parametrize('end', ['drop', 'cancel', 'timeout'])
def test_held_repeats_stop_on_drop_interruption_or_ten_second_timeout(end):
  decoder = Decoder(mapping={'key:115@long': 'accelCruise'})
  decoder.feed(1, 115, 1, 1)
  decoder.feed(0, 0, 0, 1)
  assert decoder.flush(1.8) == ['key:115@long']
  if end == 'drop':
    decoder.feed(0, 3, 0, 2)
  elif end == 'cancel':
    decoder.cancel_holds()
  assert decoder.flush(11.1 if end == 'timeout' else 3) == []
  assert not decoder.active_longs
  decoder.feed(1, 115, 0, 12)
  assert decoder.feed(0, 0, 0, 12) == []


def test_incomplete_frame_cannot_generate_a_held_tick():
  decoder = Decoder(mapping={'key:115@long': 'accelCruise'})
  decoder.feed(1, 115, 1, 1)
  assert decoder.flush(2) == []
  decoder.feed(0, 0, 0, 2)
  assert decoder.flush(2) == ['key:115@long']
  decoder.feed(1, 115, 0, 2.1)
  assert decoder.flush(3) == []
  assert decoder.feed(0, 0, 0, 3) == []


@pytest.mark.parametrize('cancel_before_first', [False, True])
def test_touch_hold_starts_once_and_direction_change_cannot_retrigger(cancel_before_first):
  decoder = Decoder('yiser-j6', {'center@long': 'carrotCruise', 'left@long': 'laneLeft'})
  for event in [(3, 0, 300), (3, 1, 500), (1, 330, 1), (0, 0, 0)]:
    decoder.feed(*event, 1)
  if cancel_before_first:
    decoder.cancel_holds()
  assert decoder.flush(1.8) == ([] if cancel_before_first else ['center@long'])
  decoder.feed(3, 0, 600, 2)
  decoder.feed(0, 0, 0, 2)
  assert decoder.flush(3) == []
  decoder.feed(1, 330, 0, 3.1)
  assert decoder.feed(0, 0, 0, 3.1) == []


def test_release_cancels_unconsumed_hold_events_but_preserves_other_device(tmp_path):
  writer = CommandWriter(tmp_path)
  reader = CommandReader('cruise', tmp_path)
  reader.started = 10
  writer.send('A', 'accelCruiseLong', 11, hold='event1:key:115', repeat=True)
  writer.send('B', 'gapAdjustCruise', 11)
  writer.prune({'A', 'B'}, 11.02, active_holds=set())
  assert reader.read(now=11.05) == 'gapAdjustCruise'
  assert not reader.is_repeat
  assert reader.read(now=11.1) is None


def test_hold_queue_keeps_only_latest_tick_and_marks_repeat(tmp_path):
  writer = CommandWriter(tmp_path)
  reader = CommandReader('cruise', tmp_path)
  reader.started = 10
  writer.send('A', 'accelCruiseLong', 11, hold='held')
  writer.send('A', 'accelCruiseLong', 11.1, hold='held', repeat=True)
  assert len(writer.events['cruise']) == 1
  assert reader.read(now=11.15) == 'accelCruiseLong'
  assert reader.is_repeat
  assert reader.read(now=11.2) is None
  assert not reader.is_repeat


def test_touch_long_press_and_firmware_short_pulses_are_distinct():
  decoder = Decoder('yiser-j6', {'center@long': 'carrotCruise'})
  for event in [(3, 0, 300), (3, 1, 500), (1, 330, 1), (0, 0, 0)]:
    decoder.feed(*event, 1)
  decoder.feed(1, 330, 0, 2)
  assert decoder.feed(0, 0, 0, 2) == ['center@long']
  # A shutter which reports only short pulses cannot expose physical hold time.
  assert press(Decoder(mapping={'key:115@long': 'carrotCruise'}), 115, 1, .01) == ['key:115']


def test_learning_detects_unassigned_gestures_and_dropped_frames_cancel_pending():
  decoder = Decoder(learning=True)
  assert press(decoder, 30, 1) == []
  assert press(decoder, 30, 1.15) == ['key:30@double']
  assert press(decoder, 31, 2, .8) == ['key:31@long']
  assert press(decoder, 32, 3) == []
  decoder.feed(0, 3, 0, 3.1)
  assert decoder.flush(3.41) == []


def test_delayed_single_expires_instead_of_firing_after_stall():
  clicks = Clicks({'key:30@double': 'carrotCruise'})
  assert clicks.release('key:30', .05, 1) == []
  assert clicks.flush(2) == []


def test_devices_cannot_complete_each_others_double_click():
  a, b = Decoder(learning=True), Decoder(learning=True)
  assert press(a, 115, 1) == []
  assert press(b, 115, 1.1) == []
  assert a.flush(1.41) == ['key:115']
  assert b.flush(1.51) == ['key:115']


def test_multi_device_queue_keeps_all_commands_in_order_once(tmp_path):
  writer = CommandWriter(tmp_path)
  reader = CommandReader('cruise', tmp_path)
  reader.started = 10
  for mac, action in [('A', 'accelCruise'), ('B', 'decelCruise'), ('C', 'carrotCruise')]:
    writer.send(mac, action, 11)
  assert reader.read(now=11.05) == 'accelCruise'
  assert reader.read(now=11.08) == 'decelCruise'
  assert reader.read(now=11.11) == 'carrotCruise'
  assert reader.read(now=11.14) is None


def test_device_disconnect_and_test_only_cancel_its_queued_commands(tmp_path):
  writer = CommandWriter(tmp_path)
  reader = CommandReader('cruise', tmp_path)
  reader.started = 10
  writer.send('A', 'accelCruise', 11)
  writer.send('B', 'decelCruise', 11)
  writer.prune({'B'}, 11.01)
  assert reader.read(now=11.05) == 'decelCruise'
  writer.send('A', 'accelCruise', 11.1)
  writer.send('B', 'carrotCruise', 11.1)
  atomic_json(tmp_path / 'learn.json', {'address': 'A', 'until': 120})
  assert reader.read(now=11.15) == 'carrotCruise'
  atomic_json(tmp_path / 'learn.json', {})
  assert reader.read(now=11.2) is None


def test_disallowed_drains_all_devices_and_channels_remain_separate(tmp_path):
  writer = CommandWriter(tmp_path)
  cruise = CommandReader('cruise', tmp_path)
  lane = CommandReader('lane', tmp_path)
  cruise.started = lane.started = 10
  writer.send('A', 'accelCruise', 11)
  writer.send('B', 'decelCruise', 11)
  writer.send('B', 'laneLeft', 11)
  assert cruise.read(allowed=False, now=11.05) is None
  assert cruise.read(now=11.08) is None
  assert lane.read(now=11.08) == 'laneLeft'


def test_command_queue_is_bounded_and_expires(tmp_path):
  writer = CommandWriter(tmp_path)
  reader = CommandReader('cruise', tmp_path)
  reader.started = 10
  for i in range(100):
    writer.send(str(i), 'accelCruise', 11)
  assert len(writer.events['cruise']) == 64
  assert reader.read(now=11.5) is None
  writer.prune(set(), 11.5)
  assert json.loads(reader.path.read_text()) == {'events': []}


def test_attention_journal_is_independent_fresh_and_one_shot_even_for_unmapped_buttons(tmp_path):
  writer = CommandWriter(tmp_path)
  attention = CommandReader('attention', tmp_path)
  cruise = CommandReader('cruise', tmp_path)
  attention.started = cruise.started = 10
  writer.attention('A', 'none', 11)
  writer.send('A', 'accelCruise', 11)
  assert attention.read(now=11.05) == 'none'
  assert attention.read(now=11.08) is None
  assert cruise.read(now=11.05) == 'accelCruise'
  writer.attention('A', 'gapAdjustCruise', 11.1)
  assert attention.read(now=12) is None
  writer.attention('A', 'none', 12.1)
  writer.prune(set(), 12.2)
  assert attention.read(now=12.2) is None


def test_cancelled_device_events_cannot_return_when_writer_republishes(tmp_path):
  writer = CommandWriter(tmp_path)
  reader = CommandReader('cruise', tmp_path)
  reader.started = 10
  writer.send('A', 'accelCruise', 11)
  atomic_json(tmp_path / 'cancelled.json', {'A': 11.01})
  writer.send('B', 'carrotCruise', 11.02)
  assert reader.read(now=11.05) == 'carrotCruise'
  assert reader.read(now=11.08) is None


def test_extended_mappings_and_device_limit():
  devices = {f'00:00:00:00:00:{i:02X}': {'profile': 'generic', 'enabled': True,
    'mapping': {'key:115': 'accelCruise', 'key:115@double': 'carrotCruise', 'key:115@long': 'paddleDecel'}} for i in range(16)}
  assert len(validate_config({'devices': devices})['devices']) == 16
  devices['00:00:00:00:00:FF'] = devices['00:00:00:00:00:00']
  with pytest.raises(ValueError, match='16'):
    validate_config({'devices': devices})


def blocked_feed(decoder, events, now):
  """Like the daemon while hold_blocked (P, brake, a button): cancel_holds between every frame."""
  out = []
  for event in events:
    out += decoder.feed(*event, now)
    decoder.cancel_holds()
  return out


def test_short_swipe_still_fires_while_holds_are_cancelled():
  # Tucson 11-16 (generic touch remote, P): the touch hold starts at touch-down, so cancelling holds every loop
  # used to drop every swipe and tap before its direction was known
  decoder = Decoder(mapping={'swipe:x+': 'blinkerLeft'}, gestures={'double': False, 'long': False})
  assert blocked_feed(decoder, [(3, 0, 100), (3, 1, 500), (1, 330, 1), (0, 0, 0)], 1.0) == []
  assert blocked_feed(decoder, [(3, 0, 400), (0, 0, 0)], 1.1) == ['swipe:x+']  # direction confirmed: fires at once
  assert blocked_feed(decoder, [(1, 330, 0), (0, 0, 0)], 1.2) == []  # no second token on release


def test_cancelled_holds_allow_short_presses_but_never_long():
  decoder = Decoder(mapping={'key:115': 'laneLeft', 'key:115@long': 'accelCruise'})
  blocked_feed(decoder, [(1, 115, 1), (0, 0, 0)], 1.0)
  assert blocked_feed(decoder, [(1, 115, 0), (0, 0, 0)], 1.2) == ['key:115']  # short: still a press
  blocked_feed(decoder, [(1, 115, 1), (0, 0, 0)], 2.0)
  assert decoder.flush(3.0) == [] and not decoder.active_longs  # cancelled: no long while held
  assert blocked_feed(decoder, [(1, 115, 0), (0, 0, 0)], 3.0) == []  # a long press released while blocked: nothing


def test_hazard_is_a_remote_action_on_the_blinker_journal(tmp_path):
  # card reads the 'blinker' journal (hazard -> CanfdHazardTest); jetlink blink_source only takes blinkerLeft/Right there
  validate_config({'devices': {'AA:BB:CC:DD:EE:FF': {'name': 'r', 'profile': 'generic', 'enabled': True,
                                                     'mapping': {'key:115': 'hazard'}}}})
  writer = CommandWriter(tmp_path)
  writer.send('AA:BB:CC:DD:EE:FF', 'hazard', 1.0)
  assert [e['action'] for e in writer.events['blinker']] == ['hazard'] and not writer.events['cruise']



@pytest.mark.parametrize('action', ['bvmLeft', 'bvmRight'])
def test_bvm_is_a_remote_action_on_the_blinker_journal(tmp_path, action):
  # card reads it from the 'blinker' journal (-> CC.remote_bvm); a mapping may use it like any other action
  validate_config({'devices': {'AA:BB:CC:DD:EE:FF': {'name': 'r', 'profile': 'generic', 'enabled': True,
                                                     'mapping': {'key:115': action}}}})
  writer = CommandWriter(tmp_path)
  writer.send('AA:BB:CC:DD:EE:FF', action, 1.0)
  assert [e['action'] for e in writer.events['blinker']] == [action] and not writer.events['cruise']


def test_bvm_long_press_still_fires_in_r_and_p():
  # user 12-10: the BVM toggle must work in any gear (seeing the other side while reversing); other long presses stay D-only
  decoder = Decoder(mapping={'key:115': 'laneLeft', 'key:115@long': 'bvmRight', 'key:114@long': 'accelCruise'},
                    gestures={'double': False, 'long': True})
  blocked_feed(decoder, [(1, 115, 1), (0, 0, 0)], 1.0)
  assert decoder.flush(2.0) == ['key:115@long'] and decoder.active_longs == {'key:115@long'}
  assert blocked_feed(decoder, [(1, 115, 0), (0, 0, 0)], 2.1) == []  # released: no extra short press
  blocked_feed(decoder, [(1, 114, 1), (0, 0, 0)], 3.0)
  assert decoder.flush(4.0) == []  # a cruise long press is still blocked
