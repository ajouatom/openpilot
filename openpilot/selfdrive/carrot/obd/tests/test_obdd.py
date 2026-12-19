# obdd scheduler / state machine with a fake ELM327 link and a fake clock (no BLE, no D-Bus).
import math
import socket
import threading
from types import SimpleNamespace
import re

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.carrot.obd.elm327 import Elm
from openpilot.selfdrive.carrot.obd.obdd import Obdd, fill
from openpilot.selfdrive.carrot.obd.tests.test_decode import R0924


class Clock:
  def __init__(self):
    self.t = 1000.

  def __call__(self):
    return self.t

  def sleep(self, s):
    self.t += s


class FakeLink:
  """ELM327 stand-in: 0.25 s per command (about the 1.9 queries/s measured with header switches)."""

  def __init__(self, clock, replies=R0924, fail_open=0):
    self.clock, self.replies, self.fail_open = clock, dict(replies), fail_open
    self.sent, self.times, self.header, self.dead = [], [], None, False
    self.opened = self.closed = self.restored = 0

  def open(self, status):
    self.opened += 1
    status('radio')
    self.clock.t += 1.5  # radio service start
    status('searching')
    if self.fail_open:
      self.fail_open -= 1
      raise LookupError('AA:BB:CC:DD:EE:FF not advertising')
    status('connecting')

  def cmd(self, text, wait):
    self.sent.append(text)
    self.times.append(self.clock.t)
    self.clock.t += 0.25
    if self.dead:
      raise ConnectionError('dongle disconnected')
    if text.startswith('ATSH'):
      self.header = int(text[4:], 16)
    if text.startswith('AT'):
      return 'ELM327 v1.5' if text == 'ATZ' else 'OK'
    reply = self.replies.get((self.header, text), 'NO DATA')
    return reply() if callable(reply) else reply

  def close(self):
    self.closed += 1

  def restore(self):
    self.restored += 1


def make(**kw):
  clock, out = Clock(), []
  link = FakeLink(clock, **kw)
  d = Obdd(link, out.append, clock=clock, sleep=clock.sleep)
  return d, link, clock, out


def run_until(d, clock, t):
  while clock.t < t:
    d.step()


def test_schedule_rates_and_read_only_requests():
  d, link, clock, _ = make()
  run_until(d, clock, 1000 + 130)
  reqs = [c for c in link.sent if not c.startswith('AT')]
  times = [t for c, t in zip(link.sent, link.times, strict=True) if c == '220102']
  assert reqs and all(re.fullmatch(r'22[0-9A-F]{4}', c) for c in reqs)  # only UDS 0x22 reaches the car
  n = {r: reqs.count(r) for r in set(reqs)}
  assert n['22E001'] == n['220101'] >= 60                 # every cycle (~1 s)
  assert 12 <= n['22C00B'] == n['220100'] == n['220105'] <= 14  # every 10 s
  assert all(n[r] == 3 for r in ('220102', '220103', '220104', '22010A', '22010B', '22010C'))
  assert all(60 <= b - a < 62 for a, b in zip(times, times[1:]))  # due from the previous request, checked once per cycle
  headers = [c for c in link.sent if c.startswith('ATSH')]
  assert all(a != b for a, b in zip(headers, headers[1:]))  # the ELM header is only rewritten when the ECU changes
  assert link.sent.count('ATZ') == 1 and d.state == 'polling'


def test_publishes_about_once_per_second_and_clears_raw():
  d, _, clock, out = make()
  run_until(d, clock, 1000 + 30)
  assert 27 <= len(out) <= 32
  first_tires = next(s for s in out if s.get('tires'))
  assert first_tires['tires'] == [(34.8, 32), (34.6, 32), (38.6, 29), (38.2, 29)] and first_tires['tiresMonoTime'] > 0
  raws = [r for s in out for r in s['raw']]
  assert len(raws) == len({(r[0], r[1], r[3]) for r in raws})  # each response is logged exactly once
  assert {(0x7A0, 0xC00B), (0x7E3, 0xE001), (0x7E4, 0x0101)} <= {r[:2] for r in raws}
  assert out[-1]['connected'] and out[-1]['soh'] == pytest.approx(97.8)


def test_can_error_after_header_switch_is_retried_once():
  replies = iter(['CAN ERROR', R0924[0x7A0, '22C00B']])
  link = FakeLink(Clock(), replies={(0x7A0, '22C00B'): lambda: next(replies)})
  assert len(Elm(link).read(0x7A0, '22C00B')) == 33
  assert link.sent == ['ATSH7A0', 'ATCRA7A8', '22C00B', '22C00B']


@pytest.mark.parametrize('ecu,req', [(0x7E4, '2E0101'), (0x7E4, '14FFFFFF'), (0x7E4, '1101'), (0x7E4, '22C00B\rATMA'), (0x100, '220101')])
def test_elm_refuses_anything_but_0x22_reads(ecu, req):
  link = FakeLink(Clock())
  with pytest.raises(ValueError):
    Elm(link).read(ecu, req)
  assert link.sent == []


def test_backoff_then_connect_then_link_loss():
  d, link, clock, out = make(fail_open=2)
  d.step()
  assert d.state == 'error:AA:BB:CC:DD:EE:FF not advertising' and d.next_try == pytest.approx(clock.t + 5)
  assert {'radio', 'searching'} <= {s['state'] for s in out}
  run_until(d, clock, d.next_try)
  d.step()
  assert d.next_try == pytest.approx(clock.t + 10)  # backoff grows while nothing answers
  run_until(d, clock, d.next_try)
  d.step()
  assert d.state == 'polling' and link.opened == 3
  d.step()
  link.dead = True
  d.step()
  assert d.state == 'error:dongle disconnected' and d.elm is None and link.closed == 3
  assert d.next_try == pytest.approx(clock.t + 5)  # replies came in, so the backoff starts over


def test_connected_but_silent_ecus_reconnect():
  d, link, clock, out = make(replies={})
  run_until(d, clock, 1000 + 40)
  assert 'error:no ECU reply' in {s['state'] for s in out} and link.closed == 1 and link.opened == 2


def test_stale_values_drop_to_unknown():
  d, link, clock, out = make()
  run_until(d, clock, 1000 + 5)
  assert out[-1]['tires']
  del link.replies[0x7A0, '22C00B']
  run_until(d, clock, 1000 + 60)
  assert 'tires' not in out[-1] and out[-1]['tiresMonoTime'] > 0  # last good read time is kept


def test_param_off_releases_dongle_and_restores():
  d, link, clock, out = make()
  on = [True]
  d.enabled = lambda: on[0]
  run_until(d, clock, 1000 + 3)
  on[0] = False
  d.step()
  assert d.state == 'off' and d.elm is None and link.closed == 1 and link.restored == 1
  d.step()
  assert link.restored == 1  # once


def test_fill_into_capnp_nan_for_unknown():
  d, _, clock, out = make()
  run_until(d, clock, 1000 + 15)  # the first cycle reaches the 60 s DIDs (cells, deterioration) last
  ev = log.Event.new_message()
  fill(ev.init('obdData'), out[-1] | {'raw': [(0x7A0, 0xC00B, b'\x01\x02', 5)]})
  with log.Event.from_bytes(ev.to_bytes()) as e:
    o = e.obdData
  assert o.state == 'polling' and o.connected
  assert [round(t.pressurePsi, 1) for t in o.tires] == [34.8, 34.6, 38.6, 38.2]
  assert [t.temperatureC for t in o.tires] == [32, 32, 29, 29]
  assert o.socBms == pytest.approx(91.5) and o.cellVoltageMaxNo == 178
  assert len(o.moduleDeterioration) == 32 and o.deteriorationMin == pytest.approx(96.8) and o.deteriorationMinCellNo == 84
  assert (o.raw[0].ecu, o.raw[0].did, o.raw[0].data, o.raw[0].monoTime) == (0x7A0, 0xC00B, b'\x01\x02', 5)
  ev = log.Event.new_message()
  fill(ev.init('obdData'), {'state': 'searching', 'connected': False, 'tiresMonoTime': 0, 'raw': []})
  o = ev.obdData
  assert math.isnan(o.socBms) and math.isnan(o.outdoorTemp) and math.isnan(o.requestedChargeCurrent)
  assert len(o.tires) == 0 and len(o.cellVoltages) == 0 and o.cellVoltageMinNo == 0
  assert len(o.moduleDeterioration) == 0 and math.isnan(o.deteriorationMax) and o.deteriorationMaxCellNo == 0


def test_ble_link_turns_bredr_off_once_and_restores_only_that(monkeypatch):
  from types import SimpleNamespace
  from openpilot.selfdrive.carrot.obd import elm327
  settings, calls = ['powered bondable ssp br/edr le secure-conn'], []

  def sudo(*args, timeout=10.):
    calls.append(args)
    out = f'hci0:\tPrimary controller\n\tcurrent settings: {settings[0]}\n' if args[-1] == 'info' else ''
    return SimpleNamespace(returncode=0, stdout=out, stderr='')
  monkeypatch.setattr(elm327, 'sudo', sudo)
  link = elm327.BleLink()
  link._le_only('/org/bluez/hci0')
  assert calls[1:] == [('btmgmt', '--index', '0', 'power', 'off'), ('btmgmt', '--index', '0', 'bredr', 'off'),
                       ('btmgmt', '--index', '0', 'power', 'on')]
  settings[0], calls[:] = 'powered le secure-conn', []
  link._le_only('/org/bluez/hci0')  # reconnect: already LE only, nothing to change
  assert calls == [('btmgmt', '--index', '0', 'info')]
  link.restore()
  assert calls[1:] == [('btmgmt', '--index', '0', 'power', 'off'), ('btmgmt', '--index', '0', 'bredr', 'on'),
                       ('btmgmt', '--index', '0', 'power', 'on')]  # radio was already on: left alone


def test_ble_link_finds_only_the_picked_dongle():
  # The user picks the dongle on the Carrot Web Bluetooth page (ObdBleAddress); names are never matched.
  from openpilot.selfdrive.carrot.obd.elm327 import DEVICE, BleLink
  objs = {
    '/org/bluez/hci0/dev_AA': {DEVICE: {'Address': ('s', 'AA:AA:AA:AA:AA:AA'), 'Name': ('s', 'infocar180'), 'RSSI': ('n', -40)}},
    '/org/bluez/hci0/dev_BB': {DEVICE: {'Address': ('s', 'BB:BB:BB:BB:BB:BB'), 'Alias': ('s', 'OBDII')}},  # cached, not seen in this scan
    '/org/bluez/hci0/dev_CC': {DEVICE: {'Address': ('s', 'CC:CC:CC:CC:CC:CC'), 'Name': ('s', 'vLinker'), 'RSSI': ('n', -70)}},
  }
  link = BleLink(target=lambda: 'bb:bb:bb:bb:bb:bb')
  link.objects = lambda: objs
  link.mac = 'BB:BB:BB:BB:BB:BB'  # what open() reads from target()
  assert link._find() is None and link._find(connected=True) is None  # same-name AA and other CC are ignored
  objs['/org/bluez/hci0/dev_BB'][DEVICE]['RSSI'] = ('n', -60)
  assert link._find() == '/org/bluez/hci0/dev_BB'
  objs['/org/bluez/hci0/dev_BB'][DEVICE]['Connected'] = ('b', True)
  assert link._find(connected=True) == '/org/bluez/hci0/dev_BB'


def test_ble_link_without_a_picked_dongle_leaves_the_radio_alone(monkeypatch):
  from openpilot.selfdrive.carrot.obd import elm327
  calls = []
  monkeypatch.setattr(elm327, 'sudo', lambda *a, **k: calls.append(a))
  states = []
  with pytest.raises(LookupError, match='no dongle selected'):
    elm327.BleLink(target=lambda: '').open(states.append)
  assert calls == [] and states == []


# --- non-EV Hyundai/Kia (owner 12-09: EVs keep the Ioniq 5 PE set; every other car reads Mode 01 from the engine) ---
ICE_REPLIES = {(0x7E0, '010C'): '410C0C80', (0x7E0, '0104'): '410480', (0x7E0, '0105'): '41057B',
               (0x7E0, '010F'): '410F46', (0x7E0, '012F'): '412FFF', (0x7E0, '0142'): '41423A98', (0x7E0, '0146'): '414632'}


def make_ice(profile='ice', **kw):
  clock, out = Clock(), []
  link = FakeLink(clock, replies={**R0924, **ICE_REPLIES}, **kw)
  kind = [profile]
  d = Obdd(link, out.append, clock=clock, sleep=clock.sleep, profile=lambda: kind[0])
  return d, link, clock, out, kind


def test_ice_profile_reads_only_mode01_from_the_engine_plus_tpms_and_fatc():
  d, link, clock, out, _ = make_ice()
  run_until(d, clock, 1000 + 40)
  reqs = {(c) for c in link.sent if not c.startswith('AT')}
  assert reqs == {'22C00B', '220100', '010C', '0104', '0105', '010F', '012F', '0142', '0146'}  # no BMS/MCU reads
  snap = out[-1]
  assert snap['profile'] == 'ice' and snap['state'] == 'polling'
  assert snap['engineRpm'] == 0x0C80 / 4 and snap['coolantTemp'] == 0x7B - 40 and snap['fuelLevel'] == 100
  assert snap['controlModuleVoltage'] == pytest.approx(15.0) and snap['ambientAirTemp'] == 10
  assert snap['tires'] and 'socBms' not in snap
  assert any(r[1] == 0xF40C for o in out for r in o['raw'])  # Mode 01 replies are logged raw as pseudo-DID F4xx
  ev = log.Event.new_message()
  fill(ev.init('obdData'), snap | {'raw': [(0x7E0, 0xF40C, b'\x0c\x80', 5)]})
  o = ev.obdData
  assert o.profile == 'ice' and o.engineRpm == 800 and math.isnan(o.socBms) and o.raw[0].did == 0xF40C


def test_ev_profile_is_unchanged_and_never_sends_mode01():
  d, link, clock, out, _ = make_ice(profile='ev')
  run_until(d, clock, 1000 + 40)
  reqs = [c for c in link.sent if not c.startswith('AT')]
  assert reqs and all(re.fullmatch(r'22[0-9A-F]{4}', c) for c in reqs)
  assert out[-1]['profile'] == 'ev' and 'engineRpm' not in out[-1]


def test_unknown_car_waits_without_touching_the_radio_or_the_backoff():
  d, link, clock, out, kind = make_ice(profile=None)
  run_until(d, clock, 1000 + 8)  # card writes CarParams a few seconds into the drive
  assert d.state == 'waiting' and link.opened == 0 and d.elm is None and d.failures == 0
  assert d.next_try - clock.t <= 1.  # re-checked every second
  kind[0] = 'ice'
  run_until(d, clock, d.next_try)
  d.step()
  assert link.opened == 1 and d.state == 'polling' and d.kind == 'ice'


def test_profile_of_hyundai_ev_only():
  from types import SimpleNamespace as NS
  from opendbc.car.hyundai.values import HyundaiFlags
  from openpilot.selfdrive.carrot.obd.obdd import profile_of
  assert profile_of(NS(brand='hyundai', flags=HyundaiFlags.EV | HyundaiFlags.CANFD_HDA2)) == 'ev'
  assert profile_of(NS(brand='hyundai', flags=HyundaiFlags.HYBRID)) == 'ice'
  assert profile_of(NS(brand='hyundai', flags=0)) == 'ice'
  assert profile_of(NS(brand='toyota', flags=HyundaiFlags.EV)) == 'ice'  # flag bits mean nothing for another brand


@pytest.mark.parametrize('ecu,pid', [(0x7A0, 0x0C), (0x7E4 + 8, 0x0C), (0x7E0, 0x100), (0x7E0, -1)])
def test_elm_mode01_only_to_engine_side_ecus(ecu, pid):
  link = FakeLink(Clock())
  with pytest.raises(ValueError):
    Elm(link).read_pid(ecu, pid)
  assert link.sent == []


def test_elm_mode01_payload_and_no_data():
  link = FakeLink(Clock(), replies=ICE_REPLIES)
  elm = Elm(link)
  assert elm.read_pid(0x7E0, 0x0C) == bytes.fromhex('0C80')
  assert elm.read_pid(0x7E0, 0x11) == b''  # NO DATA


# --- classic (PIN) dongles, user 12-10: paired on the Carrot Web Bluetooth page, SPP over RFCOMM ---
SPP = '00001101-0000-1000-8000-00805f9b34fb'


def classic_link(monkeypatch, props, channel=2):
  from openpilot.selfdrive.carrot.obd import elm327
  calls, made = [], []
  monkeypatch.setattr(elm327, 'sudo', lambda *a, **k: calls.append(a) or SimpleNamespace(returncode=0, stdout='', stderr=''))
  monkeypatch.setattr(elm327, 'spp_channel', lambda mac: channel)
  ours, peer = socket.socketpair()

  class Sock:
    def __init__(self, *args):
      made.append(args)
      self.connected = None
    def settimeout(self, t): pass
    def connect(self, addr): self.connected = addr
    def sendall(self, data): ours.sendall(data)
    def recv(self, n): return ours.recv(n)
    def fileno(self): return ours.fileno()
    def close(self): ours.close()
  monkeypatch.setattr(elm327.socket, 'socket', Sock)
  link = elm327.BleLink(target=lambda: '11:99:17:42:C7:0D')
  link.mac = '11:99:17:42:C7:0D'
  link.objects = lambda: {'/org/bluez/hci0/dev_11': {elm327.DEVICE: {'Address': ('s', '11:99:17:42:C7:0D'), **props}}}
  return link, calls, made, peer


def test_classic_pin_dongle_connects_over_rfcomm_and_talks_elm(monkeypatch):
  link, calls, made, peer = classic_link(monkeypatch, {'Paired': ('b', True), 'UUIDs': ('as', [SPP]), 'Alias': ('s', 'OBDII')})
  link.bredr_index = '0'  # an earlier BLE try switched BR/EDR off: RFCOMM needs it back
  states = []
  assert link._classic(states.append)
  assert link.sock.connected == ('11:99:17:42:C7:0D', 2) and states == ['connecting'] and link.name == 'OBDII'
  assert calls == [('btmgmt', '--index', '0', c, v) for c, v in (('power', 'off'), ('bredr', 'on'), ('power', 'on'))]
  assert link.bredr_index is None
  answer = threading.Thread(target=lambda: (peer.recv(64), peer.sendall(b'OK\r\r>')))
  answer.start()
  assert link.cmd('ATE0', 2.0) == 'OK'
  answer.join()
  link.close()
  assert link.sock is None and link.fd == -1 and link.dev is None
  peer.close()


@pytest.mark.parametrize('props', [
  {},                                                   # seen in a scan only (BLE dongles are never paired)
  {'Paired': ('b', False), 'UUIDs': ('as', [SPP])},     # classic but not paired yet: pair with its PIN first
])
def test_unpaired_dongles_stay_on_ble(monkeypatch, props):
  link, calls, made, peer = classic_link(monkeypatch, props)
  link.bredr_index = '0'
  assert not link._classic(lambda s: None)
  assert made == [] and calls == [] and link.bredr_index == '0' and link.sock is None
  peer.close()


def test_paired_dongle_without_spp_yet_never_takes_the_ble_path(monkeypatch):
  # review 12-10: BlueZ shows Paired before SDP fills UUIDs; the BLE path would power-cycle and RemoveDevice the bond
  link, calls, made, peer = classic_link(monkeypatch, {'Paired': ('b', True), 'UUIDs': ('as', [])})
  link.bredr_index = '0'
  with pytest.raises(LookupError, match='no serial port service'):
    link._classic(lambda s: None)
  assert made == [] and calls == [] and link.sock is None
  peer.close()


def test_no_pick_hands_back_bredr_an_earlier_ble_pick_switched_off(monkeypatch):
  # Delete the BLE dongle, then pair a PIN dongle on the same drive: scan and pairing need BR/EDR again
  from openpilot.selfdrive.carrot.obd import elm327
  calls = []
  monkeypatch.setattr(elm327, 'sudo', lambda *a, **k: calls.append(a))
  link = elm327.BleLink(target=lambda: '')
  link.bredr_index = '0'
  with pytest.raises(LookupError, match='no dongle selected'):
    link.open(lambda s: None)
  assert calls == [('btmgmt', '--index', '0', c, v) for c, v in (('power', 'off'), ('bredr', 'on'), ('power', 'on'))]
  assert link.bredr_index is None
