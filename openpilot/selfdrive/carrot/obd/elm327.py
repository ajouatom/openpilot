"""BLE ELM327 link (BlueZ over D-Bus, blocking jeepney) and the ELM327 text protocol, read-only.

Proven on the car 12-08 with an infocar180 (scratch ble_tpms.py / ble_cpu.py): LE GATT service FFF0, write FFF2 as
write-without-response ('command'), replies on notify FFF1 through an AcquireNotify socket (MTU 23).
Classic (PIN) dongles (user 12-10): a dongle paired on the Carrot Web Bluetooth page with its PIN that offers SPP gets
an RFCOMM socket instead (BleLink._classic); same cmd()/close(), so Elm and obdd do not change. Not tried on a car yet.
Request invariant: Elm sends AT commands (to the dongle itself), UDS 0x22 ReadDataByIdentifier from read(), OBD Mode 01
reads from read_pid() (engine ECU, non-EV Hyundai/Kia), and from
request() only what diag.check() allows (0x22/0x19/Mode 01 reads, 0x14 FF FF FF while parked); anything else raises
before it reaches the car.
"""
from contextlib import suppress
import os
import re
import select
import socket
import subprocess
import time

from jeepney import DBusAddress, new_method_call
from jeepney.io.blocking import open_dbus_connection
from jeepney.wrappers import DBusErrorResponse, unwrap_msg

from openpilot.selfdrive.carrot.obd.diag import CLEAR, check, parse

WRITE_UUID = '0000fff2-0000-1000-8000-00805f9b34fb'
NOTIFY_UUID = '0000fff1-0000-1000-8000-00805f9b34fb'
INIT = ('ATZ', 'ATE0', 'ATL0', 'ATS0', 'ATH0', 'ATSP6', 'ATCAF1')  # echo/linefeed/spaces/headers off, ISO 15765-4 11 bit 500k
READ_REQUEST = re.compile(r'22[0-9A-F]{4}')
DEVICE, ADAPTER, GATT = 'org.bluez.Device1', 'org.bluez.Adapter1', 'org.bluez.GattCharacteristic1'
ENABLED = '/data/bluetooth/ENABLED'
# Same switch as the Carrot Web Bluetooth page (server/features/bluetooth.py, operation 'radio').
RADIO_ON = (('mkdir', '-p', '/data/bluetooth'), ('touch', ENABLED), ('systemctl', 'start', 'carrot-bluetooth-radio'))
RADIO_OFF = (('rm', '-f', ENABLED), ('systemctl', 'stop', 'carrot-bluetooth-radio'), ('systemctl', 'stop', 'bluetooth'))
DISCOVER_S = 15.
SPP_UUID = '00001101-0000-1000-8000-00805f9b34fb'  # Serial Port Profile: classic ELM327 clones


def payload(resp, req):
  """ELM327 reply text -> bytes after the 62 xx xx echo, b'' when absent. Owner's ioniq5_logger.py payload().

  Multi-frame replies look like '024 0:62C00BFFFFFF 1:F8CA41010000C9 ...': a 3-hex-digit total length, then
  'n:' frame indices that are stripped; the total (which counts the 3 echo bytes) trims the AA padding.
  """
  echo, s = '62' + req[2:], resp.strip()
  m = re.match(r'^([0-9A-Fa-f]{3})\s', s)
  total = int(m.group(1), 16) if m else None
  body = re.sub(r'(^|\s)[0-9A-F]+:', '', s[(m.end() if m else 0):], flags=re.I)
  hx = ''.join(re.findall(r'[0-9A-Fa-f]{2}', body.replace(' ', ''))).upper()
  i = hx.find(echo.upper())
  if i < 0:
    return b''
  hx = hx[i + len(echo):]
  b = bytes.fromhex(hx[:len(hx) - len(hx) % 2])
  return b[:total - 3] if total else b


class Elm:
  """ELM327 protocol on any link with cmd(text, wait_s) -> reply text."""

  def __init__(self, link):
    self.link, self.header = link, None

  def init(self):
    for c in INIT:
      reply = self.link.cmd(c, 3.0)
    if 'OK' not in reply:
      raise ConnectionError(f'ELM327 init: {reply!r}')
    self.header = None

  def read(self, ecu, req, wait=2.0):
    if not READ_REQUEST.fullmatch(req) or not 0x700 <= ecu <= 0x7F7:
      raise ValueError(f'not a 0x22 read: {ecu:#x} {req!r}')
    return payload(self._send(ecu, req, wait, retry=True), req)

  def read_pid(self, ecu, pid, wait=2.0):
    """SAE J1979 Mode 01 (current data) from an engine-side ECU (7E0..7E7) -> bytes after '41 pid', b'' when absent."""
    if not 0x7E0 <= ecu <= 0x7E7 or not 0 <= pid <= 0xFF:
      raise ValueError(f'not a Mode 01 read: {ecu:#x} {pid!r}')
    req = '01%02X' % pid
    ok, data = parse(self._send(ecu, req, wait, retry=True), req)
    return data if ok else b''

  def request(self, ecu, req, wait=2.5, parked=False):
    """Carrot Web diagnostic request -> raw reply text (diag.parse() reads it). A clear is never re-sent."""
    check(ecu, req, parked)
    return self._send(ecu, req, wait, retry=req != CLEAR)

  def _send(self, ecu, req, wait, retry):
    if ecu != self.header:
      self.link.cmd('ATSH%03X' % ecu, 0.8)
      self.link.cmd('ATCRA%03X' % (ecu + 8), 0.8)  # replies come from ecu + 8
      self.header = ecu
    reply = self.link.cmd(req, wait)
    if retry and 'CANERROR' in reply.replace(' ', '').upper():  # seen on the first query after a header switch: retry once
      reply = self.link.cmd(req, wait)
    return reply


def sudo(*args, timeout=10.):
  return subprocess.run(('sudo', '-n') + args, capture_output=True, text=True, timeout=timeout, check=False)


def spp_channel(mac):
  """RFCOMM channel of the dongle's SPP record (sdptool, on the device since AGNOS); 1 when the lookup says nothing,
  the channel ELM327 clones use."""
  with suppress(Exception):
    out = subprocess.run(('sdptool', 'search', '--bdaddr', mac, 'SP'), capture_output=True, text=True, timeout=10.,
                         check=False).stdout
    if m := re.search(r'Channel:\s*(\d+)', out):
      return int(m.group(1))
  return 1


def _address(props):
  return str(props.get('Address', ('s', ''))[1]).upper()


class BleLink:
  """One process-long link object: open()/close() per connection, restore() once when the feature stops."""

  def __init__(self, target=lambda: ''):
    # The dongle is the one the user picked on the Carrot Web Bluetooth page (ObdBleAddress), by MAC, never by name:
    # ELM327 clones advertise many names. Re-read on every open() so a new pick applies on the next retry.
    self.target, self.mac = target, ''
    self.conn = self.dev = self.write = None
    self.name = ''
    self.fd = -1
    self.sock = None  # RFCOMM socket of a classic dongle; None on BLE
    self.radio_changed = False
    self.bredr_index = None  # set while BR/EDR is off because of us

  def call(self, path, iface, method, sig=None, body=(), timeout=10.):
    msg = new_method_call(DBusAddress(path, bus_name='org.bluez', interface=iface), method, sig, body)
    return unwrap_msg(self.conn.send_and_get_reply(msg, timeout=timeout))

  def prop(self, path, iface, name):
    return self.call(path, 'org.freedesktop.DBus.Properties', 'Get', 'ss', (iface, name))[0][1]

  def objects(self):
    return self.call('/', 'org.freedesktop.DBus.ObjectManager', 'GetManagedObjects')[0]

  def open(self, status):
    """Radio on, LE-only adapter, find the picked dongle, connect, acquire notify. status(state) lets obdd publish."""
    self.mac = str(self.target() or '').strip().upper()
    if not self.mac:  # nothing picked yet: leave the radio alone, but hand back BR/EDR an earlier BLE pick switched off
      self._bredr_back()  # (Delete, then pair a PIN dongle on the same drive: its scan and pairing need BR/EDR)
      raise LookupError('no dongle selected')
    status('radio')
    self.radio_changed |= sudo('test', '-f', ENABLED).returncode != 0
    for c in RADIO_ON:  # idempotent; also restarts the radio service if it died
      r = sudo(*c, timeout=20.)
      if r.returncode:
        raise OSError(f'radio: {r.stderr.strip()[:60]}')
    self.conn = open_dbus_connection(bus='SYSTEM', enable_fds=True)
    adapter = self._adapter()
    if self._classic(status):
      return
    self._le_only(adapter)
    self.dev = self._find(connected=True) or self._discover(adapter, status)
    with suppress(Exception):
      self.name = str(self.prop(self.dev, DEVICE, 'Alias'))
    status('connecting')
    if not self.prop(self.dev, DEVICE, 'Connected'):
      self.call(self.dev, DEVICE, 'Connect', timeout=20.)
    end = time.monotonic() + 10.
    while not self.prop(self.dev, DEVICE, 'ServicesResolved'):
      if time.monotonic() > end:
        raise TimeoutError('GATT services not resolved')
      time.sleep(0.1)
    chars = {v[GATT]['UUID'][1]: p for p, v in self.objects().items() if p.startswith(self.dev + '/') and GATT in v}
    if WRITE_UUID not in chars or NOTIFY_UUID not in chars:
      raise LookupError('not an FFF0 ELM327')
    self.write = chars[WRITE_UUID]
    fd, _mtu = self.call(chars[NOTIFY_UUID], GATT, 'AcquireNotify', 'a{sv}', ({},))
    self.fd = fd.to_raw_fd()

  def _adapter(self):
    end = time.monotonic() + 10.  # the radio service attaches the controller a moment after it starts
    while True:
      adapters = sorted(p for p, v in self.objects().items() if ADAPTER in v)
      if adapters:
        return adapters[0]
      if time.monotonic() > end:
        raise LookupError('no Bluetooth adapter')
      time.sleep(0.5)

  def _classic(self, status):
    """A classic (PIN) dongle: paired on the Carrot Web Bluetooth page and offering SPP -> RFCOMM socket, True.

    Why paired + SPP and nothing looser: the BLE dongle proven 12-08 is dual mode and its BR/EDR bearer failed
    (br-connection-profile-unavailable), so any other dongle stays on the LE path. A BLE GATT dongle is never paired
    (no pairing needed) and _discover forgets its cached entry, so it cannot land here by accident.
    """
    props = next((i[DEVICE] for i in self.objects().values() if DEVICE in i and _address(i[DEVICE]) == self.mac), {})
    if not props.get('Paired', ('b', False))[1]:
      return False
    if SPP_UUID not in props.get('UUIDs', ('as', []))[1]:
      # BlueZ shows Paired before its SDP browse fills UUIDs (review 12-10). Never fall to the BLE path here: _le_only
      # would power-cycle the radio and _discover would RemoveDevice the bond just made. The next retry looks again.
      raise LookupError(f'{self.mac} paired, no serial port service (SPP) yet')
    self._bredr_back()  # an earlier BLE try may have switched BR/EDR off; RFCOMM needs it
    self.name = str(props.get('Alias', ('s', ''))[1])
    status('connecting')
    sock = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
    try:
      sock.settimeout(15.)
      sock.connect((self.mac, spp_channel(self.mac)))
      sock.settimeout(None)  # cmd() waits with select()
    except OSError:
      sock.close()
      raise
    self.sock, self.fd = sock, sock.fileno()
    return True

  def _bredr_back(self):
    if self.bredr_index is not None:
      for c in (('power', 'off'), ('bredr', 'on'), ('power', 'on')):
        sudo('btmgmt', '--index', self.bredr_index, *c, timeout=3.)
      self.bredr_index = None

  def _le_only(self, adapter):
    # The dongle is dual mode and BlueZ 5.72 tried BR/EDR first, failing with br-connection-profile-unavailable (car,
    # 12-08). With BR/EDR off the controller can only connect over LE. Classic (BR/EDR) devices cannot connect while it is
    # off, so restore() turns it back on when the feature stops. power off/on is needed to change it and drops other links.
    index = adapter.rsplit('hci', 1)[-1]
    settings = next((line.split(':', 1)[1].split() for line in sudo('btmgmt', '--index', index, 'info').stdout.splitlines()
                     if 'current settings' in line), [])
    if 'br/edr' in settings:
      sudo('btmgmt', '--index', index, 'power', 'off')
      sudo('btmgmt', '--index', index, 'bredr', 'off')
      self.bredr_index = index
    if 'br/edr' in settings or 'powered' not in settings:
      sudo('btmgmt', '--index', index, 'power', 'on')

  def _find(self, connected=False):
    for path, ifaces in self.objects().items():
      props = ifaces.get(DEVICE)
      if props and _address(props) == self.mac and (not connected or props.get('Connected', ('b', False))[1]):
        # A discovered (not cached) entry carries RSSI; a connected one is ours from a previous run.
        if connected or 'RSSI' in props:
          return path
    return None

  def _discover(self, adapter, status):
    status('searching')
    for path, ifaces in self.objects().items():  # a cached entry keeps the BR/EDR bearer that failed: forget it first
      if DEVICE in ifaces and _address(ifaces[DEVICE]) == self.mac and not ifaces[DEVICE].get('Paired', ('b', False))[1]:
        with suppress(DBusErrorResponse):
          self.call(adapter, ADAPTER, 'RemoveDevice', 'o', (path,))
    self.call(adapter, ADAPTER, 'SetDiscoveryFilter', 'a{sv}', ({'Transport': ('s', 'le')},))
    self.call(adapter, ADAPTER, 'StartDiscovery')
    try:
      end = time.monotonic() + DISCOVER_S
      while time.monotonic() < end:
        if found := self._find():
          return found
        status('searching')
        time.sleep(0.25)
    finally:
      with suppress(Exception):
        self.call(adapter, ADAPTER, 'StopDiscovery')
    raise LookupError(f'{self.mac} not advertising (BLE). PIN dongle: OBD off, pair it with its PIN, OBD on')

  def cmd(self, text, wait):
    while select.select([self.fd], [], [], 0)[0]:  # drop a late reply to an earlier command
      if not self._read():
        raise ConnectionError('dongle disconnected')
    if self.sock is not None:
      self.sock.sendall((text + '\r').encode())
    else:
      self.call(self.write, GATT, 'WriteValue', 'aya{sv}', ((text + '\r').encode(), {'type': ('s', 'command')}), timeout=3.)
    buf, end = b'', time.monotonic() + wait
    while b'>' not in buf:  # '>' is the ELM327 prompt: reply complete
      left = end - time.monotonic()
      if left <= 0 or not select.select([self.fd], [], [], left)[0]:
        break
      data = self._read()
      if not data:
        raise ConnectionError('dongle disconnected')
      buf += data
    return buf.decode(errors='replace').replace('\r', ' ').replace('>', '').strip()

  def _read(self):
    return self.sock.recv(1024) if self.sock is not None else os.read(self.fd, 1024)

  def close(self):
    """Release the dongle (one BLE central at a time) so the phone app can use it. Safe after a partial open."""
    if self.sock is not None:  # the socket owns its fd: closing both would close a reused fd number
      with suppress(OSError):
        self.sock.close()
      self.sock, self.fd = None, -1
    if self.fd >= 0:
      with suppress(OSError):
        os.close(self.fd)
      self.fd = -1
    dev, self.dev, self.write = self.dev, None, None
    if self.conn is not None:
      with suppress(Exception):
        self.conn.close()
      self.conn = None
    if dev:
      # Fresh bus connection: manager's SIGINT may have interrupted self.conn in the middle of a message.
      with suppress(Exception), open_dbus_connection(bus='SYSTEM') as conn:
        conn.send_and_get_reply(new_method_call(DBusAddress(dev, bus_name='org.bluez', interface=DEVICE), 'Disconnect'), timeout=3.)

  def restore(self):
    """Undo only the global changes this process made: BR/EDR off, and the radio if it was off before."""
    self._bredr_back()
    if self.radio_changed:
      for c in RADIO_OFF:
        sudo(*c, timeout=5.)
      self.radio_changed = False
