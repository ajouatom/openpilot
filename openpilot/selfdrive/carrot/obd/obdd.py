"""obdd: BLE ELM327 OBD dongle -> cereal obdData (~1 Hz, logged). Runs onroad while ObdBleDongle is on (process_config).

Display and logging only: no control path subscribes to obdData. It is a separate process, every link error is caught
and retried with backoff, so a missing or busy dongle only shows up as obdData.state.
The dongle takes one BLE central at a time: it is released (Disconnect, notify fd closed) whenever this process stops
(offroad, param off: manager SIGINT -> KeyboardInterrupt -> finally) so the phone app can connect again.
Measured 12-08 with this request mix: 1.9 queries/s, 105/113 ok; CPU 1.4 % (poller) + 2.6 % bluetoothd + 1.1 % dbus.

Carrot Web OBD tool (server/features/obd_diag.py) talks to us through files in DIAG_DIR, served between polls:
req_<id>.json -> res_<id>.json (one diag.check()-ed request each), watch.json (ECU whose DIDs the open tab wants,
dropped after WATCH_TTL_S without a rewrite), live.json (snapshot + raw DIDs + link stats, ~1 Hz).
"""
from contextlib import suppress
import json
import math
import os
import time

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.carrot.obd.decode import CELL_DIDS, DET_DIDS, ENGINE_ECU, NAN, PID_BASE, TIRES, decode_all, tires
from openpilot.selfdrive.carrot.obd.diag import CLEAR, DIAG_DIR, DIDS, is_parked, parse
from openpilot.selfdrive.carrot.obd.elm327 import Elm

# (period s, ecu, did); 0 = every cycle (~1 s). Order keeps same-ECU requests together (an ELM header switch costs two
# commands) and puts TPMS first so the tire display fills within the first cycle.
SCHEDULE = (  # Hyundai/Kia EV: the owner's Ioniq 5 PE set, used as is for every EV (owner 12-09)
  (10, 0x7A0, 0xC00B),  # TPMS pressure/temperature
  (10, 0x7B3, 0x0100),  # FATC indoor/outdoor temperature
  (0, 0x7E3, 0xE001),   # MCU: DC link, torque, temperature
  (0, 0x7E4, 0x0101),   # BMS: SOC, pack V/A, temperatures, cell extremes, rpm
  (10, 0x7E4, 0x0105),  # BMS: SOH, display SOC, power limits, remaining energy
  *((60, 0x7E4, did) for did in CELL_DIDS),  # 192 cell voltages
  *((60, 0x7E4, did) for did in DET_DIDS),   # 32 module deterioration values (slow-changing)
)
# Every other Hyundai/Kia (ICE, HEV, PHEV): no BMS/MCU set, so SAE J1979 Mode 01 from the engine ECU (decode.PIDS,
# pseudo-DID PID_BASE | pid) plus the same TPMS/FATC reads. About 2 PIDs per cycle at the dongle's ~1.9 queries/s.
SCHEDULE_ICE = (
  (10, 0x7A0, 0xC00B),
  (10, 0x7B3, 0x0100),
  (0, ENGINE_ECU, PID_BASE | 0x0C),   # rpm
  (5, ENGINE_ECU, PID_BASE | 0x04),   # load
  (5, ENGINE_ECU, PID_BASE | 0x05),   # coolant
  (10, ENGINE_ECU, PID_BASE | 0x0F),  # intake air
  (10, ENGINE_ECU, PID_BASE | 0x2F),  # fuel level
  (10, ENGINE_ECU, PID_BASE | 0x42),  # control module voltage
  (10, ENGINE_ECU, PID_BASE | 0x46),  # ambient air
)
EV, ICE = 'ev', 'ice'
SCHEDULES = {EV: SCHEDULE, ICE: SCHEDULE_ICE}
# Keys never collide across profiles (shared TPMS/FATC keys have the same period), so one staleness table serves both.
PERIOD = {(ecu, did): period for schedule in SCHEDULES.values() for period, ecu, did in schedule}
CYCLE_S = 1.0
PUBLISH_S = 1.0
NO_REPLY_S = 30.  # connected but nothing decodable for this long -> reconnect
BACKOFF_S = (5, 10, 20, 40, 60)
WATCH_TTL_S = 30.
EXTRA_PER_CYCLE = 2  # watched-tab DIDs read per cycle, oldest first (the dongle does ~1.9 queries/s)


def json_safe(v):
  if isinstance(v, float):
    return None if math.isnan(v) else v
  if isinstance(v, (list, tuple)):
    return [json_safe(x) for x in v]
  if isinstance(v, dict):
    return {k: json_safe(x) for k, x in v.items()}
  return v


def stale_after(period):
  return 3 * max(period, 1) + 10  # a value missing three of its own periods is dropped (NaN), not shown stale


class Obdd:
  def __init__(self, link, send, enabled=lambda: True, clock=time.monotonic, sleep=time.sleep, qdir=None, parked=lambda: False,
               profile=lambda: EV):
    self.link, self.send, self.enabled, self.clock, self.sleep = link, send, enabled, clock, sleep
    self.profile = profile  # () -> EV | ICE | None (car not identified yet); read at every connect
    self.kind, self.schedule = '', SCHEDULE
    self.qdir, self.parked = qdir, parked
    self.extra_t = {}  # (ecu, did) -> last request mono, watched-tab DIDs
    self.nq, self.q_mark, self.qps, self.last_error = 0, (0, clock()), 0., ''
    self.elm = None
    self.state = 'off'
    self.latest = {}  # (ecu, did) -> (payload, mono s)
    self.raw = []     # (ecu, did, payload, mono ns) since the last message
    self.due = {}
    self.tires_mono = 0
    self.failures = 0
    self.next_try = self.last_ok = 0.
    self.next_pub = -math.inf

  def set_state(self, state):
    self.state = state
    self.publish()

  def snapshot(self, now):
    fresh = {k: p for k, (p, t) in self.latest.items() if now - t <= stale_after(PERIOD.get(k, 0))}
    return {**decode_all(fresh), 'state': self.state, 'connected': self.elm is not None, 'profile': self.kind,
            'tiresMonoTime': self.tires_mono, 'raw': self.raw}

  def publish(self, force=False):
    now = self.clock()
    if force or now >= self.next_pub:
      # Keep a 1 s phase although we can only publish between ELM commands; after a long block wait half a period.
      self.next_pub = max(self.next_pub + PUBLISH_S, now + PUBLISH_S / 2)
      snap, self.raw = self.snapshot(now), []
      try:
        self.send(snap)
      except Exception:
        cloudlog.exception('obdd: publish failed')
      if self.qdir:
        try:
          self.write('live.json', self.live(snap, now))
        except Exception:
          cloudlog.exception('obdd: live.json failed')

  def live(self, snap, now):
    n0, t0 = self.q_mark
    if now - t0 >= 5:
      self.qps, self.q_mark = (self.nq - n0) / (now - t0), (self.nq, now)
    dev = getattr(self.link, 'dev', None) or ''
    out = {k: v for k, v in snap.items() if k != 'raw'}
    out.update(time=time.time(), qps=round(self.qps, 2), lastError=self.last_error,  # noqa: TID251 freshness across processes
               dongle=getattr(self.link, 'name', ''), mac=dev.rsplit('dev_', 1)[-1].replace('_', ':') if dev else '',
               dids={'%03X:%04X' % k: [p.hex().upper(), round(now - t, 1)] for k, (p, t) in self.latest.items()})
    return json_safe(out)

  def write(self, name, obj):
    tmp = os.path.join(self.qdir, f'.{name}.tmp')
    with open(tmp, 'w', encoding='utf-8') as f:
      json.dump(obj, f, allow_nan=False)
    os.replace(tmp, os.path.join(self.qdir, name))

  def watched(self):
    """ECU-data tab heartbeat -> that ECU's known DIDs; nothing once the tab stops rewriting watch.json."""
    path = os.path.join(self.qdir, 'watch.json') if self.qdir else ''
    try:
      if time.time() - os.path.getmtime(path) > WATCH_TTL_S:  # noqa: TID251 file mtime is wall clock
        return []
      with open(path, encoding='utf-8') as f:
        ecu = json.load(f).get('ecu')
    except (OSError, ValueError, AttributeError):
      return []
    return [(ecu, did) for did in DIDS.get(ecu, ())]

  def serve(self):
    """Answer one Carrot Web request. Validation errors become a result; link errors also propagate to fail()."""
    try:
      name = min((n for n in os.listdir(self.qdir) if n.startswith('req_') and n.endswith('.json')), default=None)
    except (OSError, TypeError):
      return
    if name is None:
      return
    path, res = os.path.join(self.qdir, name), {'id': name[4:-5], 'ok': False}
    try:
      with open(path, encoding='utf-8') as f:
        req = json.load(f)
      os.unlink(path)
      if self.elm is None:
        raise ConnectionError(f'동글 연결 안 됨 ({self.state})')
      ecu, cmd = req.get('ecu'), req.get('req')
      raw = self.elm.request(ecu, cmd, parked=cmd == CLEAR and self.parked())
      self.nq += 1
      ok, data = parse(raw, cmd)
      if not ok and data.startswith('거부 78') and cmd != CLEAR:  # response pending: ask a read again, never a clear
        raw = self.elm.request(ecu, cmd, 5.0)
        self.nq += 1
        ok, data = parse(raw, cmd)
      res.update(ok=ok, raw=raw, **({'hex': data.hex().upper()} if ok else {'error': data}))
    except (ValueError, AttributeError) as e:
      res['error'] = str(e)
    except Exception as e:
      res['error'] = str(e) or type(e).__name__
      if not isinstance(e, ConnectionError) or self.elm is not None:
        raise
    finally:
      with suppress(OSError):
        os.unlink(path)
      try:
        self.write(f'res_{res["id"]}.json', res)
      except Exception:
        cloudlog.exception('obdd: result write failed')

  def release(self):
    self.elm = None
    try:
      self.link.close()
    except Exception:
      cloudlog.exception('obdd: release failed')

  def fail(self, e):
    self.release()
    self.next_try = self.clock() + BACKOFF_S[min(self.failures, len(BACKOFF_S) - 1)]
    self.failures += 1
    self.state = 'error:' + (str(e) or type(e).__name__)[:80]
    self.last_error = self.state[6:]
    cloudlog.warning(f'obdd: {self.state}')
    self.publish(force=True)

  def step(self):
    if not self.enabled():  # manager stops us too; this also covers a manual run
      if self.state != 'off':
        self.shutdown()
        self.state = 'off'
      self.publish()
      self.sleep(1.)
      return
    now = self.clock()
    if self.elm is None:
      if now < self.next_try:
        self.serve()  # answer web requests with "not connected" instead of letting them time out
        self.publish()
        self.sleep(min(1., self.next_try - now))
        return
      kind = self.profile()
      if kind not in SCHEDULES:  # CarParams not written yet (card writes it as the drive starts): re-check in 1 s,
        self.next_try = now + 1.  # radio untouched and the BLE backoff not spent (failures counts link errors only)
        if self.state != 'waiting':
          self.set_state('waiting')
        return
      try:
        self.link.open(self.set_state)
        elm = Elm(self.link)
        elm.init()
      except Exception as e:
        self.fail(e)
        return
      self.kind, self.schedule = kind, SCHEDULES[kind]
      self.elm, self.last_ok, self.due = elm, self.clock(), {}  # failures reset on the first reply, not on connect
      self.set_state('polling')
      return
    try:
      self.poll()
    except Exception as e:
      self.fail(e)

  def poll(self):
    start = self.clock()
    for period, ecu, did in self.schedule:
      if self.clock() < self.due.get((ecu, did), 0.):
        continue
      self.due[ecu, did] = self.clock() + period
      self.read(ecu, did)
      self.serve()
    for key in sorted(self.watched(), key=lambda k: self.extra_t.get(k, 0.))[:EXTRA_PER_CYCLE]:
      self.extra_t[key] = self.clock()
      self.read(*key)
    self.serve()
    if self.clock() - self.last_ok > NO_REPLY_S:
      raise TimeoutError('no ECU reply')
    if (rest := CYCLE_S - (self.clock() - start)) > 0:
      self.sleep(rest)

  def read(self, ecu, did):
    pid = did - PID_BASE
    data = self.elm.read_pid(ecu, pid) if ecu == ENGINE_ECU and 0 <= pid <= 0xFF else self.elm.read(ecu, '22%04X' % did)
    self.nq += 1
    now = self.clock()
    if data:
      self.latest[ecu, did] = data, now
      self.raw.append((ecu, did, data, int(now * 1e9)))
      self.last_ok, self.failures = now, 0
      if (ecu, did) == TIRES and tires(data):
        self.tires_mono = int(now * 1e9)
    self.publish()

  def shutdown(self):
    self.release()
    try:
      self.link.restore()
    except Exception:
      cloudlog.exception('obdd: restore failed')


def profile_of(cp):
  """CarParams -> EV (the Ioniq 5 PE set) when the Hyundai EV flag is set (also HYUNDAI_NEXO, which carries it), else ICE
  (Mode 01): HEV, PHEV, NEXO_1ST_GEN (FCEV flag only) and other brands."""
  from opendbc.car.hyundai.values import HyundaiFlags
  return EV if cp.brand == 'hyundai' and cp.flags & HyundaiFlags.EV else ICE


def fill(o, snap):
  """Snapshot -> ObdData builder. Every Float32 field missing from the snapshot is NaN (unknown), never 0."""
  t = snap.get('tires', [])
  for dst, (psi, temp) in zip(o.init('tires', len(t)), t, strict=True):
    dst.pressurePsi, dst.temperatureC = psi, temp
  for name, field in o.schema.fields.items():  # schema-driven so a new Float32 field cannot default to 0
    if field.proto.slot.type.which() == 'float32':
      setattr(o, name, float(snap.get(name, NAN)))
  o.state, o.connected, o.tiresMonoTime = snap['state'], snap['connected'], snap['tiresMonoTime']
  o.profile = snap.get('profile', '')
  o.cellVoltageMaxNo, o.cellVoltageMinNo = snap.get('cellVoltageMaxNo', 0), snap.get('cellVoltageMinNo', 0)
  o.moduleTemps, o.cellVoltages = snap.get('moduleTemps', []), snap.get('cellVoltages', [])
  o.moduleDeterioration = snap.get('moduleDeterioration', [])
  o.deteriorationMaxCellNo, o.deteriorationMinCellNo = snap.get('deteriorationMaxCellNo', 0), snap.get('deteriorationMinCellNo', 0)
  for dst, (ecu, did, data, mono) in zip(o.init('raw', len(snap['raw'])), snap['raw'], strict=True):
    dst.ecu, dst.did, dst.data, dst.monoTime = ecu, did, bytes(data), mono


def main():
  from openpilot.cereal import car, messaging
  from openpilot.common.params import Params
  from openpilot.selfdrive.carrot.obd.elm327 import BleLink

  params, pm, sm = Params(), messaging.PubMaster(['obdData']), messaging.SubMaster(['carState'])

  def send(snap):
    msg = messaging.new_message('obdData')
    fill(msg.obdData, snap)
    pm.send('obdData', msg)

  def parked():
    sm.update(0)
    return sm.alive['carState'] and sm.valid['carState'] and is_parked(sm['carState'])

  os.makedirs(DIAG_DIR, exist_ok=True)
  def dongle():
    v = params.get('ObdBleAddress')  # picked on the Carrot Web Bluetooth page
    return v.decode() if isinstance(v, bytes) else (v or '')

  def profile():
    raw = params.get('CarParams')  # written by card at the start of the drive
    return profile_of(messaging.log_from_bytes(raw, car.CarParams)) if raw else None

  d = Obdd(BleLink(target=dongle), send, enabled=lambda: params.get_bool('ObdBleDongle'), qdir=DIAG_DIR, parked=parked,
           profile=profile)
  try:
    while True:
      try:
        d.step()
      except Exception:  # last resort: never let a bug end the loop with the dongle held
        cloudlog.exception('obdd: step failed')
        d.fail(RuntimeError('internal'))
        d.sleep(1.)
  finally:
    d.shutdown()


if __name__ == '__main__':
  main()
