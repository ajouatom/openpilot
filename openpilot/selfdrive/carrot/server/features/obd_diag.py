"""Carrot Web > Tools > OBD 진단기(시험중): HTTP front of obdd's file queue (obd/obdd.py docstring).

obdd owns the BLE dongle (one central only), so this never opens it: requests go to DIAG_DIR and obdd answers between
its polls. Allowed requests are diag.check()-ed here and again in obdd/Elm. A DTC clear also needs carState P +
standstill here (fresh SubMaster) and in obdd, and backs the ECU's DTC list up to BACKUP_DIR before it is sent.
"""
import asyncio
import datetime
import json
import os
import secrets
import time
from urllib.parse import urlsplit

from aiohttp import web

from openpilot.selfdrive.carrot.obd import diag

from ..services.params import HAS_PARAMS, Params

BACKUP_DIR = '/data/media/0/obd_diag'
LIVE_STALE_S = 5.
TIMEOUT_S = 20.
LOCK = web.AppKey('obd_diag_lock', asyncio.Lock)
META = {
  'ecus': [{'ecu': '%03X' % a, 'name': n, 'desc': d, 'dids': ['%04X' % x for x in diag.DIDS.get(a, ())],
            'clear': a not in diag.NO_CLEAR} for a, (n, d) in diag.ECUS.items()],
  'ident': {'%04X' % k: v for k, v in diag.IDENT_DIDS.items()},
  'quickIdent': ['%04X' % k for k in diag.QUICK_DIDS],
  'mode01Ecu': '%03X' % diag.MODE01_ECU,
}


def read_json(path, default):
  try:
    with open(path, encoding='utf-8') as f:
      return json.load(f)
  except (OSError, ValueError):
    return default


def write_json(path, obj):
  tmp = f'{path}.tmp'
  with open(tmp, 'w', encoding='utf-8') as f:
    json.dump(obj, f, ensure_ascii=False)
  os.replace(tmp, path)


def parse_ecu(value):
  try:
    ecu = int(str(value), 16)
  except (TypeError, ValueError):
    return None
  return ecu if ecu in diag.ECUS else None


def guard(request):
  origin = request.headers.get('Origin')
  if (origin and urlsplit(origin).netloc != request.host) or request.headers.get('Sec-Fetch-Site') == 'cross-site':
    raise web.HTTPForbidden(text='same-origin requests only')


def state():
  enabled = onroad = False
  if HAS_PARAMS:
    params = Params()
    enabled, onroad = params.get_bool('ObdBleDongle'), params.get_bool('IsOnroad')
  live = read_json(os.path.join(diag.DIAG_DIR, 'live.json'), {})
  stamp = live.get('time') if isinstance(live, dict) else None
  running = isinstance(stamp, (int, float)) and 0 <= time.time() - stamp < LIVE_STALE_S  # noqa: TID251 obdd writes wall time
  message = '' if running else ('Joongyu Lab › 기기 › ObdBleDongle을 켜세요' if not enabled else
                                '시동을 켜세요' if not onroad else 'obdd 시작 대기 중')
  return {'enabled': enabled, 'onroad': onroad, 'running': running, 'message': message, 'live': live if running else {}}


def parked_now():
  from openpilot.cereal import messaging
  sm = messaging.SubMaster(['carState'])
  end = time.monotonic() + 1.
  while sm.recv_frame['carState'] == 0 and time.monotonic() < end:
    sm.update(100)
  return sm.recv_frame['carState'] > 0 and sm.valid['carState'] and diag.is_parked(sm['carState'])


async def ask(ecu, req, timeout=TIMEOUT_S):
  """Queue one request for obdd and wait for its result (+ 'decoded' when diag.decode() knows the reply)."""
  diag.check(ecu, req, parked=req == diag.CLEAR)  # the clear's parked check happened in clear()
  s = state()
  if not s['running']:
    raise web.HTTPConflict(text=s['message'])
  rid = '%016x%s' % (time.time_ns(), secrets.token_hex(2))  # sortable: obdd serves the oldest first
  req_path, res_path = (os.path.join(diag.DIAG_DIR, f'{kind}_{rid}.json') for kind in ('req', 'res'))
  write_json(req_path, {'ecu': ecu, 'req': req})
  end = time.monotonic() + timeout
  while (res := read_json(res_path, None)) is None:
    if time.monotonic() > end:
      try:
        os.unlink(req_path)
      except FileNotFoundError:  # obdd already took it: a late result file stays in /dev/shm (tiny)
        pass
      raise web.HTTPGatewayTimeout(text='obdd 응답 시간 초과')
    await asyncio.sleep(0.1)
  os.unlink(res_path)
  if res.get('ok'):
    res['decoded'] = diag.decode(ecu, req, bytes.fromhex(res.get('hex', '')))
  return res


async def live(request):
  ecu = parse_ecu(request.query.get('watch'))
  s = state()
  watch = os.path.join(diag.DIAG_DIR, 'watch.json')
  if s['running'] and ecu in diag.DIDS:
    write_json(watch, {'ecu': ecu})  # heartbeat: obdd drops it after obdd.WATCH_TTL_S without a rewrite
    dids = s['live'].get('dids', {})
    rows = []
    for did in diag.DIDS[ecu]:
      hx, age = dids.get('%03X:%04X' % (ecu, did), (None, None))
      decoded = diag.decode(ecu, '22%04X' % did, bytes.fromhex(hx)) if hx else None
      rows.append({'did': '%04X' % did, 'hex': hx, 'age': age, 'decoded': decoded})
    s['ecuData'] = rows
  else:
    try:
      os.unlink(watch)
    except OSError:
      pass
  s['live'].pop('dids', None)
  s['meta'] = META
  return web.json_response(s)


async def body_of(request):
  guard(request)
  try:
    body = await request.json()
  except Exception:
    raise web.HTTPBadRequest(text='invalid json') from None
  if not isinstance(body, dict):
    raise web.HTTPBadRequest(text='object required')
  return body


async def request_one(request):
  body = await body_of(request)
  ecu, req = parse_ecu(body.get('ecu')), str(body.get('req') or '').upper()
  if req == diag.CLEAR:
    raise web.HTTPBadRequest(text='clear goes through /api/obd/clear')
  try:
    diag.check(ecu, req)
  except ValueError as e:
    raise web.HTTPBadRequest(text=str(e)) from None
  async with request.app[LOCK]:
    return web.json_response(await ask(ecu, req))


async def clear(request):
  body = await body_of(request)
  ecu = parse_ecu(body.get('ecu'))
  async with request.app[LOCK]:
    if not await asyncio.to_thread(parked_now):
      raise web.HTTPConflict(text='P단 정차 상태에서만 지울 수 있습니다')
    try:
      diag.check(ecu, diag.CLEAR, parked=True)
    except ValueError as e:
      raise web.HTTPBadRequest(text=str(e)) from None
    before = await ask(ecu, '1902FF')
    if not before.get('ok'):
      raise web.HTTPConflict(text=f'고장코드를 먼저 읽지 못해 지우지 않았습니다: {before.get("error")}')
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    path = os.path.join(BACKUP_DIR, f'diag_before_clear_{ecu:03X}_{stamp}.json')
    os.makedirs(BACKUP_DIR, exist_ok=True)
    write_json(path, {'ecu': '%03X' % ecu, 'name': diag.ECUS[ecu][0], 'time': stamp, 'raw': before.get('raw'),
                      'dtcs': (before.get('decoded') or {}).get('dtcs', [])})
    res = await ask(ecu, diag.CLEAR)
  return web.json_response({'ok': bool(res.get('ok')), 'response': '54 (지움 완료)' if res.get('ok') else res.get('error'),
                            'raw': res.get('raw'), 'backup': path, 'before': (before.get('decoded') or {}).get('dtcs', [])})


def register(app):
  app[LOCK] = asyncio.Lock()
  app.router.add_get('/api/obd/live', live)
  app.router.add_post('/api/obd/request', request_one)
  app.router.add_post('/api/obd/clear', clear)
