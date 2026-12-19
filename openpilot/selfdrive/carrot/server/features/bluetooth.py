"""Stationary-only Bluetooth setup. HTTP can configure mappings, never fire them."""
import asyncio
import time
from urllib.parse import urlsplit

from aiohttp import web

from openpilot.selfdrive.carrot.bluetooth.b1_monitor import ENROLLMENT, SETUP, Monitor, compatible
from openpilot.selfdrive.carrot.bluetooth.bluez import Bluez, radio_enabled
from openpilot.selfdrive.carrot.bluetooth.model import CONFIG_PATH, RUNTIME, ACTIONS, DEFAULT_MAPPING, address, atomic_json, config, read_json, validate_config

CLIENT = web.AppKey('bluetooth', Bluez)
B1 = web.AppKey('b1_monitor', Monitor)
LOCK = web.AppKey('bluetooth_lock', asyncio.Lock)
OBD_PARAM = 'ObdBleAddress'  # read by obdd (obd/elm327.py BleLink): it connects only to this MAC


def obd_dongle():
  from openpilot.common.params import Params
  value = Params().get(OBD_PARAM)
  value = value.decode() if isinstance(value, bytes) else (value or '')
  return value.strip().upper()


def runtime():
  state = read_json(RUNTIME / 'status.json', {})
  if not isinstance(state, dict):
    state = {}
  stamp = state.get('time', 0)
  state['alive'] = isinstance(stamp, (float, int)) and 0 <= time.monotonic() - stamp < 2 and not state.get('stopped')
  state['stationary'] = bool(state['alive'] and state.get('stationary'))
  return state


def guard(request):
  origin = request.headers.get('Origin')
  if (origin and urlsplit(origin).netloc != request.host) or request.headers.get('Sec-Fetch-Site') == 'cross-site':
    raise web.HTTPForbidden(text='same-origin requests only')
  if request.content_type != 'application/json':
    raise web.HTTPUnsupportedMediaType(text='application/json required')
  if not runtime()['stationary']:
    raise web.HTTPConflict(text='setup requires fresh stationary and disengaged state')


def cancel_pending(mac):
  cancelled = read_json(RUNTIME / 'cancelled.json', {})
  if not isinstance(cancelled, dict):
    cancelled = {}
  cancelled[mac] = time.monotonic()
  atomic_json(RUNTIME / 'cancelled.json', cancelled)
  # Only the daemon writes command journals. Readers reject cancelled events;
  # rewriting a journal here could race a simultaneous event from another device.


async def status(request):
  result = {'runtime': runtime(), 'config': config(), 'actions': ACTIONS, 'defaults': DEFAULT_MAPPING,
            'radioEnabled': await radio_enabled(), 'obd': {'address': obd_dongle()}}
  try:
    result['b1'] = {'address': read_json(ENROLLMENT, {}).get('address'), 'state': request.app[B1].state,
                    'firmware': request.app[B1].firmware_state}
    result.update(await request.app[CLIENT].snapshot())
    result['available'] = True
  except Exception as exc:
    result.update(available=False, error=str(exc), devices=[], adapters=[])
  return web.json_response(result)


async def mutate(request):
  guard(request)
  if request.content_length is not None and request.content_length > 32768:
    raise web.HTTPRequestEntityTooLarge(max_size=32768, actual_size=request.content_length)
  raw = await request.content.read(32769)
  if len(raw) > 32768:
    raise web.HTTPRequestEntityTooLarge(max_size=32768, actual_size=len(raw))
  import json
  try:
    body = json.loads(raw)
    if not isinstance(body, dict):
      raise ValueError('object required')
    client = request.app[CLIENT]
    operation = request.match_info['operation']
    async with request.app[LOCK]:
      guard(request)
      if operation == 'b1-register':
        mac = address(body.get('address'))
        devices = (await client.snapshot())['devices']
        if not any(device['address'] == mac and compatible(device) for device in devices):
          raise ValueError('Scan for a Carrot-B1 service first')
        ENROLLMENT.unlink(missing_ok=True)
        atomic_json(SETUP, {'selected': mac})
        request.app[B1].next_discovery = 0.
      elif operation == 'b1-forget':
        atomic_json(SETUP, {'disabled':True})
        ENROLLMENT.unlink(missing_ok=True)
      elif operation == 'obd-select':
        # Any scanned device: ELM327 clones advertise many names, so the user decides. BLE GATT needs no pairing.
        mac = address(body.get('address'))
        if not any(device['address'] == mac for device in (await client.snapshot())['devices']):
          raise ValueError('Scan for the OBD dongle first')
        from openpilot.common.params import Params
        Params().put(OBD_PARAM, mac)
      elif operation == 'obd-forget':
        from openpilot.common.params import Params
        Params().remove(OBD_PARAM)
      elif operation == 'scan':
        await client.scan()
      elif operation == 'pair':
        await client.start_pair(address(body.get('address')))
      elif operation == 'cancel':
        await client.cancel_pair()
      elif operation == 'answer':
        client.respond(body.get('id'), body.get('value'))
      elif operation in ('connect', 'disconnect', 'forget'):
        mac = address(body.get('address'))
        await client.device_action(mac, operation)
        if operation != 'connect':
          cancel_pending(mac)
        if operation == 'forget':  # like forgetting a saved Wi-Fi network: pairing, remote mapping and the OBD2 pick
          settings = config()
          settings['devices'].pop(mac, None)
          atomic_json(CONFIG_PATH, settings)
          if obd_dongle() == mac:
            from openpilot.common.params import Params
            Params().remove(OBD_PARAM)
      elif operation in ('config', 'device-config'):
        previous = config()
        if operation == 'device-config':
          mac = address(body.get('address'))
          settings = config()
          settings['devices'][mac] = body.get('device')
          settings = validate_config(settings)
        else:
          settings = validate_config(body)
        paired = {d['address'] for d in (await client.snapshot())['devices'] if d['paired']}
        if any(mac not in paired for mac in settings['devices']):
          raise ValueError('pair devices before configuring input')
        atomic_json(CONFIG_PATH, settings)
        for mac, old in previous['devices'].items():
          if settings['devices'].get(mac) != old:
            cancel_pending(mac)
      elif operation == 'learn':
        mac = address(body.get('address'))
        if mac not in config()['devices']:
          raise ValueError('save the input profile first')
        if type(body.get('enabled')) is not bool:
          raise ValueError('enabled must be boolean')
        atomic_json(RUNTIME / 'learn.json', {'address': mac, 'until': time.monotonic() + 120} if body['enabled'] else {})
        cancel_pending(mac)
      elif operation == 'radio':
        if type(body.get('enabled')) is not bool:
          raise ValueError('enabled must be boolean')
        await client.close()
        commands = ([['sudo', '-n', 'mkdir', '-p', '/data/bluetooth'],
                     ['sudo', '-n', 'touch', '/data/bluetooth/ENABLED'],
                     ['sudo', '-n', 'systemctl', 'start', 'carrot-bluetooth-radio']] if body['enabled'] else
                    [['sudo', '-n', 'rm', '-f', '/data/bluetooth/ENABLED'],
                     ['sudo', '-n', 'systemctl', 'stop', 'carrot-bluetooth-radio'],
                     ['sudo', '-n', 'systemctl', 'stop', 'bluetooth']])
        for command in commands:
          process = await asyncio.create_subprocess_exec(*command, stdout=asyncio.subprocess.DEVNULL, stderr=asyncio.subprocess.PIPE)
          try:
            _, error = await asyncio.wait_for(process.communicate(), 20)
          except TimeoutError:
            process.kill()
            await process.wait()
            raise ValueError('radio operation timed out') from None
          if process.returncode:
            raise ValueError(error.decode(errors='replace')[:500])
      else:
        raise web.HTTPNotFound()
    return web.json_response({'ok': True})
  except (ValueError, TypeError, KeyError) as exc:
    raise web.HTTPBadRequest(text=str(exc)) from exc
  except web.HTTPException:
    raise
  except Exception as exc:
    raise web.HTTPBadGateway(text=str(exc)) from exc


def register(app):
  app[B1] = Monitor()

  async def monitor_context(app):
    from tools.carrot_b1.auto_update import run as auto_update  # noqa: TID251 -- board release package
    tasks = [asyncio.create_task(app[B1].run()), asyncio.create_task(auto_update(app[B1]))]
    try:
      yield
    finally:
      for task in tasks:
        task.cancel()
      await asyncio.gather(*tasks, return_exceptions=True)

  app.cleanup_ctx.append(monitor_context)
  app[CLIENT] = Bluez()
  app[LOCK] = asyncio.Lock()
  app.router.add_get('/api/bluetooth', status)
  app.router.add_post('/api/bluetooth/{operation}', mutate)

  async def cleanup(app):
    await app[CLIENT].close()
  app.on_cleanup.append(cleanup)
