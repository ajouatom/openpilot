"""CarrotAssist device adapter. Private inherited socket only, no HTTP listener."""
import asyncio
import json
import os
import socket
import sys
import time
from pathlib import Path

from ..bluetooth.model import read_json
from .config import CARROT_STATE_DIR
from .services.assistant_connection import TOKEN, local_origin
from .services.assistant_drive import AssistantDrive
from .services.assistant_settings import AssistantSettings


class Worker:
  def __init__(self, state, drive=None, tools=None):
    self.drive = drive or AssistantDrive(state / 'assistant_drive_grants.json', lambda: False)
    self.tools = tools
    self.sm = None

  async def speeds(self):
    from openpilot.cereal import messaging
    from .features.assistant_drive import speed_sample
    if self.sm is None:
      self.sm = messaging.SubMaster(['carState'], poll='carState')
    self.sm.update(200)
    return speed_sample(self.sm)

  @staticmethod
  def refresh(service):
    # Read the current origin binding even after Android moves an existing grant.
    current = service.permissions
    store = AssistantSettings(current.path, dict, lambda _: None, lambda *_: None, lambda: False, lambda *_: None)
    if hasattr(service, 'proposals'):
      service.proposals = {key: item for key, item in service.proposals.items()
                           if store.grants.get(item['owner']) == current.grants.get(item['owner']) is not None}
    current.grants = store.grants

  async def request(self, message):
    role, origin, token, command = (message[k] for k in ('channel', 'origin', 'token', 'command'))
    if role not in ('drive', 'tools') or not local_origin(origin) or not TOKEN.fullmatch(token):
      raise PermissionError
    if role == 'tools' and self.tools is None:
      from .features.assistant_tools import make_service
      self.tools = make_service()
    service = self.drive if role == 'drive' else self.tools
    self.refresh(service)
    service.permissions.authorize(token, origin)
    if command is None and role == 'drive':
      return await self.speeds()
    if not isinstance(command, dict) or not TOKEN.fullmatch(command.get('id', '')):
      raise ValueError
    # The deadline includes lock contention and a possible first Python startup.
    ttl = command['expires_at'] - time.time() * 1000  # noqa: TID251
    if not 0 < ttl <= (5000 if role == 'drive' else 30000):
      raise ValueError
    if role == 'drive':
      if command['operation'] not in ('execute', 'status'):
        raise ValueError
      # A server restart must not publish the same execute request again.
      if command['id'] not in service.requests:
        for root in (service.root, service.root / 'speed'):
          saved = read_json(root / 'request.json', {})
          if isinstance(saved, dict) and saved.get('id') == command['id']:
            if saved.get('owner') != service.permissions.authorize(token, origin):
              raise PermissionError
            return service.status({**saved, 'root': root})
      try:
        result = service.execute(token, origin, command)
      except ValueError as exc:
        if 'already pending' in str(exc):
          return {'id': command['id'], 'status': 'rejected', 'reason': 'request_in_progress'}
        raise
      for _ in range(4):
        if result['status'] != 'waiting':
          break
        await asyncio.sleep(.05)
        result = service.execute(token, origin, {**command, 'operation': 'status'})
      return result
    result = service.execute(token, origin, command)
    if result['status'] == 'open_requested':
      return {**result, 'status': 'needs_input'}
    if result['status'] == 'failed':
      return {'status': 'failed', 'error': 'job_failed'}
    return result


async def serve(sock):
  reader, writer = await asyncio.open_connection(sock=sock, limit=8192)
  try:
    worker = Worker(Path(CARROT_STATE_DIR))
    while line := await reader.readline():
      try:
        reply = await worker.request(json.loads(line))
        data = json.dumps(reply, allow_nan=False).encode()
      except PermissionError:
        data = b'{"status":"forbidden"}'
      except (KeyError, ValueError, TypeError):
        data = b'{"status":"invalid"}'
      except Exception:
        # Don't leak command arguments, credentials, or job output to the relay.
        data = b'{"status":"unavailable"}'
      writer.write(data + b'\n')
      await writer.drain()
  finally:
    writer.close()
    await writer.wait_closed()


def configure_device_imports():
  # The native host starts this module with only the checkout on PYTHONPATH.
  # AGNOS installs the web dependencies in pydeps, outside its read-only venv.
  deps = str(Path(__file__).resolve().parents[4] / 'pydeps')
  if Path(deps).is_dir() and deps not in sys.path:
    sys.path.insert(0, deps)
    os.environ['PYTHONPATH'] = os.pathsep.join(filter(None, (deps, os.environ.get('PYTHONPATH'))))


if __name__ == '__main__':
  configure_device_imports()
  channel = socket.socket(fileno=os.dup(0))
  with open(os.devnull, 'rb') as null:
    os.dup2(null.fileno(), 0)
  asyncio.run(serve(channel))
