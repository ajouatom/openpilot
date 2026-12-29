"""Exercise the native device adapter using only disposable grants and files."""
import asyncio
import time

import pytest

from openpilot.selfdrive.carrot.bluetooth.model import atomic_json, read_json
from openpilot.selfdrive.carrot.server.assistant_worker import Worker
from openpilot.selfdrive.carrot.server.services.assistant_drive import AssistantDrive
from openpilot.selfdrive.carrot.server.services.assistant_tools import AssistantTools

ORIGIN = 'http://192.168.1.34:7000'


def message(channel, token, letter, **fields):
  return {'origin': ORIGIN, 'channel': channel, 'token': token,
          'command': {'id': letter * 43, 'expires_at': int(time.time() * 1000) + 4000, **fields}}  # noqa: TID251


def test_consecutive_commands_and_restart(tmp_path):
  drive = AssistantDrive(tmp_path / 'grants.json', lambda: True, tmp_path / 'runtime')
  token = drive.enable(ORIGIN)
  worker = Worker(tmp_path, drive)
  speed = message('drive', token, 'a', operation='execute', action='speed_set', value=60)
  lane = message('drive', token, 'b', operation='execute', action='lane_right')
  gap = message('drive', token, 'c', operation='execute', action='gap_set', value=1)
  assert asyncio.run(worker.request(speed))['status'] == 'waiting'
  assert asyncio.run(worker.request(lane))['reason'] == 'request_in_progress'
  atomic_json(drive.root / 'speed/result.json', {'id': 'a' * 43, 'time': time.monotonic(), 'status': 'applied', 'current': 60})
  assert asyncio.run(worker.request(lane))['status'] == 'waiting'
  before = read_json(drive.root / 'request.json', {})
  assert before['direction'] == 'right'
  atomic_json(drive.root / 'result.json', {'id': 'b' * 43, 'time': time.monotonic(), 'status': 'rejected', 'reason': 'blindspot'})
  restarted = Worker(tmp_path, AssistantDrive(drive.permissions.path, lambda: True, drive.root))
  assert asyncio.run(restarted.request(lane))['reason'] == 'blindspot'
  assert before == read_json(drive.root / 'request.json', {})
  assert asyncio.run(restarted.request(gap))['status'] == 'waiting'
  assert read_json(drive.root / 'speed/request.json', {})['value'] == 1
  drive.revoke(token, ORIGIN)
  with pytest.raises(PermissionError):
    asyncio.run(restarted.request(gap))


def test_invalid_clock_origin_and_role(tmp_path):
  drive = AssistantDrive(tmp_path / 'grants.json', lambda: True, tmp_path / 'runtime')
  token = drive.enable(ORIGIN)
  worker = Worker(tmp_path, drive)
  for data in [{'value': 5}, {'value': True}, {'value': 4, 'expires_at': 0}, {'value': 4, 'expires_at': 10 ** 16}]:
    with pytest.raises(ValueError):
      asyncio.run(worker.request(message('drive', token, 'a', operation='execute', action='gap_set', **data)))
  for override in [{'origin': 'http://192.168.1.35:7000'}, {'channel': 'other'}, {'token': 'x' * 43}]:
    with pytest.raises(PermissionError):
      asyncio.run(worker.request({**message('drive', token, 'c', operation='execute', action='lane_left'), **override}))
  assert not drive.root.exists()


def test_tools_only_after_confirmation(tmp_path):
  started = []
  parked = [True]
  def start(payload, guard):
    guard()
    started.append(payload)
    return '123456789abc'
  tools = AssistantTools(tmp_path / 'tools.json', lambda: parked[0], start, lambda _: None, lambda _: None)
  token = tools.enable(ORIGIN)
  worker = Worker(tmp_path, AssistantDrive(tmp_path / 'drive.json', lambda: False, tmp_path / 'runtime'), tools)
  panel = message('tools', token, 'm', operation='open', action='naver_map')
  assert asyncio.run(worker.request(panel)) == {'status': 'needs_input', 'action': 'naver_map'}
  prepared = asyncio.run(worker.request(message('tools', token, 'a', operation='prepare', action='git_pull')))
  assert prepared['confirmation_required'] and not started
  commit = message('tools', token, 'b', operation='commit', proposal_id=prepared['proposal_id'])
  parked[0] = False
  with pytest.raises(ValueError):
    asyncio.run(worker.request(commit))
  assert not started
  parked[0] = True
  assert asyncio.run(worker.request(commit))['status'] == 'running'
  assert asyncio.run(worker.request(commit))['status'] == 'running'
  assert started == [{'action': 'git_pull'}]


def test_device_worker_loads_checkout_dependencies_once(monkeypatch, tmp_path):
  import os
  import sys
  from openpilot.selfdrive.carrot.server import assistant_worker

  (tmp_path / 'pydeps').mkdir()
  monkeypatch.setattr(assistant_worker, '__file__', str(tmp_path / 'openpilot/selfdrive/carrot/server/assistant_worker.py'))
  monkeypatch.setattr(sys, 'path', sys.path.copy())
  monkeypatch.setenv('PYTHONPATH', str(tmp_path))
  assistant_worker.configure_device_imports()
  assistant_worker.configure_device_imports()
  assert sys.path[0] == str(tmp_path / 'pydeps')
  assert os.environ['PYTHONPATH'].split(os.pathsep) == [str(tmp_path / 'pydeps'), str(tmp_path)]
