"""Sender for the native and Python Web services' authorized, one-shot intents."""
import json
import time

from openpilot.selfdrive.carrot.control_messages import event, number, text
from openpilot.selfdrive.controls.lib.desire_lib.assistant_lane import ROOT, IDENTITY


def read(path):
  try:
    with path.open('rb') as stream:
      data = stream.read(4097)
    value = json.loads(data) if len(data) <= 4096 else None
    return value if isinstance(value, dict) else None
  except FileNotFoundError:
    return {}
  except (OSError, ValueError, RecursionError):
    return None


def request(root, out):
  data = read(root / 'request.json')
  if data is None:
    return
  identity = text(data.get('id'))
  if not IDENTITY.fullmatch(identity):
    return
  out.id, out.time = identity, number(data.get('time'))
  out.direction, out.action = text(data.get('direction')), text(data.get('action'))
  value = data.get('value')
  if type(value) is int and 1 <= value <= 199:
    out.value = value
  cancel = read(root / 'cancel.json')
  # An unreadable revocation must never grant a pending request.
  out.cancelled = text(cancel.get('id')) if cancel is not None else identity


def build(root, now):
  msg = event('carrotAssistant', now)
  request(root, msg.carrotAssistant.lane)
  request(root / 'speed', msg.carrotAssistant.speed)
  return msg


def main():
  from openpilot.cereal import messaging
  # A single owner for the two Web implementations. No Params or result writes
  # on this path. Buttons and indicators have their own existing producers.
  pm = messaging.PubMaster(['carrotAssistant'])
  while True:
    started = time.monotonic()
    msg = build(ROOT, started)
    pm.send('carrotAssistant', msg)
    time.sleep(max(.001, .01 - (time.monotonic() - started)))


if __name__ == '__main__':
  main()
