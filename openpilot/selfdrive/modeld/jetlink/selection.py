"""Remember an offroad-approved App model; never adopt a new pick onroad."""
import json
import os
import re
from pathlib import Path

from openpilot.selfdrive.modeld.jetlink.contracts import validate_model_spec
from jetlink.spec import ModelSpec


class ModelChanged(RuntimeError):
  pass


def app_pick(peer):
  # The resident engine can be a preload from a previous session.
  pick = peer.get('pick') if isinstance(peer, dict) else None
  sha = pick.get('sha256') if isinstance(pick, dict) else None
  return sha if isinstance(sha, str) and re.fullmatch('[0-9a-f]{64}', sha) else None


def check_app_pick(peer, selected):
  # Some App versions only advertise the choice in HELLO, not STATE.
  if app_pick(peer) not in (None, selected):
    raise ModelChanged('Jetlink App selection changed; reconnect to its current pick')


def approved_spec(cache):
  path = Path(cache) / 'selected.json'
  try:
    value = json.loads(path.read_text())
  except FileNotFoundError:
    return None
  return validate_model_spec(ModelSpec.from_dict(value))


def remember_spec(cache, spec):
  validate_model_spec(spec)
  cache = Path(cache)
  cache.mkdir(parents=True, exist_ok=True)
  temporary = cache / 'selected.tmp'
  with temporary.open('w') as stream:
    json.dump(spec.to_dict(), stream)
    stream.flush()
    os.fsync(stream.fileno())
  os.replace(temporary, cache / 'selected.json')


def check_loaded(client, telemetry):
  if isinstance(telemetry, dict) and 'loaded' in telemetry and telemetry['loaded'] != client.spec.sha256:
    raise ModelChanged('Jetlink App model changed or unloaded; reconnect and prepare offroad')
