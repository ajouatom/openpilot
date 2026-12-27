"""Reviewed external models and a selection frozen for the entire device boot.

The setting is deliberately separate from downloaded/loaded model status. Saving
a choice must never change a running model, including during worker recovery.
"""
from contextlib import contextmanager
from functools import wraps
import json
import threading
import os
from pathlib import Path
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DIRECTORY = ROOT / 'openpilot/selfdrive/modeld/model_catalog'
DEFAULT = 'n16'
INTERNAL = {'cd210': 'CD210', 'scarab': 'Scarab', 'k-model': 'K-model Nav'}


_LOCK = threading.RLock()


@contextmanager
def library_lock():
  with _LOCK:
    storage().mkdir(parents=True, exist_ok=True)
    with (storage() / '.library.lock').open('a') as f:
      if os.name != 'nt':
        import fcntl
        fcntl.flock(f, fcntl.LOCK_EX)
      yield


def synchronized(fn):
  @wraps(fn)
  def call(*args, **kwargs):
    with library_lock():
      return fn(*args, **kwargs)
  return call


def catalog():
  return json.loads((DIRECTORY / 'catalog.json').read_text(encoding='utf-8'))


def available():
  """Curator-owned choices; retired metadata stays for safe cache cleanup."""
  models = {key: entry for key, entry in catalog().items() if entry.get('retired') is not True}
  if DEFAULT not in models:
    raise ValueError('catalog must retain an available default model')
  return models


def storage():
  override = os.getenv('CARROT_BIG_MODEL_DIR')
  return Path(override) if override else Path('/data/media/0/carrot/models') if Path('/TICI').is_file() else Path.home() / '.comma/models'


def read_json(path):
  try:
    value = json.loads(path.read_text(encoding='utf-8'))
    return value if isinstance(value, dict) else {}
  except (OSError, ValueError):
    return {}


def atomic_json(path, value):
  path.parent.mkdir(parents=True, exist_ok=True)
  fd, name = tempfile.mkstemp(prefix='.selection-', dir=path.parent)
  try:
    with os.fdopen(fd, 'w', encoding='utf-8') as f:
      json.dump(value, f, indent=2)
      f.write('\n')
      f.flush()
      os.fsync(f.fileno())
    os.replace(name, path)
  finally:
    if os.path.exists(name):
      os.unlink(name)


def boot_id():
  try:
    return Path('/proc/sys/kernel/random/boot_id').read_text().strip()
  except OSError:
    return 'desktop'


def preferences():
  value = read_json(storage() / 'selection.json')
  models = available()
  return {'selected': value.get('selected') if isinstance(value.get('selected'), str) and value['selected'] in models else DEFAULT}


def internal_id(*, pending=False):
  if pending:
    key = read_json(storage() / 'internal-selection.json').get('selected')
  else:
    boot = read_json(storage() / 'boot-selection.json')
    key = boot.get('internal') if boot.get('boot') == boot_id() else None
  return key if isinstance(key, str) and key in INTERNAL else 'cd210'


@synchronized
def select_internal(key):
  if not isinstance(key, str) or key not in INTERNAL:
    raise ValueError('unknown internal model')
  atomic_json(storage() / 'internal-selection.json', {'selected': key})


@synchronized
def internal_failed():
  # Never retry a failed worker on every modeld restart during this boot.
  path = storage() / 'boot-selection.json'
  boot = read_json(path)
  if boot.get('boot') == boot_id() and boot.get('internal') in ('scarab', 'k-model'):
    atomic_json(path, {**boot, 'internal': 'cd210', 'internal_failed': True})


def effective_id():
  value = read_json(storage() / 'boot-selection.json')
  # Missing/corrupt boot state always keeps the branch's known default. Only
  # launch, before delivery/modeld/jetlinkd, may accept the pending preference.
  return value['selected'] if value.get('boot') == boot_id() and isinstance(value.get('selected'), str) and value['selected'] in catalog() else DEFAULT


def parallax_requested():
  # Sample the persistent setting only at boot, after Params has been built.
  if not Path('/TICI').is_file():
    return False
  try:
    from openpilot.common.params import Params
    return Params().get_int('CarrotCruiseMode') in (1, 2, 3)
  except (ImportError, KeyError, OSError, RuntimeError, ValueError):
    return False


def study_requested():
  if not parallax_requested():
    return False
  try:
    from openpilot.common.params import Params
    from openpilot.selfdrive.modeld.steering_research import collecting
    model = Path('/sys/firmware/devicetree/base/model').read_text().strip('\x00')
    return model.split('comma ')[-1] == 'mici' and collecting(Params())
  except Exception:
    return False


def lab_consent():
  # A versioned local choice, never imported by remote settings or backup restore.
  try:
    path = storage() / 'shadow-lab-v1'
    return not path.is_symlink() and path.read_bytes() == b'windows+local-features-v1'
  except OSError:
    return False


def lab_active():
  profile = parallax_profile()
  return (profile is not None and effective_id() == 'springbock-noo-v8'
          and profile == signed_parallax(noo=True, study=True, lab=True) and lab_consent())


def signed_parallax(*, noo=False, study=False, lab=False):
  name = 'noo-release.json' if noo else 'parallax-release.json'
  if noo and study:
    name = 'noo-lab-release.json' if lab else 'noo-study-release.json'
  release = read_json(DIRECTORY / name)
  spec = read_json(DIRECTORY / 'parallax.json')
  model = release.get('model')
  # Match a committed pin here. The Jetson authenticates the entire manifest.
  if (release.get('signature') and 'delivery' not in release and isinstance(model, dict)
      and model.get('sha256') == spec.get('sha256') and model.get('size') == spec.get('nbytes')
      and spec.get('sha256') and spec.get('nbytes')):
    return release
  return None


@synchronized
def freeze_boot():
  path = storage() / 'boot-selection.json'
  value = read_json(path)
  if value.get('boot') != boot_id() or not isinstance(value.get('selected'), str) or value['selected'] not in catalog():
    value = {'boot': boot_id(), 'selected': preferences()['selected'], 'internal': internal_id(pending=True)}
    # A locally provisioned experiment must never replace another selection
    # or change the protocol halfway through a boot.
    if value['selected'] == 'springbock-noo-v8':
      trial = signed_parallax(noo=True, study=True, lab=lab_consent()) if study_requested() else None
      value['parallax'] = trial or signed_parallax(noo=True)
    elif value['selected'] == 'springbock':
      local = read_json(storage() / 'parallax-jetson.json')
      if local and local == read_json(DIRECTORY / 'parallax-local.json'):
        value['parallax'] = local
      elif not local and parallax_requested() and (release := signed_parallax()):
        value['parallax'] = release
    atomic_json(path, value)
  return value['selected']


def parallax_profile():
  boot = read_json(storage() / 'boot-selection.json')
  if boot.get('boot') == boot_id() and boot.get('parallax'):
    if ((boot.get('selected') == 'springbock-noo-v8' and
         boot['parallax'] in (signed_parallax(noo=True), signed_parallax(noo=True, study=True),
                              signed_parallax(noo=True, study=True, lab=True))) or
        (boot.get('selected') == 'springbock' and boot['parallax'] in (signed_parallax(), read_json(DIRECTORY / 'parallax-local.json')))):
      return boot['parallax']
  return None


def study_active():
  profile = parallax_profile()
  return profile is not None and effective_id() == 'springbock-noo-v8' and profile == signed_parallax(noo=True, study=True)


def selected():
  return catalog()[effective_id()]


@synchronized
def select(key):
  if key not in available():
    raise ValueError('model is not available')
  value = preferences()
  value['selected'] = key
  atomic_json(storage() / 'selection.json', value)


def model_spec(key):
  return json.loads((DIRECTORY / catalog()[key]['jetson_spec']).read_text())


def noo(key):
  if key == "springbock-noo-v8":
    return True
  inputs = model_spec(key)['input_shapes']
  return inputs.get('nav_map') == [1, 1, 256, 256] and inputs.get('navigation') == [1, 47]


if __name__ == '__main__':
  print(freeze_boot())
