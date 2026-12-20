"""Prepare the selected internal model once at startup. CD210 stays available independently."""
import hashlib
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import traceback

from openpilot.common import big_model_catalog as catalog
from openpilot.selfdrive.modeld import cheddar_runtime as runtime

ROOT = Path(__file__).resolve().parent


def artifact_for(key):
  return ROOT / 'models' / f'{key}_tinygrad.pkl'


def prepare():
  key = catalog.internal_id()
  if key not in runtime.MODELS:
    return
  artifact = artifact_for(key)
  from openpilot.selfdrive.modeld.helpers import get_tg_input_devices
  device = get_tg_input_devices('openpilot.selfdrive.modeld.modeld', False)['WARP_DEV']
  if device == 'CPU' and sys.platform != 'darwin':
    device = 'CPU:LLVM'
  identity = hashlib.sha256((device + runtime.MODELS[key][0]).encode())
  for source in (Path(__file__), Path(runtime.__file__), ROOT / 'precompiled_artifact.py',
                 ROOT.parents[1] / 'system/camerad/cameras/nv12_info.py'):
    identity.update(source.read_bytes())
  runtime.ensure_runtime(artifact.parent / '.cheddar-runtime')
  marker = artifact.with_suffix('.stamp')
  if artifact.is_file() and marker.is_file() and marker.read_text() == identity.hexdigest():
    return
  env = os.environ | {'DEV': device, 'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'}
  if device == 'QCOM':
    env.update(IMAGE='1', FLOAT16='1', NOLOCALS='1', JIT_BATCH_SIZE='0', OPENPILOT_HACKS='1')
  with tempfile.TemporaryDirectory(dir=artifact.parent, prefix=f'.{key}-') as directory:
    output = Path(directory) / artifact.name
    subprocess.run([sys.executable, runtime.__file__, '--model', key, '--onnx', str(ROOT / 'models' / f'{key}.onnx'),
                    '--output', str(output), '--camera-resolutions', '1928x1208', '1344x760'],
                   env=env, check=True, timeout=600)
    output.replace(artifact)
    marker.write_text(identity.hexdigest())


def load(width, height, default, *, enable_shadow):
  key = catalog.internal_id()
  # carrot model selector: upstream_custom sets MODELD_MODELS_DIR to the user's model dir.
  # Scarab and K-model load fixed built-in artifacts, so a custom model stays on the legacy loader.
  if key in runtime.MODELS and not os.getenv('MODELD_MODELS_DIR'):
    artifact = artifact_for(key)
    try:
      from openpilot.selfdrive.modeld.cheddar_model import CheddarModelState
      return CheddarModelState(width, height, artifact, model=key)
    except Exception:
      traceback.print_exc()
      catalog.internal_failed()
      try:
        artifact.with_suffix('.stamp').unlink(missing_ok=True)
      except OSError:
        traceback.print_exc()
  return default(width, height, False, enable_shadow=enable_shadow)


if __name__ == '__main__':
  try:
    prepare()
  except Exception:
    traceback.print_exc()
    catalog.internal_failed()
