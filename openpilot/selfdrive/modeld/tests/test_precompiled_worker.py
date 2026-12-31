"""precompiled_worker.py's protocol with a stand-in GPU: no tinygrad, no USB."""
import hashlib
import io
import json
import os
import sys
from types import ModuleType, SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.modeld import generic_model_runtime, local_gpu_warp, precompiled_artifact, precompiled_worker


@pytest.mark.parametrize('arguments,device', [([], 'tizi'), (['--recovery'], '')])
def test_a_first_load_can_be_reset_and_may_warp_on_the_comma(monkeypatch, tmp_path, arguments, device):
  # Rust tests the model before the first use and then clears its history.
  pkl, shared, chosen, resets = tmp_path / 'model.pkl', tmp_path / 'shared', [], []
  pkl.write_bytes(b'model')
  shared.write_bytes(b'')
  (tmp_path / 'installed.json').write_text(json.dumps({
    'format': 'comma-generic-onnx', 'model_checkpoint': 'test', 'gpu_arch': 'gfx1200', 'runtime': {'sha256': 'a' * 64},
    'pickle': {'sha256': hashlib.sha256(b'model').hexdigest()}}))
  packed = np.zeros(8, np.uint8)
  adapter = SimpleNamespace(checkpoint='test', input_shapes={}, output_slices={'plan': slice(0, 2, None)}, device='AMD', frame_size=4,
                            packed=packed, views={'img': packed[:4], 'big_img': packed[4:]}, last_timings={}, init_recovery_state=lambda: None,
                            save_recovery_state=lambda: None, reset_state=lambda: resets.append(1), run=lambda: np.ones(2, np.float32))
  monkeypatch.setattr(precompiled_artifact, 'load_artifact', lambda *_: {})
  monkeypatch.setattr(generic_model_runtime, 'model_metadata', lambda _: ('test', None, None, None))
  monkeypatch.setattr(local_gpu_warp, 'vehicle_device_type', lambda: 'tizi')
  monkeypatch.setattr(local_gpu_warp, 'create_runtime', lambda _args, device, _report: chosen.append(device) or adapter)
  monkeypatch.setattr(local_gpu_warp, 'bind_runtime', lambda adapter, *_: adapter)
  for name, values in {
    'tinygrad': {'Device': {'AMD': SimpleNamespace(arch='gfx1200')}, 'Tensor': None},
    'openpilot.common.swaglog': {'cloudlog': SimpleNamespace(event=lambda *_, **__: None, exception=None)},
    'openpilot.system.camerad.cameras.nv12_info': {'get_nv12_info': lambda *_: (0, 0, 0)},
  }.items():
    module = ModuleType(name)
    module.__dict__.update(values)
    monkeypatch.setitem(sys.modules, name, module)
  replies = io.BytesIO()
  monkeypatch.setattr(sys, 'argv', ['worker', str(pkl), str(shared), '1928', '1208', *arguments])
  monkeypatch.setattr(sys, 'stdin', SimpleNamespace(buffer=io.BytesIO(b'rrzrq')))
  monkeypatch.setattr(sys, 'stdout', SimpleNamespace(buffer=replies))
  monkeypatch.setattr(precompiled_worker, 'claim_gpu_owner', lambda: None)
  monkeypatch.setattr(precompiled_worker, 'watch_parent', lambda *_: None)
  monkeypatch.syspath_prepend(os.path.dirname(precompiled_worker.__file__))
  for name in ('DEV', 'GMMU', 'JIT_BATCH_SIZE', 'FLOAT16', 'TC_OPT', 'TC_MIN_GLOBALS'):
    monkeypatch.setenv(name, '')  # restored after the worker sets its own
  precompiled_worker.main()
  assert replies.getvalue().splitlines()[1:] == [b'1', b'1', b'Z', b'1']
  assert chosen == [device] and resets == [1]
