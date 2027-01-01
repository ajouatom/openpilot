"""Adapter for comma's generic ONNX artifact, using its isolated pinned tinygrad."""
import base64
import math
import os
from pathlib import Path
import pickle
import time

import numpy as np

from openpilot.selfdrive.modeld.precompiled_artifact import compile_warp, load_warp, prepare_jit


# Captured transfer API reviewed for the exact d39227, ec91b74 and 9ae5c0b runtime pairs.
COMPILED_COPY_RUNTIME = 'cb9bf2cfa14746485f75b1dd89d8b7ab65011c10c8fc6c4aea4d41b45a47dc51'


def use_compiled_copies(manifest):
  runtime = manifest.get('runtime')
  from openpilot.selfdrive.modeld.egpu_usb_wait import LIGHT_SPEED_2_RUNTIME_SHA, SPRINGBOCK_RUNTIME_SHA
  return isinstance(runtime, dict) and runtime.get('sha256') in (COMPILED_COPY_RUNTIME, LIGHT_SPEED_2_RUNTIME_SHA, SPRINGBOCK_RUNTIME_SHA)


def compile_copy(tensor):
  # Same construction as upstream #39187. Imports use the worker's pinned runtime.
  from tinygrad.engine.jit import CapturedJit
  if hasattr(type(tensor), 'export') and hasattr(type(tensor), 'compile'):
    # Upstream #39484 captures the exported storage alongside the transfer.
    fn, externs = type(tensor).export(tensor)
    jit = CapturedJit(tensor, type(tensor).compile(fn), externs, [], [], {})
  else:
    from tinygrad.engine.realize import compile_linear
    jit = CapturedJit(tensor, compile_linear(tensor.schedule_linear()), [], [])
  return lambda: jit([], {})


def input_view(buffer, shape, dtype, offset=0):
  from tinygrad import Tensor
  from tinygrad.uop.ops import UOp

  if hasattr(buffer, 'dtype'):
    # Cinque and the earlier MDM runtime carry the dtype on each Buffer.
    buf = buffer.view(math.prod(shape), dtype, offset).ensure_allocated()
    uop = UOp.from_buffer(buf)
  else:
    # Retrained MDM uses byte-addressed storage; interpretation belongs to UOp.
    buf = buffer.view(math.prod(shape) * dtype.itemsize, offset).ensure_allocated()
    uop = UOp.from_buffer(buf, dtype)
  return Tensor(uop).reshape(shape)


def model_metadata(jits, *, device='AMD'):
  metadata = jits['metadata']
  specs = jits['input_specs']
  outputs = jits['output_specs']
  if tuple(specs['new_img'][0]) != (2, 6, 128, 256) or np.dtype(specs['new_img'][1]) != np.uint8:
    raise ValueError('unsupported generic model image input')
  state_pairs = {name: f'next_{name}' for name in specs if f'next_{name}' in outputs}
  nav = set(specs) & {'nav_map', 'navigation'}
  if nav:
    if nav != {'nav_map', 'navigation'}:
      raise ValueError('unsupported navigation input contract')
    # Original nav uses byte maps/flat commands; RL nav exports float maps and
    # batched commands. Both take 0..255 pixels (normalization is in the model).
    contract = (np.dtype(specs['nav_map'][1]), tuple(specs['navigation'][0]))
    if (tuple(specs['nav_map'][0]) != (1, 1, 256, 256) or np.dtype(specs['navigation'][1]) != np.float32
        or contract not in ((np.dtype(np.uint8), (47,)), (np.dtype(np.float32), (1, 47)))):
      raise ValueError('unsupported navigation input contract')
  if set(specs) != {'new_img', 'desire', 'traffic_convention', 'action_t'} | set(state_pairs) | nav:
    raise ValueError('unsupported generic model inputs')
  for name, next_name in state_pairs.items():
    shape, dtype, state_device = specs[name]
    out_shape, out_dtype, out_device = outputs[next_name]
    if tuple(shape) != tuple(out_shape) or np.dtype(dtype) != np.dtype(out_dtype) or state_device != out_device:
      raise ValueError('incompatible generic model state feedback')
  if not state_pairs or any(spec[2] != device for spec in list(specs.values()) + list(outputs.values())):
    raise ValueError('unsupported generic model device/state')
  slices = pickle.loads(base64.b64decode(metadata['metadata']['output_slices']))
  count = math.prod(outputs['outputs'][0])
  if any(s.start < 0 or s.stop > count or s.step not in (None, 1) for s in slices.values()):
    raise ValueError('invalid generic model output slices')
  return metadata['metadata']['model_checkpoint'], slices, state_pairs, count


def host_input_layout(specs, frame_size, state_pairs):
  """Pack maps and commands at declared widths, aligned to 128 bytes."""
  shapes = {name: tuple(spec[0]) for name, spec in specs.items() if name not in state_pairs and name != 'new_img'}
  sizes = {name: (math.prod(shape) * np.dtype(specs[name][1]).itemsize + 127) // 128 * 128 for name, shape in shapes.items()}
  packed = np.zeros(128 + sum(sizes.values()) + 2 * frame_size, np.uint8)
  views = {'tfm': np.ndarray((3, 3), np.float32, buffer=packed, offset=0),
                'big_tfm': np.ndarray((3, 3), np.float32, buffer=packed, offset=36)}
  offset = 128
  for name, shape in shapes.items():
    views[name] = np.ndarray(shape, np.dtype(specs[name][1]), buffer=packed, offset=offset)
    offset += sizes[name]
  frames_offset = offset
  for name in ('img', 'big_img'):
    views[name] = np.ndarray((frame_size,), np.uint8, buffer=packed, offset=offset)
    offset += frame_size
  return packed, views, frames_offset


class GenericModelRuntime:
  def __init__(self, jits, width, height, runtime_dir: Path, frame_info, compiled_copies=False):
    # Imports must happen after the worker selects the artifact's tinygrad.
    from tinygrad import Tensor, Device
    from examples.openpilot.compile_warp import NV12Frame

    self.compiled_copies = compiled_copies
    self.checkpoint, self.output_slices, self.state_pairs, self.count = model_metadata(jits)
    self.device = jits['input_specs']['new_img'][2]
    self.gpu_arch = Device[self.device].arch
    if self.gpu_arch != 'gfx1200':
      raise ValueError('precompiled GPU architecture mismatch')
    self.specs = jits['input_specs']
    self.run_model = prepare_jit(jits['run'])
    stride, y_height, uv_height = frame_info[:3]
    self.frame_size = stride * (y_height + uv_height)
    self.input_shapes = {'img': [self.frame_size], 'big_img': [self.frame_size]}
    self.packed, self.views, self.frames_offset = host_input_layout(self.specs, self.frame_size, self.state_pairs)
    self.queues = {name: Tensor(np.zeros(shape, dtype=dtype), device=device).realize()
                   for name, (shape, dtype, device) in self.specs.items() if name in self.state_pairs}
    self.outputs = {name: Tensor(np.zeros(shape, dtype=dtype), device=device).realize()
                    for name, (shape, dtype, device) in jits['output_specs'].items() if name not in self.state_pairs.values()}
    # Match upstream: next_state outputs alias the existing state input buffers.
    for name, next_name in self.state_pairs.items():
      state = self.queues[name]
      self.outputs[next_name] = input_view(state._buffer(), state.shape, state.dtype)
    # Rebuild this runtime's host dispatch after the USB lowering backport.
    # Old immutable caches stay on disk; other runtime pairs keep their paths.
    warp_tag = '-usb-wrap-v1' if compiled_copies else ''
    warp_path = runtime_dir / f'warp-{self.gpu_arch}-{width}x{height}{warp_tag}.pkl'
    if warp_path.is_file():
      self.run_warp = load_warp(warp_path)
    else:
      warp = compile_warp(NV12Frame(width, height, stride, y_height, uv_height, self.frame_size),
                          (512, 256), layout='yuv420', frames=2, benchmark_runs=1)
      temporary = warp_path.with_suffix('.tmp')
      with temporary.open('wb') as f:
        pickle.dump(warp, f)
      os.replace(temporary, warp_path)
      self.run_warp = prepare_jit(warp['run'])

  def bind_transfers(self, packed):
    from tinygrad import Tensor

    if self.compiled_copies:
      host = Tensor(packed, device='NPY')
      device = host.to(self.device)
      self.copy_inputs = compile_copy(device)
      self.copy_inputs()  # allocate once before binding views into this storage
      self.host, self.device_buffer = host._buffer(), device._buffer()
      self.copy_outputs = compile_copy(self.outputs['outputs'].to('CPU'))
      self.copy_outputs().numpy()  # link/synchronize before any live inference
    else:
      self.host = Tensor(packed, device='NPY')._buffer()
      self.device_buffer = Tensor(np.zeros_like(packed), device=self.device)._buffer()

  # Pinned runtimes with compiled transfers replace these methods during binding.
  def copy_inputs(self):
    self.device_buffer.copy_from(self.host)

  def copy_outputs(self):
    return self.outputs['outputs']

  def bind_shared(self, packed):
    from tinygrad.dtype import dtypes

    self.bind_transfers(packed)

    for name, value in self.views.items():
      if name not in ('img', 'big_img', 'tfm', 'big_tfm'):
        self.queues[name] = input_view(self.device_buffer, value.shape, getattr(dtypes, str(value.dtype)), value.ctypes.data - self.packed.ctypes.data)
    self.transforms = input_view(self.device_buffer, (2, 3, 3), dtypes.float32)
    self.frames = input_view(self.device_buffer, (2, self.frame_size), dtypes.uint8, self.frames_offset)

  def init_recovery_state(self):
    from tinygrad import Tensor, TinyJit, Device
    # Separate allocations, preserving the compiled graph's required aliases.
    self.recovery_state = {
      name: Tensor(np.zeros(shape, dtype=dtype), device=device).realize()
      for name, (shape, dtype, device) in self.specs.items() if name in self.state_pairs
    }
    # Capture the copies once. Buffer.copy_from dispatches each copy through
    # Python on every frame; on USB AMD this adds substantial host overhead.
    # Explicit tensor inputs retain current storage and the output aliases.
    backups = tuple(self.recovery_state.values())

    @TinyJit
    def save(*states):
      Tensor.realize(*(backup.assign(state) for backup, state in zip(backups, states, strict=True)))

    self._save_recovery_state = save
    self._recurrent = tuple(self.queues[name] for name in self.recovery_state)
    # Compile/capture during initialization, never during a live frame.
    for _ in range(3):
      save(*self._recurrent)
    Device[self.device].synchronize()

  def save_recovery_state(self):
    from tinygrad import Device
    started, cpu_started = time.monotonic(), time.thread_time()
    self._save_recovery_state(*self._recurrent)
    Device[self.device].synchronize()
    self.last_timings = getattr(self, 'last_timings', {})
    self.last_timings.update(state_checkpoint_ms=(time.monotonic() - started) * 1000,
                             state_checkpoint_cpu_ms=(time.thread_time() - cpu_started) * 1000)

  def reset_state(self):
    from tinygrad import Device, Tensor
    # Same initial zero state and buffer identities as construction; captured
    # recurrent outputs must continue to alias their original inputs.
    for name in self.state_pairs:
      tensor = self.queues[name]
      zeros = Tensor(np.zeros(tensor.shape, dtype=self.specs[name][1]), device='NPY')
      tensor._buffer().copy_from(zeros._buffer())
    Device[self.device].synchronize()

  def restore_recovery_state(self):
    from tinygrad import Device
    # Download/check only on failure. Never restore non-finite hidden state.
    for backup in self.recovery_state.values():
      if not np.isfinite(backup.numpy()).all():
        raise ValueError('invalid eGPU recovery state')
    for name, backup in self.recovery_state.items():
      self.queues[name]._buffer().copy_from(backup._buffer())
    Device[self.device].synchronize()

  def _prepare_inputs(self, progress, started, cpu_started):
    progress('input_upload')
    self.copy_inputs()
    uploaded, cpu_uploaded = time.monotonic(), time.thread_time()
    progress('warp')
    self.queues['new_img'] = self.run_warp(input_frame=self.frames, M_inv=self.transforms)
    warped, cpu_warped = time.monotonic(), time.thread_time()
    return warped, cpu_warped, {
      'input_upload_ms': (uploaded - started) * 1000,
      'input_upload_cpu_ms': (cpu_uploaded - cpu_started) * 1000,
      'warp_call_ms': (warped - uploaded) * 1000,
      'warp_call_cpu_ms': (cpu_warped - cpu_uploaded) * 1000,
    }

  def run(self):
    progress = getattr(self, 'progress', lambda stage: None)
    started, cpu_started = time.monotonic(), time.thread_time()
    ready, cpu_ready, timings = self._prepare_inputs(progress, started, cpu_started)
    progress('model_call')
    self.run_model(output_buffers=self.outputs, **self.queues)
    dispatched, cpu_dispatched = time.monotonic(), time.thread_time()
    progress('output_read')
    result = self.copy_outputs().numpy().reshape(-1)
    finished, cpu_finished = time.monotonic(), time.thread_time()
    # Call boundaries only: GPU work may finish in a later call. Do not insert
    # synchronizations that change pipelining or label these as kernel timings.
    timings.update(model_call_ms=(dispatched - ready) * 1000,
                   model_call_cpu_ms=(cpu_dispatched - cpu_ready) * 1000,
                   output_read_ms=(finished - dispatched) * 1000,
                   output_read_cpu_ms=(cpu_finished - cpu_dispatched) * 1000)
    self.last_timings = timings
    return result
