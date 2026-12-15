"""Prepare and register the offline N16 KR T6w5 engine on a parked Jetson."""

import argparse
from contextlib import contextmanager
import hashlib
from importlib.util import find_spec
import json
import os
from pathlib import Path
import re
import shutil
import stat
import subprocess
import tempfile


MODEL_ID = 'n16-kr-t6w5'
SPEC = json.loads(Path(__file__).with_name('spec.json').read_text(encoding='utf-8'))
SHA = SPEC['sha256']
CURRENT = Path('/opt/carrot-jetlink/current')
DEFAULT_CACHE = CURRENT.parent / 'cache'
RUNTIME_DIR = 'n16-wip-abbe9fa5'
SERVER_SHA = '6aac030c0cde72dcb49c5ff15e743468f343fc240030b763f08cd21e0cb85bc5'
# The NX4 release adds the CCNC lane auxiliary handler to the V8 server.
CCNC_SERVER_SHA = '66b592164ad898588e3ac69c653eda2af19523748750a129249ed723e1e4cda5'
CCNC_AUX_SHA = 'acbe9f5c8be75e498c12afae793e59455f0f76dad92e58d962de65b88beb08b0'
INSTALL_LOCK = Path('/run/lock/carrot-n16-v8-install.lock')
PLAN = 'engine.plan'
METADATA = 'engine.json'
BLOCK = 4 << 20
DISK_RESERVE = 256 << 20


@contextmanager
def install_lock():
  import fcntl

  # Only root creates the shared file so the V8 installer can open it in /run/lock.
  flags = os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK
  if os.geteuid() == 0:
    flags |= os.O_CREAT
  try:
    fd = os.open(INSTALL_LOCK, flags, 0o644)
  except FileNotFoundError as error:
    raise RuntimeError(f'Cannot open {INSTALL_LOCK}. Use sudo to create the shared V8 lock.') from error
  try:
    if not stat.S_ISREG(os.fstat(fd).st_mode):
      raise RuntimeError(f'Shared V8 lock is not a regular file: {INSTALL_LOCK}')
    try:
      fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as error:
      raise RuntimeError(f'Another N16 installer holds {INSTALL_LOCK}. Retry after it exits.') from error
    yield
  finally:
    os.close(fd)


@contextmanager
def open_regular(path):
  def open_no_follow(name, flags):
    return os.open(name, flags | getattr(os, 'O_NOFOLLOW', 0) | getattr(os, 'O_NONBLOCK', 0))

  with open(path, 'rb', opener=open_no_follow) as stream:
    if not stat.S_ISREG(os.fstat(stream.fileno()).st_mode):
      raise ValueError(f'Expected a regular file: {path}')
    yield stream


def file_identity(path, destination=None, expected_size=None):
  digest = hashlib.sha256()
  with open_regular(path) as source:
    size = os.fstat(source.fileno()).st_size
    if size <= 0 or (expected_size is not None and size != expected_size):
      raise ValueError(f'Unexpected size for {path}')
    copied = 0
    while block := source.read(BLOCK):
      copied += len(block)
      if copied > size:
        raise ValueError(f'{path.name} grew while being read')
      digest.update(block)
      if destination is not None:
        destination.write(block)
    if copied != size:
      raise ValueError(f'{path.name} changed size while being read')
  return {'sha256': digest.hexdigest(), 'nbytes': size}


def verify_model(path, destination=None):
  identity = file_identity(path.resolve(strict=True), destination, SPEC['nbytes'])
  if identity['sha256'] != SHA:
    raise ValueError('ONNX does not match the APK .87 model SHA-256')


def require_parked_service(stopped_at=None):
  result = subprocess.run(['systemctl', 'show', 'carrot-jetlink.service', '-p', 'LoadState', '-p', 'ActiveState',
                           '-p', 'InactiveEnterTimestampMonotonic'],
                          check=True, capture_output=True, text=True, timeout=5)
  state = dict(line.split('=', 1) for line in result.stdout.splitlines() if '=' in line)
  timestamp = state.get('InactiveEnterTimestampMonotonic', '')
  if state.get('LoadState') != 'loaded' or state.get('ActiveState') != 'inactive' or not timestamp.isdecimal():
    raise RuntimeError('Run with carrot-jetlink.service stopped on the parked Jetson')
  if stopped_at is not None and timestamp != stopped_at:
    raise RuntimeError('carrot-jetlink.service changed state during maintenance. Stop it and retry.')
  return timestamp


def active_runtime():
  release = CURRENT.resolve(strict=True)
  server = release / 'tools/jetlink/server.py'
  digest = file_identity(server)['sha256'] if server.resolve(strict=True) == server else None
  if digest == CCNC_SERVER_SHA:
    aux = server.with_name('ccnc_lane_aux.py')
    if aux.resolve() != aux or not aux.is_file() or file_identity(aux)['sha256'] != CCNC_AUX_SHA:
      raise RuntimeError(f'Unexpected CCNC lane auxiliary module: {aux}')
  elif digest != SERVER_SHA:
    raise RuntimeError(f'Active JetLink server does not match V8 patched.py or pinned NX4 release: {server}')
  directory = release / RUNTIME_DIR
  package = directory / 'jetlink/__init__.py'
  if package.resolve(strict=True) != package or not package.is_file():
    raise RuntimeError(f'Unexpected V8 runtime package path: {package}')
  return directory


def require_maintenance_window(stopped_at, directory):
  if active_runtime() != directory:
    raise RuntimeError('Active JetLink runtime changed during maintenance. Check current and retry.')
  require_parked_service(stopped_at)


def runtime():
  directory = active_runtime()
  package = directory / 'jetlink/__init__.py'
  module_spec = find_spec('jetlink')
  if not module_spec or not module_spec.origin or Path(module_spec.origin).resolve() != package:
    raise RuntimeError(f'Set PYTHONPATH to {CURRENT / RUNTIME_DIR} for the active V8 runtime')
  import jetlink

  imported_path = getattr(jetlink, '__file__', None)
  if not imported_path or Path(imported_path).resolve() != package:
    raise RuntimeError(f'Imported JetLink package differs from the active V8 runtime: {imported_path}')
  from jetlink.server.backends.trt import TrtBackend

  backend = TrtBackend()
  tag = backend.tag()
  if not re.fullmatch(r'trt10\.[0-9]+\.[0-9]+(?:\.[0-9]+)?\.Orin-sm87', tag):
    raise RuntimeError(f'Expected the Orin TensorRT 10 cache tag, got {tag!r}')
  return backend, tag, directory


def require_disk_space(directory, scratch_bytes):
  free = shutil.disk_usage(directory).free
  required = scratch_bytes + DISK_RESERVE
  if free < required:
    raise OSError(f'Insufficient disk space at {directory}: need {required} bytes, have {free} bytes')


def exercise(backend, path):
  import numpy as np
  from jetlink.queues import make_queues
  from jetlink.server.session import _check_shapes
  from jetlink.spec import ModelSpec

  spec = ModelSpec.from_dict(SPEC)
  engine = backend.load(path)
  try:
    _check_shapes(engine, spec)
    engine.configure_state_feedback(spec.state_pairs)
    inputs = {name: engine.host_input(name) for name in engine.inputs}
    queues = make_queues(spec, inputs, getattr(engine, 'device_state', None))
    warped = np.zeros(spec.warped_shape, dtype=np.uint8)
    packed = np.zeros(spec.packed_nelem, dtype=np.float32)
    queues.step_into(warped, packed, inputs)
    engine.warm()
    queues.reset()
    for value in (0, 127, 255):
      warped.fill(value)
      queues.step_into(warped, packed, inputs)
      queues.feedback(engine.run())
  finally:
    engine.close()


def write_metadata(path, metadata):
  with path.open('w', encoding='utf-8') as stream:
    json.dump(metadata, stream, indent=2, allow_nan=False)
    stream.write('\n')
    stream.flush()
    os.fchmod(stream.fileno(), 0o644)
    os.fsync(stream.fileno())


def read_metadata(path):
  with open_regular(path) as stream:
    try:
      metadata = json.load(stream)
    except ValueError as error:
      raise ValueError(f'Invalid engine metadata JSON at {path}: {error}') from error
  if not isinstance(metadata, dict):
    raise ValueError(f'Expected an engine metadata object at {path}')
  return metadata


def sync_directory(path):
  fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
  try:
    os.fsync(fd)
  finally:
    os.close(fd)


def prepare(model, output):
  with install_lock():
    stopped_at = require_parked_service()
    if os.path.lexists(output):
      raise FileExistsError(f'Preparation output already exists: {output}')
    # Budget for the staged ONNX, a patched ONNX, and a plan of comparable size.
    require_disk_space(output.parent, 3 * SPEC['nbytes'])
    backend, tag, directory = runtime()
    from jetlink.server.backends.trt.build import build_engine
    from jetlink.spec import spec_from_onnx

    with tempfile.TemporaryDirectory(dir=output.parent, prefix='.t6w5-prepare-') as temporary:
      work = Path(temporary)
      staged_model = work / 'n16_t6w5_noo2.onnx'
      with staged_model.open('wb') as target:
        verify_model(model, target)
      derived = spec_from_onnx(str(staged_model), frame_skip=SPEC['frame_skip'], sha256=SHA, nbytes=SPEC['nbytes'])
      if derived.to_dict() != SPEC:
        raise ValueError('ONNX does not match the pinned T6w5 tensor contract')

      bundle = work / 'bundle'
      bundle.mkdir()
      plan = bundle / PLAN

      def report(stage, progress, detail):
        print(f'{stage} {progress:.0%} {detail}', flush=True)

      require_maintenance_window(stopped_at, directory)
      build_engine(staged_model, plan, workspace=1 << 30, optimization_level=1, report=report)
      require_maintenance_window(stopped_at, directory)
      exercise(backend, plan)
      sidecar = bundle / METADATA
      metadata = read_metadata(sidecar)
      metadata.update(model_id=MODEL_ID, cache_tag=tag, plan=file_identity(plan), spec=SPEC)
      write_metadata(sidecar, metadata)
      sync_directory(bundle)
      require_maintenance_window(stopped_at, directory)
      if os.path.lexists(output):
        raise FileExistsError(f'Preparation output already exists: {output}')
      bundle.rename(output)
      sync_directory(output.parent)


def read_prepared(bundle, tag):
  metadata = read_metadata(bundle / METADATA)
  if (metadata.get('model_id') != MODEL_ID or metadata.get('backend') != 'trt'
      or metadata.get('cache_tag') != tag or metadata.get('spec') != SPEC):
    raise ValueError('Prepared engine metadata does not match T6w5 and this TensorRT runtime')
  identity = metadata.get('plan')
  if (not isinstance(identity, dict) or identity.keys() != {'nbytes', 'sha256'}
      or type(identity['nbytes']) is not int or identity['nbytes'] <= 0
      or not isinstance(identity['sha256'], str) or not re.fullmatch(r'[0-9a-f]{64}', identity['sha256'])):
    raise ValueError('Invalid prepared plan identity')
  return metadata


def publish_plan(staged, target, identity):
  try:
    os.link(staged, target)
  except FileExistsError:
    if (target.is_symlink() or not target.is_file() or target.stat().st_size != identity['nbytes']
        or file_identity(target) != identity):
      raise FileExistsError(f'A different plan already exists at {target}') from None


def publish_metadata(staged, target, metadata):
  try:
    os.link(staged, target)
  except FileExistsError:
    check_existing_metadata(target, metadata)


def check_existing_metadata(target, metadata):
  try:
    existing = read_metadata(target)
  except (OSError, ValueError) as error:
    raise FileExistsError(f'Conflicting engine sidecar at {target}: {error}') from error
  if existing != metadata:
    raise FileExistsError(f'Different metadata already exists at {target}')


def install(bundle, cache):
  with install_lock():
    stopped_at = require_parked_service()
    backend, tag, directory = runtime()
    metadata = read_prepared(bundle, tag)
    identity = metadata['plan']
    engines = cache / 'engines'
    stem = f'{SHA[:16]}.{tag}'
    target_plan = engines / f'{stem}.plan'
    target_meta = engines / f'{stem}.json'
    require_disk_space(engines, identity['nbytes'])
    with tempfile.TemporaryDirectory(dir=engines, prefix='tmp-t6w5-install-') as temporary:
      plan = Path(temporary) / PLAN
      with plan.open('wb') as stream:
        copied = file_identity(bundle / PLAN, stream, expected_size=identity['nbytes'])
        if copied != identity:
          raise ValueError('Prepared TensorRT plan failed its SHA-256 check')
        stream.flush()
        os.fchmod(stream.fileno(), 0o644)
        os.fsync(stream.fileno())
      require_maintenance_window(stopped_at, directory)
      exercise(backend, plan)
      sidecar = Path(temporary) / METADATA
      write_metadata(sidecar, metadata)
      if os.path.lexists(target_meta):
        if target_plan.is_symlink() or not target_plan.is_file():
          raise FileExistsError(f'Existing engine sidecar has no usable plan at {target_meta}')
        check_existing_metadata(target_meta, metadata)
      require_maintenance_window(stopped_at, directory)
      publish_plan(plan, target_plan, identity)
      sync_directory(engines)
      # HELLO inventory only sees the plan after the sidecar is linked.
      require_maintenance_window(stopped_at, directory)
      publish_metadata(sidecar, target_meta, metadata)
      sync_directory(engines)
    return target_plan


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  commands = parser.add_subparsers(dest='operation', required=True)
  verify = commands.add_parser('verify', help='check the original ONNX size and SHA-256')
  verify.add_argument('model', type=Path)
  build = commands.add_parser('prepare', help='build and check the engine in a new offline bundle')
  build.add_argument('model', type=Path)
  build.add_argument('output', type=Path)
  register = commands.add_parser('install', help='check and register the prepared plan in the Jetson cache')
  register.add_argument('bundle', type=Path)
  register.add_argument('--cache', type=Path, default=DEFAULT_CACHE)
  args = parser.parse_args()
  try:
    if args.operation == 'verify':
      verify_model(args.model)
      print(f'{MODEL_ID}: {SPEC["nbytes"]} bytes, SHA-256 {SHA}')
    elif args.operation == 'prepare':
      prepare(args.model, args.output)
      print(f'Prepared {args.output}')
    else:
      print(f'Installed {install(args.bundle, args.cache)}')
  except (AttributeError, FloatingPointError, ImportError, KeyError, OSError, RuntimeError, TypeError, ValueError,
          subprocess.SubprocessError) as error:
    parser.exit(1, f'{error}\n')
  except KeyboardInterrupt:
    parser.exit(130, 'Interrupted. See README.md for service restoration and retry steps.\n')


if __name__ == '__main__':
  main()
