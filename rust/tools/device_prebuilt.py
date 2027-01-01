#!/usr/bin/env python3
"""Commit-specific executable bundles. No archive members are extracted into the live bin."""
import ctypes
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import shutil
import subprocess
import sys
import tempfile
import time
from zipfile import ZipFile

sys.path.insert(0, str(Path(__file__).resolve().parent))
import prebuilt_bundle as bundle

ROOT = Path(__file__).resolve().parents[2]
REPO = 'ajouatom/openpilot'
AGNOS = '20.8-carrot-bt1'
RESERVE = 2 << 30
LOCAL_BUILD, OFFLINE, NO_SPACE = 10, 11, 12
LOCAL_BUNDLES = Path('/data/openpilot-prebuilt')


def git(root, *args):
  return subprocess.check_output(['git', '-C', root, *args], text=True, timeout=45).strip()


def filename(head, os_version):
  if not re.fullmatch('[0-9a-f]{40}', head) or os_version != AGNOS:
    raise ValueError(f'no prebuilt is made for AGNOS {os_version}')
  return f'openpilot-bin-{head}-{os_version}-aarch64.zip'


class Offline(Exception):
  """GitHub did not answer; the same request may work later."""


class NoSpace(Exception):
  """The compiled files do not fit; a compile from nothing needs more still."""


def need_space(path, size):
  free = shutil.disk_usage(path).free
  if free < RESERVE + size:
    raise NoSpace(f'not enough free space: {free / 1e9:.1f} GB, {(RESERVE + size) / 1e9:.1f} GB needed')


def fetch(url, dest, maximum, timeout, waits=()):
  # Each wait is one more try that goes on from the bytes already here.
  for wait in (*waits, None):
    result = subprocess.run(['curl', '-q', '-fsSL', '--proto', '=https', '--proto-redir', '=https',
                             '--connect-timeout', '5', '--max-time', str(timeout), '--max-filesize', str(maximum),
                             '--speed-limit', '10000', '--speed-time', '30', '--continue-at', '-',
                             '--write-out', '%{http_code}', '--output', dest, url],
                            timeout=timeout + 5, stdout=subprocess.PIPE, text=True)
    # An HTTP error other than 404 is GitHub being busy.
    if result.returncode in (0, 63) or (result.returncode, result.stdout) == (22, '404') or wait is None:
      break
    time.sleep(wait)
  if result.returncode == 22 and result.stdout == '404':
    raise ValueError(f'GitHub has no release for this version ({url})')
  if result.returncode == 63:
    raise ValueError('unexpected download size')
  if result.returncode:
    # After the waits a compile is the shorter way, so the caller must not start over.
    raise (ValueError if waits else Offline)(f'could not download from GitHub (curl {result.returncode}, HTTP {result.stdout})')
  if not 0 < dest.stat().st_size <= maximum:
    raise ValueError('unexpected download size')


def download(temp, head, os_version):
  # Only trust the release from the configured upstream. Never derive download
  # hosts from git config or reuse a moving "latest" tag.
  name = filename(head, os_version)
  tag = f'joongyu-bin-{head}'
  metadata = temp / 'release.json'
  fetch(f'https://api.github.com/repos/{REPO}/releases/tags/{tag}', metadata, 1 << 20, 10)
  release = json.loads(metadata.read_bytes())
  if release['tag_name'] != tag or release['target_commitish'] != head or release['draft'] is not False:
    raise ValueError('release does not target this commit')
  asset = next((item for item in release['assets'] if item['name'] == name), None)
  if asset is None:
    raise ValueError(f'the release has no {name}')
  size, digest = asset['size'], asset['digest']
  if (asset['state'] != 'uploaded' or type(size) is not int or not 0 < size <= bundle.MAX_BYTES
      or not re.fullmatch('sha256:[0-9a-f]{64}', digest)):
    raise ValueError('release has no usable checksum or size')
  need_space(temp, size)
  archive = temp / name
  fetch(f'https://github.com/{REPO}/releases/download/{tag}/{name}', archive, size, 600, (0, 5, 15, 30, 30))
  with archive.open('rb') as stream:
    if archive.stat().st_size != size or 'sha256:' + hashlib.file_digest(stream, 'sha256').hexdigest() != digest:
      raise ValueError('release digest mismatch')
  return archive


def sync_dir(path):
  fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
  try:
    os.fsync(fd)
  finally:
    os.close(fd)


def write_state(path, text):
  with tempfile.NamedTemporaryFile(dir=path.parent, delete=False, mode='w') as f:
    f.write(text + '\n')
    f.flush()
    os.fsync(f.fileno())
  os.replace(f.name, path)
  sync_dir(path.parent)


def exchange(left, right):
  # Same filesystem, single directory exchange even across power loss.
  libc = ctypes.CDLL(None, use_errno=True)
  if libc.renameat2(-100, os.fsencode(left), -100, os.fsencode(right), 2):
    raise OSError(ctypes.get_errno(), 'cannot exchange runtime directories')
  sync_dir(left.parent)


def recover(rust):
  pending, previous = rust / '.prebuilt-pending', rust / '.prebuilt-previous'
  live = rust / 'bin'
  cache = rust / '.prebuilt-download'
  if cache.exists():
    shutil.rmtree(cache)
  if pending.exists():
    # Record the staged inode before the swap. An interruption on either
    # side of renameat2 must not turn a second recovery into a second swap.
    staged_inode = int(pending.read_text())
    if live.stat().st_ino == staged_inode:
      if previous.is_symlink() or not previous.is_dir():
        raise RuntimeError('missing previous runtime')
      exchange(live, previous)
    (rust / '.device-built').unlink(missing_ok=True)
    pending.unlink()
    sync_dir(rust)
    print('Recovered previous executables; rebuilding current checkout')
  if previous.exists():
    shutil.rmtree(previous)


def smoke_test(stage):
  env = dict(os.environ, LD_LIBRARY_PATH=str(stage / 'lib'))
  # Resolve required shared objects without starting any vehicle processes.
  for name in ('openpilot-launch', 'openpilot-manager', 'openpilot-carrot-recovery', 'openpilot-agnos'):
    subprocess.run(['/lib/ld-linux-aarch64.so.1', '--list', stage / name], env=env, timeout=10,
                   check=True, stdout=subprocess.DEVNULL)
  subprocess.run([stage / 'openpilot-launch', '--help'], env=env, timeout=10, check=True,
                 stdout=subprocess.DEVNULL)


def activate(root, archive, head, os_version):
  rust = root / 'rust'
  live = rust / 'bin'
  stage = rust / '.prebuilt-previous'
  pending = rust / '.prebuilt-pending'
  if (live.is_symlink() or not (live / 'signal-qcom').is_dir() or
      not os.access(live / 'openpilot-runtime-install', os.X_OK) or pending.exists() or stage.exists()):
    raise ValueError('asset preparation or earlier recovery incomplete')
  with ZipFile(archive) as z:
    need_space(rust, sum(i.file_size for i in z.infolist()))
  stage.mkdir()
  try:
    bundle.unpack(root, archive, stage, head, os_version)
    # Models, libraries, DBCs and the Git update helper are prepared by
    # device_build.sh. Hard links keep the second copy off the data budget.
    skip = set(bundle.binaries(root)) | {'.prebuilt-os'}
    shutil.copytree(live, stage, symlinks=True, copy_function=os.link, dirs_exist_ok=True,
                    ignore=lambda parent, _: skip if Path(parent) == live else set())
    write_state(stage / '.prebuilt-os', os_version)
    smoke_test(stage)
    if git(root, 'rev-parse', 'HEAD') != head:
      raise ValueError('checkout moved during download')
    for name in bundle.binaries(root):
      with (stage / name).open('rb') as f:
        os.fsync(f.fileno())
    sync_dir(stage)
    write_state(pending, str(stage.stat().st_ino))
    (rust / '.device-built').unlink(missing_ok=True)
    exchange(live, stage)
    write_state(rust / '.device-built', head)
  except Exception:
    recover(rust)
    raise


def install(root, head):
  if platform.machine() != 'aarch64' or not Path('/AGNOS').is_file():
    raise ValueError('not a comma device')
  os_version = Path('/VERSION').read_text().strip()
  if git(root, 'rev-parse', 'HEAD') != head:
    raise ValueError('checkout changed')
  if (root / 'rust/runtime-manifest.json').exists():
    raise ValueError('legacy packaged runtime needs a local migration')
  if subprocess.run(['git', '-C', root, 'diff', '--quiet', 'HEAD', '--', 'rust', 'opendbc_repo',
                     'openpilot/common'], timeout=45).returncode:
    raise ValueError('modified build inputs')
  if os.getenv('OPENPILOT_PREBUILT') == 'local':
    # The first device can test the Actions artifact without publishing a
    # release. Get the checksum independently from the build summary.
    archive = LOCAL_BUNDLES / filename(head, os_version)
    digest = os.environ.get('OPENPILOT_PREBUILT_SHA256', '')
    if (not re.fullmatch('[0-9a-f]{64}', digest) or archive.is_symlink() or not archive.is_file()
        or not 0 < archive.stat().st_size <= bundle.MAX_BYTES):
      raise ValueError('missing local prebuilt or expected checksum')
    with archive.open('rb') as stream:
      if hashlib.file_digest(stream, 'sha256').hexdigest() != digest:
        raise ValueError('local prebuilt digest mismatch')
    activate(root, archive, head, os_version)
    return
  cache = root / 'rust/.prebuilt-download'
  cache.mkdir(mode=0o700)
  try:
    archive = download(cache, head, os_version)
    activate(root, archive, head, os_version)
  finally:
    if cache.exists():
      shutil.rmtree(cache)


def main(args):
  if len(args) == 3 and args[0] == 'pack':
    source, output = map(Path, args[1:])
    head = git(ROOT, 'rev-parse', 'HEAD')
    output.mkdir(parents=True, exist_ok=True)
    bundle.pack(ROOT, source, output / filename(head, AGNOS), head, AGNOS)
  elif args == ['recover']:
    recover(ROOT / 'rust')
  elif len(args) == 2 and args[0] == 'install':
    try:
      install(ROOT, args[1])
    except Exception as e:
      print(f'Prebuilt unavailable: {e}', file=sys.stderr)
      if (ROOT / 'rust/.prebuilt-pending').exists():
        return 1
      return OFFLINE if isinstance(e, Offline) else NO_SPACE if isinstance(e, NoSpace) else LOCAL_BUILD
  else:
    raise SystemExit('expected pack SOURCE OUTPUT, install SHA or recover')
  return 0


if __name__ == '__main__':
  sys.exit(main(sys.argv[1:]))
