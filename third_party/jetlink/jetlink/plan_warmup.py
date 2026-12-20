"""Best-effort Linux page-cache warmup. Never select, deserialize or retain a plan."""
import json
import os
from pathlib import Path
import re
import stat
import threading
import time

stop = threading.Event()


def _read(path, budget):
  started = time.monotonic()
  with open(path, 'rb', buffering=0, opener=lambda p, flags: os.open(p, flags | os.O_NOFOLLOW | os.O_NONBLOCK)) as stream:
    info = os.fstat(stream.fileno())
    if not stat.S_ISREG(info.st_mode) or not 0 < info.st_size <= 1024 << 20:
      return
    buf = bytearray(1 << 20)
    count = 0
    while count < info.st_size and not stop.is_set() and time.monotonic() - started < budget:
      n = stream.readinto(buf)
      if not n:
        break
      count += n
    print(f'jetlink_boot prefetch_bytes={count} seconds={time.monotonic()-started:.3f}', flush=True)


# Linux cold-start optimization. Never open an engine for execution here.
def stock_sd_ready(cache, *, system=Path('/')):
  root = system/'opt/carrot-jetlink'
  try:
    if (cache != root/'cache' or os.geteuid() != 1000 or not (root/'boot-update-required').is_file()
        or any((root/'updates'/name).exists() for name in ('transaction.json', 'pending.json'))):
      return False
    for path in (root, cache, cache/'engines'):
      info = path.lstat()
      if not stat.S_ISDIR(info.st_mode) or info.st_dev != os.makedev(179, 17):
        return False
    if (system/'sys/class/block/mmcblk0p1/ro').read_text().strip() != '1':
      return False
    if (system/'sys/class/dmi/id/bios_version').read_text().strip() != '36.4.7-gcid-42132812':
      return False
    if b'nvidia,p3768-0000+p3767-0005-super' not in (system/'proc/device-tree/compatible').read_bytes().split(b'\0'):
      return False
    if 'carrot.sdrcm' in (system/'proc/cmdline').read_text():
      return False
    if b'--read-cache-only' in (root/'updater/update_host.py').read_bytes():
      return False  # A locally customized updater already starts its own reader.
    status = json.loads((system/'run/carrot-storage.json').read_bytes())
    return isinstance(status, dict) and status.get('state') == 'protected' and status.get('system_read_only') is True
  except (OSError, ValueError, TypeError, AttributeError, MemoryError, RecursionError):
    return False


def matches_engine(plan, sha):
  with open(plan.with_suffix('.json'), 'rb', opener=lambda p, flags: os.open(p, flags | os.O_NOFOLLOW | os.O_NONBLOCK)) as f:
    info = os.fstat(f.fileno())
    if not stat.S_ISREG(info.st_mode) or not 0 < info.st_size <= 65536:
      return False
    return json.loads(f.read(65537))['spec']['sha256'] == sha


def warm(cache, pin, budget=12., *, early=False):
  try:
    sha = json.loads(pin.read_text())['sha256']
    if not isinstance(sha, str) or not re.fullmatch('[0-9a-f]{64}', sha):
      return
    if cache.is_symlink() or (cache/'engines').is_symlink():
      return
    last = cache/'last-loaded.json'
    if last.is_symlink() or not last.is_file() or last.stat().st_size > 4096:
      return
    with open(last, 'rb', opener=lambda p, flags: os.open(p, flags | os.O_NOFOLLOW | os.O_NONBLOCK)) as stream:
      previous = json.loads(stream.read(4097))
    if not isinstance(previous, dict) or previous.get('sha256') != sha or previous.get('backend') != 'trt':
      return
    # Only the unique Orin plan for the signed pin. No fallback to another
    # model, no persistent writes, no CUDA import and no engine validation here.
    plans = list((cache/'engines').glob(sha[:16]+'.trt*.Orin-sm87.plan'))
    if len(plans) != 1 or not re.fullmatch(r'[a-f0-9]{16}\.trt[0-9.]+\.Orin-sm87\.plan', plans[0].name):
      return
    if early and not matches_engine(plans[0], sha):
      return
    if early:
      print('jetlink_boot sd_prefetch_at=%.3f' % time.monotonic(), flush=True)
    _read(plans[0], budget)
  except (OSError, ValueError, TypeError, KeyError, MemoryError, RecursionError):
    return


def start(cache, pin, *, early=False):
  try:
    threading.Thread(target=warm, args=(Path(cache), Path(pin)), kwargs={'early': early}, name='plan-warm', daemon=True).start()
    return True
  except (OSError, RuntimeError, MemoryError):
    return False
