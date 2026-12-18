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


def warm(cache, pin, budget=12.):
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
    _read(plans[0], budget)
  except (OSError, ValueError, TypeError, KeyError, MemoryError):
    return


def start(cache, pin):
  try:
    threading.Thread(target=warm, args=(Path(cache), Path(pin)), name='plan-warm', daemon=True).start()
  except (OSError, RuntimeError):
    pass
