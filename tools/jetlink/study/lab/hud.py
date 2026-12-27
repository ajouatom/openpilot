"""Low-priority read-only vehicle display publisher, independent of inference."""
import ctypes
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from hud_protocol import SnapshotBuilder, HEADER


def main(path, nav_map=False):
  from openpilot.common.display_scheduling import DisplayScheduler
  from openpilot.common.params import Params
  ctypes.CDLL(None).prctl(1, signal.SIGTERM, 0, 0, 0)
  if os.getppid() == 1:
    return
  def stop(*_):
    raise SystemExit
  signal.signal(signal.SIGTERM, stop)
  scheduler = DisplayScheduler(7, enabled=True)
  params = Params()
  builder = SnapshotBuilder(nav_map=nav_map)
  study = map_study = None
  nav_tap = path.with_suffix('.owner-nav')
  tap = path.with_suffix('.study')
  if nav_map:
    try:
      from tools.jetlink.study.lab.summary import opted_in
      if opted_in(params):
        tap.unlink(missing_ok=True)
        study = subprocess.Popen([sys.executable, str(Path(__file__).parent / 'device.py'), str(tap)],
                                 stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                 env={**os.environ, 'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'})
        nav_tap.unlink(missing_ok=True)
        map_study = subprocess.Popen([sys.executable, str(Path(__file__).parent / 'route_map.py'), str(nav_tap)],
                                     stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                     env={**os.environ, 'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'})
    except Exception:
      pass
  next_warning = 0.
  try:
    while True:
      start = time.monotonic()
      scheduler.update(params.get_bool('IsOnroad'))
      try:
        packet = builder.packet()
        if packet is not None:
          if study is not None and study.poll() is None and opted_in(params):
            try:
              extra = tap.read_bytes()
              if (len(extra) <= 2600 and extra.startswith(b'[') and extra.endswith(b']') and packet.endswith(b'}') and
                  len(packet)+len(extra)+32 <= 96*1024 and 0 <= time.monotonic()-json.loads(extra)[1] < .2):
                token, stamp, entry, turns = json.loads(extra)
                fields = json.dumps({'studyEntry3': [token, stamp, entry], 'turnStudy': turns}, separators=(',', ':')).encode()
                if len(packet)+len(fields) <= 96*1024:
                  packet = packet[:-1] + b',' + fields[1:]
                  if map_study is not None and map_study.poll() is None:
                    content = nav_tap.read_bytes()
                    if len(content) <= 1152 and 0 <= time.monotonic_ns()-json.loads(content)[0] <= 450_000_000:
                      suffix = b',"ownerMap413":' + content + b'}'
                      if len(packet)+len(suffix) <= 96*1024:
                        packet = packet[:-1] + suffix
            except (OSError, ValueError, IndexError, TypeError):
              pass
          temporary = path.with_suffix('.tmp')
          temporary.write_bytes(HEADER.pack(time.monotonic()) + packet)
          os.replace(temporary, path)
      except Exception as exc:
        # A transient display/size failure expires the last snapshot. Retry in
        # this low-priority worker without disturbing the active model session.
        if start >= next_warning:
          print(f'Jetlink display snapshot unavailable: {exc}', file=sys.stderr, flush=True)
          next_warning = start + 2
      time.sleep(max(0, start + .1 - time.monotonic()))
  finally:
    if study is not None:
      if study.poll() is None:
        study.terminate()
      tap.unlink(missing_ok=True)
    if map_study is not None:
      if map_study.poll() is None:
        map_study.terminate()
      nav_tap.unlink(missing_ok=True)
    builder.close()
    path.unlink(missing_ok=True)
    path.with_suffix('.tmp').unlink(missing_ok=True)
