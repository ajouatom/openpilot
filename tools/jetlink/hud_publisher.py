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
  if nav_map:
    from openpilot.common.big_model_catalog import lab_active
    if lab_active():
      from tools.jetlink.study.lab.hud import main as lab_main
      return lab_main(path, nav_map)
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
  study = None
  tap = path.with_suffix('.study')
  if nav_map:
    try:
      from openpilot.common.big_model_catalog import study_active
      from openpilot.selfdrive.modeld.steering_research import collecting
      if collecting(params) and study_active():
        tap.unlink(missing_ok=True)
        study = subprocess.Popen([sys.executable, str(Path(__file__).parent / 'study/device.py'), str(tap)],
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
          if study is not None and study.poll() is None and collecting(params):
            try:
              extra = tap.read_bytes()
              if (len(extra) <= 1100 and extra.startswith(b'[') and extra.endswith(b']') and packet.endswith(b'}') and
                  len(packet)+len(extra)+32 <= 96*1024 and 0 <= time.monotonic()-json.loads(extra)[1] < .2):
                packet = packet[:-1] + b',"study426":' + extra + b'}'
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
    builder.close()
    path.unlink(missing_ok=True)
    path.with_suffix('.tmp').unlink(missing_ok=True)


if __name__ == '__main__':
  main(Path(sys.argv[1]), nav_map='--nav-map' in sys.argv[2:])
