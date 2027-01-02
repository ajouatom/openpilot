"""Passive local road-marking diagnostics. No control or messaging publisher."""

import base64
from collections import Counter
import ctypes
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import tempfile

from hud_protocol import read_snapshot
from lane_snapshot import WIRE, POINTS

STATUS = Path('/dev/shm/carrot-lane-observer.json')


def start_observer():
  # A disabled observer costs no additional process. Only a paired preview opts in.
  try:
    snapshot = read_snapshot()
    if snapshot and 'lane_shadow' in snapshot[1] and not os.environ.get('CARROT_LANE_DISABLED'):
      return subprocess.Popen(
        [sys.executable, '-B', str(Path(__file__).resolve()), str(os.getpid())],
        stdin=subprocess.DEVNULL,
        stdout=subprocess.DEVNULL,
        env=dict(
          os.environ,
          OPENBLAS_NUM_THREADS='1',
          OMP_NUM_THREADS='1',
          MKL_NUM_THREADS='1',
          OPENCV_OPENCL_RUNTIME='disabled',
        ),
      )
  except Exception:
    pass
  return None


def unpack(blob, cal):
  import numpy as np
  from lane_marks import X

  fid, eof, *raw = WIRE.unpack(base64.b64decode(blob, validate=True))
  data = np.asarray(raw[4:]).reshape(6, POINTS)
  x = data[0]
  if len(cal) != 3 or not np.isfinite([*cal, *raw]).all() or not np.all(np.diff(x) > 0) or x[0] > X[0] or x[-1] < X[-1]:
    raise ValueError('invalid road geometry')
  y, z, outer, edge, left = [np.interp(X, x, v) for v in data[1:]]
  return np.array([fid, eof / 1e9, 1, 0, *raw[:4], *cal, *y, *z, *(outer - y), *(edge - y), *(y - left)])


class Observer:
  def __init__(self):
    from lane_marks import Window

    self.window = Window()
    self.done = None
    self.frames = {}

  def read(self, packet, cal):
    import cv2
    import numpy as np
    from lane_marks import vision

    sent = packet['sent']
    cam = packet.get('cameras', {}).get('road')
    self.frames = {k: v for k, v in self.frames.items() if 0 <= sent - v['capture_time'] < 0.25}
    if cam and (cam['width'], cam['height'], cam['source_width'], cam['source_height']) == (384, 240, 1344, 760):
      if -0.005 <= sent - cam['capture_time'] < 0.25 and len(cam['jpeg']) <= 28000:
        self.frames[cam['frame']] = cam
    while len(self.frames) > 4:
      del self.frames[next(iter(self.frames))]
    for blob in reversed(packet.get('lane_shadow', [])[:3]):
      row = unpack(blob, cal)
      fid, stamp = int(row[0]), row[1]
      if self.done is not None and stamp <= self.done:
        continue
      frame = self.frames.pop(fid, None)
      if not frame or abs(frame['capture_time'] - stamp) >= 0.001 or not 0 <= sent - stamp < 0.25:
        continue
      buf = base64.b64decode(frame['jpeg'], validate=True)
      if len(buf) > 20480:
        return None
      image = cv2.imdecode(np.frombuffer(buf, np.uint8), cv2.IMREAD_GRAYSCALE)
      if image is None or image.shape != (240, 384):
        return None
      crop = cv2.resize(image, (526, 330), interpolation=cv2.INTER_LINEAR)[155:306]
      flags = self.window.add(row, vision(crop, row))
      self.done = stamp
      return fid, round(1000 * (sent - stamp), 2), flags
    return None


def main(parent):
  os.nice(12)
  ctypes.CDLL(None).prctl(1, signal.SIGTERM, 0, 0, 0)
  if os.getppid() != parent:
    return
  import capnp
  from lane_marks import cv2

  cv2.setNumThreads(1)
  root = Path(__file__).resolve().parents[2]
  log = capnp.load(
    str(root / 'openpilot/cereal/log.capnp'),
    imports=[str(root / 'opendbc_repo/opendbc/car'), str(root / 'openpilot/cereal'), str(root)],
  )
  temp = next(
    p.parent / 'temp'
    for p in Path('/sys/class/thermal').glob('thermal_zone*/type')
    if p.read_text().strip() == 'tj-thermal'
  )
  observer = Observer()
  counts = Counter()
  recent = []
  last = 0.0
  last_write = pause = 0.0
  active = time.monotonic()
  latest = None
  while os.getppid() == parent and time.monotonic() - active < 15:
    time.sleep(0.021)
    now = time.monotonic()
    if now < pause:
      continue
    try:
      snapshot = read_snapshot()
      if not snapshot or snapshot[0] <= last:
        continue
      last, d = snapshot
      if 'lane_shadow' not in d or now - last > 0.3:
        continue
      active = now
      if now - last_write >= 2:
        if float(temp.read_text()) >= 82000:
          pause = now + 6
          counts['thermal'] += 1
          continue
        with tempfile.NamedTemporaryFile(mode='w', dir=STATUS.parent, delete=False) as tmp:
          json.dump(dict(updated=now, counts=counts, recent=recent[-60:], last=latest), tmp)
        os.replace(tmp.name, STATUS)
        last_write = now
      counts['packets'] += 1
      if not all(d['valid'].get(k) and d['alive'].get(k) for k in ('modelV2', 'liveCalibration')):
        continue
      with log.Event.from_bytes(base64.b64decode(d['events']['modelV2'])) as ev:
        if not 0 <= d['sent'] - ev.modelV2.timestampEof / 1e9 < 0.25:
          continue
        if not 0 < ev.logMonoTime - ev.modelV2.timestampEof < 90000000:
          pause = now + 1
          counts['delay'] += 1
          continue
      with log.Event.from_bytes(base64.b64decode(d['events']['liveCalibration'])) as ev:
        if str(ev.liveCalibration.calStatus) != 'calibrated':
          continue
        cal = list(ev.liveCalibration.rpyCalib)
      result = observer.read(d, cal)
      if result is None:
        counts['unpaired'] += 1
        continue
      cost = round((time.monotonic() - now) * 1000, 3)
      latest = [now, *result, cost]
      recent.append(latest)
      recent = recent[-60:]
      counts['matched'] += 1
      if cost > 40:
        counts['slow'] += 1
        pause = now + 1
    except Exception:
      counts['invalid'] += 1
      time.sleep(0.15)


if __name__ == '__main__':
  main(int(sys.argv[1]))
