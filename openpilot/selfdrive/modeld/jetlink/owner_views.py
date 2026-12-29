"""Opt-in, low-priority camera reader. No vehicle publisher and no image files."""
import json
import os
from pathlib import Path
import resource
import socket
import sys
import time
from collections import deque

import numpy as np

sys.path.insert(0, '/data/openpilot/third_party/jetlink')
from jetlink import park_client as pc, view_wire as vw
from msgq.visionipc import VisionIpcClient, VisionStreamType as V
from openpilot.cereal import messaging
from openpilot.common.params import Params
from tools.jetlink.study.lab.summary import opted_in
from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.selfdrive.modeld.parallax.vision.camera425 import CameraViews


def delayed(sm):
  # Measure at publication, in the same clock domain as camera EOF. Sampling
  # the current time here would add the phase offset of the research reader.
  eof = sm['modelV2'].timestampEof
  age = sm.logMonoTime['modelV2'] - eof
  return not (eof > 0 and 0 < age < 90_000_000)


def ready(pin):
  j, d = [json.loads(Path('/dev/shm/carrot-jetlink' + tail + '.json').read_text()) for tail in ('', '-model')]
  return (all(0 <= time.monotonic() - obj['updated'] < 2 for obj in (j, d))
          and j['transport'] == 'usb' and j['state'] == 'ready' and d['active'] and d['ready'] and not d.get('error')
          and j['peer']['carrot_source_commit'] == pin and j['peer'].get(vw.CAPABILITY) == 1)


def enabled(p, sm):
  cs = sm['carState']
  now = time.monotonic()
  return (str(cs.gearShifter) == 'drive' and cs.canValid and sm['deviceState'].started
          and all(sm.valid[k] and 0 <= now - sm.logMonoTime[k]*1e-9 < limit for k, limit in
                  [('carState', .15), ('modelV2', .2), ('liveCalibration', 2.), ('deviceState', 2.), ('roadCameraState', .2)])
          and str(sm['liveCalibration'].calStatus) == 'calibrated'
          and opted_in(p))


def capture(p, sm, parent, pin):
  d = DEVICE_CAMERAS[str(sm['deviceState'].deviceType), str(sm['roadCameraState'].sensor)]
  views = CameraViews(d)
  wc, cc = [VisionIpcClient('camerad', t, False) for t in (V.VISION_STREAM_WIDE_ROAD, V.VISION_STREAM_DRIVER)]
  if not wc.connect(False) or not cc.connect(False):
    return
  recent = deque(maxlen=20)
  pause_until = 0.
  di, dc = -1, None
  with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as sock:
    sock.settimeout(.5)
    sock.connect(pc.ADDRESS)
    if not pc.trusted(sock):
      return
    sock.setblocking(False)
    checked = 0.
    while os.getppid() == parent:
      buf = wc.recv(90)
      sm.update(0)
      if not enabled(p, sm) or buf is None:
        return
      if time.monotonic() - checked > .5:
        if not ready(pin):
          return
        checked = time.monotonic()
      # Stop the optional stream when the primary model misses deadlines.
      ms = sm['modelV2'].modelExecutionTime * 1000
      recent.append(ms >= 50)
      if not 0 < ms < 80 or sum(recent) >= 3:
        return
      for _ in range(4):
        try:
          if not sock.recv(128):
            return
        except BlockingIOError:
          break
      if delayed(sm):
        pause_until = time.monotonic() + .75
      if time.monotonic() < pause_until:
        # Drain without conversion while paused. Continue updating the guard
        # on each wide frame, independently of the driving model.
        cc.recv(0)
        di, dc = -1, None
        continue
      fid, sof, eof = wc.frame_id, wc.timestamp_sof, wc.timestamp_eof
      rpy = np.array(sm['liveCalibration'].rpyCalib)
      strips, wide = views.wide(buf, rpy)
      start = time.monotonic()
      while di < fid and time.monotonic() - start < .035:
        dc = cc.recv(34)
        if dc is None:
          break
        di = cc.frame_id
      windows = views.cabin(fid, di, dc, rpy)
      if windows is None or abs(cc.timestamp_sof - sof) > 2000000 or not wide.any() or not windows.any():
        continue
      sm.update(0)
      if not enabled(p, sm):
        return
      if delayed(sm):
        pause_until = time.monotonic() + .75
        continue
      if not 0 <= time.monotonic_ns() - sof < 100000000:
        continue
      try:
        sock.send(b'DV25' + pc.META.pack(sof, eof) + vw.encode(fid, strips, wide, windows))
      except BlockingIOError:
        continue


def main(parent, pin):
  resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
  os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
  os.nice(5)
  p = Params()
  sm = messaging.SubMaster(['liveCalibration', 'carState', 'roadCameraState', 'deviceState', 'modelV2'])
  while os.getppid() == parent:
    try:
      sm.update(0)
      if not enabled(p, sm) or not ready(pin):
        time.sleep(.25)
        continue
      capture(p, sm, parent, pin)
    except Exception:
      pass
    time.sleep(4.)


if __name__ == '__main__':
  main(int(sys.argv[1]), sys.argv[2])
