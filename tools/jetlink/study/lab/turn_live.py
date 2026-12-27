"""Optional observer. Inputs arrive after inference. No control output."""
from collections import deque
import json
import math
import os
from pathlib import Path
import shutil
import struct
import tempfile
import time

import numpy as np
from openpilot.selfdrive.modeld.parallax.context.v4 import V4Context
from openpilot.selfdrive.modeld.parallax.heads.v4 import V4Head, checked_weights
from openpilot.selfdrive.modeld.parallax.runner import ParallaxRunner
from .turn_fit import Fit, T

ROW = struct.Struct('<IQB21f')
STORE = Path('/opt/carrot-jetlink/cache/owner-turnlab-v1')
DISPLAY = Path('/dev/shm/owner-turnlab-v1.json')
META = struct.Struct('<4sIQQBB8f')
LIMIT = 256 << 20


class Records:
  def __init__(self, root):
    self.root, self.next_check, self.room = root, 0., 0
    self.file = None

  def put(self, data):
    now = time.monotonic()
    if now >= self.next_check:
      self.next_check = now + 5
      self.room = 0
      self.root.mkdir(mode=0o700, exist_ok=True)
      st = self.root.stat()
      if self.root.is_symlink() or st.st_uid != os.getuid() or st.st_mode & 0o077:
        return False
      self.room = min(LIMIT - sum(p.stat().st_size for p in self.root.glob('*.bin')),
                      shutil.disk_usage(self.root).free - (1 << 30), 1 << 20)
    if self.room < len(data):
      return False
    if self.file is None or self.file.tell() >= 8 << 20:
      if self.file is not None:
        self.file.close()
      self.file = tempfile.NamedTemporaryFile(mode='wb', buffering=0, dir=self.root,
                                               prefix='trace-4211-blend8055-', suffix='.bin', delete=False)
    self.room -= len(data)
    return self.file.write(data) == len(data)


class Lab:
  def __init__(self, root=STORE, display=DISPLAY):
    # Keep the speed observer on its original V4.2.11 features across driving updates.
    weights = checked_weights(Path(__file__).with_name('parallax4211.npz').read_bytes(), '131ceca47292fd5089f25c9152b16e0a2f48c8cbd3cde3bba034a31b74c2bde5')
    self.runner = ParallaxRunner(context=V4Context(max_bridge=1, parameters=weights), heads=V4Head(parameters=weights))
    self.fit = Fit()
    self.records, self.display = Records(root), display
    self.history = deque(maxlen=36)
    self.reset()

  def reset(self):
    self.runner.reset()
    self.runner.context.rhd = False
    self.history.clear()

  def step(self, row, f, rec, stamp, *, manual_window=False):
    frame, eof, t, v, k, _, _, flags, *_ = row
    bits, angle, torque, accel, *plan = rec
    if not (0 <= t-eof < 150000000 and 0 <= v <= 15 and abs(k)<.5 and
            all(math.isfinite(x) for x in rec) and 0 <= time.monotonic()-stamp < .35):
      self.reset()
      return
    if self.history:
      i, ts, pub, *_ = self.history[-1]
      if not (frame == i+1 and 0 < eof-ts <= 85000000 and 0 < t-pub <= 100000000):
        self.reset()
    self.history.append((frame, eof, t, v, k))
    l, r = bool(flags & 1), bool(flags & 2)
    self.runner.set_blindspot(bool(flags & 4), bool(flags & 8))
    predict = len(self.history)>=33 and frame%4==0 and 1 <= v <= 15 and not (bits & 128)
    pred = self.runner.begin(frame, eof, v, k, l, r, history_only=not predict)
    grid, early, off = f[:16384].reshape(32,512), f[16384:19456].reshape(128,24), f[19456:]
    self.runner.context.finish(np.zeros(4), np.zeros((2,5)), grid, early, off)
    if pred is None or not predict:
      return
    ti, _, _, pv, _, a = pred.plan.T.astype(float)
    rate = np.gradient(np.unwrap(np.deg2rad(a)), ti)
    px = np.r_[np.interp(T, ti, rate/np.maximum(1.,pv)), np.interp(T, ti, pv)]
    vis = np.r_[grid.mean(0), grid.std(0), early.mean(0), off]
    trace = np.asarray(self.history, dtype=float)
    lag = (trace[:,2]-t)*1e-9
    hist = np.concatenate([np.interp([-.2,-.5,-1.],lag,trace[:,j]) for j in (4,3)])
    straight = np.max(abs(trace[lag>=-.55,4])) < .012
    eta, v1, v2 = self.fit.predict([v],[k],[l],[r],hist[None],vis[None],np.array([plan]),px[None],straight)
    if not (0 <= eta <= 2 and 0 <= v1 < 100 and 0 <= v2 < 100 and np.isfinite(px).all()):
      return
    saved = False
    # This file includes both axes. No assisted or mixed history, including overrides.
    if manual_window and not bits & (1 | 2 | 32 | 128):
      meta = META.pack(b'TL01',frame,eof,t,flags,bits,v,k,angle,torque,accel,eta,v1,v2)
      try:
        saved = self.records.put(meta+np.r_[hist,plan,px,vis].astype('<f4').tobytes())
      except OSError:
        pass
    with tempfile.NamedTemporaryFile('w',dir=self.display.parent,delete=False) as tmp:
      json.dump([stamp,eta,v1,v2,saved,abs(k)>=.012],tmp,allow_nan=False)
    try:
      os.replace(tmp.name,self.display)
    finally:
      Path(tmp.name).unlink(missing_ok=True)
    return eta, v1, v2, saved
