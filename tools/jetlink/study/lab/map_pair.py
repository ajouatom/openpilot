"""Private map A/B observer. No connection to the driving head or vehicle outputs."""
import base64
import json
from pathlib import Path
import time
import numpy as np

from openpilot.selfdrive.modeld.parallax.runner import ParallaxRunner
from openpilot.selfdrive.modeld.parallax.context.v4 import V4Context
from openpilot.selfdrive.modeld.parallax.heads.v4 import V4Head, checked_weights


class Pair(ParallaxRunner):
  def __init__(self):
    # The C4 comparison stream retains the 38-value V4.2.13 encoder.
    w = checked_weights(Path(__file__).with_name('parallax4213.npz').read_bytes(),
                        '67ed24b8aad879e168e3c4919af8f2da8743ff43b28120ef947c21ecf2beaf81')
    h = V4Head(parameters=w)
    if not h.has_nav or h.motion_mask is None or np.any(h.motion_mask):
      raise ValueError('Incompatible research input')
    super().__init__(context=V4Context(max_bridge=1, parameters=w), heads=h)
    self.reset()
    self.last = None

  def reset(self):
    super().reset()
    self.context.rhd = False
    self.last = None

  def observe(self, row, vector, feature=None):
    frame, eof, t, v, k, _, _, flags = row[:8]
    if self.last is not None:
      i,ns,pub = self.last
      if frame != i+1 or not 0 < eof-ns <= 85000000 or not 0 < t-pub <= 100000000:
        self.reset()
    if not (0 <= v <= 15 and 0 <= t-eof < 150000000 and abs(k)<.5):
      self.reset()
      return
    self.last = frame,eof,t
    self.set_blindspot(bool(flags & 4), bool(flags & 8))
    inputs = self.context.begin(frame,eof,v,k,bool(flags&1),bool(flags&2))
    try:
      if inputs is None or feature is None or not 1 <= v <= 10:
        return
      if feature.shape != (192,) or not np.isfinite(feature).all():
        return
      # One unchanged context, two predictions. Copy the plan before reusing the head.
      result = []
      for x in (None, feature):
        self.nav = x
        pred = self._forecast(inputs,v,None)
        tt,xx,yy = pred.plan[:,:3].T
        result.extend((pred.curvature, pred.acceleration, *np.interp([1.,2.,3.],tt,yy), *np.interp([1.,2.,3.],tt,xx)))
      if np.isfinite(result).all():
        return list(map(float,result))
    finally:
      self.nav = None
      self.context.finish(np.zeros(4),np.zeros((2,5)),vector[:16384].reshape(32,512),
                          vector[16384:19456].reshape(128,24),vector[19456:])


class MapTrial:
  """Independent per-session telemetry, separate from both training datasets."""
  def __init__(self, root=Path('/opt/carrot-jetlink/cache/owner-nav413')):
    self.root = root
    self.fp = None
    self.check = self.room = 0
    self.model = self.feature = None
    self.seen = self.used = self.last_active = 0

  def receive(self, item, now):
    if not item:
      self.feature = None
      if now-self.last_active>2:
        self.model = None
      return
    ts, cost, text = item
    if not (type(ts) is int and ts>0 and 0 <= cost < 180 and isinstance(text,str) and len(text)==1024):
      raise ValueError('invalid map')
    x = np.frombuffer(base64.b64decode(text,validate=True),dtype='<f4')
    if x.shape!=(192,) or not np.isfinite(x).all():
      raise ValueError('invalid features')
    if self.feature is None or ts>self.seen:
      self.feature,self.seen,self.cost = x,ts,cost
    self.last_active = now

  def observe(self, row, vector, rec, now):
    if self.feature is None or now-self.last_active>.45:
      return
    if self.model is None:
      self.model=Pair()
    age = (row[1]-self.seen)*1e-6
    choose = self.used != self.seen and 0 <= age <= 450 and rec is not None and not rec[0]&128
    start=time.perf_counter()
    result=self.model.observe(row,vector,self.feature if choose else None)
    if result is None:
      return
    ms=(time.perf_counter()-start)*1000
    self.used=self.seen
    data=[row[0],row[1],self.seen,rec[0],row[3],row[4],self.cost,round(ms,3),*result]
    self.save(data)
    return data

  def save(self, data):
    import os,shutil,tempfile
    now=time.monotonic()
    if now>=self.check:
      self.check,self.room=now+5,0
      self.root.mkdir(mode=0o700,parents=True,exist_ok=True)
      st=self.root.stat()
      if self.root.is_symlink() or st.st_uid!=os.getuid() or st.st_mode&0o077:
        return
      self.room=min((16<<20)-sum(f.stat().st_size for f in self.root.glob('*.jsonl')),
                    shutil.disk_usage(self.root).free-(1<<30),1<<20)
    payload=(json.dumps(data,allow_nan=False,separators=(',',':'))+'\n').encode()
    if self.room<len(payload):
      return
    if self.fp is None or self.fp.tell()>=(1<<20):
      if self.fp is not None:
        self.fp.close()
      self.fp=tempfile.NamedTemporaryFile('wb',dir=self.root,prefix='pair-',suffix='.jsonl',buffering=0,delete=False)
    self.room-=len(payload)
    self.fp.write(payload)
