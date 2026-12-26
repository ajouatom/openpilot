"""Owner-only shadow telemetry. No messaging, CAN, or return channel from the worker."""
from collections import deque
import csv
import json
import math
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import time

ROOT = Path('/data/ioniq5-shadow')
KNOTS = (0, 4, 6, 8, 10, 12, 15)
LAGS = (0, 1, 2, 5, 10)
COLUMNS = ('frame eof_ns publish_ns sample_ns valid speed_mps noo_k px_k wire_mode published_mode section '
           'noo_active measured_k wheel_deg steering_pressed lat_active px_steer_active model_ms publish_ms dropped '
           'server_ms roundtrip_ms missed paused noo_before_lane_k prev_enqueue_ms').split()
PACKET = struct.Struct('<4Q' + 'd' * (len(COLUMNS) - 4 + 16))
assert PACKET.size <= 512  # atomic even at POSIX minimum PIPE_BUF


def split_reply(row, prefix, original):
  """Recover normal wire semantics BEFORE either NOO history, parser or raw publication."""
  mode, accel, curvature, stop = row[prefix:prefix+4]
  ok = mode == 2 and math.isfinite(curvature) and -3.5 <= accel <= 2. and stop in (0, 1)
  raw = float(curvature) if ok else math.nan
  if original != 2 and not (original == 1 and mode == 1):
    row = row.copy()
    if original == 1 and mode == 2:
      row[prefix], row[prefix+2] = 1, 0.
    else:
      row[prefix:] = 0.
  return row, raw


def start():
  try:
    if not (ROOT/'enabled').is_file() or not Path('/TICI').is_file():
      return None
    return Recorder(ROOT)
  except Exception:
    return None


class ShadowBudget:
  """Gate only optional mode-0 forecasts. Real control requests bypass this gate."""
  def __init__(self):
    self.late = deque(maxlen=20)
    self.headroom = deque(maxlen=20)
    self.last_frame = None
    self.paused = False
    self.stable = 0
    self.strict = False

  def update(self, frame, model_ms, publish_ms, dropped):
    gap = self.last_frame is not None and frame != self.last_frame + 1
    self.last_frame = frame
    hard = gap or dropped > 0 or not (0 <= model_ms < 50 and 0 <= publish_ms < math.inf)
    self.late.append(2 if hard else int(publish_ms >= 50))
    self.headroom.append(not self.late[-1] and max(model_ms, publish_ms) < 48)
    self.stable = self.stable + 1 if self.headroom[-1] else 0
    if len(self.late) - self.late.count(0) >= 3:
      self.paused = True
    if self.paused:
      # Keep the five-second recovery after model overruns or lost frames.
      # For publication jitter require a full second without a deadline miss,
      # at least 16 frames with 2 ms spare, and headroom on the latest frame.
      self.strict |= 2 in self.late
      if self.stable >= 100 or (not self.strict and not any(self.late) and self.headroom[-1] and sum(self.headroom) >= 16):
        self.paused = self.strict = False
    return self.paused


class Recorder:
  def __init__(self, root):
    self.child = subprocess.Popen([sys.executable, '-I', '-u', str(Path(__file__).resolve()), '--record', str(root)],
                                  stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, bufsize=0)
    self.fd = self.child.stdin.fileno()
    os.set_blocking(self.fd, False)
    self.missed = 0
    self.budget = ShadowBudget()
    self.paused = False
    self.enabled = True
    self.enqueue_ms = 0.

  def record(self, msg, cs, ctrl, cc, prediction, publish_ms, dropped):
    if not self.enabled:
      return
    try:
      started = time.monotonic_ns()
      m = msg.modelV2
      px_k, original, server_ms, roundtrip_ms = prediction
      model_ms = m.modelExecutionTime * 1000.
      self.paused = self.budget.update(m.frameId, model_ms, publish_ms, dropped)
      rates, velocity, lanes = m.orientationRate.z, m.velocity.x, m.laneLineProbs
      valid = msg.valid and m.nooReadout.present and len(rates) == len(velocity) == 33 and len(lanes) == 4
      features = ([lanes[1], lanes[2]] + [a[i] for a in (rates, velocity) for i in KNOTS]) if valid else [0.] * 16
      data = PACKET.pack(m.frameId, m.timestampEof, msg.logMonoTime, time.monotonic_ns(), valid, cs.vEgo,
                         m.action.desiredCurvature, px_k, original, m.action.parallaxMode, cs.parallaxAutoState,
                         m.nooReadout.baseActive, ctrl.curvature, cs.steeringAngleDeg, cs.steeringPressed,
                         cc.latActive, ctrl.parallaxSteeringActive, model_ms, publish_ms, dropped, server_ms,
                         roundtrip_ms, self.missed, self.paused, m.nooReadout.baseAfter, self.enqueue_ms, *features)
      if os.write(self.fd, data) != len(data):
        self.enabled = False
      self.enqueue_ms = (time.monotonic_ns()-started)/1e6
    except BlockingIOError:
      self.missed += 1
      if self.missed >= 20:
        self.enabled = False
    except Exception:
      self.enabled = False


def corrected(v, history, rates, velocity, lane, weights, limit):
  # Frozen 106-term fit, target measured curvature 200 ms after publication.
  def clip(x):
    return min(8., max(-8., x))
  s = max(4., v)**2
  yaw = [[clip(r/max(1.5, u)*s) for r, u in zip(rr, uu, strict=True)] for rr, uu in zip(rates, velocity, strict=True)]
  action = [clip(h*s) for h in history]
  near, a = yaw[0], action[0]
  simple = [a] + near + [y-a for y in near] + [r*max(v, 4.) for r in rates[0]]
  delta = []
  for i in range(1, 5):
    delta += [a-action[i]] + [near[j]-yaw[i][j] for j in range(5)]
  env = [1/(1+(v/4)**2), math.tanh((v-5)/4), math.tanh((velocity[0][0]-v)/2),
         math.tanh(abs(near[2])), math.tanh(abs(near[2]-a)), min(lane)]
  key = [a] + near[:5] + delta[2::6]
  features = simple + delta + [k*e for k in key for e in env]
  residual = sum(w*min(10., max(-10., x)) for w, x in zip(weights, features, strict=True))
  return history[0] + limit*math.tanh(residual/limit)/s


class Estimator:
  def __init__(self):
    config = json.loads(Path(__file__).with_name('ioniq_shadow.json').read_bytes())
    self.weights, self.limit = config['weights'], config['max_scaled_delta']
    assert len(self.weights) == 106 and self.limit == .9
    self.rows = deque(maxlen=11)

  def step(self, data):
    frame, eof, t, _, valid, v, base = data[:7]
    if self.rows:
      prev = self.rows[-1]
      if frame != prev[0]+1 or not 0 < eof-prev[1] <= 85e6 or not 0 < t-prev[2] <= 100e6:
        self.rows.clear()
    if not (valid and 1 <= v < 38 and abs(base) < .3 and 0 <= t-eof <= 150e6 and all(map(math.isfinite, data[-16:]))):
      self.rows.clear()
      return None
    self.rows.append(data)
    if v > 10 or len(self.rows) < 11 or not 400e6 <= t-self.rows[0][2] <= 600e6:
      return None
    hist = [self.rows[-1-i] for i in LAGS]
    return corrected(v, [r[6] for r in hist], [r[-14:-7] for r in hist], [r[-7:] for r in hist],
                     data[-16:-14], self.weights, self.limit)


def worker(root):
  os.nice(10)
  if cpus := os.sched_getaffinity(0) & {0, 1, 2, 3}:
    os.sched_setaffinity(0, cpus)
  os.umask(0o077)
  estimator = Estimator()
  out = None
  flush = 0.
  try:
    while len(buf := sys.stdin.buffer.read(PACKET.size)) == PACKET.size:
      start_ns = time.monotonic_ns()
      data = PACKET.unpack(buf)
      k = estimator.step(data)
      elapsed = (time.monotonic_ns()-start_ns)/1e6
      if time.monotonic() >= flush:
        if out:
          out.flush()
          if out.tell() >= 16*1024**2:
            out.close()
            out = None
        if shutil.disk_usage(root).free < 2*1024**3 or not (root/'enabled').is_file():
          return
        if not out:
          for old in sorted(root.glob('shadow-*.csv'), key=lambda p: p.stat().st_mtime)[:-7]:
            old.unlink()
          out = (root/f'shadow-{time.time_ns()}.csv').open('x', newline='')
          writer = csv.writer(out)
          writer.writerow(COLUMNS + ['i5_k', 'worker_ms', 'queue_ms'])
        flush = time.monotonic()+1
      writer.writerow([x if math.isfinite(x) else '' for x in data[:len(COLUMNS)]] +
                      [k, round(elapsed, 5), round((start_ns-data[3])/1e6, 5)])
  finally:
    if out:
      out.close()


if __name__ == '__main__' and len(sys.argv) == 3 and sys.argv[1] == '--record':
  worker(Path(sys.argv[2]))
