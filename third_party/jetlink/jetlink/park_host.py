"""Private post-reply observer. Only fixed numerical columns leave the worker."""
from collections import deque
import json
import os
from pathlib import Path
import queue
import shutil
import struct
import threading
import time

from jetlink import parallax_wire as px, view_wire as vw

STAMP = struct.Struct('<4sQ')
META = struct.Struct('<QQ')
ROOT = Path('/opt/carrot-jetlink/cache/owner-views425')
COLUMNS = ('fid,request,skew_ms,compute_ms,worker_ms,pred,wide,cabin,wide_fresh,cabin_fresh,wide_ms,cabin_ms,'
           'road_eof_ns,speed_mps,actual_k,signals,wire_mode,source_frame,source_ns,live_ref,base_k,views_k,delta_k,'
           'paired,jet_us,gpu_us,queue_us,usb_us,rx,bad,busy,gaps,errors')


class Recorder:
  def __init__(self, root):
    self.root = root
    self.fd = None
    self.count = 0
    self.retry = 0.

  def close(self):
    if self.fd is not None:
      fd, self.fd = self.fd, None
      os.close(fd)

  def append(self, row):
    if time.monotonic() < self.retry:
      return False
    try:
      if self.fd is None or self.count >= 1200:
        self.close()
        root = self.root
        root.mkdir(mode=0o700, exist_ok=True)
        if root.is_symlink() or root.stat().st_mode & 0o077 or root.stat().st_uid != os.getuid():
          raise OSError('private directory required')
        chunks = sorted(root.glob('pair-*.csv'), key=lambda f: f.stat().st_mtime_ns, reverse=True)
        size = 0
        for i, f in enumerate(chunks):
          size += f.stat().st_size
          if i >= 255 or size > 63 * 1024**2:
            f.unlink()
        if shutil.disk_usage(root).free < (512 if root == ROOT else 8) * 1024**2:
          raise OSError('space')
        self.fd = os.open(root / ('pair-' + os.urandom(10).hex() + '.csv'),
                          os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
        os.write(self.fd, (COLUMNS + '\n').encode())
        self.count = 0
      data = (','.join('' if x is None else str(x) for x in row) + '\n').encode('ascii')
      if os.write(self.fd, data) != len(data):
        raise OSError('short write')
      self.count += 1
      return True
    except OSError:
      self.close()
      self.retry = time.monotonic() + 10
      return False


class ParkObserver:
  def __init__(self):
    self.epoch = 0
    self.new_session()

  def new_session(self):
    self.epoch += 1
    self.last = self.tag = self.tasks = self.fid = None
    self.rx = self.bad = self.busy = self.gaps = 0

  def offer_parked(self, spec, sample, traffic, row, packet, request_id, live=None, timing=(0, 0, 0)):
    if len(packet) < STAMP.size:
      self.last = None
      return
    tag, sof = STAMP.unpack_from(packet)
    if not sof or tag != (b'DV25' if sample.any() else b'PK25'):
      self.last = None
      return
    if self.tag != tag:
      self.new_session()
      self.tag = tag
    road = tag == b'DV25'
    ref = None if live is None else (int(live.source_frame), int(live.source_timestamp_ns), float(live.curvature))
    prev = self.last
    self.last = (sof, traffic.copy(), row.copy(), request_id, sample.copy() if road else None, ref, timing)
    if len(packet) == STAMP.size:
      return
    self.rx += 1
    if prev is None or len(packet) != STAMP.size + META.size + vw.MAX_PACKET:
      self.bad += 1
      return
    if road:
      ws, duration, rtt = struct.unpack_from('<QII', packet, STAMP.size)
      eof = ws + duration
    else:
      ws, eof = META.unpack_from(packet, STAMP.size)
      rtt = 0
    views = packet[STAMP.size+META.size:]
    magic, fid, flags, _ = vw.HEADER.unpack_from(views)
    if (magic != b'PXV1' or flags != 7 or abs(prev[0]-ws) > 2000000 or
        not 0 < eof-ws < 50000000 or not 0 < sof-prev[0] < 100000000 or
        (road and (int(prev[4][4])*65536 + int(prev[4][5]) != fid or int(sample[4])*65536 + int(sample[5]) != fid+1))):
      self.bad += 1
      return
    self.gaps += int(self.fid is not None and self.fid+1 != fid)
    self.fid = fid
    if self.tasks is None:
      self.tasks = queue.Queue(2)
      threading.Thread(target=self.run, args=(self.epoch, spec, self.tasks, road), daemon=True, name='pair-views').start()
    try:
      self.tasks.put_nowait((time.monotonic(), fid, eof, prev, bytes(views), ws, rtt))
    except queue.Full:
      self.busy += 1

  def run(self, epoch, spec, tasks, road):
    from jetlink.views_host import ShadowViews, paired_runner
    path = Path('/dev/shm/px425-road.json' if road else '/dev/shm/px425-park.json')
    recorder = Recorder(ROOT if road else path.parent / 'px425-diagnostic')
    model = None
    rows = deque(maxlen=1500)
    errors = saved = pairs = forwarded = 0

    def publish():
      if epoch != self.epoch:
        return
      payload = dict(epoch=epoch, updated=time.monotonic(), rx=self.rx, bad=self.bad, busy=self.busy,
                     gaps=self.gaps, errors=errors, rows=[] if road else list(rows), skipped=model.skipped, failed=model.failed,
                     saved=saved, pairs=pairs, forwarded=forwarded, columns=COLUMNS)
      import tempfile
      with tempfile.NamedTemporaryFile(dir=path.parent, mode='w', delete=False) as fp:
        json.dump(payload, fp, separators=(',', ':'))
      os.replace(fp.name, path)

    try:
      if hasattr(os, 'nice'):
        os.nice(3)
      model = ShadowViews(spec)
      runner = model.policy.runner = paired_runner(model.policy.runner)
      while epoch == self.epoch:
        try:
          queued, fid, eof, prev, views, ws, rtt = tasks.get(timeout=.7)
        except queue.Empty:
          break
        start = time.monotonic()
        if epoch != self.epoch:
          break
        try:
          if start - queued > .12:
            self.busy += 1
            continue
          sample = prev[4] if road else px.motion(2, 0., 0., False, False, fid, eof)
          stamp = sum(int(x) << shift for x, shift in zip(sample[6:10], (48, 32, 16, 0)))
          mode = int(sample[0])
          sample[0] = 2  # copy only, never visible to the driving policy
          runner.live, runner.baseline = prev[5], None
          pred = model.predict(sample, prev[1], prev[2], views)
          end = time.monotonic()
          ctx = runner.context
          src, ts, k = (int(pred.source_frame), int(pred.source_timestamp_ns), float(pred.curvature)) if pred else (None, None, None)
          ref = runner.baseline
          match = ref is not None and ref[:2] == (src, ts)
          wide = bool(pred and runner.heads.side_used)
          cabin = bool(pred and ctx.cabin_inputs and ctx.cabin_inputs[0] is not None)
          fresh_w, fresh_c = fid-1 in ctx.side_answers, fid-1 in ctx.cabin_answers
          paired = bool(match and src == fid-1 and wide and cabin and fresh_w and fresh_c)
          if paired and epoch == self.epoch and (not road or 1 <= sample[1] <= 10):
            try:
              from tools.jetlink.study.lab.view_mix import post, MAIL
              forwarded += post(fid, stamp, ts, k, (end-queued)*1000, MAIL if road else path.parent / 'px425-mix-check')
            except Exception:
              pass
          end = time.monotonic()
          record = (fid, prev[3], round((prev[0]-ws)/1e6, 4), round((end-start)*1000, 3),
                    round((end-queued)*1000, 3), int(pred is not None), int(wide), int(cabin), int(fresh_w), int(fresh_c),
                    *[round(x, 3) if x is not None else None for x in model.ms],
                    stamp, float(sample[1]), float(sample[2]), int(sample[3]), mode, src, ts, int(prev[5] is not None),
                    float(ref[2]) if match else None, k, k-float(ref[2]) if paired else None, int(paired),
                    *prev[6], rtt, self.rx, self.bad, self.busy, self.gaps, errors)
          if epoch == self.epoch:
            rows.append(record)
            saved += recorder.append(record)
            pairs += paired
            if road and self.rx % 200 == 0:
              publish()
        except Exception:
          errors += 1
    finally:
      if model is not None:
        model.close()
      recorder.close()
      if epoch == self.epoch:
        self.tasks = None
        if model is not None:
          publish()
