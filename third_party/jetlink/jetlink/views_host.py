"""Isolated V4.2.25 timing/forecast worker. No USB driving reply and no logging of images."""
from concurrent.futures import ThreadPoolExecutor
from time import perf_counter
import numpy as np

from jetlink import parallax_wire as px, view_wire
from openpilot.selfdrive.modeld.parallax.rev425.vision.cpu_views import SideNet, side_weights, cabin_weights, v4, SIDE_LOOKS
from openpilot.selfdrive.modeld.parallax.rev425.context.indexes import SIDE_REUSE


def timing(net, stack):
  t = perf_counter()
  answer = net(stack)
  if not np.isfinite(answer).all():
    raise ValueError('non-finite view embedding')
  return answer, (perf_counter() - t) * 1000


def paired_runner(runner):
  # This runner exists only inside the observer. Advance the history exactly once.
  from openpilot.selfdrive.modeld.parallax.runner import ParallaxRunner

  class PairedRunner(ParallaxRunner):
    live = baseline = None

    def _forecast(self, inputs, speed, audio):
      ctx = self.context
      if self.live is not None:
        self.baseline = self.live
      else:
        side, cabin = ctx.side_answer, ctx.cabin_inputs
        try:
          ctx.side_answer = ctx.cabin_inputs = None
          ref = super()._forecast(inputs, speed, audio)
          self.baseline = (ref.source_frame, ref.source_timestamp_ns, ref.curvature)
        finally:
          ctx.side_answer, ctx.cabin_inputs = side, cabin
      return super()._forecast(inputs, speed, audio)

  return PairedRunner(runner.context, runner.heads)


class ShadowViews:
  def __init__(self, spec):
    self.policy = px.HostPolicy(spec)
    self.nets = [SideNet(fn(v4.weights())) for fn in (side_weights, cabin_weights)]
    self.pool = ThreadPoolExecutor(max_workers=2, thread_name_prefix='px-view')
    self.pending = [None, None]
    self.skipped = [0, 0]
    self.failed = [0, 0]
    self.generation = 0
    self.reset()

  def reset(self):
    self.policy.reset()
    self.generation += 1
    self.images = [{}, {}]
    self.last = None
    self.ms = [None, None]

  def close(self):
    self.pool.shutdown(wait=True, cancel_futures=True)
    self.pending = [None, None]
    self.reset()

  def _step(self, i, fid, image, add):
    # One in flight per camera. Never reuse a working buffer across two calls.
    self.ms[i] = None
    if self.pending[i]:
      gen, old, job = self.pending[i]
      if job.done():
        self.pending[i] = None
        if gen == self.generation and 1 <= fid - old <= SIDE_REUSE + 1:
          try:
            answer, self.ms[i] = job.result()
            add(old, answer)
          except Exception:
            self.failed[i] += 1
    kept = self.images[i] = {k: v for k, v in self.images[i].items() if 0 < fid - k <= max(SIDE_LOOKS)}
    if image is None:
      return
    kept[fid] = image
    if self.pending[i]:
      self.skipped[i] += 1
      return
    blank = np.zeros_like(image)
    stack = np.stack([kept.get(fid - lag, blank) for lag in SIDE_LOOKS])
    self.pending[i] = self.generation, fid, self.pool.submit(timing, self.nets[i], stack)

  def predict(self, sample, traffic, row, packet):
    # Use only an independent policy and a copy of motion. Never write a host reply.
    try:
      fid = int(sample[4]) << 16 | int(sample[5])
      eof = sum(int(x) << shift for x, shift in zip(sample[6:10], (48, 32, 16, 0)))
      if self.last and (fid != self.last[0] + 1 or not 0 < eof - self.last[1] < 100000000):
        self.reset()
      self.last = fid, eof
      shadow = sample.copy()
      strips, wide, windows = view_wire.decode(fid, packet)
      shadow[px.HEADER:px.SIDE.stop] = 0
      px.add_sensors(shadow, strips, None)
      ctx = self.policy.runner.context
      self._step(0, fid, wide, ctx.add_side_answer)
      self._step(1, fid, windows, ctx.add_cabin_answer)
      prepared = self.policy.prepare(shadow, traffic)
      if prepared is None:
        raise ValueError('invalid shadow input')
      self.policy.runner.finish(row)
      return prepared[1]
    except Exception:
      self.reset()
      raise


class ShadowSink:
  """Opt-in lab observer. Pair delayed crops with their original row, after the USB reply."""
  def __init__(self, spec):
    self.shadow = ShadowViews(spec)
    self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='px-observe')
    self.job = None
    self.epoch = self.done_epoch = 0
    self.completed = self.dropped = self.errors = 0
    self.new_session()

  def new_session(self):
    self.epoch += 1
    self.previous = None
    self.latest = None

  def _evaluate(self, epoch, previous, packet):
    if epoch != self.done_epoch:
      self.shadow.reset()
      self.done_epoch = epoch
    sample, traffic, row = previous
    # Only the independent copy requests a full forecast. Never modify the driving mode.
    sample[0] = 2
    start = perf_counter()
    prediction = self.shadow.predict(sample, traffic, row, packet)
    if prediction is None or epoch != self.epoch:
      return
    self.completed += 1
    self.latest = (epoch, int(sample[4])*65536+int(sample[5]), (perf_counter()-start)*1e3,
                   prediction.acceleration, prediction.curvature)

  def offer(self, sample, traffic, row, packet):
    prev = self.previous
    self.previous = sample.copy(), traffic.copy(), row.copy()
    if not packet or prev is None:
      return
    if self.job is not None:
      if not self.job.done():
        self.dropped += 1
        return
      if self.job.exception() is not None:
        self.errors += 1
    fid = int(sample[4])*65536 + int(sample[5])
    if int(prev[0][4])*65536 + int(prev[0][5]) != fid-1:
      self.dropped += 1
      return
    self.job = self.pool.submit(self._evaluate, self.epoch, prev, bytes(packet))

  def close(self):
    self.new_session()
    self.pool.shutdown(wait=True, cancel_futures=True)
    self.shadow.close()
