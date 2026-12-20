"""Jetson-only v8 head. One instance per loaded stock graph."""
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import hashlib
from pathlib import Path

import numpy as np

from jetlink import parallax_wire as px
from jetlink.noo_math import curb_adjust, direct_adjust, merge


PLANS = {'turn': '08ab0ace378b356ce5be641ebb69d8a49d21daac6ded7f6a01b7378487c95d17',
         'curb': 'bd124ad673fd65e27f062a288253e376b1b76881077120119097f21ee0711aad'}


class Curb:
  def __init__(self, engine):
    self.engine = engine

  def run(self, _, feed):
    return [self.engine.infer(feed)['delta_y']]


class Policy:
  def __init__(self, spec, stock):
    from jetlink.server.backends.trt.engine import TrtEngine
    from jetlink.server.backends.trt import cudart
    self.px = px.HostPolicy(spec)
    self.stock = stock
    if stock.device_state is None:
      raise ValueError('NOO requires device state')
    with ExitStack() as stack:
      engines = {}
      for name, digest in PLANS.items():
        path = Path(__file__).resolve().with_name(name + '.plan')
        if path.is_symlink() or path.stat().st_uid or path.stat().st_mode & 0o022 or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
          raise ValueError('Invalid NOO engine ' + name)
        e = engines[name] = TrtEngine(str(path))
        stack.callback(e.close)
        for binding in e.inputs.values():
          binding.host.fill(0)
      self.turn = engines['turn']
      self.curb = Curb(engines['curb'])
      engines['curb'].warm()
      taps = []
      for key in ('state_feat_q', 'state_desire_q'):
        source, dest = stock.inputs[key], self.turn.inputs[key]
        if source.dtype != dest.dtype or source.shape != dest.shape:
          raise ValueError('Incompatible NOO recurrent state')
        taps.append((source, dest))
      self.turn.warm()
      # Capture only after warming on zero inputs. Save a device-to-device
      # snapshot before the stock engine advances its recurrent buffers.
      if self.turn.graph_exec is not None:
        cudart.graph_exec_destroy(self.turn.graph_exec)
        self.turn.graph_exec = None
      self.turn.gpu_inputs = {'state_feat_q', 'state_desire_q'}
      if not self.turn.capture_graph():
        raise RuntimeError('NOO graph capture failed')
      stock.state_taps = taps
      self.executor = stack.enter_context(ThreadPoolExecutor(1, thread_name_prefix='noo-px'))
      self.history = np.zeros(1, np.float32)
      self.reset()
      self.resources = stack.pop_all()

  def close(self):
    from jetlink.server.backends.trt import cudart
    cudart.stream_sync(self.stock.stream)
    self.stock.state_taps = ()
    self.resources.close()

  def reset(self):
    self.px.reset()
    self.last_route = None
    self.steer = 0.
    self.history.fill(0)
    for key in ('state_map_features_q', 'state_navigation_features_q'):
      self.turn.host_input(key).fill(0)

  def run_stock(self, wire, inputs):
    # expand_noo owns the request bytes for this frame. Snapshot the small
    # engine binding before TensorRT starts and drain the job even on failure.
    motion = wire[:px.MOTION]
    traffic = inputs['traffic_convention'].copy()
    if not motion.any():
      self.px.prepare(motion, traffic)
      return self.stock.run(), None
    pending = self.executor.submit(self.px.prepare, motion, traffic)
    try:
      outputs = self.stock.run()
      return outputs, pending.result()
    except BaseException:
      pending.exception()
      self.reset()
      raise

  def reply(self, row, wire, inputs, *, prepared=...):
    if wire.shape != (px.WIRE,) or not np.isfinite(wire).all():
      raise ValueError('Invalid NOO payload')
    speed = float(wire[px.SPEED])
    pixels, command = wire[px.PIXELS], wire[px.COMMAND]
    if speed < 0 or pixels.min() < 0 or pixels.max() > 65535 or not np.array_equal(pixels, np.floor(pixels)):
      raise ValueError('Invalid NOO map or speed')
    # Parallax always reads the unmodified Springbock output.
    if prepared is ...:
      # Standalone replay can still supply a precomputed stock row.
      prepared = self.px.prepare(wire[:px.MOTION], inputs['traffic_convention'])
    future = self.executor.submit(self.px.reply_prepared, row, prepared)
    try:
      for name in ('desire', 'traffic_convention', 'action_t'):
        np.copyto(self.turn.host_input(name), inputs[name], casting='same_kind')
      self.turn.host_input('stock_outputs')[:] = row
      self.turn.host_input('view_39').reshape(-1)[:] = row[2066:18450]
      self.turn.host_input('nav_map').reshape(-1)[:] = pixels.astype('<u2').view(np.uint8)
      self.turn.host_input('navigation')[:] = command
      out = self.turn.run()
      if not all(np.isfinite(x).all() for x in out.values()):
        raise ValueError('Invalid NOO turn prediction')
      for key in ('state_map_features_q', 'state_navigation_features_q'):
        self.turn.host_input(key)[:] = out['next_' + key]
      active = None
      if (np.count_nonzero(command[:-1]) == 1 and max(command[10], command[15]) == 1
          and 0 <= command[-1] <= 1 and pixels.any() and wire[px.ROUTE].any()):
        active = (tuple(wire[px.ROUTE]), int(np.argmax(command[:-1])))
      if self.last_route != active:
        self.steer = 0.
        self.history.fill(0)
      self.last_route = active
      corrected = merge(row, out['lateral_values'])
      corrected = curb_adjust(corrected, command, self.curb if active else None, self.history)
      self.steer = direct_adjust(corrected, speed, self.history[0], float(out['steering_candidate'][0, 0]), self.steer)
      if not np.isfinite(corrected).all():
        raise ValueError('Invalid NOO merged output')
    finally:
      result = future.result()
    result[:px.PREFIX] = corrected[:px.PREFIX]
    return result
