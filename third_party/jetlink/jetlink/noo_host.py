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
    self.study = None
    try:
      from pathlib import Path as LocalPath
      if (LocalPath(__file__).resolve().parents[3] / 'STEERING_LAB').is_file():
        from tools.jetlink.study.lab.sender import Sender
      else:
        from tools.jetlink.study.sender import Sender
      self.study = Sender()
    except Exception:
      pass

  def close(self):
    if getattr(self, 'study', None) is not None:
      try:
        self.study.close()
      except Exception:
        pass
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

  def _stage_turn(self, wire, inputs):
    # Only independent CPU inputs. The two recurrent GPU taps are still
    # captured on the stock stream before it advances its state.
    if wire.shape != (px.WIRE,) or not np.isfinite(wire).all():
      raise ValueError('Invalid NOO payload')
    pixels, command = wire[px.PIXELS], wire[px.COMMAND]
    if wire[px.SPEED] < 0 or pixels.min() < 0 or pixels.max() > 65535 or not np.array_equal(pixels, np.floor(pixels)):
      raise ValueError('Invalid NOO map or speed')
    for name in ('desire', 'traffic_convention', 'action_t'):
      np.copyto(self.turn.host_input(name), inputs[name], casting='same_kind')
    self.turn.host_input('nav_map').reshape(-1)[:] = pixels.astype('<u2').view(np.uint8)
    self.turn.host_input('navigation')[:] = command
    if (np.count_nonzero(command[:-1]) == 1 and max(command[10], command[15]) == 1
        and 0 <= command[-1] <= 1 and pixels.any() and wire[px.ROUTE].any()):
      return tuple(wire[px.ROUTE]), int(np.argmax(command[:-1]))
    return None

  def _prepare(self, wire, inputs):
    side = self.px.prepare(wire[:px.MOTION], inputs['traffic_convention'])
    if wire.size == px.MOTION:
      return side  # Standard Springbock session, no turn state.
    return side, self._stage_turn(wire, inputs)

  def run_stock(self, wire, inputs):
    # Snapshot the three small bindings. A single worker owns this frame's
    # preparation, and must finish before reply, reset or buffer reuse.
    if wire.size == px.MOTION and not wire.any():
      self.px.prepare(wire, inputs['traffic_convention'].copy())
      return self.stock.run(), None
    names = ('traffic_convention',) if wire.size == px.MOTION else ('traffic_convention', 'desire', 'action_t')
    pending = self.executor.submit(self._prepare, wire, {name: inputs[name].copy() for name in names})
    try:
      outputs = self.stock.run()
      return outputs, pending.result()
    except BaseException:
      pending.exception()
      self.reset()
      raise

  def reply(self, row, wire, inputs, *, prepared=...):
    if prepared is ...:
      active = self._stage_turn(wire, inputs)
      side = self.px.prepare(wire[:px.MOTION], inputs['traffic_convention'])
    else:
      side, active = prepared
    speed, command = float(wire[px.SPEED]), wire[px.COMMAND]
    future = self.executor.submit(self.px.reply_prepared, row, side)
    try:
      self.turn.host_input('stock_outputs')[:] = row
      self.turn.host_input('view_39').reshape(-1)[:] = row[2066:18450]
      out = self.turn.run()
      if not all(np.isfinite(x).all() for x in out.values()):
        raise ValueError('Invalid NOO turn prediction')
      for key in ('state_map_features_q', 'state_navigation_features_q'):
        self.turn.host_input(key)[:] = out['next_' + key]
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
