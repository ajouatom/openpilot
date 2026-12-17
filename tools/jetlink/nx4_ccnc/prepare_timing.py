"""Build an offline overlay against the actual NX4 server. Never edit the supplied tree."""
import argparse
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory

NX4 = '66b592164ad898588e3ac69c653eda2af19523748750a129249ed723e1e4cda5'
PINNED = {
  'tools/jetlink/host_reader.py': '991b975dfb4c65c93f82711da25818981b71ef01281a65bc94a28946246b319a',
  'tools/jetlink/host_usb.py': '49609ee4a4179369d6e6e3e048ff1669854de9ec42d92ac5f764eb23c50dcba4',
  'n16-wip-abbe9fa5/jetlink/server/session.py': '975e36a680fe57a1ed6e865c3bba119903508a0ed21032d83b77295580998591',
  'n16-wip-abbe9fa5/jetlink/server/backends/trt/engine.py': '44cfa18fa841bf83c70dfeab0e53debf07675c9c7d5ff23838d86eb509762c6e',
  'n16-wip-abbe9fa5/jetlink/server/backends/trt/cudart.py': 'd4079ec3bebb889b4b2b7dce3bd5629f64e357733d75d35e2cf3fa7eb5836db1',
}


def change(source, anchor, replacement):
  if source.count(anchor) != 1:
    raise ValueError(f'unsupported Jetlink source near {anchor!r}')
  return source.replace(anchor, replacement)


def reader(source):
  source = change(source, 'class ReadAheadTransport:', '''from jetlink.server import frame_timing as timing


class ReadAheadTransport:''')
  source = change(source, '    self.thread = threading.Thread(', '''    self.timing_rx = timing.Reception() if timing._writer is not None else None
    if self.timing_rx is not None and self.bulk_input is not None:
      read = transport._read_into
      transport._read_into = lambda dest, timeout: self.timing_rx.read(read, dest, timeout)
    self.thread = threading.Thread(''')
  source = change(source, '          msg = self.transport.recv(', '''          if self.timing_rx is not None and self.timing_rx.entered is None:
            self.timing_rx.start()
          msg = self.transport.recv(''')
  return change(source, '        self._put(Message(', '''        if self.timing_rx is not None:
          self.timing_rx.finish(msg.seq, msg.msg_type == P.Msg.INFER_REQ)
        self._put(Message(''')


def session(source):
  source = change(source, 'class Session:', '''from jetlink.server import frame_timing as timing


class Session:''')
  source = change(source, '    wanted_sha, wanted_skip = self._wanted()\n    with host.lock:',
                  '''    timing.begin(self.t, msg.seq)
    try:
      self._timed_infer(host, msg)
    finally:
      timing.finish()

  def _timed_infer(self, host, msg):
    wanted_sha, wanted_skip = self._wanted()
    timing.mark("lock_start_ns")
    with host.lock:
      timing.mark("lock_ns")''')
  for line, addition, before in (
      ('      frame_id, flags = P.unpack_infer_req(msg.payload)', '      timing.identify(frame_id)', False),
      ('    outputs = loaded.engine.run()', '    timing.mark("engine_start_ns")', True),
      ('    out32 = np.asarray(out, dtype=np.float32)', '    timing.mark("converted_ns")', False),
      ('    status = P.Status.OK if np.all(np.isfinite(out32)) else P.Status.NOT_FINITE', '    timing.mark("finite_ns")', False),
      ('    total_us = int((time.perf_counter() - t0) * 1e6)', '    timing.mark("feedback_ns")', True),
      ('    send_started = time.perf_counter()', '    timing.mark("send_start_ns")', True),
      ('    send_us = int((time.perf_counter() - send_started) * 1e6)', '    timing.mark("send_done_ns")', False)):
    source = change(source, line, addition + '\n' + line if before else line + '\n' + addition)
  return source


def engine(source):
  source = change(source, 'from jetlink.server.backends.trt import cudart',
                  'from jetlink.server.backends.trt import cudart\nfrom jetlink.server import frame_timing as timing')
  source = change(source, '      self.last_gpu_us = 0', '      self.last_gpu_us = 0\n      self.timer = timing.DeviceTimer(cudart)\n      cleanup.callback(self.timer.close)')
  source = change(source, '      self.device_state.before_run()', '''      self.device_state.before_run()
    self.timer.record(self.stream, 0)''')
  source = change(source, '      self._enqueue()\n    if self.device_state is not None:', '''      self._enqueue()
    timing.mark("submit_ns")
    self.timer.record(self.stream, 1)
    if self.device_state is not None:''')
  source = change(source, '    self.last_gpu_us = int((time.perf_counter() - t0) * 1e6)',
                  '''    timing.mark("sync_ns")
    self.last_gpu_us = int((time.perf_counter() - t0) * 1e6)
    self.timer.elapsed()''')
  return change(source, '  def close(self) -> None:\n', '  def close(self) -> None:\n    self.timer.close()\n')


def digest(data):
  return hashlib.sha256(data).hexdigest()


def stage(root, output, reference=False):
  root = root.resolve(strict=True)
  output = output.resolve()
  if output.exists() or root in output.parents:
    raise ValueError('choose a new output directory outside the input tree')
  server = root / 'tools/jetlink/server.py'
  if not reference and (server.resolve() != server or digest(server.read_bytes()) != NX4):
    raise ValueError('NX4 server.py hash mismatch')
  if not reference:
    for name, expected in PINNED.items():
      path = root / name
      if path.resolve() != path or digest(path.read_bytes()) != expected:
        raise ValueError(f'NX4 source mismatch: {name}')
  prefix = 'third_party/jetlink' if reference else 'n16-wip-abbe9fa5'
  base = prefix + '/jetlink/server/'
  module = base + 'frame_timing.py'
  if (root / module).exists():
    raise ValueError('already instrumented')
  data = {module: Path(__file__).with_name('frame_timing.py').read_bytes()}
  inputs = {}
  for name, transform in [('tools/jetlink/host_reader.py', reader),
                          (base + 'session.py', session), (base + 'backends/trt/engine.py', engine)]:
    path = root / name
    if path.resolve(strict=True) != path:
      raise ValueError('expected regular source files')
    raw = path.read_bytes()
    inputs[name] = digest(raw)
    data[name] = transform(raw.decode('utf-8').replace('\r\n', '\n')).encode()
  manifest = dict(reference=reference, server=digest(server.read_bytes()), originals=inputs,
                  files={k: digest(v) for k, v in data.items()})
  with TemporaryDirectory(dir=output.parent) as tmp:
    overlay = Path(tmp) / 'overlay'
    for name, value in data.items():
      compile(value, name, 'exec')
      dest = overlay / name
      dest.parent.mkdir(parents=True, exist_ok=True)
      dest.write_bytes(value)
    (overlay / 'timing-manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    overlay.rename(output)
  return manifest


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('source', type=Path)
  parser.add_argument('output', type=Path)
  parser.add_argument('--reference', action='store_true', help='offline vendor-source tests only')
  args = parser.parse_args()
  print(json.dumps(stage(args.source, args.output, args.reference), indent=2))
