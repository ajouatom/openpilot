"""CPU-only tests. The reference snapshot is deliberately not an installed Jetson server."""
import ast
import json
import os
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
import prepare_timing as prepare
with patch.dict(os.environ, JETLINK_TIMING='0'):
  import frame_timing as timing

ROOT = Path(__file__).resolve().parents[3]


def methods(path, name, names, env):
  tree = ast.parse(path.read_text())
  cls = next(x for x in tree.body if isinstance(x, ast.ClassDef) and x.name == name)
  cls.body = [x for x in cls.body if isinstance(x, ast.FunctionDef) and x.name in names]
  env.update(time=time, timing=timing)
  exec(compile('from __future__ import annotations\n' + ast.unparse(cls), str(path), 'exec'), env)
  return env[name]


class TestTiming(unittest.TestCase):
  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.folder = Path(tmp.name)
    self.rec = timing.Recorder(self.folder / 'rows')
    self.writer = patch.object(timing, '_writer', self.rec)
    self.writer.start()
    self.addCleanup(self.writer.stop)
    self.addCleanup(timing.finish)

  def test_staged_inference_and_pairing(self):
    overlay = self.folder / 'overlay'
    result = prepare.stage(ROOT, overlay, True)
    self.assertEqual(len(result['files']), 4)
    base = overlay / 'third_party/jetlink/jetlink/server'
    # Run the actual instrumented functions with a one-byte CPU fixture.
    cuda = NS(stream_sync=lambda _: None, event_destroy=lambda _: None,
              event_record=lambda ev, stream: None, check=lambda v: v, cudaSuccess=0,
              _rt=NS(cudaEventCreateWithFlags=lambda _: 1, cudaEventQuery=lambda _: (0,),
                     cudaEventElapsedTime=lambda a, b: 2.5))
    engine = methods(base / 'backends/trt/engine.py', 'TrtEngine', ['run'], dict(cudart=cuda))()
    engine.stream, engine.device_state, engine.graph_exec = 0, None, None
    engine.timer = timing.DeviceTimer(cuda)
    engine._enqueue = lambda: None
    out = NS(reshape=lambda _: [7])
    engine.outputs = {'outputs': NS(host=out)}
    proto = NS(INFER_REQ_SIZE=1, unpack_infer_req=lambda b: (22611, 0), Flag=NS(RESET_QUEUES=1, WANT_STATE=2),
               Status=NS(OK=0, NOT_READY=1, NOT_FINITE=2, BAD_SHAPE=3), Msg=NS(INFER_RESP=9),
               pack_infer_resp=lambda frame, status, *args: (frame, status))
    np = NS(uint8=1, float32=2, asarray=lambda x, dtype: x, isfinite=lambda _: True,
            all=bool, frombuffer=lambda *args: NS(reshape=lambda shape: 1))
    fixture = dict(P=proto, projection=NS(FLAG=8), np=np, SLOW_FRAME_US=1000000)
    session = methods(base / 'session.py', 'Session', ['on_infer', '_timed_infer', '_infer'], fixture)()
    spec = NS(frame_skip=4, warped_nbytes=1, warped_shape=(1,), packed_nbytes=0, packed_nelem=0)
    feedback = []
    loaded = NS(engine=engine, sha256='test', spec=spec, host_inputs={},
                queues=NS(step_into=lambda *args: None, feedback=feedback.append))
    session.host = NS(loaded=loaded, lock=threading.Lock(), frame_stats=NS(record=lambda *args: None))
    session._wanted = lambda: ('test', 4)
    session.frames = 0
    sent = []
    session._send = lambda *args: sent.append(args)
    rx = timing.Reception()
    rx.start()
    for _ in range(2):
      self.assertEqual(rx.read(lambda buf, timeout: 1, b'secret', None), 1)
    rx.finish(31, True)
    session.t = NS(timing_rx=rx)
    codec = NS(decode=None, FLAG=32)
    with patch.dict(sys.modules, {'jetlink.packed_codec': codec, 'jetlink.block_codec': codec}):
      session.on_infer(NS(seq=31, payload=memoryview(b'ab')))
    row = self.rec.pending.get_nowait()
    self.assertEqual(sent, [(9, 31, [(22611, 0), [7]])])
    self.assertEqual((len(feedback), row['rx_reads'], row['cuda_elapsed_us']), (1, 2, 2500))
    self.assertEqual((row['frame_id'], row['wire_seq']), (22611, 31))
    marks = [row[k + '_ns'] for k in ('rx_first', 'rx_done', 'dispatch', 'lock_start', 'lock', 'engine_start',
                                      'submit', 'sync', 'converted', 'finite', 'feedback', 'send_start', 'send_done')]
    self.assertEqual(marks, sorted(marks))
    self.assertNotIn('secret', json.dumps(row))
    self.assertIsNone(timing._local.row)

  def test_rejects_different_sources_and_repeat(self):
    with self.assertRaises(ValueError):
      prepare.stage(ROOT, self.folder / 'wrong')
    with self.assertRaises(ValueError):
      prepare.stage(ROOT, self.folder)
    with self.assertRaises(ValueError):
      prepare.engine('unknown')

  def test_timing_failure_preserves_io_and_gpu_sync(self):
    overlay = self.folder / 'overlay'
    prepare.stage(ROOT, overlay, True)
    path = overlay / 'third_party/jetlink/jetlink/server/backends/trt/engine.py'
    calls = []
    cuda = NS(stream_sync=lambda _: calls.append('sync'))
    engine = methods(path, 'TrtEngine', ['run'], dict(cudart=cuda))()
    engine.stream, engine.device_state, engine.graph_exec, engine.outputs = 0, None, None, {}
    engine.timer = timing.DeviceTimer(cuda)
    engine._enqueue = lambda: calls.append('enqueue')
    rx = timing.Reception()
    timing.begin(NS(), 42)
    with patch.object(timing, 'now', side_effect=OSError), patch.object(time, 'thread_time_ns', side_effect=OSError):
      rx.start()
      self.assertEqual(rx.read(lambda *_: 7, b'x', None), 7)
      rx.finish(2, True)
      self.assertEqual(engine.run(), {})
      self.assertEqual(calls, ['enqueue', 'sync'])
      with self.assertRaisesRegex(OSError, 'USB'):
        rx.read(unittest.mock.Mock(side_effect=OSError('USB')), b'x', None)
      cuda.stream_sync = unittest.mock.Mock(side_effect=RuntimeError('CUDA'))
      with self.assertRaisesRegex(RuntimeError, 'CUDA'):
        engine.run()
      timing.finish()
    self.assertEqual(rx.count, 0)

  def test_missed_sequence_never_reuses_previous_read(self):
    rx = timing.Reception()
    rx.start()
    rx.read(lambda *_: 1, b'x', None)
    rx.finish(2, False)
    rx.finish(3, True)
    self.assertNotIn('rx_first_ns', rx.take(3))
    for i in range(20):
      rx.finish(i, True)
    self.assertEqual(len(rx.rows), 8)
    self.assertEqual(rx.take(99), {})

  def test_writer_full_and_rotation(self):
    for i in range(70):
      self.rec.emit(dict(frame_id=i))
    self.assertEqual(self.rec.dropped, 6)
    self.rec.limit = 40
    self.rec._append(dict(frame_id=1234))
    self.rec._append(dict(frame_id=5678))
    self.rec._append(dict(frame_id=9012))
    self.assertIn('9012', self.rec.path.read_text())
    self.assertIn('1234', Path(str(self.rec.path) + '.1').read_text())
    self.assertEqual(self.rec.path.stat().st_mode & 0o777, 0o600)

  def test_scheduler_and_cuda_unavailable(self):
    with patch.object(timing, '_wait', return_value=None):
      timing.begin(NS(), 8)
      timing.identify(19)
      timer = timing.DeviceTimer(NS())
      timer.record(0, 0)
      timer.elapsed()
      timing.finish()
    row = self.rec.pending.get_nowait()
    self.assertNotIn('runqueue_wait_ns', row)
    self.assertNotIn('cuda_elapsed_us', row)

  def test_disable(self):
    with patch.object(timing, '_writer', None):
      timing.begin(NS(), 6)
      timing.identify(23)
      timing.finish()
    self.assertTrue(self.rec.pending.empty())


if __name__ == '__main__':
  unittest.main()
