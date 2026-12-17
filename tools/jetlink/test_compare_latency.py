"""Run from tools/jetlink with python3 -B -m unittest test_compare_latency."""
import io
import json
import subprocess
import sys
import unittest
from pathlib import Path

if __package__:
  from . import compare_latency as tool
else:
  import compare_latency as tool

KEY = dict(frame_id=0, wire_seq=4)
HOST = dict(KEY, usb=dict(zip(tool.C4, (100, 110, 190, 200))))
JET = dict(KEY, **{k: 10**17 + i * 10 for i, k in enumerate(tool.JET)},
           thread_cpu_ns=0, runqueue_wait_ns=7, cuda_elapsed_us=1.25)


def run_rows(hosts, devices):
  return list(tool.compare(map(json.dumps, hosts), map(json.dumps, devices)))


class TestCompare(unittest.TestCase):
  def test_response_before_writer_wakes(self):
    host = dict(KEY, usb=dict(zip(tool.C4, (100, 255, 240, 250))))
    row, = run_rows([host], [JET])
    self.assertEqual(row['status'], 'matched')
    self.assertEqual(row['c4']['reader_overlap_ns'], 15)
    self.assertEqual(row['c4_roundtrip_ns'], 150)

  def test_rlog_extraction_and_zero_counters(self):
    if __package__:
      from .extract_latency import sample
    else:
      from extract_latency import sample
    context = dict(HOST, aux_messages=1, note='secret', usb=dict(HOST['usb'], write_retries=0, blob='private'))
    records = [sample(json.dumps({'msg': value})) for value in (
      dict(context, event='jetlinkUsbFrame'), dict(event='runtimeTiming', component='jetlinkd', peak_sample={'context': context}))]
    self.assertEqual(records[0], records[1])
    self.assertNotIn('secret', str(records))
    self.assertNotIn('private', str(records))
    row, = run_rows(records, [JET])
    self.assertEqual(row['c4']['aux_messages'], 1)
    self.assertEqual(row['c4']['write_retries'], 0)
    self.assertIsNone(sample('{"frame_id":22611}'))

  def test_unrelated_epochs(self):
    row, = run_rows([HOST], [JET])
    self.assertEqual(row['status'], 'matched')
    self.assertEqual(row['roundtrip_residual_ns'], 30)
    self.assertEqual(row['jetson']['submit_to_sync_ns'], 10)
    self.assertEqual(row['jetson']['cuda_elapsed_us'], 1.25)
    self.assertEqual(row['jetson']['thread_cpu_ns'], 0)
    self.assertEqual(row['jetson']['runqueue_wait_ns'], 7)
    shifted = dict(JET, **{k: JET[k] - 10**17 + 1 for k in tool.JET})
    self.assertEqual(run_rows([HOST], [shifted]), [row])

  def test_complementary_peak_and_owner(self):
    first = dict(KEY, usb=dict(write_first_submit_ns=100, write_last_done_ns=110))
    last = dict(KEY, usb=dict(write_first_submit_ns=0, read_first_ns=190, read_done_ns=200))
    peak = {'component': 'jetlinkd', 'peak_sample': {'context': last}, 'frame_id': 9}
    for msg in (peak, json.dumps(peak), {'runtimeTiming': {'jetlinkd': peak}}, {'runtimeTiming.jetlinkd': peak}):
      row, = run_rows([first, first, {'msg': msg}], [JET])
      self.assertEqual(row['status'], 'matched')
      self.assertEqual(row['c4_rows'], 3)
      self.assertEqual(row['roundtrip_residual_ns'], 30)

  def test_restart(self):
    for hosts, devices in (([HOST, dict(KEY, usb={'read_done_ns': 300})], [JET]), ([HOST], [JET, JET])):
      row, = run_rows(hosts, devices)
      self.assertEqual(row['status'], 'ambiguous')
      self.assertNotIn('roundtrip_residual_ns', row)

  def test_both_ids_required(self):
    rows = run_rows([HOST], [dict(JET, wire_seq=5), dict(JET, frame_id=1)])
    self.assertEqual([r['status'] for r in rows], ['missing_jetson', 'missing_c4', 'missing_c4'])

  def test_incomplete_or_invalid(self):
    for usb, status in (({'read_done_ns': 7}, 'partial'),
                        ({'write_first_submit_ns': 9, 'read_done_ns': 7}, 'invalid_order'),
                        ({'write_first_submit_ns': 9, 'read_done_ns': 10}, 'inconsistent_timing')):
      row, = run_rows([dict(KEY, usb=usb)], [JET])
      self.assertEqual(row['status'], status)
      self.assertNotIn('roundtrip_residual_ns', row)

  def test_redaction(self):
    errors = io.StringIO()
    lines = [b'\xff', 'secret', '{}', json.dumps(dict(HOST, location='secret'))]
    row, = tool.compare(lines, [json.dumps(dict(JET, serial='secret'))], errors)
    self.assertNotIn('secret', str(row) + errors.getvalue())
    self.assertEqual(json.loads(errors.getvalue())['skipped_c4'], 3)

  @unittest.skipUnless(sys.platform == 'linux', 'Linux file descriptors')
  def test_cli_utf8(self):
    data = json.dumps(dict(HOST, note='비공개'), ensure_ascii=False).encode()
    proc = subprocess.run([sys.executable, '-B', str(Path(tool.__file__)), '/dev/stdin', '/dev/null'],
                          input=data, capture_output=True, check=True)
    self.assertEqual(json.loads(proc.stdout)['status'], 'missing_jetson')
    self.assertNotIn('비공개', proc.stdout.decode())
