# Carrot Web OBD tool: request policy, DTC decode and the obdd file queue with a fake ELM327 link.
import json
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.carrot.obd import diag
from openpilot.selfdrive.carrot.obd.elm327 import Elm
from openpilot.selfdrive.carrot.obd.obdd import Obdd
from openpilot.selfdrive.carrot.obd.tests.test_obdd import Clock, FakeLink

DTC_REPLY = '00B 0:5902FFC10100 1:2FD18A0108AAAA'  # mask FF, U0101-00 status 2F, U118A-01 status 08


@pytest.mark.parametrize('ecu,req', [(0x7E4, '220101'), (0x7D0, '22F187'), (0x7E4, '1902FF'), (0x7E4, '190A'),
                                     (0x7E3, '0100'), (0x7E3, '01A6')])
def test_reads_allowed(ecu, req):
  diag.check(ecu, req)


@pytest.mark.parametrize('ecu,req', [(0x7E4, '2E0101AA'), (0x7E4, '2F010003'), (0x7E4, '31010203'), (0x7E4, '1101'),
                                     (0x7E4, '2701'), (0x7E4, '1003'), (0x7E4, '14FFFF00'), (0x7E4, '22C00B\rATMA'),
                                     (0x7E4, '0101FF'), (0x123, '220101'), ('7E4', '220101'), (0x7E4, None)])
def test_everything_else_rejected(ecu, req):
  with pytest.raises(ValueError):
    diag.check(ecu, req)


def test_clear_needs_park_airbag_included():
  with pytest.raises(ValueError):
    diag.check(0x7E4, diag.CLEAR)
  diag.check(0x7E4, diag.CLEAR, parked=True)
  with pytest.raises(ValueError):
    diag.check(0x7D2, diag.CLEAR)
  diag.check(0x7D2, diag.CLEAR, parked=True)
  assert diag.is_parked(SimpleNamespace(gearShifter='park', standstill=True))
  assert not diag.is_parked(SimpleNamespace(gearShifter='park', standstill=False))
  assert not diag.is_parked(SimpleNamespace(gearShifter='drive', standstill=True))


def test_elm_request_refuses_before_sending():
  link = FakeLink(Clock())
  for req in ('2E0101AA', '1101', diag.CLEAR):
    with pytest.raises(ValueError):
      Elm(link).request(0x7E4, req)
  assert link.sent == []


def test_dtc_decode_and_negative_reply():
  ok, data = diag.parse(DTC_REPLY, '1902FF')
  dtcs = diag.decode(0x7E4, '1902FF', data)['dtcs']
  assert ok and [(d['code'], d['ftb'], d['status']) for d in dtcs] == [('U0101', '00', '2F'), ('U118A', '01', '08')]
  assert dtcs[0]['flags'] == ['지금 고장', '이번 운행 중 고장', '대기(미확정)', '확정', '지운 뒤 고장 있었음']
  assert diag.parse('7F1422', diag.CLEAR) == (False, '거부 22: 지금 조건에서는 안 됨')
  assert diag.parse('54', diag.CLEAR) == (True, b'')
  assert diag.decode(0x7E3, '0100', diag.parse('4100BE1FA813', '0100')[1])['supported'][:3] == [0x01, 0x03, 0x04]
  assert diag.decode(0x7E2, '22F18B', diag.parse('62F18B20241029', '22F18B')[1])['value'] == '2024-10-29'


def queue(tmp_path, parked=False, replies=None):
  clock = Clock()
  link = FakeLink(clock, **({'replies': replies} if replies is not None else {}))
  d = Obdd(link, lambda s: None, clock=clock, sleep=clock.sleep, qdir=str(tmp_path), parked=lambda: parked)
  return d, link, clock


def ask(d, tmp_path, rid, ecu, req, steps=3):
  (tmp_path / f'req_{rid}.json').write_text(json.dumps({'ecu': ecu, 'req': req}))
  for _ in range(steps):
    d.step()
    if (tmp_path / f'res_{rid}.json').exists():
      return json.loads((tmp_path / f'res_{rid}.json').read_text())
  raise AssertionError('no result')


def test_queue_round_trip_and_clear_gate(tmp_path):
  replies = {(0x7E4, '1902FF'): DTC_REPLY, (0x7E4, diag.CLEAR): '54', (0x7E4, '220101'): 'NO DATA'}
  d, link, _ = queue(tmp_path, replies=replies)
  res = ask(d, tmp_path, '01', 0x7E4, '1902FF')
  assert res['ok'] and res['hex'].startswith('FFC10100') and not (tmp_path / 'req_01.json').exists()
  res = ask(d, tmp_path, '02', 0x7E4, diag.CLEAR)
  assert not res['ok'] and 'P단' in res['error'] and diag.CLEAR not in link.sent  # obdd re-checks park itself
  res = ask(d, tmp_path, '03', 0x7E4, '2E0101AA')
  assert not res['ok'] and '2E0101AA' not in link.sent
  d.parked = lambda: True
  res = ask(d, tmp_path, '04', 0x7E4, diag.CLEAR)
  assert res['ok'] and link.sent.count(diag.CLEAR) == 1
  live = json.loads((tmp_path / 'live.json').read_text())
  assert live['state'] == 'polling' and 'time' in live and 'raw' not in live


def test_not_connected_answers_instead_of_timing_out(tmp_path):
  d, link, _ = queue(tmp_path)
  link.fail_open = 1
  d.step()  # open fails -> backoff
  res = ask(d, tmp_path, '01', 0x7E4, '1902FF', steps=1)
  assert not res['ok'] and '연결 안 됨' in res['error']


def test_watch_polls_only_that_ecu_and_expires(tmp_path):
  d, link, clock = queue(tmp_path)
  (tmp_path / 'watch.json').write_text(json.dumps({'ecu': 0x7D1}))
  for _ in range(5):
    d.step()
  assert link.sent.count('ATSH7D1') >= 1 and {'220100', '220104'} <= set(link.sent)
  (tmp_path / 'watch.json').unlink()
  n = len(link.sent)
  for _ in range(5):
    d.step()
  assert 'ATSH7D1' not in link.sent[n:]
