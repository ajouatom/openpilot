"""Release checks for native loading, camera resets and separate transports."""
import hashlib
import json
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.carrot.signal_display import publish_display
from openpilot.selfdrive.modeld.signal_tracking_shadow import next_delay
from tools.signal_analysis.rust_exact import runtime


def test_arm_package():
  assert hashlib.sha256(runtime.LIBRARY.read_bytes()).hexdigest() == runtime.ARM_SHA256


def test_corrupt_package_falls_back_once(tmp_path, monkeypatch):
  bad = tmp_path / 'bad.so'
  bad.write_bytes(b'invalid')
  monkeypatch.setattr(runtime, 'LIBRARY', bad)
  monkeypatch.setattr(runtime, 'sys', SimpleNamespace(platform='linux'))
  monkeypatch.setattr(runtime, 'platform', SimpleNamespace(machine=lambda: 'aarch64'))
  events = []
  obs = runtime.Observer(SimpleNamespace(exception=events.append))
  obs.reset(True)
  obs.reset(True)
  assert obs.tracker is None and obs.failed
  assert events == ['signalRustTrackerFallback']


def test_camera_reset_and_native_failure(monkeypatch):
  closed, events = [], []
  monkeypatch.setattr(runtime, 'open_native', lambda: SimpleNamespace(close=lambda: closed.append(True)))
  obs = runtime.Observer(SimpleNamespace(exception=events.append))
  obs.reset(True)
  obs.cadence.red = 100
  obs.reset(False)
  assert obs.tracker is None and closed == [True] and obs.cadence.red is None
  obs.reset(True)
  obs.disable()
  obs.reset(True)
  assert obs.tracker is None and len(closed) == 2 and len(events) == 1


def test_dim_display_without_control_vote(tmp_path):
  track = dict(id=1, box=[620, 240, 675, 260], state='green', age=0, confirmation='dim_green',
               base_state='unknown', evidence=dict(raw='unknown'))
  record = dict(tracks=[track], frame_id=42, timestamp_eof=1_000_000_000, session='test')
  control = runtime.control_record(record)
  assert control['tracks'][0]['state'] == 'unknown'
  assert 'confirmation' not in control['tracks'][0]
  out = tmp_path / 'display.json'
  publish_display(record, path=out)
  assert json.loads(out.read_text())['tracks'][0]['raw'] == 'green'
  assert track['evidence']['raw'] == 'unknown'
  track['evidence']['raw'] = 'red'
  publish_display(record, path=out)
  assert json.loads(out.read_text())['tracks'][0]['raw'] == 'red'


def test_wait_budget_only_shortens_slow_cycles():
  assert next_delay(.035, .035, True) == pytest.approx(.015)
  assert next_delay(.035, .035, False) == pytest.approx(.035)
  assert next_delay(.010, .010, True) == pytest.approx(.040)
  assert next_delay(.120, .045, True) == 0.
