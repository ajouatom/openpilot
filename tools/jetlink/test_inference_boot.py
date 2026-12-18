"""The fast path must not select a release, engine or arbitrary kernel module."""
import hashlib
import json
import os
from pathlib import Path
import sys
import threading

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'third_party/jetlink'))
import blink_driver as driver
from jetlink import plan_warmup
from openpilot.selfdrive.modeld.jetlink import startup


@pytest.mark.parametrize('gate', [True, False])
def test_network_wait_hint_only_for_existing_signed_jetson(gate, monkeypatch):
  commit = 'd'*40
  selected = {'source_commit': commit, 'signature': 'example'}
  monkeypatch.setattr(startup, 'selected_release', lambda *a, **kw: selected)
  field = 'usb_source_commit' if gate else 'carrot_source_commit'
  peer = {'carrot_host': 'jetson', startup.CAPABILITY: gate, field: commit}
  assert startup.same_signed_release(peer)
  assert not startup.same_signed_release(dict(peer, carrot_host='mac'))
  assert not startup.same_signed_release({**peer, field: 'a'*40})
  assert not startup.same_signed_release({**peer, field: None})
  selected['delivery'] = 'usb'
  assert not startup.same_signed_release(peer)
  selected.pop('delivery')
  selected.pop('signature')
  assert not startup.same_signed_release(peer)


@pytest.mark.skipif(not hasattr(os, 'O_NOFOLLOW'), reason='Linux Jetson')
def test_unique_model_pin_only(tmp_path, monkeypatch):
  calls = []
  monkeypatch.setattr(plan_warmup, '_read', lambda path, seconds: calls.append(path))
  pin = tmp_path/'pin'
  folder = tmp_path/'engines'
  folder.mkdir()
  plan = folder/('a'*16+'.trt10.3.0.Orin-sm87.plan')
  plan.touch()
  for value in ('{', 'null', '{"sha256":"*"}', json.dumps({'sha256': 'b'*64})):
    pin.write_text(value)
    plan_warmup.warm(tmp_path, pin)
  assert not calls
  pin.write_text(json.dumps({'sha256': 'a'*64}))
  plan_warmup.warm(tmp_path, pin)
  assert not calls
  (tmp_path/'last-loaded.json').write_text(json.dumps({'sha256': 'a'*64, 'backend': 'trt'}))
  plan_warmup.warm(tmp_path, pin)
  assert calls == [plan]
  (folder/('a'*16+'.trt10.4.0.Orin-sm87.plan')).touch()
  plan_warmup.warm(tmp_path, pin)
  assert calls == [plan]


@pytest.mark.skipif(not hasattr(os, 'O_NOFOLLOW'), reason='Linux Jetson')
def test_read_bounded_cancelled_and_no_symlinks(tmp_path, monkeypatch, capsys):
  stopped = threading.Event()
  monkeypatch.setattr(plan_warmup, 'stop', stopped)
  pin = tmp_path/'pin'
  pin.write_text(json.dumps({'sha256': 'a'*64}))
  (tmp_path/'last-loaded.json').write_text(json.dumps({'sha256': 'a'*64, 'backend': 'trt'}))
  (tmp_path/'engines').mkdir()
  plan = tmp_path/'engines'/('a'*16+'.trt10.3.0.Orin-sm87.plan')
  plan.symlink_to(pin)
  plan_warmup.warm(tmp_path, pin)
  assert not capsys.readouterr().out
  plan.unlink()
  plan.write_bytes(b'hello')
  plan_warmup.warm(tmp_path, pin)
  assert 'prefetch_bytes=5 ' in capsys.readouterr().out
  stopped.set()
  plan_warmup.warm(tmp_path, pin)
  assert 'prefetch_bytes=0 ' in capsys.readouterr().out


@pytest.mark.skipif(not hasattr(os, 'O_NOFOLLOW'), reason='Linux Jetson')
def test_untrusted_cache_must_match_pinned_bytes(tmp_path, monkeypatch):
  cache = tmp_path/'cache'
  target = tmp_path/'module'
  monkeypatch.setattr(driver, 'PEAK_CACHE', cache)
  monkeypatch.setattr(driver, 'PEAK_DIGEST', hashlib.sha256(b'pinned').hexdigest())
  assert not driver.restore_module(target)
  cache.write_bytes(b'invalid')
  assert not driver.restore_module(target) and not target.exists()
  cache.write_bytes(b'pinned')
  assert driver.restore_module(target)
  cache.write_bytes(b'changed')
  assert target.read_bytes() == b'pinned'
  cache.unlink()
  cache.symlink_to(target)
  assert not driver.restore_module(tmp_path/'untrusted')


def test_bad_header_or_source_disables_cache(tmp_path, monkeypatch):
  monkeypatch.setattr(driver.platform, 'version', lambda: '#1 SMP PREEMPT Thu Sep 18 15:08:33 PDT 2025')
  monkeypatch.setattr(driver.platform, 'machine', lambda: 'aarch64')
  assert not driver.cache_supported(tmp_path, tmp_path)
  (tmp_path/'sources.json').write_text('{}')
  assert not driver.cache_supported(tmp_path, tmp_path)


def test_pending_boot_selection_ignored_only_before_runtime_hello(monkeypatch):
  from types import SimpleNamespace as NS
  from jetlink.server.session import Session
  from server import CarrotSession
  session = object.__new__(CarrotSession)
  session.client = ''
  calls = []
  monkeypatch.setattr(Session, 'handle', lambda self, msg: calls.append(msg.msg_type))
  msg = NS(msg_type=0x4003)
  session.handle(msg)
  assert not calls
  session.client = 'connected'
  session.handle(msg)
  assert calls == [0x4003]
