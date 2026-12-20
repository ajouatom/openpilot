"""The SD fast path only reads a pinned engine into the Linux file cache."""
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'third_party/jetlink'))
from jetlink import plan_warmup as plan


@pytest.fixture
def sd(tmp_path, monkeypatch):
  root = tmp_path / 'opt/carrot-jetlink'
  cache = root / 'cache'
  (cache / 'engines').mkdir(parents=True)
  (root / 'updates').mkdir()
  for path, text in {
    'opt/carrot-jetlink/boot-update-required': 'older',
    'opt/carrot-jetlink/updater/update_host.py': 'stock',
    'sys/class/block/mmcblk0p1/ro': '1',
    'sys/class/dmi/id/bios_version': '36.4.7-gcid-42132812',
    'proc/device-tree/compatible': 'nvidia,p3768-0000+p3767-0005-super\0nvidia,tegra234\0',
    'proc/cmdline': 'root=/dev/mmcblk0p1',
    'run/carrot-storage.json': '{"state":"protected","system_read_only":true}',
  }.items():
    p = tmp_path / path
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(text)
  monkeypatch.setattr(plan, 'os', SimpleNamespace(geteuid=lambda: 1000, makedev=lambda a, b: root.stat().st_dev))
  return cache


@pytest.mark.parametrize('path,content', [
  ('opt/carrot-jetlink/updates/transaction.json', '{}'),
  ('opt/carrot-jetlink/updates/pending.json', '{}'),
  ('opt/carrot-jetlink/updater/update_host.py', '--read-cache-only'),
  ('sys/class/block/mmcblk0p1/ro', '0'),
  ('sys/class/dmi/id/bios_version', 'unknown'),
  ('proc/device-tree/compatible', 'nvidia,p3768-0000+p3767-0005-super-modified\0'),
  ('proc/cmdline', 'carrot.sdrcm=1'),
  ('run/carrot-storage.json', '{"state":"protected","system_read_only":false}'),
  ('run/carrot-storage.json', '{"state":"failed","system_read_only":true}'),
  ('run/carrot-storage.json', '{'),
])
def test_stock_only(tmp_path, sd, path, content):
  assert plan.stock_sd_ready(sd, system=tmp_path)
  (tmp_path/path).write_text(content)
  assert not plan.stock_sd_ready(sd, system=tmp_path)


def test_unsupported_or_missing_installation(tmp_path, sd, monkeypatch):
  assert not plan.stock_sd_ready(tmp_path, system=tmp_path)
  monkeypatch.setattr(plan.os, 'makedev', lambda *args: -1)
  assert not plan.stock_sd_ready(sd, system=tmp_path)
  monkeypatch.setattr(plan.os, 'makedev', lambda *args: sd.stat().st_dev)
  monkeypatch.setattr(plan.os, 'geteuid', lambda: 0)
  assert not plan.stock_sd_ready(sd, system=tmp_path)
  monkeypatch.setattr(plan.os, 'geteuid', lambda: 1000)
  (sd.parent/'boot-update-required').unlink()
  assert not plan.stock_sd_ready(sd, system=tmp_path)


def test_sidecar_and_previous_model(tmp_path, monkeypatch):
  for flag in ('O_NOFOLLOW', 'O_NONBLOCK'):
    if not hasattr(os, flag):
      monkeypatch.setattr(os, flag, 0, raising=False)
  calls = []
  monkeypatch.setattr(plan, '_read', lambda path, budget: calls.append(path))
  sha = 'a'*64
  pin = tmp_path/'pin.json'
  pin.write_text(json.dumps({'sha256': sha}))
  (tmp_path/'last-loaded.json').write_text(json.dumps({'sha256': sha, 'backend': 'trt'}))
  folder = tmp_path/'engines'
  folder.mkdir()
  engine = folder/(sha[:16]+'.trt10.3.0.Orin-sm87.plan')
  engine.write_bytes(b'test')
  meta = engine.with_suffix('.json')
  plan.warm(tmp_path, pin, early=True)
  for data in ('null', '{', '{}', ' '*65537, json.dumps({'spec': {'sha256': 'b'*64}})):
    meta.write_text(data)
    plan.warm(tmp_path, pin, early=True)
  assert not calls
  meta.write_text(json.dumps({'spec': {'sha256': sha}}))
  plan.warm(tmp_path, pin, early=True)
  assert calls == [engine]
  (tmp_path/'last-loaded.json').write_text(json.dumps({'sha256': 'b'*64, 'backend': 'trt'}))
  plan.warm(tmp_path, pin, early=True)
  assert calls == [engine]


@pytest.mark.parametrize('allowed,started,expected', [
  (True, True, ['early', 'migration', 'wait', 'approved']),
  (True, False, ['early', 'migration', 'wait', 'approved', 'normal']),
  (False, False, ['migration', 'wait', 'approved', 'normal']),
])
def test_server_approval_order(monkeypatch, allowed, started, expected):
  import runpy

  calls = []
  script = Path(__file__).with_name('server.py')
  original = Path.is_file
  monkeypatch.setattr(Path, 'is_file', lambda path: path.as_posix() == '/etc/nv_tegra_release' or original(path))
  monkeypatch.setattr(sys, 'path', list(sys.path))
  monkeypatch.setattr(sys, 'argv', [str(script), '--cache', '/opt/carrot-jetlink/cache'])
  monkeypatch.setattr(plan, 'stock_sd_ready', lambda cache: allowed)

  def read(cache, pin, *, early):
    assert cache == Path('/opt/carrot-jetlink/cache') and pin.name == 'jetson_model.json'
    calls.append('early' if early else 'normal')
    return started

  def wait():
    calls.extend(['wait', 'approved'])

  monkeypatch.setattr(plan, 'start', read)
  monkeypatch.setitem(sys.modules, 'boot_update', SimpleNamespace(wait_for_runtime=wait))
  monkeypatch.setitem(sys.modules, 'install_updates', SimpleNamespace(migrate_running_release=lambda: calls.append('migration')))
  # Stop at the first post-approval protocol import. No CUDA or real USB clients.
  monkeypatch.setitem(sys.modules, 'hud_protocol', None)
  with pytest.raises(ModuleNotFoundError, match='hud_protocol'):
    runpy.run_path(str(script), run_name='__main__')
  assert calls == expected
