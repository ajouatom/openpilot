"""Jetson runtime retention tests only operate in an isolated fixture."""
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).parent))
import install_updates
import update_host as update
from test_update_host import manifest


def make_release(root, letter):
  release = root / 'releases' / (letter * 40)
  release.mkdir(parents=True)
  (release / 'SOURCE_COMMIT').write_text(release.name)
  (release / '.bundle-sha256').write_text('c' * 64)
  (root / 'updates' / (release.name + '.tar.gz')).write_bytes(b'old')
  return release


@pytest.fixture
def installed(tmp_path, monkeypatch):
  if not sys.platform.startswith('linux'):
    pytest.skip('Linux updater filesystem semantics')
  # Match the root updater even under a group-writable SSH session.
  old_mask = os.umask(0o022)
  try:
    monkeypatch.setattr(update, 'ROOT', tmp_path)
    monkeypatch.setattr(update, 'PROTECTED_MARKER', tmp_path / 'unprotected')
    (tmp_path / 'updates').mkdir()
    new, active, backup, stale = [make_release(tmp_path, letter) for letter in 'abcd']
    (tmp_path / 'current').symlink_to(active)
    update.atomic_json(tmp_path / 'updates/previous.json', {'release': str(backup), 'last_loaded': None})
    yield tmp_path, new, active, backup, stale
  finally:
    os.umask(old_mask)


def test_before_download_preserves_candidate_current_and_fallback(installed, monkeypatch):
  root, new, active, backup, stale = installed
  monkeypatch.setattr(update, 'verify_signature', lambda m: None)
  monkeypatch.setattr(update, 'check_runtime', lambda m: None)
  def download(*a, **kwargs):
    assert not stale.exists()
    assert not (root / 'updates' / (stale.name + '.tar.gz')).exists()
    assert all(p.is_dir() and (root / 'updates' / (p.name + '.tar.gz')).is_file() for p in (new, active, backup))
    raise TimeoutError
  monkeypatch.setattr(update, 'fetch', download)
  with pytest.raises(TimeoutError):
    update.stage_manifest(manifest())


@pytest.mark.parametrize('success', [True, False])
def test_activation_retains_recovery_even_when_rejected(installed, monkeypatch, success):
  root, new, active, backup, stale = installed
  monkeypatch.setattr(update, 'verify_signature', lambda m: None)
  monkeypatch.setattr(update.subprocess, 'run', lambda *a, **kw: SimpleNamespace(returncode=3))
  monkeypatch.setattr(update.os, 'sync', lambda: None)
  def probe(release):
    assert backup.exists() and active.exists() and new == release
    if not success:
      raise ValueError('bad candidate')
  monkeypatch.setattr(update, 'probe_release', probe)
  update.atomic_json(root / 'updates/pending.json', manifest())
  update.activate()
  assert (root / 'current').resolve() == (new if success else active)
  assert Path(json.loads((root / 'updates/previous.json').read_text())['release']) == (active if success else backup)
  assert active.is_dir()
  assert backup.exists() != success
  assert stale.exists() != success
  if success:
    assert set((root / 'releases').iterdir()) == {active, new}
    assert len(list((root / 'updates').glob('*.tar.gz'))) == 2


@pytest.mark.parametrize('name', ['pending.json', 'transaction.json', 'previous.json'])
def test_incomplete_or_corrupt_update_defers_cleanup(installed, name):
  root, *_, stale = installed
  (root / 'updates' / name).write_text('{')
  update.prune_releases()
  assert stale.is_dir()


def test_links_and_unknown_files_are_never_followed(installed):
  root, new, active, backup, stale = installed
  unknown = make_release(root, 'e')
  (unknown / 'SOURCE_COMMIT').write_text(active.name)
  (root / 'releases' / ('f' * 40)).symlink_to(active)
  target = root / 'cache/models/keep.onnx'
  target.parent.mkdir(parents=True)
  target.write_text('keep')
  (stale / 'link').symlink_to(target.parent)
  archive = root / 'updates' / (stale.name + '.tar.gz')
  archive.unlink()
  archive.symlink_to(target)
  local = root / 'local-releases/private/host.tar.gz'
  local.parent.mkdir(parents=True)
  local.write_text('local')
  (root / 'updates/unknown.tar.gz').touch()
  update.prune_releases()
  update.prune_releases()
  assert not stale.exists() and unknown.is_dir() and archive.is_symlink()
  assert (root / 'releases' / ('f' * 40)).is_symlink()
  assert active.is_dir() and backup.is_dir()
  assert target.read_text() == 'keep' and local.read_text() == 'local'
  assert (root / 'updates/unknown.tar.gz').exists()


def test_cleanup_of_other_entries_continues_on_io_error(installed, monkeypatch):
  root, new, active, backup, stale = installed
  original = update.shutil.rmtree
  def remove(path):
    if path == stale:
      raise OSError('busy')
    original(path)
  remove.avoids_symlink_attacks = True
  monkeypatch.setattr(update.shutil, 'rmtree', remove)
  update.prune_releases()
  assert active.is_dir() and backup.is_dir() and stale.is_dir() and not new.exists()


def test_legacy_bootstrap_uses_signed_runtime_without_replacing_boot_gate(tmp_path, monkeypatch):
  calls = []
  monkeypatch.setattr(install_updates.subprocess, 'run', lambda args, **kw: calls.append(args))
  install_updates.schedule_release_cleanup(tmp_path)
  assert not calls
  helper = tmp_path / 'current/tools/jetlink/update_host.py'
  helper.parent.mkdir(parents=True)
  helper.touch()
  (tmp_path / 'updates').mkdir()
  (tmp_path / 'updates/previous.json').touch()
  install_updates.schedule_release_cleanup(tmp_path)
  assert len(calls) == 1
  assert calls[0][-2:] == [str(helper), 'cleanup']
  assert '--on-active=15s' in calls[0]


@pytest.mark.parametrize('unsafe', ['backup_missing', 'writable', 'indirect', 'mount'])
def test_preserve_untrusted_or_mounted_paths(installed, monkeypatch, unsafe):
  root, _, active, backup, stale = installed
  if unsafe == 'backup_missing':
    (backup / 'SOURCE_COMMIT').unlink()
  elif unsafe == 'writable':
    stale.chmod(0o777)
  elif unsafe == 'indirect':
    (root / 'current').unlink()
    (stale / 'alias').symlink_to(active)
    (root / 'current').symlink_to(stale / 'alias')
  else:
    original = Path.read_text
    monkeypatch.setattr(Path, 'read_text', lambda p: f'1 2 3 4 {stale}/nested rw' if str(p) == '/proc/self/mountinfo' else original(p))
  update.prune_releases()
  assert stale.is_dir() and active.is_dir() and backup.is_dir()
  assert (root / 'updates' / (stale.name + '.tar.gz')).is_file()
