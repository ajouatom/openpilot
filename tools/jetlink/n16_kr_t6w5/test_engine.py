import fcntl
import hashlib
from importlib.machinery import ModuleSpec
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, patch

from tools.jetlink.n16_kr_t6w5 import engine


class EngineInstallTest(unittest.TestCase):
  def setUp(self):
    self.work = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.lock = self.work / 'carrot-n16-v8-install.lock'
    self.lock.touch()
    self.enterContext(patch.object(engine, 'INSTALL_LOCK', self.lock))
    self.bundle = self.work / 'bundle'
    self.bundle.mkdir()
    self.bundle_plan = self.bundle / engine.PLAN
    self.bundle_plan.write_bytes(b'T6w5 test plan')
    self.tag = 'trt10.3.0.Orin-sm87'
    self.meta = {
      'model_id': engine.MODEL_ID, 'backend': 'trt', 'cache_tag': self.tag,
      'plan': engine.file_identity(self.bundle_plan), 'spec': engine.SPEC,
      'trt_version': '10.3.0', 'device': 'Orin-sm87', 'fp16': True, 'build_seconds': 180.2,
    }
    self.write_bundle_metadata()
    self.cache = self.work / 'cache'
    engines = self.cache / 'engines'
    engines.mkdir(parents=True)
    self.last_loaded = self.cache / 'last-loaded.json'
    self.last_loaded.write_bytes(b'V8 selection')
    self.v8_plan = engines / f'82c9330e32bee390.{self.tag}.plan'
    self.v8_plan.write_bytes(b'V8 plan')
    self.v8_sidecar = self.v8_plan.with_suffix('.json')
    self.v8_sidecar.write_bytes(b'V8 metadata')
    stem = f'{engine.SHA[:16]}.{self.tag}'
    self.target = engines / f'{stem}.plan'
    self.sidecar = engines / f'{stem}.json'
    self.systemctl = self.enterContext(patch.object(engine.subprocess, 'run', return_value=self.service_state()))
    runtime_dir = self.work / engine.RUNTIME_DIR
    self.runtime = self.enterContext(patch.object(engine, 'runtime', return_value=(object(), self.tag, runtime_dir)))
    self.active_runtime = self.enterContext(patch.object(engine, 'active_runtime', return_value=runtime_dir))
    self.probe = self.enterContext(patch.object(engine, 'exercise'))
    self.disk_space = self.enterContext(patch.object(engine.shutil, 'disk_usage', return_value=SimpleNamespace(free=8 << 30)))

  @staticmethod
  def service_state(state='inactive', timestamp='1234'):
    return subprocess.CompletedProcess([], 0, f'LoadState=loaded\nActiveState={state}\nInactiveEnterTimestampMonotonic={timestamp}\n')

  def write_bundle_metadata(self):
    (self.bundle / engine.METADATA).write_text(json.dumps(self.meta), encoding='utf-8')

  def test_install_and_repeat_preserve_v8(self):
    for _ in range(2):
      self.assertEqual(engine.install(self.bundle, self.cache), self.target)
      self.assertEqual(self.target.read_bytes(), self.bundle_plan.read_bytes())
      self.assertEqual(json.loads(self.sidecar.read_text(encoding='utf-8')), self.meta)
    self.assertEqual(self.last_loaded.read_bytes(), b'V8 selection')
    self.assertEqual(self.v8_plan.read_bytes(), b'V8 plan')
    self.assertEqual(self.v8_sidecar.read_bytes(), b'V8 metadata')

  def test_installs_legacy_bundle_without_trt_build_fields(self):
    for key in ('trt_version', 'device', 'fp16', 'build_seconds'):
      del self.meta[key]
    self.write_bundle_metadata()
    self.assertEqual(engine.install(self.bundle, self.cache), self.target)
    self.assertEqual(json.loads(self.sidecar.read_text(encoding='utf-8')), self.meta)

  def test_retry_recovers_sidecar_after_interrupted_publish(self):
    self.target.write_bytes(self.bundle_plan.read_bytes())
    self.assertEqual(engine.install(self.bundle, self.cache), self.target)
    self.assertEqual(json.loads(self.sidecar.read_text(encoding='utf-8')), self.meta)

  def test_refuses_a_different_existing_plan(self):
    self.target.write_bytes(b'affected plan!')
    with self.assertRaises(FileExistsError):
      engine.install(self.bundle, self.cache)
    self.assertEqual(self.target.read_bytes(), b'affected plan!')
    self.assertFalse(self.sidecar.exists())

  def test_plan_digest_and_probe_are_checked_before_publish(self):
    for bad_probe in (True, False):
      with self.subTest(bad_probe=bad_probe):
        if bad_probe:
          self.probe.side_effect = ValueError('probe failed')
        else:
          self.bundle_plan.write_bytes(b'X' * self.meta['plan']['nbytes'])
          self.probe.reset_mock(side_effect=True)
        with self.assertRaisesRegex(ValueError, 'probe failed' if bad_probe else 'SHA-256'):
          engine.install(self.bundle, self.cache)
        self.assertFalse(self.target.exists())
        self.assertFalse(self.sidecar.exists())
    self.probe.assert_not_called()

  def test_rejects_other_runtime_tag(self):
    self.meta['cache_tag'] = 'trt10.8.0.Orin-sm87'
    self.write_bundle_metadata()
    with self.assertRaisesRegex(ValueError, 'does not match'):
      engine.install(self.bundle, self.cache)
    self.probe.assert_not_called()

  def test_prepare_and_install_refuse_v8_lock_contention(self):
    output = self.work / 'prepared'
    with self.lock.open('a') as v8_lock:
      fcntl.flock(v8_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
      with self.assertRaisesRegex(RuntimeError, 'Another N16 installer'):
        engine.prepare(self.work / 'model.onnx', output)
      with self.assertRaisesRegex(RuntimeError, 'Another N16 installer'):
        engine.install(self.bundle, self.cache)
    self.systemctl.assert_not_called()
    self.runtime.assert_not_called()
    self.assertFalse(output.exists())
    self.assertEqual(engine.install(self.bundle, self.cache), self.target)

  def test_holds_v8_lock_during_probe_and_publish(self):
    publish = engine.publish_metadata

    def assert_locked():
      with self.lock.open('a') as v8_lock:
        with self.assertRaises(BlockingIOError):
          fcntl.flock(v8_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)

    def publish_while_locked(*args):
      assert_locked()
      publish(*args)

    self.probe.side_effect = lambda *_: assert_locked()
    with patch.object(engine, 'publish_metadata', side_effect=publish_while_locked) as metadata_publish:
      engine.install(self.bundle, self.cache)
    self.probe.assert_called_once()
    metadata_publish.assert_called_once()

  def test_install_refuses_service_start_before_exercise(self):
    self.systemctl.side_effect = [self.service_state(), self.service_state(state='active')]
    with self.assertRaisesRegex(RuntimeError, 'service stopped'):
      engine.install(self.bundle, self.cache)
    self.probe.assert_not_called()
    self.assertFalse(self.target.exists())
    self.assertFalse(self.sidecar.exists())
    self.assertEqual(list(self.target.parent.glob('tmp-t6w5-install-*')), [])

  def test_install_refuses_restart_followed_by_stop_before_publish(self):
    self.systemctl.side_effect = [self.service_state(), self.service_state(), self.service_state(timestamp='5999')]
    with self.assertRaisesRegex(RuntimeError, 'changed state'):
      engine.install(self.bundle, self.cache)
    self.probe.assert_called_once()
    self.assertFalse(self.target.exists())
    self.assertFalse(self.sidecar.exists())

  def test_install_refuses_service_start_between_plan_and_sidecar(self):
    self.systemctl.side_effect = [self.service_state()] * 3 + [self.service_state(state='activating')]
    with self.assertRaisesRegex(RuntimeError, 'service stopped'):
      engine.install(self.bundle, self.cache)
    self.assertEqual(self.target.read_bytes(), self.bundle_plan.read_bytes())
    self.assertFalse(self.sidecar.exists())
    self.systemctl.side_effect = None
    self.assertEqual(engine.install(self.bundle, self.cache), self.target)
    self.assertTrue(self.sidecar.is_file())

  def test_install_refuses_release_change_before_publish(self):
    original = self.active_runtime.return_value
    self.active_runtime.side_effect = [original, self.work / 'new-release' / engine.RUNTIME_DIR]
    with self.assertRaisesRegex(RuntimeError, 'runtime changed'):
      engine.install(self.bundle, self.cache)
    self.assertFalse(self.target.exists())
    self.assertFalse(self.sidecar.exists())

  def test_install_refuses_underprovisioned_cache(self):
    self.disk_space.return_value.free = self.meta['plan']['nbytes'] + engine.DISK_RESERVE - 1
    with self.assertRaisesRegex(OSError, 'Insufficient disk space'):
      engine.install(self.bundle, self.cache)
    self.disk_space.assert_called_once_with(self.target.parent)
    self.probe.assert_not_called()
    self.assertFalse(self.target.exists())

  def test_refuses_prepared_plan_and_metadata_symlinks(self):
    for path in (self.bundle_plan, self.bundle / engine.METADATA):
      with self.subTest(path=path):
        original = path.rename(path.with_suffix('.original'))
        path.symlink_to(original)
        with self.assertRaises(OSError):
          engine.install(self.bundle, self.cache)
        path.unlink()
        original.rename(path)
    self.probe.assert_not_called()
    self.assertFalse(self.target.exists())
    self.assertFalse(self.sidecar.exists())

  def test_refuses_matching_cache_plan_and_sidecar_symlinks(self):
    self.target.symlink_to(self.bundle_plan)
    with self.assertRaises(FileExistsError):
      engine.install(self.bundle, self.cache)
    self.assertTrue(self.target.is_symlink())
    self.assertFalse(self.sidecar.exists())
    self.target.unlink()
    self.target.write_bytes(self.bundle_plan.read_bytes())
    self.sidecar.symlink_to(self.bundle / engine.METADATA)
    with self.assertRaises(FileExistsError):
      engine.install(self.bundle, self.cache)
    self.assertTrue(self.sidecar.is_symlink())

  def test_refuses_orphan_sidecar(self):
    self.sidecar.write_text(json.dumps(self.meta), encoding='utf-8')
    with self.assertRaisesRegex(FileExistsError, 'sidecar has no usable plan'):
      engine.install(self.bundle, self.cache)
    self.assertTrue(self.sidecar.exists())
    self.assertFalse(self.target.exists())

  def test_refuses_malformed_bundle_sidecar(self):
    for value in ('[', '[]', '{"plan": null}'):
      with self.subTest(value=value):
        (self.bundle / engine.METADATA).write_text(value, encoding='utf-8')
        with self.assertRaises(ValueError):
          engine.install(self.bundle, self.cache)
    self.probe.assert_not_called()

  def test_prepare_refuses_active_service_existing_output_and_low_disk(self):
    output = self.work / 'prepared'
    model = self.work / 'model.onnx'
    self.systemctl.return_value = self.service_state(state='active')
    with self.assertRaisesRegex(RuntimeError, 'service stopped'):
      engine.prepare(model, output)
    self.systemctl.return_value = self.service_state()
    output.symlink_to(self.work / 'missing')
    with self.assertRaises(FileExistsError):
      engine.prepare(model, output)
    self.assertTrue(output.is_symlink())
    output.unlink()
    self.disk_space.return_value.free = 3 * engine.SPEC['nbytes'] + engine.DISK_RESERVE - 1
    with self.assertRaisesRegex(OSError, 'Insufficient disk space'):
      engine.prepare(model, output)
    self.runtime.assert_not_called()
    self.probe.assert_not_called()
    self.assertEqual(list(self.work.glob('.t6w5-prepare-*')), [])

  def mock_builder(self):
    build_module = ModuleType('jetlink.server.backends.trt.build')
    spec_module = ModuleType('jetlink.spec')
    spec_module.spec_from_onnx = Mock(return_value=SimpleNamespace(to_dict=lambda: engine.SPEC))
    metadata = {'backend': 'trt', 'trt_version': '10.3.0', 'device': 'Orin-sm87', 'build_seconds': 180.2}

    def build(model_path, plan_path, **options):
      self.assertEqual(model_path.read_bytes(), b'ONNX')
      self.assertEqual(options['workspace'], 1 << 30)
      self.assertEqual(options['optimization_level'], 1)
      plan_path.write_bytes(self.bundle_plan.read_bytes())
      plan_path.with_suffix('.json').write_text(json.dumps(metadata), encoding='utf-8')

    build_module.build_engine = Mock(side_effect=build)
    self.enterContext(patch.dict(sys.modules, {build_module.__name__: build_module, spec_module.__name__: spec_module}))
    self.model = self.work / 'model.onnx'
    self.model.write_bytes(b'ONNX')
    sha = hashlib.sha256(b'ONNX').hexdigest()
    self.enterContext(patch.multiple(engine, SHA=sha, SPEC={**engine.SPEC, 'sha256': sha, 'nbytes': 4}))
    return build_module.build_engine, metadata

  def test_prepare_preserves_trt_build_metadata(self):
    build, metadata = self.mock_builder()
    output = self.work / 'prepared'
    engine.prepare(self.model, output)
    build.assert_called_once()
    self.probe.assert_called_once()
    self.assertEqual(engine.read_prepared(output, self.tag), {
      **metadata, 'model_id': engine.MODEL_ID, 'cache_tag': self.tag,
      'plan': engine.file_identity(output / engine.PLAN), 'spec': engine.SPEC,
    })

  def test_prepare_refuses_model_sha_mismatch(self):
    build, _ = self.mock_builder()
    self.model.write_bytes(b'OOPS')
    output = self.work / 'prepared'
    with self.assertRaisesRegex(ValueError, 'model SHA-256'):
      engine.prepare(self.model, output)
    build.assert_not_called()
    self.probe.assert_not_called()
    self.assertFalse(output.exists())
    self.assertEqual(list(self.work.glob('.t6w5-prepare-*')), [])

  def test_prepare_refuses_output_created_during_exercise(self):
    self.mock_builder()
    output = self.work / 'prepared'
    self.probe.side_effect = lambda *_: output.mkdir()
    with self.assertRaisesRegex(FileExistsError, 'output already exists'):
      engine.prepare(self.model, output)
    self.assertEqual(list(output.iterdir()), [])
    self.assertEqual(list(self.work.glob('.t6w5-prepare-*')), [])

  def test_prepare_checks_service_before_build_exercise_and_publish(self):
    build, _ = self.mock_builder()
    output = self.work / 'prepared'
    for stage in ('build', 'exercise', 'publish'):
      with self.subTest(stage=stage):
        checks = {'build': 1, 'exercise': 2, 'publish': 3}[stage]
        self.systemctl.side_effect = [self.service_state()] * checks + [self.service_state(state='activating')]
        build.reset_mock()
        self.probe.reset_mock()
        with self.assertRaisesRegex(RuntimeError, 'service stopped'):
          engine.prepare(self.model, output)
        self.assertEqual(build.call_count, int(stage != 'build'))
        self.assertEqual(self.probe.call_count, int(stage == 'publish'))
        self.assertFalse(output.exists())
        self.assertEqual(list(self.work.glob('.t6w5-prepare-*')), [])


class RuntimeValidationTest(unittest.TestCase):
  def setUp(self):
    self.work = Path(self.enterContext(tempfile.TemporaryDirectory())).resolve()
    current = self.work / 'current'
    release = self.work / 'releases' / 'v8'
    self.server = release / 'tools/jetlink/server.py'
    self.server.parent.mkdir(parents=True)
    self.server.write_bytes(b'pinned server')
    self.directory = release / engine.RUNTIME_DIR
    self.package = self.directory / 'jetlink/__init__.py'
    self.package.parent.mkdir(parents=True)
    self.package.touch()
    current.symlink_to(release, target_is_directory=True)
    self.enterContext(patch.multiple(engine, CURRENT=current, SERVER_SHA=engine.file_identity(self.server)['sha256']))
    self.jetlink = ModuleType('jetlink')
    self.jetlink.__file__ = str(current / engine.RUNTIME_DIR / 'jetlink/__init__.py')
    self.jetlink.__spec__ = ModuleSpec('jetlink', None, origin=self.jetlink.__file__)
    trt = ModuleType('jetlink.server.backends.trt')
    trt.TrtBackend = Mock(return_value=SimpleNamespace(tag=lambda: 'trt10.3.0.Orin-sm87'))
    self.backend = trt.TrtBackend
    self.enterContext(patch.dict(sys.modules, {self.jetlink.__name__: self.jetlink, trt.__name__: trt}))

  def test_runtime_matches_resolved_current(self):
    backend, tag, directory = engine.runtime()
    self.assertIs(backend, self.backend.return_value)
    self.assertEqual(tag, 'trt10.3.0.Orin-sm87')
    self.assertEqual(directory, self.directory)

  def test_runtime_rejects_wrong_package_origin_and_imported_file(self):
    origin = self.jetlink.__spec__.origin
    self.jetlink.__spec__.origin = str(self.work / 'shadow/jetlink/__init__.py')
    with self.assertRaisesRegex(RuntimeError, 'Set PYTHONPATH'):
      engine.runtime()
    self.jetlink.__spec__.origin = origin
    self.jetlink.__file__ = str(self.work / 'shadow/jetlink/__init__.py')
    with self.assertRaisesRegex(RuntimeError, 'Imported JetLink package differs'):
      engine.runtime()
    self.backend.assert_not_called()

  def test_runtime_rejects_wrong_active_server_sha(self):
    self.server.write_bytes(b'server rolled back')
    with self.assertRaisesRegex(RuntimeError, 'does not match V8 patched.py'):
      engine.runtime()
    self.backend.assert_not_called()

  def test_nx4_server_requires_exact_local_auxiliary_module(self):
    self.server.write_bytes(b'NX4 server')
    aux = self.server.with_name('ccnc_lane_aux.py')
    with patch.multiple(engine, CCNC_SERVER_SHA=engine.file_identity(self.server)['sha256'],
                        CCNC_AUX_SHA=hashlib.sha256(b'lane aux').hexdigest()):
      with self.assertRaisesRegex(RuntimeError, 'CCNC lane auxiliary'):
        engine.active_runtime()
      aux.write_bytes(b'lane aux')
      self.assertEqual(engine.active_runtime(), self.directory)
      aux.write_bytes(b'changed')
      with self.assertRaisesRegex(RuntimeError, 'CCNC lane auxiliary'):
        engine.active_runtime()
      other = self.work / 'aux.py'
      other.write_bytes(b'lane aux')
      aux.unlink()
      aux.symlink_to(other)
      with self.assertRaisesRegex(RuntimeError, 'CCNC lane auxiliary'):
        engine.active_runtime()

  def test_runtime_rejects_symlinked_server_and_package(self):
    for path in (self.server, self.package):
      with self.subTest(path=path):
        original = path.rename(path.with_suffix('.original'))
        path.symlink_to(original)
        with self.assertRaisesRegex(RuntimeError, 'V8 patched.py|runtime package path'):
          engine.runtime()
        path.unlink()
        original.rename(path)
    self.backend.assert_not_called()


if __name__ == '__main__':
  unittest.main()
