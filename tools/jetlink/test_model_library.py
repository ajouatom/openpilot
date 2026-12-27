import json
import sys
from types import SimpleNamespace
import threading

import pytest

from openpilot.common import big_model_catalog as C
from openpilot.selfdrive.modeld import model_library as library
from tools.jetlink import model_library as wire  # noqa: TID251 -- standalone host protocol


@pytest.fixture
def store(monkeypatch, tmp_path):
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path))
  monkeypatch.setattr(C, 'boot_id', lambda: 'boot-one')
  library._SIZES.clear()
  return tmp_path


def test_selection_waits_for_real_reboot_and_recovers_corrupt_settings(store, monkeypatch):
  assert C.freeze_boot() == 'n16'
  C.select('flip-flop')
  assert C.preferences()['selected'] == 'flip-flop'
  assert C.freeze_boot() == C.effective_id() == 'n16'
  monkeypatch.setattr(C, 'boot_id', lambda: 'boot-two')
  assert C.freeze_boot() == C.effective_id() == 'flip-flop'
  (store / 'selection.json').write_text('{invalid')
  assert C.preferences()['selected'] == 'n16'
  assert C.effective_id() == 'flip-flop'


@pytest.mark.parametrize('key', ['../n16', '', 'unknown', 'https://example/model'])
def test_only_reviewed_models_selectable(store, key):
  with pytest.raises(ValueError):
    C.select(key)
  assert not (store / 'selection.json').exists()


def test_model_name_reuses_catalog_until_identity_changes(monkeypatch):
  monkeypatch.syspath_prepend(str(C.ROOT / 'third_party/jetlink'))
  from openpilot.selfdrive.modeld.jetlink.contracts import model_name, _catalog_model_name
  calls = []
  monkeypatch.setattr(C, 'available', lambda: {'model': {'name': 'Demo'}})
  monkeypatch.setattr(C, 'model_spec', lambda key: calls.append(key) or {'sha256': 'a' * 64})
  spec = SimpleNamespace(sha256='a' * 64, checkpoint='00112233-0000-0000-0000-000000000000')
  _catalog_model_name.cache_clear()
  try:
    for _ in range(10):
      assert model_name(SimpleNamespace(**vars(spec))) == 'Demo (00112233)'
    assert calls == ['model']
    spec.checkpoint = ''
    assert model_name(spec) == 'Demo'
    spec.sha256 = 'b' * 64
    assert model_name(spec) == 'App model bbbbbbbbbbbb'
    assert len(calls) == 3
  finally:
    _catalog_model_name.cache_clear()


def test_official_inputs_and_retired_legacy_alias():
  assert set(C.available()) == {'n16', 'flip-flop', 'light-speed', 'light-speed-2', 'springbock', 'springbock-noo-v8'}
  assert C.catalog()['md-v3']['retired']
  assert C.noo('n16')
  assert {key for key in C.catalog() if C.noo(key)} == {'n16', 'springbock-noo-v8'}
  assert C.model_spec('md-v3') == C.model_spec('flip-flop')
  assert C.catalog()['md-v3']['egpu']['sha256'] != C.catalog()['flip-flop']['egpu']['sha256']
  sys.path.insert(0, str(C.ROOT / 'third_party/jetlink'))
  from jetlink.spec import ModelSpec
  from openpilot.selfdrive.modeld.jetlink.contracts import validate_model_spec, model_name

  for key in C.catalog():
    spec = ModelSpec.from_dict(C.model_spec(key))
    assert validate_model_spec(spec) is spec
    names = {'springbock-noo-v8': 'Springbock + Parallax V4.2.25', 'n16': 'N16 Nav (96244b1f)', 'springbock': 'Springbock (96459b27)',
             'light-speed-2': 'Light speed 2 (ea2f516f)', 'light-speed': 'Light speed (f22b8b34)',
             'flip-flop': 'Flip Flop (1365126a)', 'md-v3': 'Flip Flop (1365126a)'}
    assert model_name(spec) == names[key]
  from openpilot.selfdrive.modeld.generic_model_runtime import model_metadata

  for key, fixture in [('md-v3', 'md_v3_metadata.json'), ('flip-flop', 'flip_flop_metadata.json'), ('light-speed', 'light_speed_metadata.json'), ('light-speed-2', 'light_speed_2_metadata.json'), ('springbock', 'springbock_metadata.json')]:
    raw = json.loads((C.ROOT / 'openpilot/selfdrive/modeld/tests/fixtures' / fixture).read_text())
    checkpoint, slices, states, count = model_metadata(raw)
    expected = C.model_spec(key)
    assert checkpoint == expected['checkpoint']
    assert {k: [v.start, v.stop] for k, v in slices.items()} == expected['output_slices']
    assert count == expected['output_shapes']['outputs'][1]
    assert 'nav_map' not in raw['input_specs']


def test_delete_protects_boot_pending_and_active_but_removes_unused(store):
  C.freeze_boot()
  C.select('flip-flop')
  for key in ('n16', 'flip-flop'):
    with pytest.raises(ValueError):
      library._remove_cache(key)
  files = library.paths('md-v3')
  for path in files[:2]:
    path.write_bytes(b'model')
  files[2].mkdir(parents=True)
  (files[2] / 'model.pkl').write_bytes(b'copy')
  other = store / 'keep'
  other.write_text('keep')
  library._remove_cache('md-v3')
  assert not any(path.exists() for path in files)
  assert other.read_text() == 'keep'
  assert 'hidden' not in C.preferences()
  assert C.read_json(store / 'jetson-delete.json')['models'] == ['md-v3']
  assert 'md-v3' not in C.available()
  C.atomic_json(store / 'state.json', {'active': C.catalog()['md-v3']['egpu']})
  with pytest.raises(ValueError):
    library._remove_cache('md-v3')


def test_cache_inventory_counts_hardlink_once(store):
  import os

  first = store / 'first'
  first.write_bytes(b'123456')
  try:
    os.link(first, store / 'second')
  except OSError:
    pytest.skip('hardlinks unsupported')
  assert library.unique_bytes([store]) == 6


def test_host_deletes_only_unused_identity_and_rejects_inflight(store):
  sys.path.insert(0, str(C.ROOT / 'third_party/jetlink'))
  from jetlink.server.cache import EngineCache

  cache = EngineCache(store, SimpleNamespace(tag=lambda: 'test', suffix='.plan'))
  n16, md = C.model_spec('n16')['sha256'], C.model_spec('md-v3')['sha256']
  for sha in (n16, md):
    for path in (cache.model_path(sha), cache.entry(sha).path, cache.entry(sha).meta_path):
      path.write_bytes(b'123')
  host = SimpleNamespace(lock=threading.Lock(), cache=cache, job=None, loaded=SimpleNamespace(sha256=n16))
  result = wire.host_request(host, {'delete': [n16, md]}, C.ROOT)
  assert result['deleted'] == [md] and result['models'][n16] == 9 and result['models'][md] == 0
  with pytest.raises(ValueError):
    wire.host_request(host, {'delete': ['../unknown']}, C.ROOT)
  host.job = SimpleNamespace(state='building')
  with pytest.raises(ValueError):
    wire.host_request(host, {'delete': []}, C.ROOT)
  host.job.state = 'ready'
  assert wire.host_request(host, {'delete': []}, C.ROOT)['models'][n16] == 9


def test_client_does_no_io_onroad_or_with_old_peer(store, monkeypatch):
  monkeypatch.setattr(wire.time, 'monotonic', lambda: 100)
  params = SimpleNamespace(get_bool=lambda key: key == 'IsOnroad')
  client = object()  # Any attempted I/O would fail.
  wire.Client({wire.CAPABILITY: True}).idle(client, params)
  wire.Client({}).idle(client, SimpleNamespace(get_bool=lambda key: key == 'IsOffroad'))
  assert not (store / 'jetson-library.json').exists()


def test_jetson_inventory_is_not_presented_as_live_after_reboot(store):
  C.atomic_json(store / 'jetson-library.json', {'boot': 'old', 'updated': 100, 'models': {}})
  result = library.status()
  assert not result['jetson_inventory_fresh']
  assert all(row['jetson_bytes'] is None for row in result['models'])


@pytest.mark.parametrize('value', [{'selected': [], 'hidden': [{}]}, {'selected': None}, {'selected': 'gone'}])
def test_bad_preferences_never_select_unreviewed_model(store, value):
  C.atomic_json(store / 'selection.json', value)
  C.atomic_json(store / 'boot-selection.json', dict(value, boot=C.boot_id()))
  assert C.preferences()['selected'] == 'n16'
  assert C.freeze_boot() == C.effective_id() == 'n16'


def test_alias_delete_keeps_shared_selected_jetson_model(store):
  C.freeze_boot()
  C.select('flip-flop')
  library._remove_cache('md-v3')
  sent = []
  client = SimpleNamespace(
    _next_seq=lambda: 1,
    t=SimpleNamespace(send_json=lambda *args: sent.append(args)),
    _expect=lambda *args: SimpleNamespace(payload=json.dumps({'models': {}, 'deleted': []}).encode()),
  )
  wire.Client({wire.CAPABILITY: True})._exchange(client)
  assert sent[0][2] == {'delete': []}
  assert C.read_json(store / 'jetson-delete.json')['models'] == []


def test_catalog_releases_are_signed_and_match_exact_onnx_contracts():
  from update_host import validate_manifest, verify_signature
  for key, entry in C.catalog().items():
    release = json.loads((C.DIRECTORY / entry['jetson_release']).read_text())
    validate_manifest(release)
    verify_signature(release)
    assert release['model']['sha256'] == C.model_spec(key)['sha256']
    assert release['model']['size'] == C.model_spec(key)['nbytes']


@pytest.mark.parametrize('model', ['flip-flop', 'light-speed', 'light-speed-2', 'springbock'])
def test_fresh_runtime_import_uses_same_model_for_both_backends(store, model):
  import os
  import subprocess
  code = '''
from pathlib import Path
from openpilot.common import big_model_catalog as C
C.select('flip-flop'); C.freeze_boot()
original = Path.is_file
Path.is_file = lambda path: path.as_posix() == '/TICI' or original(path)
from openpilot.common.jetson_model import read_spec, selected_release
from openpilot.selfdrive.modeld.big_model import DEFAULT_MANIFEST_URL, fetch_manifest
assert fetch_manifest(DEFAULT_MANIFEST_URL).sha256 == C.catalog()['flip-flop']['egpu']['sha256']
assert read_spec() == C.model_spec('flip-flop')
assert selected_release(C.DIRECTORY / '../jetlink/host_release.json', required=True)['model']['sha256'] == read_spec()['sha256']
C.select('n16')
assert read_spec() == C.model_spec('flip-flop')
assert C.effective_id() == 'flip-flop'
'''
  subprocess.run([sys.executable, '-P', '-c', code.replace('flip-flop', model)], env=dict(os.environ, PYTHONPATH=str(C.ROOT)), check=True)


def retire(monkeypatch, *keys):
  models = C.catalog()
  for key in keys:
    models[key]['retired'] = True
  monkeypatch.setattr(C, 'catalog', lambda: models)


def test_retirement_preserves_running_boot_and_falls_back_next_boot(store, monkeypatch):
  C.atomic_json(store / 'selection.json', {'selected': 'md-v3'})
  C.atomic_json(store / 'boot-selection.json', {'selected': 'md-v3', 'boot': C.boot_id()})
  retire(monkeypatch, 'md-v3')
  assert C.effective_id() == C.freeze_boot() == 'md-v3'
  assert C.preferences()['selected'] == 'n16'
  assert 'md-v3' not in C.available()
  with pytest.raises(ValueError):
    C.select('md-v3')
  offroad = SimpleNamespace(get_bool=lambda key: key == 'IsOffroad')
  assert library.reconcile_retired(offroad) == []
  monkeypatch.setattr(C, 'boot_id', lambda: 'next-boot')
  assert C.freeze_boot() == 'n16'
  assert library.reconcile_retired(offroad) == ['md-v3']


def test_curated_retirement_only_deletes_offroad_after_active_transition(store, monkeypatch):
  C.freeze_boot()
  retire(monkeypatch, 'md-v3')
  target = library.paths('md-v3')[0]
  target.write_bytes(b'old')
  keep = store / 'keep.txt'
  keep.write_text('keep')
  onroad = SimpleNamespace(get_bool=lambda key: key == 'IsOnroad')
  offroad = SimpleNamespace(get_bool=lambda key: key == 'IsOffroad')
  assert library.reconcile_retired(onroad) == [] and target.exists()
  C.atomic_json(store / 'state.json', {'active': C.catalog()['md-v3']['egpu']})
  assert library.reconcile_retired(offroad) == [] and target.exists()
  C.atomic_json(store / 'state.json', {'active': C.catalog()['n16']['egpu']})
  assert library.reconcile_retired(offroad) == ['md-v3']
  assert not target.exists() and keep.read_text() == 'keep'
  assert C.read_json(store / 'jetson-delete.json')['models'] == ['md-v3']
  assert 'md-v3' not in {m['id'] for m in library.status()['models']}


def test_hidden_preferences_migrate_to_full_curated_list(store):
  C.atomic_json(store / 'selection.json', {'selected': 'n16', 'hidden': ['md-v3', 'flip-flop']})
  assert {m['id'] for m in library.status()['models']} == set(C.available())


def test_retired_alias_never_deletes_available_flip_onnx(store, monkeypatch):
  C.freeze_boot()
  C.select('flip-flop')
  retire(monkeypatch, 'md-v3')
  library._remove_cache('md-v3')
  sent = []
  reply = {'models': {}, 'deleted': []}
  client = SimpleNamespace(_next_seq=lambda: 1, t=SimpleNamespace(send_json=lambda *args: sent.append(args)),
                           _expect=lambda *args: SimpleNamespace(payload=json.dumps(reply).encode()))
  wire.Client({wire.CAPABILITY: True})._exchange(client)
  assert sent[-1][2] == {'delete': []}
  assert C.read_json(store / 'jetson-delete.json')['models'] == []
  C.select('n16')
  reply['deleted'] = []
  wire.Client({wire.CAPABILITY: True})._exchange(client)
  assert sent[-1][2] == {'delete': []}
  assert C.read_json(store / 'jetson-delete.json')['models'] == []


@pytest.mark.parametrize('mode', [0, 1, 2, 3, 4])
@pytest.mark.parametrize('legacy_v4', [0, 1])
def test_parallax_signed_boot_selection(store, monkeypatch, mode, legacy_v4):
  from openpilot.common import jetson_model as jet
  from update_host import validate_manifest, verify_signature
  from pathlib import Path
  original = Path.is_file
  monkeypatch.setattr(Path, 'is_file', lambda path: path.as_posix() == '/TICI' or original(path))
  setting = [mode, legacy_v4]
  monkeypatch.setitem(sys.modules, 'openpilot.common.params', SimpleNamespace(
    Params=lambda: SimpleNamespace(get_int=lambda key: {'CarrotCruiseMode': setting[0], 'CarrotParallaxV4': setting[1]}.get(key, 0))))
  assert C.freeze_boot() == 'n16'
  assert C.parallax_profile() is None
  C.select('springbock')
  monkeypatch.setattr(C, 'boot_id', lambda: 'spring')
  C.freeze_boot()
  setting[0] = 0 if mode in (1, 2, 3) else 2
  setting[1] = 1 - legacy_v4
  C.freeze_boot()
  pin = jet.selected_release(store / 'host_release.json', required=True)
  validate_manifest(pin)
  verify_signature(pin)
  assert pin['model']['sha256'] == jet.read_spec()['sha256']
  assert pin['model']['size'] == jet.read_spec()['nbytes']
  assert (C.parallax_profile() is not None) == (mode in (1, 2, 3))
  expected = 'parallax-release.json' if mode in (1, 2, 3) else 'springbock-release.json'
  assert pin == C.read_json(C.DIRECTORY / expected)
  if mode in (1, 2, 3):
    from openpilot.selfdrive.modeld.jetlink.contracts import model_name
    assert model_name(SimpleNamespace(sha256=pin['model']['sha256'])).endswith('V4.2.25')
  monkeypatch.setattr(C, 'boot_id', lambda: 'next')
  C.freeze_boot()
  assert C.parallax_profile() == (C.signed_parallax() if setting[0] == 2 else None)


def test_old_parallax_pin_is_ignored_until_reboot(store, monkeypatch):
  C.select('springbock')
  monkeypatch.setattr(C, 'parallax_requested', lambda: True)
  previous = dict(C.signed_parallax(), source_commit='5e07b2ef9b425cc998a0e767c5f6b3a29dc6a617')
  C.atomic_json(store / 'boot-selection.json', {
    'boot': C.boot_id(), 'selected': 'springbock', 'parallax': previous, 'parallax_v4': True,
  })
  C.freeze_boot()
  assert C.parallax_profile() is None
  monkeypatch.setattr(C, 'boot_id', lambda: 'next')
  C.freeze_boot()
  assert C.parallax_profile() == C.signed_parallax()
  assert 'parallax_v4' not in C.read_json(store / 'boot-selection.json')


def test_v8_explicit_boot_and_rollback(store, monkeypatch):
  monkeypatch.setattr(C, 'parallax_requested', lambda: True)
  C.select('springbock')
  C.freeze_boot()
  C.select('springbock-noo-v8')
  assert C.parallax_profile() == C.signed_parallax()
  monkeypatch.setattr(C, 'boot_id', lambda: 'second')
  assert C.freeze_boot() == 'springbock-noo-v8'
  assert C.parallax_profile() == C.signed_parallax(noo=True) != C.signed_parallax()
  assert C.noo(C.effective_id())
  C.select('springbock')
  assert C.freeze_boot() == 'springbock-noo-v8'
  monkeypatch.setattr(C, 'boot_id', lambda: 'third')
  assert C.freeze_boot() == 'springbock'
  assert C.parallax_profile() == C.signed_parallax()


def test_v8_wire_and_clear():
  import time
  import numpy as np
  from openpilot.selfdrive.modeld.jetlink.noo_v8 import Navigation, px
  nav = Navigation()
  wire = np.zeros(px.PIXELS.stop, np.float32)
  nav.views['nav_map'][:] = np.arange(256)
  nav.views['navigation'][10] = 1.
  nav.pack(wire, (77, 1, time.monotonic_ns() + 10**9), (1, 10**9, 5., .03))
  assert nav.route == (77, 10)
  assert np.array_equal(wire[px.PIXELS].astype('<u2').view(np.uint8).reshape(256, 256), nav.views['nav_map'])
  row = np.zeros(px.REPLY, np.float32)
  assert nav.predict(row)[0] is not None
  nav.pack(wire, None, None)
  assert not wire.any() and nav.route is None and nav.predict(row) is None


def test_v8_map_exact_usb_roundtrip():
  import numpy as np
  from openpilot.selfdrive.modeld.jetlink.noo_v8 import px
  from jetlink.spec import ModelSpec
  spec = ModelSpec.from_dict(C.model_spec('springbock-noo-v8'))
  buf = np.zeros(spec.packed_nelem + px.PIXELS.stop, np.float32)
  original = memoryview(buf).cast('B')
  empty = b''.join(px.compact_noo(original, spec))
  assert bytes(px.expand_noo(empty, spec)) == original
  buf[spec.packed_nelem + px.ROUTE.start] = 43.
  buf[-32768:] = np.arange(32768) * 2 + 1
  packed = b''.join(px.compact_noo(original, spec))
  assert len(packed) == len(empty) + 65536
  assert bytes(px.expand_noo(packed, spec)) == original
  for bad in (empty + b'x', packed[:-65536], packed[:-1], packed + b'0'):
    with pytest.raises(ValueError):
      px.expand_noo(bad, spec)


def test_steering_study_needs_explicit_consent_and_reboot(store, monkeypatch):
  from pathlib import Path
  from openpilot.common import jetson_model as jet
  from update_host import validate_manifest, verify_signature

  real_file, read = Path.is_file, Path.read_text
  monkeypatch.setattr(Path, 'is_file', lambda path: path.as_posix() == '/TICI' or real_file(path))
  device = '/sys/firmware/devicetree/base/model'
  state = {'CarrotCruiseMode': 3, 'CarrotResearchMode': False, 'DisableLogging': False, 'device': 'mici'}
  monkeypatch.setattr(Path, 'read_text', lambda path, *a, **kw: 'comma ' + state['device'] + '\x00'
                      if path.as_posix() == device else read(path, *a, **kw))
  params = SimpleNamespace(get_bool=state.__getitem__, get_int=state.__getitem__)
  monkeypatch.setitem(sys.modules, 'openpilot.common.params', SimpleNamespace(Params=lambda: params))
  C.select('springbock-noo-v8')
  normal = C.signed_parallax(noo=True)
  assert not C.study_requested()
  C.freeze_boot()
  assert C.parallax_profile() == normal and not C.study_active()
  state['CarrotResearchMode'] = True
  assert C.study_requested()
  C.freeze_boot()
  assert C.parallax_profile() == normal and not C.study_active()
  for key, bad in [('DisableLogging', True), ('CarrotCruiseMode', 0), ('device', 'tici')]:
    old, state[key] = state[key], bad
    assert not C.study_requested()
    state[key] = old
  trial = C.signed_parallax(noo=True, study=True)
  assert trial is not None
  validate_manifest(trial)
  verify_signature(trial)
  assert trial['model'] == normal['model'] and trial['source_commit'] != normal['source_commit']
  monkeypatch.setattr(C, 'boot_id', lambda: 'opt-in')
  C.freeze_boot()
  assert jet.selected_release(store / 'host_release.json', required=True) == trial
  assert C.study_active()
  state['CarrotResearchMode'] = False
  assert not C.study_requested()
  C.freeze_boot()
  assert C.parallax_profile() == trial
  monkeypatch.setattr(C, 'boot_id', lambda: 'opt-out')
  C.freeze_boot()
  assert C.parallax_profile() == normal and not C.study_active()
  state['CarrotResearchMode'] = True
  C.select('springbock')
  monkeypatch.setattr(C, 'boot_id', lambda: 'regular')
  C.freeze_boot()
  assert C.parallax_profile() == C.signed_parallax() and not C.study_active()

  C.select('springbock-noo-v8')
  # The ordinary study cannot select the lab via backup, settings or a stale token.
  token = C.storage() / 'shadow-lab-v1'
  token.write_bytes(b'invalid')
  assert not C.lab_consent()
  token.write_bytes(b'windows+local-features-v1')
  monkeypatch.setattr(C, 'boot_id', lambda: 'camera-lab')
  C.freeze_boot()
  lab = C.signed_parallax(noo=True, study=True, lab=True)
  assert lab is not None and lab != trial and C.lab_active() and not C.study_active()
  verify_signature(lab)
  validate_manifest(lab)
  assert jet.selected_release(store / 'host_release.json', required=True) == lab
  token.unlink()
  assert not C.lab_active()
  monkeypatch.setattr(C, 'boot_id', lambda: 'no-study-manifest')
  reader = C.read_json
  monkeypatch.setattr(C, 'read_json', lambda path: {} if path.name == 'noo-study-release.json' else reader(path))
  C.freeze_boot()
  assert C.parallax_profile() == normal and not C.study_active()
