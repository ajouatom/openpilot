import json
import re
import shutil
import subprocess
import sys

import pytest

from openpilot.selfdrive.ui.onroad_native.tools import input_hash as ih

SOURCES = {
  f'{ih.WORKSPACE}/Cargo.toml': '[workspace]\n',
  f'{ih.WORKSPACE}/Cargo.lock': 'version = 4\n',
  f'{ih.WORKSPACE}/rust-toolchain.toml': '[toolchain]\nchannel = "1.94.1"\n',
  f'{ih.WORKSPACE}/.cargo/config.toml': '[net]\noffline = true\n',
  f'{ih.WORKSPACE}/crates/app/src/lib.rs': 'fn main() {}\n',
  f'{ih.WORKSPACE}/assets/fonts/font.ttf': 'font',
  'openpilot/cereal/log.capnp': 'struct Event {}\n',
  'openpilot/cereal/include/c++.capnp': 'annotation\n',
  'openpilot/cereal/services.py': 'services = {}\n',
  'opendbc_repo/opendbc/car/car.capnp': 'struct CarState {}\n',
  'opendbc_repo/opendbc/car/include/c++.capnp': 'annotation\n',
  'msgq_repo/msgq/msgq.cc': 'int a;\n',
  'msgq_repo/msgq/msgq.h': 'int a;\n',
  'msgq_repo/msgq/visionipc/visionbuf_ion.cc': 'int b;\n',
  'msgq_repo/msgq/visionipc/visionbuf.h': 'int b;\n',
}


@pytest.fixture
def repo(tmp_path):
  for name, text in SOURCES.items():
    path = tmp_path / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(text.encode())
  return tmp_path


@pytest.fixture
def built(repo):
  folder = repo / 'out'
  folder.mkdir()
  (folder / ih.LIBRARY).write_bytes(b'library')
  ih.write_manifest(folder, repo, 'aarch64')
  return folder


def test_line_endings_and_build_leftovers_do_not_change_the_hash(repo):
  before = ih.input_hash(repo, 'aarch64')
  for name in SOURCES:
    path = repo / name
    path.write_bytes(path.read_bytes().replace(b'\n', b'\r\n'))
  leftovers = ('msgq_repo/msgq/msgq.os', 'msgq_repo/msgq/ipc_pyx.cpp', f'{ih.WORKSPACE}/crates/app/target/debug/x',
               f'{ih.WORKSPACE}/vendor/glow/lib.rs', f'{ih.WORKSPACE}/prebuilt/aarch64/{ih.LIBRARY}', 'openpilot/selfdrive/ui/ui.py')
  for name in leftovers:
    (repo / name).parent.mkdir(parents=True, exist_ok=True)
    (repo / name).write_text('leftover')
  assert ih.input_hash(repo, 'aarch64') == before


@pytest.mark.parametrize('name', SOURCES)
def test_every_input_changes_the_hash(repo, name):
  before = ih.input_hash(repo, 'aarch64')
  (repo / name).write_text(SOURCES[name] + '# changed\n')
  assert ih.input_hash(repo, 'aarch64') != before


def test_architecture_and_new_files_change_the_hash(repo):
  before = ih.input_hash(repo, 'aarch64')
  assert ih.input_hash(repo, 'x86_64') != before
  (repo / ih.WORKSPACE / 'crates/app/src/new.rs').write_text('')
  assert ih.input_hash(repo, 'aarch64') != before


@pytest.mark.parametrize('name', SOURCES)
def test_missing_input_is_named(repo, name):
  (repo / name).unlink()
  with pytest.raises(ih.InputError, match='missing input'):
    ih.input_hash(repo, 'aarch64')


def test_manifest_contents(repo, built):
  manifest = json.loads((built / ih.MANIFEST).read_text())
  assert manifest == {'schema': 1, 'abi': ih.ABI, 'arch': 'aarch64', 'rust': '1.94.1', 'inputs': ih.input_hash(repo, 'aarch64'),
                      'files': {ih.LIBRARY: ih.file_hash(built / ih.LIBRARY)}}
  assert ih.check(built, manifest['inputs'], repo, 'aarch64') == built / ih.LIBRARY


@pytest.mark.parametrize('key, value', [('schema', 2), ('abi', 0), ('arch', 'x86_64'), ('rust', '1.0'), ('inputs', 'old'), ('files', {}), ('files', None)])
def test_check_rejects_a_different_manifest(repo, built, key, value):
  path = built / ih.MANIFEST
  path.write_text(json.dumps(json.loads(path.read_text()) | {key: value}))
  with pytest.raises(ih.Mismatch):
    ih.check(built, ih.input_hash(repo, 'aarch64'), repo, 'aarch64')


@pytest.mark.parametrize('damage', [
  lambda d: (d / ih.LIBRARY).write_bytes(b''),
  lambda d: (d / ih.LIBRARY).unlink(),
  lambda d: (d / ih.MANIFEST).write_text('{'),
  lambda d: (d / ih.MANIFEST).write_text('[]'),
  lambda d: (d / ih.MANIFEST).unlink(),
  shutil.rmtree,
])
def test_check_rejects_damaged_output(repo, built, damage):
  inputs = ih.input_hash(repo, 'aarch64')
  damage(built)
  with pytest.raises(ih.Mismatch):
    ih.check(built, inputs, repo, 'aarch64')


def test_header_and_manifest_agree_on_the_abi():
  header = (ih.ROOT / ih.WORKSPACE / 'crates/app/include/carrot_onroad.h').read_text(encoding='utf-8')
  assert re.search(r'^#define CARROT_ONROAD_ABI (\d+)$', header, re.MULTILINE)[1] == str(ih.ABI)


def test_command_reports_a_missing_library(tmp_path):
  result = subprocess.run([sys.executable, ih.__file__, 'write', str(tmp_path)], capture_output=True, text=True)
  assert result.returncode == 1
  assert ih.LIBRARY in result.stderr
