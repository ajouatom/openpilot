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
  'openpilot/cereal/include/c++.capnp': 'annotation\n',
  'opendbc_repo/opendbc/car/include/c++.capnp': 'annotation\n',
  'msgq_repo/msgq/msgq.cc': 'int a;\n',
  'msgq_repo/msgq/msgq.h': 'int a;\n',
  'msgq_repo/msgq/visionipc/visionbuf_ion.cc': 'int b;\n',
  'msgq_repo/msgq/visionipc/visionbuf.h': 'int b;\n',
}
HOST = {name: f'# {name}\n' for name in ih.HOST_FILES}
MESSAGES = {
  ih.SERVICES: 'services! {\n    CarState "carState" 100.0 SMALL;\n}\n',
  'openpilot/cereal/log.capnp': """@0xf3b1f17e25a4285b;
struct Event {
  logMonoTime @0 :UInt64;  # nanoseconds; {not a scope}
  valid @2 :Bool = true;
  union {
    carState @1 :Car.CarState;
    can @3 :List(CanData);
  }
}
struct CanData { address @0 :UInt32; }
""",
  'openpilot/cereal/custom.capnp': '',
  'openpilot/cereal/deprecated.capnp': '',
  'opendbc_repo/opendbc/car/car.capnp': """struct CarState {
  vEgo @0 :Float32;
  gear @1 :GearShifter;
  wheels @2 :WheelSpeeds;
  events @7 :List(EventName);
  deprecated :group { brake @3 :Float32; }
  control :union { angle @4 :Float32; torque @5 :Float32; }
  enum GearShifter { park @0; drive @1; }
  enum EventName { canError @0; }
  struct WheelSpeeds { fl @0 :Float32; }
}
struct CarParams { mass @0 :Float32; }
""",
  'openpilot/cereal/services.py': """class Service:
  def __init__(self, frequency, queue_size=250):
    self.frequency, self.queue_size = frequency, queue_size
SERVICE_LIST = {"carState": Service(100.), "can": Service(100.)}
""",
}


@pytest.fixture
def repo(tmp_path):
  for name, text in (SOURCES | MESSAGES | HOST).items():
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
  definitions = ih.messages(repo)
  for name in SOURCES | MESSAGES:
    path = repo / name
    path.write_bytes(path.read_bytes().replace(b'\n', b'\r\n'))
  leftovers = ('msgq_repo/msgq/msgq.os', 'msgq_repo/msgq/ipc_pyx.cpp', f'{ih.WORKSPACE}/crates/app/target/debug/x',
               f'{ih.WORKSPACE}/vendor/glow/lib.rs', f'{ih.WORKSPACE}/prebuilt/aarch64/{ih.LIBRARY}', 'openpilot/selfdrive/ui/ui.py')
  for name in leftovers:
    (repo / name).parent.mkdir(parents=True, exist_ok=True)
    (repo / name).write_text('leftover')
  assert ih.input_hash(repo, 'aarch64') == before
  assert ih.messages(repo) == definitions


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
  if '/crates/' in name:
    shutil.rmtree(repo / ih.WORKSPACE / 'crates')
  else:
    (repo / name).unlink()
  with pytest.raises(ih.InputError, match='missing input'):
    ih.input_hash(repo, 'aarch64')


@pytest.mark.parametrize('name', MESSAGES)
def test_missing_message_file_is_named(repo, name):
  (repo / name).unlink()
  with pytest.raises(ih.InputError, match='missing input'):
    ih.messages(repo)


LOG, CAR, SENDERS = 'openpilot/cereal/log.capnp', 'opendbc_repo/opendbc/car/car.capnp', ih.SENDERS


def check_after(repo, built, name, old, new):
  text = (repo / name).read_text()
  assert text.count(old) == 1
  (repo / name).write_text(text.replace(old, new))
  return ih.check(built, ih.input_hash(repo, 'aarch64'), repo, 'aarch64')


@pytest.mark.parametrize('name, old, new', [
  (CAR, 'vEgo @0 :Float32;', 'vEgo @0 :Float32;  # m/s\n  aEgo @6 :Float32;'),  # 새 항목
  (CAR, 'vEgo @0 :Float32;', 'vEgo  @0: Float32 ;'),  # 띄어쓰기
  (CAR, 'canError @0;', 'canError @0; newAlert @1;'),  # 화면이 읽지 않는 enum
  (CAR, 'mass @0 :Float32;', 'mass @0 :Float64;'),  # 화면이 받지 않는 메시지
  (LOG, 'can @3 :List(CanData);', 'can @3 :List(CanData);\n    boot @4 :Text;'),  # 새 서비스
  (LOG, 'can @3 :List(CanData);', 'canDEPRECATED @3 :List(CanData);'),
  (LOG, 'address @0 :UInt32;', 'address @0 :UInt64;'),
  (SENDERS, '"can": Service(100.)', '"can": Service(50.), "boot": Service(0.)'),
])
def test_messages_may_grow(repo, built, name, old, new):
  assert check_after(repo, built, name, old, new) == built / ih.LIBRARY


@pytest.mark.parametrize('name, old, new', [
  (CAR, 'vEgo @0 :Float32;', 'vEgo @0 :Float64;'),  # 형
  (CAR, 'vEgo @0 :Float32;', 'vEgo @6 :Float32;'),  # 번호
  (CAR, 'vEgo @0 :Float32;', 'vEgoDEPRECATED @0 :Float32;'),  # 이름
  (CAR, 'vEgo @0 :Float32;', 'vEgo @0 :Float32 = 1;'),  # 기본값
  (CAR, 'vEgo @0 :Float32;', ''),
  (CAR, 'fl @0 :Float32;', 'fl @0 :Float64;'),  # 안에 든 struct
  (CAR, 'brake @3 :Float32;', 'brake @3 :Int32;'),  # group
  (CAR, 'drive @1;', 'drive @1; reverse @2;'),  # 읽는 enum 과 union 은 늘어도 안 된다
  (CAR, 'torque @5 :Float32;', 'torque @5 :Float32; pid @6 :Float32;'),
  (CAR, 'enum GearShifter {', 'enum Gear {'),
  (CAR, 'canError @0;', 'other @0;'),
  (LOG, 'logMonoTime @0 :UInt64;', 'logMonoTime @0 :Int64;'),
  (LOG, 'carState @1 :Car.CarState;', 'carState @4 :Car.CarState;'),
  (SENDERS, '"carState": Service(100.)', '"carState": Service(50.)'),
  (SENDERS, '"carState": Service(100.)', '"carState": Service(100., 2000)'),
])
def test_messages_the_screen_reads_may_not_change(repo, built, name, old, new):
  with pytest.raises(ih.Mismatch, match='message definition changed'):
    check_after(repo, built, name, old, new)


@pytest.mark.parametrize('name, old, new', [
  (LOG, 'carState @1 :Car.CarState;', ''), (SENDERS, '"carState": Service(100.),', ''), (CAR, 'struct CarParams {', 'struct CarParams'),
])
def test_unusable_definitions_are_refused(repo, built, name, old, new):
  with pytest.raises(ih.InputError):
    check_after(repo, built, name, old, new)


def test_the_real_definitions_are_read():
  found = ih.messages()
  places = {place.rsplit('/', 1)[-1].split(' @')[0] for place in found}
  assert {'struct ModelDataV2', 'struct CarState', 'struct RadarState', 'struct CarrotMan', 'enum GearShifter', 'enum AlertStatus'} <= places
  assert len(found['services.py']) == len(found['Event']) - 2 > 20
  crates = (ih.ROOT / ih.WORKSPACE / 'crates').rglob('*.rs')
  assert not [path for path in crates if any(name in path.read_text(encoding='utf-8') for name in ih.UNREAD_ENUMS)]


def test_manifest_contents(repo, built):
  manifest = json.loads((built / ih.MANIFEST).read_text())
  assert manifest == {'schema': 3, 'abi': ih.ABI, 'arch': 'aarch64', 'rust': '1.94.1', 'inputs': ih.input_hash(repo, 'aarch64'),
                      'shared': ih.shared_hash(repo), 'host': ih.host_hash(repo), 'assets': ['fonts/font.ttf'],
                      'files': {ih.LIBRARY: ih.file_hash(built / ih.LIBRARY)}, 'messages': ih.messages(repo)}
  assert ih.check(built, manifest['inputs'], repo, 'aarch64') == built / ih.LIBRARY


@pytest.mark.parametrize('key, value', [
  ('schema', 1), ('abi', 0), ('arch', 'x86_64'), ('rust', '1.0'), ('inputs', 'old'), ('files', {}), ('files', None),
  ('messages', {}), ('messages', None), ('assets', []), ('assets', None), ('assets', ['images/gone.png']),
])
def test_check_rejects_a_different_manifest(repo, built, key, value):
  path = built / ih.MANIFEST
  path.write_text(json.dumps(json.loads(path.read_text()) | {key: value}))
  with pytest.raises(ih.Mismatch):
    ih.check(built, ih.input_hash(repo, 'aarch64'), repo, 'aarch64')
  # 앞서 만든 것을 쓸 때 눈감아 주는 것은 소스와 Rust 판뿐이다.
  if key in ('rust', 'inputs'):
    assert ih.check_usable(built, repo, 'aarch64') == built / ih.LIBRARY
  else:
    with pytest.raises(ih.Mismatch):
      ih.check_usable(built, repo, 'aarch64')


@pytest.mark.parametrize('name, usable', [
  (f'{ih.WORKSPACE}/crates/app/src/lib.rs', True), (f'{ih.WORKSPACE}/crates/app/src/new.rs', True),
  (f'{ih.WORKSPACE}/Cargo.lock', True), (f'{ih.WORKSPACE}/assets/images/new.png', True),
  *((name, False) for name in ih.HOST_FILES),
  ('msgq_repo/msgq/msgq.cc', False), ('msgq_repo/msgq/visionipc/visionbuf.h', False), ('openpilot/cereal/include/c++.capnp', False),
])
def test_code_pushed_before_its_library_keeps_the_older_one(repo, built, name, usable):
  (repo / name).parent.mkdir(parents=True, exist_ok=True)
  (repo / name).write_text('changed')
  if name in HOST:  # 화면 코드가 그대로면 완성 파일은 여전히 맞는다
    assert ih.check(built, ih.input_hash(repo, 'aarch64'), repo, 'aarch64') == built / ih.LIBRARY
  else:
    with pytest.raises(ih.Mismatch):
      ih.check(built, ih.input_hash(repo, 'aarch64'), repo, 'aarch64')
  if usable:
    assert ih.check_usable(built, repo, 'aarch64') == built / ih.LIBRARY
  else:
    with pytest.raises(ih.Mismatch, match='(shared|host) is'):
      ih.check_usable(built, repo, 'aarch64')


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
  with pytest.raises(ih.Mismatch):
    ih.check_usable(built, repo, 'aarch64')


def test_header_and_manifest_agree_on_the_abi():
  header = (ih.ROOT / ih.WORKSPACE / 'crates/app/include/carrot_onroad.h').read_text(encoding='utf-8')
  assert re.search(r'^#define CARROT_ONROAD_ABI (\d+)$', header, re.MULTILINE)[1] == str(ih.ABI)


def test_command_reports_a_missing_library(tmp_path):
  result = subprocess.run([sys.executable, ih.__file__, 'write', str(tmp_path)], capture_output=True, text=True)
  assert result.returncode == 1
  assert ih.LIBRARY in result.stderr
