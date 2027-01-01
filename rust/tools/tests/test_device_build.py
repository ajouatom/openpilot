"""Parts of device_build.sh and its helpers that decide what a comma runs next, on scratch trees."""
import os
import re
import subprocess
import tempfile
import unittest  # noqa: TID251 - stdlib-only device packaging tests
from pathlib import Path

TOOLS = Path(__file__).resolve().parents[1]
SCRIPT = (TOOLS / 'device_build.sh').read_text()


def part(start, end):
  return re.search(rf'^{start}.*?^{end}$', SCRIPT, re.M | re.S).group()


MODELS_THERE = re.search(r'^models_there\(\) .*\n', SCRIPT, re.M).group()


class DeviceBuildTests(unittest.TestCase):
  def setUp(self):
    self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))

  def bash(self, script, check=True):
    env = {'PATH': os.environ['PATH'], 'GIT_CONFIG_NOSYSTEM': '1', 'GIT_CONFIG_GLOBAL': os.devnull,
           'GIT_AUTHOR_NAME': 't', 'GIT_AUTHOR_EMAIL': 't@example.invalid',
           'GIT_COMMITTER_NAME': 't', 'GIT_COMMITTER_EMAIL': 't@example.invalid'}
    result = subprocess.run(['bash', '-c', 'set -uo pipefail\n' + script], cwd=self.root, env=env, text=True,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    if check:
      self.assertEqual(result.returncode, 0, result.stdout)
    return result

  def test_go_back_skips_every_entry_of_the_refused_update(self):
    go_back = part(r'go_back\(\) \{', r'\}')
    self.bash('git init -q -b wip && git commit -q --allow-empty -m old && git tag old')
    self.assertEqual(self.bash(f'head=$(git rev-parse HEAD)\n{go_back}\ngo_back', check=False).returncode, 1)
    new = 'git commit-tree -p old -m new old^{tree}'
    for name, move, branch in (
      ('from another branch', 'git checkout -q -B ours $new && git reset -q --hard $new', 'wip'),
      ('same branch', 'git checkout -q -B wip $new && git reset -q --hard && git reset -q --hard', 'wip'),
      ('pull', 'git merge -q --ff-only $new', 'wip'),
      ('detached', 'git switch -q --detach $new && git reset -q --hard', 'wip'),
    ):
      with self.subTest(name):
        self.bash(f'git switch -q -C wip old && rm -rf .git/logs && git reset -q --hard && new=$({new})\n'
                  # A comma in use has hundreds of entries: grep closes the pipe while git still writes.
                  f'for _ in $(seq 9); do cat .git/logs/HEAD .git/logs/HEAD > log && cp log .git/logs/HEAD; done; {move}')
        self.bash(f'head=$(git rev-parse HEAD)\n{go_back}\ngo_back')
        self.assertEqual(self.bash('git branch --show-current; git describe --tags').stdout.split(), [branch, 'old'])

  def test_a_release_that_did_not_start_is_rejected_by_commit(self):
    marker = part('  if \\[\\[ -e rust/.prebuilt-pending', '    fi')
    rust = self.root / 'rust'
    (rust / 'bin').mkdir(parents=True)
    rejected = rust / '.prebuilt-rejected'
    run = f'stamp=rust/.device-built head=X\n{marker}\nfi'
    (rust / '.prebuilt-pending').write_text(f"{(rust / 'bin').stat().st_ino}\n")
    self.bash(run)  # no stamp: the power went before the trial could start
    self.assertFalse(rejected.exists())
    (rust / '.device-built').write_text('X\n')
    self.bash(run)
    self.assertFalse(rejected.exists())  # a second start
    self.bash(run)
    self.assertEqual(rejected.read_text(), 'X\n')

  def test_a_full_comma_is_told_what_to_do_and_not_to_compile_from_nothing(self):
    script = (
      'fail() { echo "FAIL $1"; exit 1; }; status() { echo "$1"; }; store=$PWD; log=$PWD/log; head=h; result=12\n'
      "echo 'Prebuilt unavailable: not enough free space: 1.0 GB, 2.3 GB needed' > log\n" + part('  case [$]result in', '  esac'))
    result = self.bash(script, check=False)
    self.assertEqual(result.returncode, 1)
    self.assertIn('FAIL This comma has not enough free space: 1.0 GB, 2.3 GB needed. Delete recordings', result.stdout)
    (self.root / 'target').mkdir()
    self.assertIn('compiling what changed', self.bash(script).stdout)

  def test_every_start_drops_cut_off_downloads_unless_git_runs(self):
    # From the line to the exit of a version already built.
    start = MODELS_THERE + part('  # Git leaves one for each', '  fi\nfi').removesuffix('\nfi')
    self.bash('git init -q && git commit -q --allow-empty -m a && git repack -adq && mkdir -p rust/bin/dri{ving,ver}-models'
              ' && tee rust/bin/dri{ving,ver}-models/current.json <<< x'
              ' && touch rust/bin/openpilot-launch && chmod +x rust/bin/openpilot-launch && git rev-parse HEAD > rust/.device-built')
    packs = self.root / '.git/objects/pack'
    kept = sorted(p.name for p in packs.iterdir())
    self.assertTrue(any(name.endswith('.pack') for name in kept))
    for running in (True, False):
      (packs / 'tmp_pack_Ab12Cd').write_text('x')
      self.bash(f'pgrep() {{ {"true" if running else "false"}; }}\ninstall_codec() {{ true; }}\n'
                f'broken= prebuilt=1 stamp=rust/.device-built head=$(git rev-parse HEAD)\n{start}\necho "not reached"; exit 1')
      self.assertEqual(sorted(p.name for p in packs.iterdir()), sorted(kept + ['tmp_pack_Ab12Cd'] * running))
    self.bash('git fsck --strict')

  def test_a_missing_model_is_unpacked_again_in_a_version_already_built(self):
    start = MODELS_THERE + part('  if \\[\\[ -z \\$broken', '  fi')
    assets = re.search(r'^if (\[\[ -L rust/bin \|\| .*); then$', SCRIPT, re.M).group(1)
    for name in ('driving-models', 'driver-models'):
      (self.root / 'rust/bin' / name).mkdir(parents=True)
      (self.root / 'rust/bin' / name / 'current.json').write_text('x')
    self.bash('touch rust/bin/openpilot-launch && chmod +x rust/bin/openpilot-launch && echo X | tee rust/.device-built rust/bin/.assets')
    run = ('install_codec() { true; }\nbroken= prebuilt=0 stamp=rust/.device-built head=X assets_stamp=rust/bin/.assets assets_id=X\n'
           f'{start}\nif {assets}; then echo unpacked; fi')
    self.assertEqual(self.bash(run).stdout, '')
    for name in ('driving-models', 'driver-models'):
      pointer = self.root / 'rust/bin' / name / 'current.json'
      pointer.write_text('')  # a power cut
      self.assertEqual(self.bash(run).stdout, 'unpacked\n')
      pointer.unlink()
      self.assertEqual(self.bash(run).stdout, 'unpacked\n')
      pointer.write_text('x')

  def test_old_programs_of_the_bundle_never_count_as_built(self):
    start = MODELS_THERE + part('  if \\[\\[ -z \\$broken', '  fi')
    block = part('if \\[\\[ -L rust/bin', 'fi')
    self.bash('mkdir -p rust/bin/dri{ving,ver}-models && echo x > rust/bin/driver-models/current.json'
              ' && touch rust/bin/openpilot-launch && chmod +x rust/bin/openpilot-launch'
              ' && echo new > rust/bin/openpilot-process-child && echo X | tee rust/.device-built rust/bin/.assets')
    pointers = 'echo x | tee rust/bin/dri{ving,ver}-models/current.json > /dev/null'
    for cut in ('echo old > rust/bin/openpilot-process-child; ' + pointers + '; exit 7',  # the power goes in the unpacking
                'echo old > rust/bin/openpilot-process-child; ' + pointers):  # or after it, before the install
      with self.subTest(cut):
        self.bash('rm -f rust/bin/driving-models/current.json; echo X > rust/.device-built')
        run = ('install_codec() { true; }\nstatus() { :; }\nfail() { exit 1; }\ngit() { :; }\nsettle_files() { :; }\n'
               f'install_update_helper() {{ :; }}\nstart_ui() {{ :; }}\nunpack() {{ {cut}; }}\n'
               'broken= prebuilt=0 stamp=rust/.device-built head=X assets_stamp=rust/bin/.assets assets_id=X\n'
               f'{start}\n{block}\necho compiles')
        self.bash(run, check=False)
        self.assertEqual((self.root / 'rust/bin/openpilot-process-child').read_text(), 'old\n')
        self.assertEqual((self.root / 'rust/bin/.assets').exists(), 'exit 7' not in cut)  # half a bundle is unpacked again
        again = run.replace('exit 7', 'true')  # this time the power stays
        self.assertEqual(self.bash(again).stdout, 'compiles\n')  # the next start does not take it for built

  def test_a_selectable_model_that_did_not_unpack_is_not_taken_for_installed(self):
    loop = part('for internal in cheddar', 'done')
    (self.root / 'device-inputs').mkdir()
    (self.root / 'rust/bin').mkdir(parents=True)
    (self.root / 'device-inputs/MANIFEST').write_text('0  cheddar.tar.zst.000\n')
    pointer = self.root / 'rust/bin/driving-models-cheddar/current.json'
    work = f'mkdir -p {pointer.parent} && echo $version > {pointer}'

    def start(version, unpack=work):
      text = self.bash(f'version={version}\nbundle_id() {{ echo $version; }}\nstatus() {{ echo "$1"; }}\nunpack() {{ {unpack}; }}\n{loop}').stdout
      return 'Preparing' in text, pointer.exists() and pointer.read_text() == f'{version}\n'

    self.assertEqual(start('A'), (True, True))
    self.assertEqual(start('A'), (False, True))
    self.assertEqual(start('B', f'mkdir -p {pointer.parent}; false'), (True, False))
    self.assertEqual(start('A'), (True, True))  # back to the version before
    self.bash(f'version=B\nbundle_id() {{ echo B; }}\nstatus() {{ :; }}\nunpack() {{ {work}; exit 0; }}\n{loop}')  # cut off half way
    self.assertEqual(start('A'), (True, True))
    pointer.write_text('')
    self.assertEqual(start('A'), (True, True))

  def test_pointers_left_by_a_branch_change_become_the_unpacked_files_again(self):
    settle = part(r'settle_files\(\) \{', r'\}')
    base = 'openpilot/selfdrive/carrot/'
    names = [base + n for n in ('web/assets/alert_camera.svg', 'web/assets/alert_police.svg',
                                'xiaoge/assets/lane.onnx', 'xiaoge/assets/v_asm_model.onnx')]
    pointer = 'version https://git-lfs.github.com/spec/v1\noid sha256:' + 'a' * 64 + '\nsize 13194895\n'
    whole = {name: name * 20 for name in names}

    def write(files):
      for name, text in files.items():
        (self.root / name).parent.mkdir(parents=True, exist_ok=True)
        (self.root / name).write_text(text)

    def read():
      return {name: (self.root / name).read_text() for name in names}

    (self.root / 'rust/bin').mkdir(parents=True)
    (self.root / 'device-inputs').mkdir()
    write(whole | {'rust/bin/newer': 'old'})
    self.bash('tar -c ./openpilot ./rust | zstd -q | split -b 200 - device-inputs/assets.tar.zst.')
    run = f'zstd=zstd\n{settle}\nsettle_files'
    write(dict.fromkeys(names, pointer) | {'rust/bin/newer': 'new'})
    self.bash(run)
    self.assertEqual(read(), dict.fromkeys(names, pointer))  # a first install unpacks everything later
    (self.root / 'rust/bin/.assets').touch()
    self.bash(run)
    self.assertEqual(read(), whole)
    self.assertEqual((self.root / 'rust/bin/newer').read_text(), 'new')
    write({names[2]: '', names[3]: 'edited' * 99})
    (self.root / names[0]).unlink()
    self.bash(run)  # only the damaged and the missing one
    self.assertEqual(read(), whole | {names[3]: 'edited' * 99})
    self.bash(f'zstd() {{ echo used; exit 1; }}\n{run}; rm device-inputs/*')
    write({names[2]: pointer})
    self.bash(run, check=False)  # the bundle is gone: the comma still starts
    self.assertEqual(read()[names[2]], pointer)
    self.assertFalse((self.root / 'rust/bin/.restore').exists())

  def test_zero_length_outputs_are_dropped_with_their_fingerprints(self):
    scan = part('for release in "\\$store"/target/release', 'done')
    base = self.root / 'target'
    broken = ['release/deps/libserde_derive-11aa.so', 'release/build/serde-22bb/build-script-build',
              'aarch64-unknown-linux-gnu/release/deps/openpilot_card-33cc']
    kept = ['release/deps/libsyn-44dd.rlib', 'release/build/serde-55ee/stderr', 'aarch64-unknown-linux-gnu/release/build/x-66ff/output']
    for name in broken + kept:
      path = base / name
      path.parent.mkdir(parents=True, exist_ok=True)
      path.write_text('x' if name.endswith('.rlib') else '')
      unit = path if path.parent.name == 'deps' else path.parent
      (base / name.split('release/')[0] / 'release/.fingerprint' / ('unit-' + unit.name.split('.')[0].rsplit('-', 1)[1])).mkdir(parents=True)
    self.bash(f'store=. ; status() {{ echo "$1"; }}\n{scan}')
    self.assertEqual([n for n in broken + kept if (base / n).exists()], kept)
    self.assertEqual(sorted(p.name for p in base.glob('**/.fingerprint/*')), ['unit-44dd', 'unit-55ee', 'unit-66ff'])

  @unittest.skipIf(Path('/AGNOS').exists(), 'PC only')
  def test_update_refuses_a_version_that_cannot_compile_here(self):
    helper = (TOOLS / 'device_stage_update.sh').read_text()
    self.assertEqual(helper.count('-f /AGNOS'), 1)
    (self.root.parent / f'{self.root.name}.sh').write_text(helper.replace('-f /AGNOS', '-d .git'))
    self.addCleanup((self.root.parent / f'{self.root.name}.sh').unlink)
    self.bash('git init -q && git commit -q --allow-empty -m wip && git tag wip && mkdir -p rust/tools device-inputs/arm64'
              ' && touch rust/tools/device_build.sh && git add . && git commit -qm old && git tag old'
              ' && touch device-inputs/arm64/tools.tar.zst && git add . && git commit -qm new && git tag new'
              ' && git commit -q --allow-empty -m newer')
    run = f'bash ../{self.root.name}.sh --root . --detach --target '
    self.assertEqual(self.bash(run + 'old', check=False).returncode, 1)
    self.assertEqual(self.bash('git log -1 --format=%s').stdout, 'newer\n')
    for target in ('new', 'wip'):  # carrot-wip has no device_build.sh and needs no compiler
      self.bash(run + target)
      self.assertEqual(self.bash('git log -1 --format=%s').stdout, f'{target}\n')


if __name__ == '__main__':
  unittest.main()
