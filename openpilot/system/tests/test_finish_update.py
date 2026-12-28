import os
from pathlib import Path
import shutil
import signal
import subprocess
import time

import pytest

from openpilot.common.basedir import BASEDIR


SCRIPT = Path(BASEDIR) / 'scripts/finish_update.sh'
STARTERS = ('launch_openpilot.sh', 'launch_env.sh', 'launch_chffrplus.sh', 'scripts/finish_update.sh')


def git(repo, *args, check=True):
  return subprocess.run(['git', '-C', str(repo), *args], check=check, capture_output=True, text=True).stdout.strip()


def write(repo, name, text):
  path = repo / name
  path.parent.mkdir(parents=True, exist_ok=True)
  path.write_text(text)


@pytest.fixture
def device(tmp_path):
  """A checkout with the commits of one update: files changed, added and removed."""
  repo = tmp_path / 'device'
  subprocess.run(['git', 'init', '-q', '-b', 'main', str(repo)], check=True)
  git(repo, 'config', 'user.name', 'Update test')
  git(repo, 'config', 'user.email', 'update@example.invalid')
  commits = []
  for text in ('old', 'new'):
    for name in STARTERS:
      write(repo, name, f'{text} {name}\n')
    for number in range(300):
      write(repo, f'code/{number % 7}/file{number}.py', f'{text} {number}\n' * 50)
    write(repo, f'only-{text}/file.txt', text)
    if text == 'new':
      shutil.rmtree(repo / 'only-old')
    git(repo, 'add', '-A')
    git(repo, 'commit', '-qm', text)
    commits.append(git(repo, 'rev-parse', 'HEAD'))
  git(repo, 'reset', '-q', '--hard', commits[0])
  return repo, *commits


def record(repo, start, target, *, start_branch='main', branch='main', old=None):
  (repo / '.git/carrot-update').write_text(
    f'carrot-update 1\nfrom {start}\nfrom-branch {start_branch}\nbranch {branch}\nold {old or start}\ntarget {target}\n')


def half_write(repo, target, share=0.5):
  """What a killed `git reset --hard` leaves: some files, the lock and the old index."""
  names = git(repo, 'ls-tree', '-r', '--name-only', target).splitlines()
  for name in names[:int(len(names) * share)]:
    write(repo, name, git(repo, 'show', f'{target}:{name}') + '\n')
  # Without a sync the last files can be empty.
  write(repo, names[int(len(names) * share)], '')
  (repo / '.git/index.lock').write_bytes(b'half an index')
  (repo / '.git/refs/heads/main.lock').write_text('')


def finish(repo):
  return subprocess.run(['bash', str(SCRIPT), str(repo)], capture_output=True, text=True, timeout=60)


def assert_at(repo, commit, branch='main'):
  assert git(repo, 'rev-parse', 'HEAD') == commit
  assert git(repo, 'symbolic-ref', '-q', '--short', 'HEAD', check=False) == branch
  assert git(repo, 'status', '--porcelain') == ''
  git(repo, 'fsck', '--no-dangling')
  assert not list((repo / '.git').rglob('*.lock'))
  assert not (repo / '.git/carrot-update').exists()


def test_ordinary_boot_changes_nothing(device):
  repo, old, _ = device
  write(repo, 'code/0/file0.py', 'edited by the user\n')
  before = (repo / '.git/index').read_bytes()
  assert finish(repo).returncode == 0
  assert git(repo, 'rev-parse', 'HEAD') == old
  assert (repo / 'code/0/file0.py').read_text() == 'edited by the user\n'
  assert (repo / '.git/index').read_bytes() == before


def test_folder_without_git_boots(tmp_path):
  assert finish(tmp_path).returncode == 0


@pytest.mark.parametrize('share', [0, 0.5, 0.99])
def test_half_written_update_is_finished_once(device, share):
  repo, old, new = device
  record(repo, old, new)
  half_write(repo, new, share)
  result = finish(repo)
  assert result.returncode == 10, result.stdout + result.stderr
  assert_at(repo, new)
  assert finish(repo).returncode == 0


def test_power_cut_damage_to_refs_and_index(device):
  repo, old, new = device
  record(repo, old, new)
  half_write(repo, new)
  (repo / '.git/index').write_bytes(b'')
  (repo / '.git/refs/heads/main').write_text('')
  result = finish(repo)
  assert result.returncode == 10, result.stdout + result.stderr
  assert_at(repo, new)


@pytest.mark.parametrize('damage', [False, True])
def test_missing_target_returns_to_the_old_version(device, damage):
  repo, old, new = device
  half_write(repo, new)
  if damage:  # the commit is there, one file is not: the move itself fails
    blob = git(repo, 'rev-parse', f'{new}:code/3/file3.py')
    (repo / '.git/objects' / blob[:2] / blob[2:]).unlink()
    record(repo, old, new)
  else:
    record(repo, old, 'f' * 40)
  result = finish(repo)
  assert result.returncode == 10, result.stdout + result.stderr
  if damage:
    assert git(repo, 'rev-parse', 'main') == old
    assert git(repo, 'status', '--porcelain') == ''
  else:
    # The added files are unknown here. They stay, nothing else does.
    assert git(repo, 'diff', '--name-only') == ''
    assert git(repo, 'rev-parse', 'main') == old


def test_new_branch_and_way_back(device):
  repo, old, new = device
  record(repo, old, new, branch='user/next', old='-')
  half_write(repo, new)
  assert finish(repo).returncode == 10
  assert_at(repo, new, 'user/next')
  assert git(repo, 'rev-parse', 'main') == old

  record(repo, new, 'f' * 40, start_branch='user/next', branch='main', old=old)
  git(repo, 'update-ref', 'refs/heads/main', new)
  assert finish(repo).returncode == 10
  assert_at(repo, new, 'user/next')
  assert git(repo, 'rev-parse', 'main') == old


def test_detached_target(device):
  repo, old, new = device
  record(repo, old, new, branch='-', old='-')
  half_write(repo, new)
  assert finish(repo).returncode == 10
  assert_at(repo, new, '')
  assert git(repo, 'rev-parse', 'main') == old


@pytest.mark.parametrize('text', [
  '', 'carrot-update 2\n', 'carrot-update 1\nfrom abc\n',
  'carrot-update 1\nfrom {old}\nfrom-branch main\nbranch --upload-pack=x\nold {old}\ntarget {new}\n',
  'carrot-update 1\nfrom {old}\nfrom-branch main\nbranch ../../x\nold {old}\ntarget {new}\n',
  'carrot-update 1\nfrom {old}\nfrom-branch main\nbranch main\nold {old}\ntarget $(touch pwned)\n',
])
def test_unreadable_record_is_dropped(device, text):
  repo, old, new = device
  (repo / '.git/carrot-update').write_text(text.format(old=old, new=new))
  write(repo, 'code/0/file0.py', 'edited by the user\n')
  assert finish(repo).returncode == 0
  assert git(repo, 'rev-parse', 'HEAD') == old
  assert (repo / 'code/0/file0.py').read_text() == 'edited by the user\n'
  assert not (repo / '.git/carrot-update').exists()


def test_later_git_work_by_hand_wins(device):
  repo, old, new = device
  record(repo, old, new)
  git(repo, 'commit', '-q', '--allow-empty', '-m', 'by hand')
  mine = git(repo, 'rev-parse', 'HEAD')
  assert finish(repo).returncode == 0
  assert_at(repo, mine)


def test_repair_survives_being_killed_at_any_moment(device):
  repo, old, new = device
  rounds = 16
  killed = 0
  for step in range(rounds):
    git(repo, 'reset', '-q', '--hard', old)
    record(repo, old, new)
    half_write(repo, new, step / rounds)
    # The first round tells how long a whole repair takes here. A quicker one corrects it.
    process = subprocess.Popen(['bash', str(SCRIPT), str(repo)], stdout=subprocess.DEVNULL,
                               stderr=subprocess.DEVNULL, start_new_session=True)
    began = time.monotonic()
    if step == 0:
      assert process.wait(timeout=60) == 10
      whole = time.monotonic() - began
    else:
      try:
        process.wait(timeout=whole * step / rounds)
        whole = min(whole, time.monotonic() - began)
      except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        killed += 1
        process.wait()
      assert finish(repo).returncode in (0, 10)
    assert_at(repo, new)
  assert killed > rounds / 2


@pytest.fixture
def launch(tmp_path):
  """Runs the repair step of launch_openpilot.sh with a stand-in for the rest of the boot."""
  source = (Path(BASEDIR) / 'launch_openpilot.sh').read_text(encoding='utf-8')
  start = source.index('  # Before anything is built from half old')
  build = '  bash "$RUST_LAUNCH_ROOT/rust/tools/device_build.sh" || exit $?\n'
  assert source.index('== aarch64') < start < source.index(build)
  (tmp_path / '.git').mkdir()
  (tmp_path / 'scripts').mkdir()
  launcher = tmp_path / 'launch_openpilot.sh'
  launcher.write_text(f'RUST_LAUNCH_ROOT={tmp_path}\n{source[start:source.index(build)]}\necho "started $*" >> log\n')
  env = {key: value for key, value in os.environ.items() if key != 'CARROT_UPDATE_FINISHED'}
  env['CARROT_REPO_LOCK_PATH'] = str(tmp_path / 'lock')

  def run(repair=None):
    (tmp_path / 'log').unlink(missing_ok=True)
    if repair is not None:
      (tmp_path / 'scripts/finish_update.sh').write_text(f'echo checked >> log\n{repair}\n')
    subprocess.run(['bash', str(launcher), 'argument'], cwd=tmp_path, env=env, check=True, timeout=10, capture_output=True)
    return (tmp_path / 'log').read_text().splitlines()
  return run


def test_launcher_restarts_itself_once_after_a_repair(launch, tmp_path):
  (tmp_path / '.git/carrot-update').write_text('')
  # The record is still there: a repair that never ends must not start twice.
  assert launch('exit 10') == ['checked', 'started argument']


@pytest.mark.parametrize('repair', ['exit 0', 'exit 1', 'kill -KILL $$', None])
def test_a_failed_or_missing_repair_never_stops_the_boot(launch, tmp_path, repair):
  (tmp_path / '.git/carrot-update').write_text('')
  assert launch(repair)[-1] == 'started argument'


def test_an_ordinary_boot_runs_no_repair(launch):
  assert launch('exit 10') == ['started argument']
