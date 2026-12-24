import hashlib
import os
from pathlib import Path
import signal
import shutil
import subprocess
import sys
import time

import pytest

from openpilot.common.basedir import BASEDIR


def _wait_for_line(path: Path, expected: str, timeout: float = 5.0) -> None:
  deadline = time.monotonic() + timeout
  while time.monotonic() < deadline:
    if path.exists() and expected in path.read_text(encoding="utf-8").splitlines():
      return
    time.sleep(0.05)
  output = path.read_text(encoding="utf-8") if path.exists() else "<missing>"
  pytest.fail(f"timed out waiting for {expected!r} in watchdog output:\n{output}")


def _write_fake_command(path: Path, body: str) -> None:
  # The fake bin directory shadows bash itself once restart.sh is running.
  bash = shutil.which("bash")
  assert bash is not None
  path.write_text(f"#!{bash}\n{body}\n", encoding="utf-8")
  path.chmod(0o755)


@pytest.mark.skipif(sys.platform == "win32", reason="requires a POSIX shell")
def test_restart_waits_for_old_web_watchdog_before_relaunch(tmp_path: Path) -> None:
  bash = shutil.which("bash")
  if bash is None:
    pytest.skip("bash is unavailable")

  fake_bin = tmp_path / "bin"
  fake_bin.mkdir()
  trace = tmp_path / "trace"
  pgrep_count = tmp_path / "pgrep_count"

  for name in ("git", "pkill", "rm", "sleep", "tmux", "bash"):
    _write_fake_command(
      fake_bin / name,
      f"printf '{name}:%s\\n' \"$*\" >> \"$CARROT_WEB_TEST_TRACE\"\nexit 0",
    )

  _write_fake_command(
    fake_bin / "pgrep",
    """printf 'pgrep:%s\\n' "$*" >> "$CARROT_WEB_TEST_TRACE"
if [[ "$1" == "-f" && "carrot_web_watchdog.sh" =~ $2 ]]; then
  count="$(cat "$CARROT_WEB_TEST_PGREP_COUNT" 2>/dev/null || printf 0)"
  count=$((count + 1))
  printf '%s\\n' "$count" > "$CARROT_WEB_TEST_PGREP_COUNT"
  if [ "$count" -eq 1 ]; then
    exit 0
  fi
fi
exit 1""",
  )

  env = os.environ.copy()
  env.update({
    "PATH": f"{fake_bin}{os.pathsep}{env.get('PATH', '')}",
    "CARROT_WEB_TEST_TRACE": str(trace),
    "CARROT_WEB_TEST_PGREP_COUNT": str(pgrep_count),
  })
  result = subprocess.run(
    [bash, str(Path(BASEDIR) / "restart.sh")],
    env=env,
    capture_output=True,
    text=True,
    timeout=5,
    check=False,
  )

  assert result.returncode == 0, result.stdout + result.stderr
  lines = trace.read_text(encoding="utf-8").splitlines()
  watchdog_checks = [i for i, line in enumerate(lines) if "pgrep:-f [c]arrot_web_watchdog" in line]
  server_checks = [i for i, line in enumerate(lines) if "pgrep:-f [o]penpilot.selfdrive.carrot.carrot_server" in line]
  relaunch = next(i for i, line in enumerate(lines) if line.startswith("tmux:new -s comma"))

  assert len(watchdog_checks) == 2
  assert server_checks
  assert max(*watchdog_checks, *server_checks) < relaunch


@pytest.fixture
def entry(tmp_path: Path):
  repo = tmp_path / "openpilot"
  data = tmp_path / "carrot"
  package = repo / "openpilot/selfdrive/carrot/web_prebuilt/aarch64"
  watch = repo / "scripts/carrot_web_watchdog.sh"
  manager = repo / "openpilot/selfdrive/carrot/carrot_server.py"
  source = Path(BASEDIR)
  for path in (watch, manager):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text((source / path.relative_to(repo)).read_text().replace("/data/carrot", str(data))
                    .replace("/tmp/carrot_web_watchdog.lock", str(tmp_path / "watch.lock")))
  package.mkdir(parents=True)
  (package / "package").mkdir()
  fake = tmp_path / "bin"
  fake.mkdir()
  trace = tmp_path / "trace"
  trace.touch()
  lease = tmp_path / "lease"
  lease.write_text("10.20.30.40")
  lock = tmp_path / "watch.lock"
  _write_fake_command(fake / "sleep", """
[[ $1 == 3 ]] || echo "$1" >> "$PAUSES"
exec /bin/sleep "${PAUSE:-0.04}"
""")
  _write_fake_command(fake / "ip", """
echo '2: wlan0 inet 203.0.113.2/24 scope global wlan0'
echo '3: rmnet0 inet 10.0.0.1/24 scope global rmnet0'
if [[ -f $WIRED ]]; then echo '4: eth0 inet 172.16.0.3/24 scope global eth0'; fi
if [[ -s $LEASE ]]; then echo "2: wlan0 inet $(cat "$LEASE")/24 scope global wlan0"; fi
""")
  pauses = tmp_path / "pauses"
  executable = package / "package/carrot-web"
  _write_fake_command(executable, """
[[ $CARROT_WEB_WATCHDOG_PID == "$PPID" ]] || exit 1
[[ $2 == install || $3 == manager && $CARROT_WEB_EXTERNAL == 0 || $3 == external && $CARROT_WEB_EXTERNAL == 1 ]] || exit 1
exec 7>>"$LOCK"
flock -n 7 || exit 0
if [[ $2 == install ]]; then
  echo install >> "$TRACE"
  [[ ! -e $DATA.broken ]] || exit 1
  mkdir -p "$DATA/bootstrap/7000"
  cp /proc/self/fd/8 "$DATA/bootstrap/7000/carrot-web"
  chmod 700 "$DATA/bootstrap/7000/carrot-web"
  printf '{"build":"%s-aarch64-candidate"}' "$SOURCE" > "$DATA/attempted-7000.json"
  exit 0
fi
[[ ! -e $DATA.rejected ]] || { echo rejected >> "$TRACE"; exit 1; }
trap 'echo stopped >> "$TRACE"; exit 0' TERM
echo "$* cores=$CARROT_WEB_CORES" >> "$TRACE"
while :; do /bin/sleep 0.02; done
""")
  build = "a" * 40
  (package / "build-id").write_text(build + "\n")
  (package / "selector.sha256").write_text(hashlib.sha256(executable.read_bytes()).hexdigest() + "\n")
  for args in (["init", "-q"], ["add", "."], ["-c", "user.name=Test", "-c", "user.email=test@example.invalid", "commit", "-qm", "fixture"]):
    subprocess.run(["git", *args], cwd=repo, check=True, timeout=5)
  env = dict(PATH=f"{fake}:/usr/bin:/bin", TRACE=str(trace), PAUSES=str(pauses), LOCK=str(lock), SOURCE=build,
             LEASE=str(lease), WIRED=str(tmp_path / "wired"), DATA=str(data))
  processes = []

  def start(mode="external", **extra):
    cmd = ["bash", str(watch), str(repo)] if mode == "external" else [sys.executable, str(manager)]
    proc = subprocess.Popen(cmd, cwd=repo, env=env | extra, start_new_session=True)
    processes.append(proc)
    return proc

  try:
    yield start, trace, lease, data, package
  finally:
    for proc in processes:
      if proc.poll() is None:
        os.killpg(proc.pid, signal.SIGKILL)
      proc.wait(timeout=3)


def test_native_watchdog_dhcp_and_single_owner(entry, tmp_path):
  start, trace, lease, data, package = entry
  lease.write_text("")
  (tmp_path / "watch.pid").write_text(f"{os.getpid()}\n")
  owner = start()
  _wait_for_line(trace, "install")
  assert b"carrot_web_watchdog.sh" in Path(f"/proc/{owner.pid}/cmdline").read_bytes()
  (tmp_path / "wired").touch()
  wired = "device 172.16.0.3 external cores=0,1,2"
  _wait_for_line(trace, wired)
  assert start("manager").wait(timeout=3) == 0
  lease.write_text("172.31.2.4")
  first = "device 172.31.2.4 external cores=0,1,2"
  _wait_for_line(trace, first)
  # Swap leases atomically. A transient empty file would advertise only Ethernet.
  updated = tmp_path / "updated"
  updated.write_text("192.168.2.6")
  updated.replace(lease)
  second = "device 192.168.2.6 external cores=0,1,2"
  _wait_for_line(trace, second)
  owner.terminate()
  assert owner.wait(timeout=3) == 0
  assert trace.read_text().splitlines() == ["install", wired, "stopped", first, "stopped", second, "stopped"]
  assert (data / "trust/7000/bootstrap.sha256").read_bytes() == (package / "selector.sha256").read_bytes()
  assert subprocess.run(["flock", "-n", tmp_path / "watch.lock", "true"], timeout=3).returncode == 0


def test_native_manager_uses_pinned_bootstrap_after_checkout_replacement(entry):
  start, trace, _, data, package = entry
  owner = start("manager", CARROT_WEB_EXTERNAL="0", CARROT_WEB_CORES="2,3")
  _wait_for_line(trace, "device 10.20.30.40 manager cores=2,3")
  assert b"openpilot.selfdrive.carrot.carrot_server" in Path(f"/proc/{owner.pid}/cmdline").read_bytes()
  owner.send_signal(signal.SIGINT)
  assert owner.wait(timeout=3) == 0
  pin = data / "trust/7000/bootstrap.sha256"
  inode = pin.stat().st_ino
  _write_fake_command(package / "package/carrot-web", 'echo untrusted >> "$TRACE"')
  owner = start()
  _wait_for_line(trace, "device 10.20.30.40 external cores=0,1,2")
  owner.terminate()
  assert owner.wait(timeout=3) == 0
  assert pin.stat().st_ino == inode
  _write_fake_command(data / "bootstrap/7000/carrot-web", 'echo untrusted >> "$TRACE"')
  assert start("manager").wait(timeout=3) == 1
  assert "untrusted" not in trace.read_text()


def test_uncommitted_metadata_is_refused(entry):
  start, trace, _, data, package = entry
  (package / "build-id").write_text("b" * 40 + "\n")
  assert start("manager").wait(timeout=3) == 1
  assert not (data / "trust").exists()
  assert not trace.read_text()


# What the Python web left running: scripts/carrot_web_watchdog.sh before the native one.
LEGACY_WATCHDOG = """
exec 9>"$CARROT_WEB_LOCK_FILE"
flock -n 9 || exit 0
trap 'exit 0' INT TERM
export CARROT_WEB_EXTERNAL=1
while true; do
  "$2" -m openpilot.selfdrive.carrot.carrot_server --host 0.0.0.0 --port 7000
  # The lock of a killed program is not free at once.
  ( /bin/sleep 0.7 & )
  sleep 2
done
"""


@pytest.fixture
def legacy(entry, tmp_path):
  """A checkout pulled under a running Python web. Its later servers come from the new checkout."""
  start, trace, _, _, _ = entry
  watch = tmp_path / "openpilot/scripts/carrot_web_watchdog.sh"
  manager = tmp_path / "openpilot/openpilot/selfdrive/carrot/carrot_server.py"
  _write_fake_command(tmp_path / "bin/python3", f"""
if [[ -e {tmp_path}/pulled ]]; then exec {sys.executable} {manager}; fi
echo "$$ legacy" >> "$TRACE"
while [[ ! -e {tmp_path}/crash ]]; do /bin/sleep 0.02; done
""")
  pulled = watch.read_text()
  watch.write_text(LEGACY_WATCHDOG)
  env = {"PATH": f"{tmp_path / 'bin'}:/usr/bin:/bin", "TRACE": str(trace), "LOCK": str(tmp_path / "watch.lock"),
         "CARROT_WEB_LOCK_FILE": str(tmp_path / "watch.lock"), "SOURCE": "a" * 40, "LEASE": str(tmp_path / "lease"),
         "WIRED": str(tmp_path / "wired"), "DATA": str(tmp_path / "carrot"), "PAUSES": str(tmp_path / "pauses")}
  python = str(tmp_path / "bin/python3")
  owner = subprocess.Popen(["bash", str(watch), str(tmp_path / "openpilot"), python], env=env, start_new_session=True)
  # Another program with the same words in its arguments does not hold the lock.
  other = subprocess.Popen(["bash", "-c", "while :; do /bin/sleep 0.1; done", str(watch), "repo", python],
                           env=env, start_new_session=True)
  try:
    deadline = time.monotonic() + 5
    while " legacy" not in trace.read_text():
      assert time.monotonic() < deadline
      time.sleep(0.02)
    # Git replaces the file. The running shell keeps reading the old one.
    watch.unlink()
    watch.write_text(pulled)
    (tmp_path / "pulled").touch()
    yield start, trace, owner
    assert other.poll() is None
  finally:
    for proc in (owner, other):
      try:
        os.killpg(proc.pid, signal.SIGKILL)
      except ProcessLookupError:
        pass
      proc.wait(timeout=3)


NATIVE = "device 10.20.30.40 external cores=0,1,2"


def test_relaunch_without_reboot_replaces_the_python_web(legacy):
  start, trace, owner = legacy
  server = int(trace.read_text().split()[0])
  native = start()
  _wait_for_line(trace, NATIVE)
  assert owner.wait(timeout=3) == -signal.SIGKILL
  assert not Path(f"/proc/{server}").exists()
  native.terminate()
  assert native.wait(timeout=3) == 0


def test_python_web_that_dies_after_a_pull_is_replaced(legacy, tmp_path):
  _, trace, owner = legacy
  (tmp_path / "crash").touch()
  _wait_for_line(trace, NATIVE)
  assert owner.wait(timeout=3) == -signal.SIGKILL


def test_first_installation_is_retried_until_the_cause_is_gone(entry, tmp_path):
  start, trace, _, data, package = entry
  broken = Path(f"{data}.broken")
  broken.touch()
  assert start("manager").wait(timeout=3) == 1
  assert trace.read_text().splitlines() == ["install"]
  owner = start()
  deadline = time.monotonic() + 5
  while trace.read_text().count("install") < 6:
    assert owner.poll() is None and time.monotonic() < deadline, trace.read_text()
    time.sleep(0.02)
  # Every pause is a row of short waits, so that a signal is never late.
  waits = (tmp_path / "pauses").read_text().split()
  assert set(waits) == {"1"}
  # A half finished pull is no different from a full disk.
  program = package / "package/carrot-web"
  program.rename(tmp_path / "missing")
  broken.unlink()
  time.sleep(0.2)
  assert owner.poll() is None
  (tmp_path / "missing").rename(program)
  _wait_for_line(trace, NATIVE)
  owner.terminate()
  assert owner.wait(timeout=3) == 0


def test_all_rejected_versions_are_tried_again(entry):
  start, trace, _, data, _ = entry
  rejected = Path(f"{data}.rejected")
  rejected.touch()
  assert start("manager").wait(timeout=3) == 1
  owner = start()
  deadline = time.monotonic() + 5
  while trace.read_text().count("rejected") < 3:
    assert owner.poll() is None and time.monotonic() < deadline, trace.read_text()
    time.sleep(0.02)
  rejected.unlink()
  _wait_for_line(trace, NATIVE)
  owner.terminate()
  assert owner.wait(timeout=3) == 0


def test_a_signal_ends_the_pause_at_once(entry, tmp_path):
  start, trace, _, data, _ = entry
  Path(f"{data}.broken").touch()
  owner = start(PAUSE="30")
  deadline = time.monotonic() + 5
  while not (tmp_path / "pauses").exists():
    assert owner.poll() is None and time.monotonic() < deadline
    time.sleep(0.02)
  owner.terminate()
  assert owner.wait(timeout=3) == 0
