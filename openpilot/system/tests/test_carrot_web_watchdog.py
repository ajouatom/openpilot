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
    path.write_text((source / path.relative_to(repo)).read_text().replace("/data/carrot", str(data)))
  package.mkdir(parents=True)
  (package / "package").mkdir()
  fake = tmp_path / "bin"
  fake.mkdir()
  trace = tmp_path / "trace"
  trace.touch()
  lease = tmp_path / "lease"
  lease.write_text("10.20.30.40")
  lock = tmp_path / "watch.lock"
  _write_fake_command(fake / "sleep", "exec /bin/sleep 0.04")
  _write_fake_command(fake / "ip", """
echo '2: wlan0 inet 203.0.113.2/24 scope global wlan0'
echo '3: rmnet0 inet 10.0.0.1/24 scope global rmnet0'
if [[ -f $WIRED ]]; then echo '4: eth0 inet 172.16.0.3/24 scope global eth0'; fi
if [[ -s $LEASE ]]; then echo "2: wlan0 inet $(cat "$LEASE")/24 scope global wlan0"; fi
""")
  executable = package / "package/carrot-web"
  _write_fake_command(executable, """
[[ $CARROT_WEB_WATCHDOG_PID == "$PPID" ]] || exit 1
[[ $2 == install || $3 == manager && $CARROT_WEB_EXTERNAL == 0 || $3 == external && $CARROT_WEB_EXTERNAL == 1 ]] || exit 1
exec 7>>"$LOCK"
flock -n 7 || exit 0
if [[ $2 == install ]]; then
  echo install >> "$TRACE"
  [[ -z ${FAIL_INSTALL:-} ]] || exit 1
  mkdir -p "$DATA/bootstrap/7000"
  cp /proc/self/fd/8 "$DATA/bootstrap/7000/carrot-web"
  chmod 700 "$DATA/bootstrap/7000/carrot-web"
  printf '{"build":"%s-aarch64-candidate"}' "$SOURCE" > "$DATA/attempted-7000.json"
  exit 0
fi
trap 'echo stopped >> "$TRACE"; exit 0' TERM
echo "$* cores=$CARROT_WEB_CORES" >> "$TRACE"
while :; do /bin/sleep 0.02; done
""")
  build = "a" * 40
  (package / "current.pub").write_bytes(bytes(range(32)))
  (package / "build-id").write_text(build + "\n")
  (package / "selector.sha256").write_text(hashlib.sha256(executable.read_bytes()).hexdigest() + "\n")
  for args in (["init", "-q"], ["add", "."], ["-c", "user.name=Test", "-c", "user.email=test@example.invalid", "commit", "-qm", "fixture"]):
    subprocess.run(["git", *args], cwd=repo, check=True, timeout=5)
  env = dict(PATH=f"{fake}:/usr/bin:/bin", TRACE=str(trace), LOCK=str(lock), SOURCE=build,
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
  start, trace, lease, data, _ = entry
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
  assert (data / "trust/7000/current.pub").read_bytes() == bytes(range(32))
  assert subprocess.run(["flock", "-n", tmp_path / "watch.lock", "true"], timeout=3).returncode == 0


def test_native_manager_uses_pinned_bootstrap_after_checkout_replacement(entry):
  start, trace, _, data, package = entry
  owner = start("manager", CARROT_WEB_EXTERNAL="0", CARROT_WEB_CORES="2,3")
  _wait_for_line(trace, "device 10.20.30.40 manager cores=2,3")
  assert b"openpilot.selfdrive.carrot.carrot_server" in Path(f"/proc/{owner.pid}/cmdline").read_bytes()
  owner.send_signal(signal.SIGINT)
  assert owner.wait(timeout=3) == 0
  key = data / "trust/7000/current.pub"
  inode = key.stat().st_ino
  _write_fake_command(package / "package/carrot-web", 'echo untrusted >> "$TRACE"')
  owner = start()
  _wait_for_line(trace, "device 10.20.30.40 external cores=0,1,2")
  owner.terminate()
  assert owner.wait(timeout=3) == 0
  assert key.stat().st_ino == inode
  _write_fake_command(data / "bootstrap/7000/carrot-web", 'echo untrusted >> "$TRACE"')
  assert start().wait(timeout=3) != 0
  assert "untrusted" not in trace.read_text()


def test_bad_metadata_or_existing_key_cannot_be_replaced(entry):
  start, trace, _, data, package = entry
  key = data / "trust/7000/current.pub"
  key.parent.mkdir(parents=True)
  key.write_bytes(b"x" * 32)
  assert start().wait(timeout=3) != 0
  assert key.read_bytes() == b"x" * 32
  key.unlink()
  (package / "current.pub").write_bytes(b"y" * 32)
  assert start().wait(timeout=3) != 0
  assert not key.exists()
  assert not trace.read_text()


def test_rejected_first_install_does_not_serve(entry):
  start, trace, _, _, _ = entry
  assert start(FAIL_INSTALL="yes").wait(timeout=3) != 0
  assert trace.read_text().splitlines() == ["install"]
