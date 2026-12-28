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


def _wait_for_line_count(path: Path, expected: int, timeout: float = 5.0) -> None:
  deadline = time.monotonic() + timeout
  while time.monotonic() < deadline:
    if path.exists() and len(path.read_text(encoding="utf-8").splitlines()) >= expected:
      return
    time.sleep(0.05)
  output = path.read_text(encoding="utf-8") if path.exists() else "<missing>"
  pytest.fail(f"timed out waiting for {expected} watchdog output lines:\n{output}")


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


@pytest.mark.skipif(sys.platform == "win32", reason="requires a POSIX shell and deleted-cwd semantics")
def test_watchdog_reenters_checkout_after_directory_replacement(tmp_path: Path) -> None:
  checkout = tmp_path / "openpilot"
  checkout.mkdir()
  (checkout / "generation").write_text("old", encoding="utf-8")

  launches = tmp_path / "launches"
  fake_python = tmp_path / "fake_python.sh"
  fake_python.write_text(
    "\n".join([
      "#!/usr/bin/env bash",
      'if physical_pwd="$(pwd -P 2>/dev/null)" && generation="$(cat generation 2>/dev/null)"; then',
      "  printf '%s:%s\\n' \"$generation\" \"$physical_pwd\" >> \"$CARROT_WEB_TEST_LAUNCHES\"",
      "else",
      "  printf 'invalid-cwd\\n' >> \"$CARROT_WEB_TEST_LAUNCHES\"",
      "fi",
      "exit 1",
      "",
    ]),
    encoding="utf-8",
  )
  fake_python.chmod(0o755)

  env = os.environ.copy()
  env.update({
    "CARROT_WEB_PID_FILE": str(tmp_path / "watchdog.pid"),
    "CARROT_WEB_LOCK_FILE": str(tmp_path / "watchdog.lock"),
    "CARROT_WEB_RESTART_DELAY": "0.05",
    "CARROT_WEB_TEST_LAUNCHES": str(launches),
  })
  watchdog = Path(BASEDIR) / "scripts" / "carrot_web_watchdog.sh"
  process = subprocess.Popen(
    ["bash", str(watchdog), str(checkout), str(fake_python)],
    cwd=checkout,
    env=env,
    stdout=subprocess.PIPE,
    stderr=subprocess.STDOUT,
    text=True,
  )

  try:
    _wait_for_line(launches, f"old:{checkout}")

    shutil.rmtree(checkout)
    checkout.mkdir()
    (checkout / "generation").write_text("new", encoding="utf-8")

    _wait_for_line(launches, f"new:{checkout}")
  finally:
    process.terminate()
    try:
      process.wait(timeout=2)
    except subprocess.TimeoutExpired:
      process.kill()
      process.wait(timeout=2)


@pytest.mark.skipif(sys.platform == "win32", reason="requires a POSIX shell and flock")
def test_watchdog_allows_only_one_instance(tmp_path: Path) -> None:
  if shutil.which("flock") is None:
    pytest.skip("flock is unavailable")

  checkout = tmp_path / "openpilot"
  checkout.mkdir()
  launches = tmp_path / "launches"
  fake_python = tmp_path / "fake_python.sh"
  fake_python.write_text(
    "#!/usr/bin/env bash\nprintf 'launch:%s\\n' \"$$\" >> \"$CARROT_WEB_TEST_LAUNCHES\"\nsleep 10\n",
    encoding="utf-8",
  )
  fake_python.chmod(0o755)

  watchdog = Path(BASEDIR) / "scripts" / "carrot_web_watchdog.sh"
  base_env = os.environ.copy()
  base_env.update({
    "CARROT_WEB_LOCK_FILE": str(tmp_path / "watchdog.lock"),
    "CARROT_WEB_RESTART_DELAY": "0.05",
    "CARROT_WEB_TEST_LAUNCHES": str(launches),
  })
  first_env = {**base_env, "CARROT_WEB_PID_FILE": str(tmp_path / "first.pid")}
  second_env = {**base_env, "CARROT_WEB_PID_FILE": str(tmp_path / "second.pid")}

  first = subprocess.Popen(
    ["bash", str(watchdog), str(checkout), str(fake_python)],
    env=first_env,
    start_new_session=True,
  )
  try:
    _wait_for_line_count(launches, 1)
    second = subprocess.run(
      ["bash", str(watchdog), str(checkout), str(fake_python)],
      env=second_env,
      capture_output=True,
      text=True,
      timeout=2,
      check=False,
    )

    assert second.returncode == 0
    assert "another watchdog already holds" in second.stdout
    time.sleep(0.2)
    assert len(launches.read_text(encoding="utf-8").splitlines()) == 1
  finally:
    os.killpg(first.pid, signal.SIGTERM)
    try:
      first.wait(timeout=2)
    except subprocess.TimeoutExpired:
      os.killpg(first.pid, signal.SIGKILL)
      first.wait(timeout=2)


@pytest.mark.skipif(shutil.which("bash") is None, reason="requires Bash")
@pytest.mark.parametrize("mode,port,native,expected", [
  (None, "7000", True, "native"), (None, "7001", True, "python"), (None, "7000", False, "python"),
  ("0", "7000", True, "python"), ("1", "7000", True, "native"), ("2", "7000", True, "python"),
  ("1", "7001", True, "python"), ("1", "7000", False, "python"), ("", "7000", True, "python"),
])
def test_boot_selects_only_one_web(tmp_path, mode, port, native, expected):
  # Run the real decision with private paths, before either service takes a lock.
  source = (Path(BASEDIR) / "scripts/carrot_web_watchdog.sh").read_text(encoding="utf8")
  source = source[:source.index('if [ -z "$PY_BIN" ]')]
  for entry in ("AGNOS", "TICI", "data/params/d/CarrotWebMode", "data/openpilot"):
    source = source.replace("/" + entry, "./" + entry)
  (tmp_path / "AGNOS").touch()
  (tmp_path / "TICI").touch()
  (tmp_path / "data/params/d").mkdir(parents=True)
  if mode is not None:
    (tmp_path / "data/params/d/CarrotWebMode").write_text(mode)
  scripts = tmp_path / "data/openpilot/scripts"
  scripts.mkdir(parents=True)
  if native:
    (scripts / "carrot_web_native.sh").write_text("echo native; exit 0")
  env = dict(os.environ, CARROT_WEB_PORT=port, CARROT_WEB_FALLBACK="0")
  def choose():
    return subprocess.check_output(["bash", "-c", source + "echo python", "test", "./data/openpilot", "python3"],
                                   cwd=tmp_path, env=env, text=True, timeout=5).strip()
  assert choose() == expected
  env["CARROT_WEB_FALLBACK"] = "1"
  assert choose() == "python"


@pytest.mark.skipif(shutil.which("bash") is None, reason="requires Bash")
@pytest.mark.parametrize("overrides", [
  {}, {"URL": "https://example.invalid/register", "TOKEN": "custom"},
  {"URL": "https://example.invalid/register"}, {"TOKEN": "custom"}, {"URL": ""}, {"TOKEN": ""},
])
def test_native_heartbeat_environment(overrides):
  source = (Path(BASEDIR) / "scripts/carrot_web_native.sh").read_text(encoding="utf8")
  # Stop before installation. A child sees only exported values, like the native server.
  prefix = "CARROT_WEB_HEARTBEAT_"
  env = {k: v for k, v in os.environ.items() if not k.startswith(prefix)}
  env.update({prefix + k: v for k, v in overrides.items()})
  probe = """bash -c 'echo "${CARROT_WEB_HEARTBEAT_URL-unset}"; echo "${CARROT_WEB_HEARTBEAT_TOKEN-unset}"'"""
  output = subprocess.check_output(["bash", "-c", source[:source.index("marker=/dev/shm/")] + probe],
                                   env=env, text=True, timeout=5)
  expected = overrides or {"URL": "https://shind0.synology.me/carrot/api_heartbeat.php", "TOKEN": "12345678"}
  assert output.splitlines() == [expected.get("URL", "unset"), expected.get("TOKEN", "unset")]


def test_native_vision_ownership_follows_the_running_server():
  import ast
  from types import SimpleNamespace

  source = Path(BASEDIR) / "openpilot/system/manager/process_config.py"
  fn = next(n for n in ast.parse(source.read_text(encoding="utf8")).body if isinstance(n, ast.FunctionDef) and n.name == "enable_webrtc")
  scope = {"car": SimpleNamespace(CarParams=object), "os": SimpleNamespace(path=SimpleNamespace(isdir=lambda path: active))}
  exec(compile(ast.Module(body=[fn], type_ignores=[]), str(source), "exec"), scope)
  for external in (True, False):
    scope["CARROT_WEB_EXTERNAL"] = external
    for active in (True, False):
      for enabled in (True, False):
        params = SimpleNamespace(get_bool=lambda key: enabled)
        assert scope["enable_webrtc"](True, params, None) == (enabled and not (active and external))


@pytest.mark.skipif(sys.platform == "win32", reason="requires procfs and Unix symlinks")
@pytest.mark.parametrize("install_ok,serve_ok", [(False, False), (True, False), (True, True)])
def test_native_watchdog_returns_to_python_only_on_failure(tmp_path, install_ok, serve_ok):
  source = (Path(BASEDIR) / "scripts/carrot_web_native.sh").read_text(encoding="utf8")
  # Keep the handoff and signal cleanup intact. No device paths, real binary or network.
  entry = source[source.index("marker=/dev/shm/"):]
  marker = tmp_path / "marker"
  entry = entry.replace("/dev/shm/carrot_web_native", str(marker))
  (tmp_path / "scripts").mkdir()
  (tmp_path / "scripts/carrot_web_watchdog.sh").write_text('echo "fallback=$CARROT_WEB_FALLBACK"')
  before = '''
repo=$PWD
previous_umask=$(umask)
PY_BIN=python3
stopping=0
choose() { test "$INSTALL_OK" = true; }
supervise() {
  test -d "$marker" || exit 3
  echo native
  test "$SERVE_OK" = true
}
'''
  env = dict(os.environ, INSTALL_OK=str(install_ok).lower(), SERVE_OK=str(serve_ok).lower())
  result = subprocess.run(["bash", "-c", before + entry], cwd=tmp_path, env=env, capture_output=True,
                          text=True, check=True, timeout=5)
  assert result.stdout.splitlines() == (["native"] if install_ok else []) + ([] if serve_ok else ["fallback=1"])
  assert not marker.is_symlink()
