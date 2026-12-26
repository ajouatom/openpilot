import hashlib
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

import pytest

from openpilot.common.basedir import BASEDIR

pytestmark = pytest.mark.skipif(sys.platform == "win32", reason="requires a POSIX shell")

SCRIPT = Path(BASEDIR) / "scripts/carrot_recovery.sh"
DELIVERY = "openpilot/selfdrive/carrot/web_prebuilt/aarch64"


def program(name: str, path: Path) -> str:
  """Writes a stand-in for the web program and returns the hash of it."""
  path.parent.mkdir(parents=True, exist_ok=True)
  path.write_text(f"""#!{shutil.which("bash")}
if {{ : >&7; }} 2>/dev/null || {{ : >&9; }} 2>/dev/null; then echo "{name} holds a lock" >> "$TRACE"; fi
[[ ! -e $BROKEN.{name} ]] || {{ echo "{name} broken" >> "$TRACE"; exit 1; }}
echo "{name} $*" >> "$TRACE"
trap 'echo "{name} stopped" >> "$TRACE"; exit 0' TERM
while :; do /bin/sleep 0.02; done
""")
  path.chmod(0o755)
  return hashlib.sha256(path.read_bytes()).hexdigest() + "\n"


class Device:
  def __init__(self, tmp_path: Path) -> None:
    self.repo, self.data = tmp_path / "openpilot", tmp_path / "carrot"
    self.trace, self.lease = tmp_path / "trace", tmp_path / "lease"
    self.package = self.repo / DELIVERY
    self.trace.touch()
    self.lease.write_text("192.168.0.10")
    fake = tmp_path / "bin"
    fake.mkdir()
    for name, body in {
      "sleep": "exec /bin/sleep 0.02",
      "ip": 'if [[ -s $LEASE ]]; then echo "2: wlan0 inet $(cat "$LEASE")/24 scope global wlan0"; fi',
    }.items():
      (fake / name).write_text(f"#!{shutil.which('bash')}\n{body}\n")
      (fake / name).chmod(0o755)
    self.env = {**os.environ, "PATH": f"{fake}:{os.environ['PATH']}", "TRACE": str(self.trace), "LEASE": str(self.lease),
                "BROKEN": str(tmp_path / "broken"), "CARROT_RECOVERY_ROOT": str(self.data), "CARROT_RECOVERY_LOCK": str(tmp_path / "lock"),
                "GIT_CONFIG_GLOBAL": os.devnull, "GIT_CONFIG_NOSYSTEM": "1"}
    pin = program("checkout", self.package / "package/carrot-web")
    (self.package / "selector.sha256").write_text(pin)
    pin = program("copy", self.data / "bootstrap/7000/carrot-web")
    (self.data / "trust/7000").mkdir(parents=True)
    (self.data / "trust/7000/bootstrap.sha256").write_text(pin)
    python = self.repo / "openpilot/selfdrive/carrot/recovery/server.py"
    python.parent.mkdir(parents=True)
    python.write_text(f"""import os
with open({str(self.trace)!r}, "a") as file:
  print("python", os.getcwd() == {str(self.repo)!r}, file=file)
""")
    git = ["git", "-c", "user.name=t", "-c", "user.email=t@example.invalid", "-c", "commit.gpgSign=false"]
    for command in (["init", "-q"], ["add", "-A"], ["commit", "-qm", "delivery"]):
      subprocess.run([*git, *command], cwd=self.repo, env=self.env, check=True)
    self.running: list[subprocess.Popen] = []

  def start(self) -> subprocess.Popen:
    process = subprocess.Popen(["bash", str(SCRIPT), str(self.repo), sys.executable], env=self.env, stderr=subprocess.DEVNULL)
    self.running.append(process)
    return process

  def wait(self, *expected: str) -> None:
    deadline = time.monotonic() + 10
    while time.monotonic() < deadline:
      lines = self.trace.read_text().splitlines()
      if lines[:len(expected)] == list(expected):
        return
      time.sleep(0.02)
    pytest.fail(f"expected {expected}, got {self.trace.read_text()!r}")

  def broken(self, name: str) -> Path:
    return Path(f"{self.env['BROKEN']}.{name}")


@pytest.fixture
def device(tmp_path: Path):
  made = Device(tmp_path)
  yield made
  for process in made.running:
    process.send_signal(signal.SIGTERM)
    process.wait(10)


def test_the_committed_program_starts_once_and_ends_with_the_loop(device: Device) -> None:
  first = device.start()
  device.wait("checkout recovery 192.168.0.10")
  assert device.start().wait(10) == 0, "a second start leaves the first one alone"
  first.send_signal(signal.SIGTERM)
  assert first.wait(10) == 0
  device.wait("checkout recovery 192.168.0.10", "checkout stopped")
  assert len(device.trace.read_text().splitlines()) == 2


def test_it_waits_for_wifi_and_follows_a_new_address(device: Device) -> None:
  device.lease.write_text("")
  device.start()
  time.sleep(0.3)
  assert device.trace.read_text() == ""
  device.lease.write_text("192.168.0.10")
  device.wait("checkout recovery 192.168.0.10")
  device.lease.write_text("10.0.0.7")
  device.wait("checkout recovery 192.168.0.10", "checkout stopped", "checkout recovery 10.0.0.7")


@pytest.mark.parametrize("damage", ["program", "pin", "missing"])
def test_a_damaged_checkout_falls_back_to_the_kept_copy(device: Device, damage: str) -> None:
  if damage == "program":
    with (device.package / "package/carrot-web").open("a") as file:
      file.write("# half written\n")
  elif damage == "pin":
    (device.package / "selector.sha256").write_text(program("other", device.package / "package/carrot-web"))
  else:
    shutil.rmtree(device.package)
  device.start()
  device.wait("copy recovery 192.168.0.10")


def test_a_program_that_cannot_run_gives_way_and_gets_another_chance(device: Device) -> None:
  device.broken("checkout").touch()
  device.start()
  device.wait("checkout broken", "copy recovery 192.168.0.10")


def test_the_python_page_takes_over_when_neither_can_run(device: Device) -> None:
  device.broken("checkout").touch()
  device.broken("copy").touch()
  assert device.start().wait(10) == 0
  assert device.trace.read_text().splitlines() == ["checkout broken", "copy broken"] * 2 + ["python True"]


def test_an_unknown_program_never_runs(device: Device) -> None:
  shutil.rmtree(device.package)
  (device.data / "trust/7000/bootstrap.sha256").write_text("0" * 64 + "\n")
  assert device.start().wait(10) == 0
  assert device.trace.read_text() == "python True\n"


@pytest.mark.parametrize("mode,device_files,expected", [("1", True, "native"), (None, True, "native"), ("0", True, "python"), ("", True, "python"), ("1", False, "python")])
def test_the_web_choice_also_picks_the_recovery_page(tmp_path: Path, mode: str | None, device_files: bool, expected: str) -> None:
  source = (Path(BASEDIR) / "launch_chffrplus.sh").read_text(encoding="utf-8")
  start = source[source.index("function start_carrot_recovery {"):source.index("function start_carrot_web {")]
  for name in ("AGNOS", "TICI", "data/params"):
    start = start.replace(f"/{name}", f"{tmp_path}/{name}")
  start = start.replace("/tmp/carrot_recovery.log", str(tmp_path / "log")).replace("setsid ", "")
  if device_files:
    (tmp_path / "AGNOS").touch()
    (tmp_path / "TICI").touch()
  (tmp_path / "data/params/d").mkdir(parents=True)
  if mode is not None:
    (tmp_path / "data/params/d/CarrotWebMode").write_text(mode)
  (tmp_path / "scripts").mkdir()
  (tmp_path / "scripts/carrot_recovery.sh").write_text("echo native")
  server = tmp_path / "openpilot/selfdrive/carrot/recovery/server.py"
  server.parent.mkdir(parents=True)
  server.write_text("print('python')")
  probe = f'pgrep() {{ return 1; }}; DIR={tmp_path}; {start}\nstart_carrot_recovery; wait; sleep 0.5'
  subprocess.run(["bash", "-c", probe], check=True, timeout=10, stdout=subprocess.DEVNULL)
  deadline = time.monotonic() + 5
  while not (tmp_path / "log").read_text() and time.monotonic() < deadline:
    time.sleep(0.05)
  assert (tmp_path / "log").read_text().strip() == expected
