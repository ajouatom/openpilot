import os
import re
import subprocess
from contextlib import contextmanager
from importlib.metadata import PackageNotFoundError, version


def _magic_calibrated() -> bool:
  # Only trust the current magic instance. A previous one may have calibrated
  # successfully before the display was reset.
  invocation = subprocess.check_output(
    ["systemctl", "show", "magic.service", "--property=InvocationID", "--value"],
    stderr=subprocess.DEVNULL, timeout=0.4,
  ).strip()
  if not re.fullmatch(rb"[0-9a-f]{32}", invocation):
    return False

  result = subprocess.check_output(
    ["journalctl", "-b", "--quiet", "--no-pager", "-o", "cat", "-n", "1",
     "--grep=Successfully setup color correction", f"_SYSTEMD_INVOCATION_ID={invocation.decode('ascii')}"],
    stderr=subprocess.DEVNULL, timeout=0.4,
  )
  return b"Successfully setup color correction" in result


def _use_system_calibration(hardware) -> bool:
  if "DISABLE_COLOR_CORRECTION" in os.environ or "COLOR_CORRECTION_PATH" in os.environ:
    return False
  try:
    return (hardware.get_device_type() in ("tizi", "c3x") and hardware.get_os_version() == "20.8-carrot-bt1"
            and version("comma-deps-raylib") == "6.0.0.1.post103" and _magic_calibrated())
  except (OSError, subprocess.SubprocessError, PackageNotFoundError):
    return False


@contextmanager
def display_calibration(hardware):
  # AGNOS 20.8 magic applies the C3X panel calibration in hardware. Our
  # EGL-compatible raylib reads the same gains into a shader at InitWindow.
  if not _use_system_calibration(hardware):
    yield False
    return

  os.environ["DISABLE_COLOR_CORRECTION"] = "1"
  try:
    yield True
  finally:
    os.environ.pop("DISABLE_COLOR_CORRECTION", None)
