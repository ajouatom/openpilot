"""Branch hook: the Toss log upload target keeps the Legacy web.

Only the Legacy (Python) web implements the Toss target. The Modern web's native
upload service sends dashcam and tmux uploads to the Carrot endpoint and reads
toss_upload_url as a legacy alias of web_upload_url, so the watchdog must not
start it for a device that relies on Toss, whatever CarrotWebMode says.
"""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest

from openpilot.common.basedir import BASEDIR

CARROT = "https://upload.shind0.synology.me"
TOSS = "https://op.wjcloud.kr"
LEGACY_STATE = "data/openpilot/openpilot/selfdrive/carrot/data/state/web_settings.json"

pytestmark = pytest.mark.skipif(shutil.which("bash") is None, reason="requires Bash")


def _choose(tmp_path: Path, settings, mode="1", legacy=None, fallback="0") -> subprocess.CompletedProcess:
  # The same private-path harness as test_carrot_web_watchdog.py, plus a private data root.
  source = (Path(BASEDIR) / "scripts/carrot_web_watchdog.sh").read_text(encoding="utf8")
  source = source[:source.index('if [ -z "$PY_BIN" ]')]
  for entry in ("AGNOS", "TICI", "data/params/d/CarrotWebMode", "data/openpilot"):
    source = source.replace("/" + entry, "./" + entry)
  (tmp_path / "AGNOS").touch()
  (tmp_path / "TICI").touch()
  (tmp_path / "data/params/d").mkdir(parents=True, exist_ok=True)
  if mode is not None:
    (tmp_path / "data/params/d/CarrotWebMode").write_text(mode)
  scripts = tmp_path / "data/openpilot/scripts"
  scripts.mkdir(parents=True, exist_ok=True)
  (scripts / "carrot_web_native.sh").write_text("echo native; exit 0")
  for path, value in ((tmp_path / "carrot/state/web_settings.json", settings), (tmp_path / LEGACY_STATE, legacy)):
    if value is not None:
      path.parent.mkdir(parents=True, exist_ok=True)
      path.write_text(value if isinstance(value, str) else json.dumps(value), encoding="utf-8")
  env = dict(os.environ, CARROT_WEB_PORT="7000", CARROT_WEB_FALLBACK=fallback, CARROT_DATA_DIR=str(tmp_path / "carrot"))
  return subprocess.run(["bash", "-c", source + "echo python", "test", "./data/openpilot", sys.executable],
                        cwd=tmp_path, env=env, capture_output=True, text=True, timeout=10, check=True)


@pytest.mark.parametrize("settings,expected", [
  (None, "native"),
  # What the Legacy web stores for a Carrot device: every key, Toss defaults included.
  ({"log_upload_target": "carrot", "web_upload_url": CARROT, "toss_upload_url": TOSS, "toss_upload_token": ""}, "native"),
  ({"web_upload_url": CARROT, "toss_upload_url": TOSS}, "native"),
  ({"log_upload_target": "toss", "web_upload_url": CARROT, "toss_upload_url": TOSS, "toss_upload_token": "t"}, "python"),
  ({"log_upload_target": " Toss "}, "python"),
  # The native service would resolve the Carrot upload address to the Toss server.
  ({"toss_upload_url": TOSS}, "python"),
  ({"web_upload_url": " ", "toss_upload_url": TOSS}, "python"),
  ({"web_upload_url": None, "toss_upload_url": TOSS}, "python"),
  ({"toss_upload_url": " "}, "native"),
  ({"log_upload_target": ["toss"]}, "native"),
  ("not json", "native"),
  ("[]", "native"),
])
def test_toss_settings_keep_the_legacy_web(tmp_path, settings, expected):
  result = _choose(tmp_path, settings)
  assert result.stdout.strip() == expected
  assert ("Legacy-only" in result.stderr) == (expected == "python")


def test_toss_gate_never_starts_modern_where_upstream_keeps_legacy(tmp_path):
  toss = {"log_upload_target": "toss"}
  assert _choose(tmp_path, toss, mode="0").stdout.strip() == "python"
  assert _choose(tmp_path, toss, fallback="1").stdout.strip() == "python"
  # Upstream's default and one-time migration select Modern; Toss still wins.
  shutil.rmtree(tmp_path / "data/params")
  assert _choose(tmp_path, toss, mode=None).stdout.strip() == "python"
  assert _choose(tmp_path, {"log_upload_target": "carrot"}, mode=None).stdout.strip() == "native"


def test_toss_gate_reads_the_pre_relocation_settings_until_migrated(tmp_path):
  assert _choose(tmp_path, None, legacy={"log_upload_target": "toss"}).stdout.strip() == "python"
  # migrate_legacy_carrot_state() never overwrites the current file, so it wins.
  assert _choose(tmp_path, {"log_upload_target": "carrot"}, legacy={"log_upload_target": "toss"}).stdout.strip() == "native"
