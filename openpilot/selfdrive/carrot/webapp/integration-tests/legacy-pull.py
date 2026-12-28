"""Run the legacy Web Git Pull against a staged carrot/ directory, entirely offline.

Set CARROT_LEGACY_REPO to a previous checkout root when testing after migration.
A third argument receives the pulled checkout, one unrelated pull ahead of the first.
"""
import asyncio
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace


CARROT = Path("openpilot/selfdrive/carrot")
DRIVE_CATALOG = CARROT / "web/src/features/drive/core/content_catalog.json"
REPO = Path(__file__).resolve().parents[5]
LEGACY = Path(os.environ.get("CARROT_LEGACY_REPO", REPO))
SETTINGS = Path("openpilot/selfdrive/carrot_settings.json")
MANIFEST = re.compile(rb'<script id="carrotAssetManifest" type="application/json">(.+?)</script>')


def git(repo, *args):
  return subprocess.check_output(["git", *args], cwd=repo, text=True, timeout=60).strip()


def seed(origin):
  # Keep the real modules but skip package initializers that start vehicle-only imports.
  source, target = LEGACY / CARROT, origin / CARROT
  shutil.copytree(source / "web", target / "web", ignore=shutil.ignore_patterns("node_modules", "tests", "*.br", "*.gz"))
  shutil.copytree(source / "server", target / "server", ignore=shutil.ignore_patterns("__init__.py", "__pycache__", "tests"))
  for name in ("web_upload.py", "cruise_gap.py"):
    shutil.copyfile(source / name, target / name)
  (origin / "openpilot/__init__.py").touch()
  common = Path("openpilot/common")
  (origin / common).mkdir()
  for name in ("repo_update", "async_process", "egpu_diagnostics", "reboot", "rebuild_request"):
    shutil.copyfile(LEGACY / common / f"{name}.py", origin / common / f"{name}.py")
  git(origin, "init", "-q", "-b", "carrot-wip")
  git(origin, "config", "user.name", "Legacy Web test")
  git(origin, "config", "user.email", "test@example.invalid")
  git(origin, "add", ".")
  git(origin, "commit", "-qm", "Legacy Web")


def everyday_commits(origin):
  """What the other people on the branch commit after a web delivery."""
  def commit(path, text):
    (origin / path).write_text(text, encoding="utf-8")
    git(origin, "add", path)
    git(origin, "commit", "-qm", f"Edit {path}")

  commit("CHANGELOG.md", "# Next\n")
  settings = json.loads((origin / SETTINGS).read_text(encoding="utf-8"))
  known = next(p for p in settings["params"] if p["name"] == "ShowCustomBrightness")
  settings["params"].append({**known, "name": "AddedLater"})
  commit(SETTINGS.as_posix(), json.dumps(settings, ensure_ascii=False, indent=2) + "\n")
  commit("openpilot/common/later.py", "LATER = True\n")
  return 3


async def pull(device, target, count):
  from openpilot.common import async_process
  from openpilot.selfdrive.carrot.server.features.tools import dispatcher, jobs
  from openpilot.selfdrive.carrot.server.services import git_config

  # Redirect the old dispatcher's hard-coded device checkout at the call boundaries.
  dispatcher.prepare_repo = lambda _: async_process.prepare_repo(str(device))
  dispatcher.prepare_git_pull = lambda _: git_config.prepare_git_pull(str(device))
  capture, stream = jobs.capture_exec, jobs.stream_exec
  commands = []

  def stream_local(job, argv, *, cwd, timeout):
    commands.append(argv)
    return stream(job, argv, cwd=device, timeout=timeout)

  jobs.stream_exec = stream_local
  jobs.capture_exec = lambda argv, *, cwd, timeout: capture(argv, cwd=device, timeout=timeout)
  job = {"id": "legacy-pull", "action": "git_pull", "payload": {}}
  await dispatcher.run_tool_job(job)
  assert job["result"]["ok"], job["result"]
  assert ["git", "merge", "--ff-only", target] in commands
  assert job["result"]["update_summary"]["commit_count"] == count
  assert git(device, "rev-parse", "HEAD") == target


async def index(handler):
  response = await handler(None)
  assert response.status == 200 and response.content_type == "text/html"
  assert response.headers["X-Carrot-Asset-Status"] == "ready"
  assert "no-store" in response.headers["Cache-Control"]
  bootstrap = re.search(r"window\.__CARROT_BOOTSTRAP__ = (.+?);</script>", response.text)
  assert bootstrap and json.loads(bootstrap[1])["intro"] == {"shouldShow": False, "reason": "user_finished"}
  return response.body


async def exercise(root, staged, rendered, checkout=None):
  origin, device = root / "origin", root / "device"
  seed(origin)
  git(root, "clone", "-q", "--depth=1", origin.as_uri(), str(device))
  sys.path.insert(0, str(device))
  sys.modules["openpilot.system.hardware"] = SimpleNamespace(HARDWARE=None)
  from openpilot.selfdrive.carrot.server.features.intro.state import mark_completed
  from openpilot.selfdrive.carrot.server.features.static import handle_index
  from openpilot.selfdrive.carrot.server.services.web_settings import load_drive_content_catalog

  mark_completed()
  catalog = load_drive_content_catalog()
  old = MANIFEST.search(await index(handle_index))  # Warm the old manifest cache before the first pull.
  assert old and json.loads(old[1])["assets"]
  git(origin, "commit", "-q", "--allow-empty", "-m", "Skipped release")
  git(origin, "rm", "-qr", "--", CARROT.as_posix())
  shutil.copytree(staged, origin / CARROT)
  # Shared settings still read this data while the previous server is running.
  git(origin, "restore", "--source=HEAD", "--staged", "--worktree", "--", DRIVE_CATALOG.as_posix())
  shutil.copyfile(REPO / SETTINGS, origin / SETTINGS)
  git(origin, "add", SETTINGS.as_posix())
  git(origin, "add", "--force", CARROT.as_posix())
  git(origin, "commit", "-qm", "Latest release")
  added = everyday_commits(origin)
  await pull(device, git(origin, "rev-parse", "HEAD"), 2 + added)
  (origin / "README.md").write_text("unrelated\n")
  git(origin, "add", "README.md")
  git(origin, "commit", "-qm", "Unrelated change")
  await pull(device, git(origin, "rev-parse", "HEAD"), 1)
  origin.rename(root / "disconnected")

  installed = device / CARROT
  files = [p.relative_to(staged) for p in (staged / "web_prebuilt").rglob("*") if p.is_file()]
  assert files
  for path in [*files, Path("web/index.html"), Path("web/generated/asset-manifest.json")]:
    assert (installed / path).read_bytes() == (staged / path).read_bytes(), path
  assert load_drive_content_catalog() == catalog
  for _ in range(2):
    page = await index(handle_index)
    discovery = page[:64 * 1024]
    assert b"<title>CarrotPilot</title>" in discovery
    manifest = MANIFEST.search(discovery)
    assert manifest and json.loads(manifest[1]) == {"schemaVersion": 1, "assets": []}
    assert b"js/generated/app.js" not in page and b'http-equiv="refresh"' not in page.lower()
  rendered.write_bytes(page)
  if checkout:
    shutil.copytree(device, checkout, symlinks=True)
  print(f"Legacy Git Pull passed: skipped release, {len(files)} prebuilt files, later commits, second pull, two offline reloads")


if __name__ == "__main__":
  sys.dont_write_bytecode = True
  with TemporaryDirectory() as tmp:
    for key in list(os.environ):
      if key.startswith("GIT_"):
        del os.environ[key]
    os.environ.update(GIT_CONFIG_NOSYSTEM="1", GIT_CONFIG_GLOBAL=os.devnull, GIT_ALLOW_PROTOCOL="file",
                      GIT_TERMINAL_PROMPT="0", CARROT_DATA_DIR=tmp, CARROT_REPO_LOCK_PATH=str(Path(tmp) / "repo.lock"))
    asyncio.run(exercise(Path(tmp), Path(sys.argv[1]).resolve(strict=True), *map(Path, sys.argv[2:])))
