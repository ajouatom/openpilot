"""Standard-library recovery commands. Mutations run inside repo_update.py's checkout lock."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

from openpilot.selfdrive.carrot.server.services import git_config as config

OFFICIAL = "https://github.com/ajouatom/openpilot.git"


def preview(repo):
  if config._git(repo, "ls-remote", "--get-url", "--", OFFICIAL) != OFFICIAL:
    raise config.GitConfigError("Unexpected recovery remote")
  heads = config._remote_heads(repo, OFFICIAL)
  current = config._git(repo, "branch", "--show-current")
  return {"ok": True, "current": current, "branches": [
    {"name": name, "tip": heads[name]} for name in sorted(heads, key=lambda n: (n != current, n))
  ]}


def retarget(repo, data, branch):
  if not branch or config._git(repo, "branch", "--show-current") != branch:
    raise config.GitConfigError("Checkout changed. Check the branch before rebooting.")
  import fcntl
  root = data / "params"
  with (root / ".lock").open("a") as lock:
    fcntl.flock(lock, fcntl.LOCK_EX)
    target = root / "d/UpdaterTargetBranch"
    with tempfile.NamedTemporaryFile(dir=root, delete=False) as staged:
      staged.write(branch.encode())
      staged.flush()
      os.fsync(staged.fileno())
    try:
      os.replace(staged.name, target)
    finally:
      Path(staged.name).unlink(missing_ok=True)
    if target.read_text() != branch:
      raise config.GitConfigError("Updater target not saved. Check before rebooting.")
    (data / "safe_staging/finalized/.overlay_consistent").unlink(missing_ok=True)


def run(repo, data, action, branch="", tip=""):
  def steps(commands):
    for command in commands:
      subprocess.run(command, cwd=repo, check=True, timeout=240)

  if action == "sync":
    steps(config.sync_commands(repo))
    return
  if action == "recover":
    if not tip or not any(
      row == {"name": branch, "tip": tip} for row in preview(repo)["branches"]
    ):
      raise config.GitConfigError("Recovery target changed. Select again.")
    source = f"refs/heads/{branch}"
    tracking = f"refs/remotes/origin/{branch}"
    missing = config._git(repo, "cat-file", "--batch-check", stdin=tip + "\n").endswith(" missing")
    depth = ["--depth=1"] if missing and config._is_shallow(repo) else []
    steps([["git", "fetch", "--no-tags", *depth, OFFICIAL, source]])
    if config._git(repo, "rev-parse", "--verify", "FETCH_HEAD^{commit}") != tip or not any(
      row == {"name": branch, "tip": tip} for row in preview(repo)["branches"]
    ):
      raise config.GitConfigError("Recovery target changed. Select again.")
    operation = "set-url" if "origin" in config._git(repo, "remote").splitlines() else "add"
    steps([["git", "remote", operation, "origin", OFFICIAL],
           ["git", "remote", "set-branches", "origin", "*"],
           ["git", "update-ref", tracking, tip],
           ["git", "checkout", "-f", "-B", branch, tip],
           ["git", "reset", "--hard", tip],
           ["git", "branch", "--set-upstream-to=origin/" + branch, branch]])
    for ref in ("HEAD", "@{upstream}"):
      if config._git(repo, "rev-parse", "--verify", ref + "^{commit}") != tip:
        raise config.GitConfigError("Recovery verification failed. Check before rebooting.")
  elif action == "switch":
    remote = branch.startswith("origin/")
    branch = branch.removeprefix("origin/")
    if config._git(repo, "check-ref-format", "--branch", branch) != branch:
      raise config.GitConfigError("Invalid branch")
    if remote:
      # A normal switch must not reset a same-named local branch.
      if config._git(repo, "branch", "--list", branch):
        raise config.GitConfigError("Local branch already exists. Select the local branch instead.")
      steps(config.fetch_branch_commands(repo, "origin", branch, refresh=True))
      steps([["git", "fetch", "--no-tags", "origin", "+refs/heads/" + branch + ":refs/remotes/origin/" + branch],
             ["git", "switch", "-c", branch, "--track", "origin/" + branch]])
    else:
      steps([["git", "switch", "--", branch]])
  else:
    raise ValueError("Unknown action")
  retarget(repo, data, branch)


def models(requested=None):
  from openpilot.common import big_model_catalog as catalog
  if requested is not None:
    catalog.select_internal(requested)
    # A missing or invalid preference falls back to the default on normal reads.
    # It must never count as confirmation of an explicit save.
    expected = {"selected": requested}
    try:
      saved = json.loads((catalog.storage() / "internal-selection.json").read_text())
    except (OSError, ValueError) as exc:
      raise ValueError("Could not read back the saved model. Check the next boot selection.") from exc
    if saved != expected:
      raise ValueError("Could not verify the saved model. Check the next boot selection.")
  return {"ok": True, "options": catalog.INTERNAL,
          "current": catalog.internal_id(), "selected": catalog.internal_id(pending=True)}


def main(args):
  repo = os.getcwd()
  if args == ["preview"]:
    print(json.dumps(preview(repo)))
  elif args == ["models"]:
    print(json.dumps(models()))
  elif len(args) == 2 and args[0] == "model":
    print("Next boot:", models(args[1])["selected"])
  else:
    run(repo, Path(repo).parent, *args)
    print("Verified:", *args)


if __name__ == "__main__":
  try:
    main(sys.argv[1:])
  except (config.GitConfigError, OSError, ValueError, subprocess.SubprocessError) as exc:
    sys.exit(str(exc))
