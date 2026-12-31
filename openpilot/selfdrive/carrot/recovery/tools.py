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


def cleanup(repo):
  """Pin each candidate and preserve its old tip in the same transaction as the deletion."""
  current = config._git(repo, "symbolic-ref", "--quiet", "HEAD")
  refs = config._git(repo, "for-each-ref", "--format=%(refname)%09%(objectname)%09%(symref)", "refs/heads")
  if not any(line.startswith(current + "\t") for line in refs.splitlines()):
    raise config.GitConfigError("Missing current branch. Local branches kept.")
  def active():
    return {line[7:] for line in config._git(repo, "worktree", "list", "--porcelain").splitlines() if line.startswith("branch ")}

  used = active()
  changes = []
  for line in refs.splitlines():
    ref, tip, *sym = line.split("\t")
    if ref == current or ref in used or any(sym):
      continue
    if not config._git(repo, "for-each-ref", "--count=1", "--format=%(refname)", "--contains", tip, "refs/remotes"):
      changes.append(f"update refs/carrot/sync/{tip}/{ref.removeprefix('refs/heads/')} {tip}")
    changes.append(f"delete {ref} {tip}")
  if changes:
    if active() != used or config._git(repo, "symbolic-ref", "--quiet", "HEAD") != current:
      raise config.GitConfigError("Checkout changed. Local branches kept.")
    config._git(repo, "update-ref", "--no-deref", "--stdin", stdin="\n".join(changes) + "\n")


def check_model(data, repo):
  """The launcher decides model compatibility. Only warn about an unavailable preference."""
  preference = data / "media/0/carrot/models/selection.json"
  if not preference.is_file():
    return
  try:
    key = json.loads(preference.read_text())["selected"]
    models = json.loads((Path(repo) / "openpilot/selfdrive/modeld/model_catalog/catalog.json").read_text())
    if isinstance(key, str) and isinstance(models, dict) and isinstance(models.get(key), dict) and not models[key].get("retired"):
      return
  except (KeyError, OSError, TypeError, ValueError):
    pass
  print("Check the external model before rebooting. Its availability could not be confirmed. Selection unchanged.", flush=True)


def run(repo, data, action, branch="", tip=""):
  def steps(commands):
    for command in commands:
      subprocess.run(command, cwd=repo, check=True, timeout=240, **config.child_lock_kwargs())

  if action == "sync":
    if not config._git(repo, "remote"):
      raise config.GitConfigError("No remote configured. Local branches kept.")
    steps(config.fetch_all_commands(repo, ["git", "fetch", "--all", "--prune"]))
    cleanup(repo)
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
    # Keep the prior remote settings available if setup fails after checkout.
    git_dir = Path(config._git(repo, "rev-parse", "--path-format=absolute", "--git-common-dir"))
    with tempfile.NamedTemporaryFile(dir=git_dir, prefix="carrot-origin-", delete=False) as saved:
      saved.write((git_dir / "config").read_bytes())
      saved.flush()
      os.fsync(saved.fileno())
    backup = Path(saved.name)
    # A checkout refusal (e.g. an active worktree) must not repoint origin.
    try:
      steps([["git", "checkout", "--no-track", "-f", "-B", branch, tip]])
    except (OSError, subprocess.SubprocessError):
      backup.unlink(missing_ok=True)
      raise
    try:
      steps([["git", "config", "--local", "--replace-all", "remote.origin.url", OFFICIAL],
             ["git", "config", "--local", "--replace-all", "remote.origin.fetch", "+refs/heads/*:refs/remotes/origin/*"],
             ["git", "update-ref", tracking, tip],
             ["git", "branch", "--set-upstream-to=origin/" + branch, branch]])
      for ref in ("HEAD", "@{upstream}"):
        if config._git(repo, "rev-parse", "--verify", ref + "^{commit}") != tip:
          raise config.GitConfigError("Recovery verification failed.")
      if config._git(repo, "remote", "get-url", "--all", "origin") != OFFICIAL:
        raise config.GitConfigError("Unexpected recovery remote.")
    except (config.GitConfigError, OSError, subprocess.SubprocessError) as exc:
      raise config.GitConfigError(f"Checkout completed but tracking failed. Previous Git config: {backup}. Check before rebooting.") from exc
    backup.unlink(missing_ok=True)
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
  check_model(data, repo)
  try:
    retarget(repo, data, branch)
  except (config.GitConfigError, OSError) as exc:
    raise config.GitConfigError("Checkout completed. Verify updater target and staged copy before rebooting.") from exc


def main(args):
  repo = os.getcwd()
  if args == ["preview"]:
    print(json.dumps(preview(repo)))
  else:
    run(repo, Path(repo).parent, *args)
    print("Verified:", *args)


if __name__ == "__main__":
  try:
    main(sys.argv[1:])
  except (config.GitConfigError, OSError, ValueError, subprocess.SubprocessError) as exc:
    sys.exit(str(exc))
