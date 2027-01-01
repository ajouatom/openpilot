"""Repair migrated checkout configuration without changing the selected model."""
from __future__ import annotations

import functools
import subprocess
import tempfile
from collections.abc import Iterator

from openpilot.common.repo_update import child_lock_kwargs


class GitConfigError(Exception):
  pass


def repair_git_config(repo_dir: str, *, remote: str | None = None, repair_upstream: bool = True) -> tuple[int, str]:
  """Verify remote heads, remove obsolete fetch refs, and reconnect missing upstreams.

  A valid differently named upstream is intentional and is preserved. A missing
  upstream may only fall back to the current branch's exact name on the selected
  remote. Never select a different model branch or replace a remote URL here.
  """
  messages: list[str] = []

  def git(*args: str, allowed: tuple[int, ...] = (0,), timeout: float = 15.0) -> str:
    proc = subprocess.run(
      ["git", *args], cwd=repo_dir, capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=timeout, **child_lock_kwargs(),
    )
    output = "\n".join(part.strip() for part in (proc.stdout, proc.stderr) if part.strip())
    if proc.returncode not in allowed:
      raise GitConfigError(output or f"git {args[0]} failed ({proc.returncode})")
    return output

  try:
    branch = git("symbolic-ref", "--quiet", "--short", "HEAD", allowed=(0, 1))
    configured_remote = git("config", "--get", f"branch.{branch}.remote", allowed=(0, 1)) if branch else ""
    remotes = git("remote").splitlines()
    selected_remote = remote or configured_remote or ("origin" if "origin" in remotes else "")
    if selected_remote == ".":
      return 0, "Git configuration: local upstream preserved."
    if not selected_remote and not remotes:
      return 0, "Git configuration: no remote configured."
    if selected_remote not in remotes:
      raise GitConfigError("Current Git remote is missing; select the intended repository before retrying.")

    messages.append(f"Checking Git configuration for {selected_remote}.")
    # Inspect the server, not potentially stale refs/remotes left in the checkout.
    advertised = git("ls-remote", "--heads", selected_remote, timeout=30.0)
    heads = {}
    for line in advertised.splitlines():
      parts = line.split()
      if len(parts) == 2 and parts[1].startswith("refs/heads/"):
        heads[parts[1][len("refs/heads/"):]] = parts[0]

    target = ""
    merge_refs = git("config", "--get-all", f"branch.{branch}.merge", allowed=(0, 1)).splitlines() if branch else []
    if repair_upstream and branch:
      if len(merge_refs) > 1:
        # A vehicle selects one branch. Recover duplicate/stale merge entries
        # using that exact branch, never by choosing an arbitrary model.
        if len(set(merge_refs)) > 1 and branch not in heads:
          raise GitConfigError("Multiple upstream branches configured and no matching remote branch exists.")
        local = git("config", "--local", "--get-all", f"branch.{branch}.merge", allowed=(0, 1)).splitlines()
        if merge_refs != local:
          raise GitConfigError("Multiple upstream branches are inherited from outside this checkout; correct their source config.")
        if len(set(merge_refs)) > 1:
          target = branch
      merge_ref = merge_refs[0] if merge_refs else ""
      tracked_branch = merge_ref[len("refs/heads/"):] if merge_ref.startswith("refs/heads/") else ""
      if not target and configured_remote == selected_remote and tracked_branch in heads:
        target = tracked_branch
      elif not target and branch in heads:
        target = branch
      elif not target:
        raise GitConfigError(f"No valid upstream or matching remote branch for {branch}; select the intended branch before retrying.")

    key = f"remote.{selected_remote}.fetch"
    specs = git("config", "--get-all", key, allowed=(0, 1)).splitlines()
    local_specs = git("config", "--local", "--get-all", key, allowed=(0, 1)).splitlines()
    obsolete = []
    for spec in specs:
      source = spec.removeprefix("+").split(":", 1)[0]
      if source.startswith("refs/heads/") and "*" not in source and source[len("refs/heads/"):] not in heads:
        if spec not in local_specs:
          raise GitConfigError(f"Obsolete fetch ref {source} is inherited from outside this checkout; its source config must be corrected.")
        obsolete.append(spec)

    for spec in dict.fromkeys(obsolete):
      git("config", "--local", "--fixed-value", "--unset-all", key, spec)
      messages.append(f"Removed obsolete fetch ref: {spec}")
    wildcard = f"+refs/heads/*:refs/remotes/{selected_remote}/*"
    if wildcard not in specs:
      # Keep tag mappings, negative refspecs, and other deliberate mappings.
      git("config", "--local", "--add", key, wildcard)
      messages.append(f"Enabled remote branch tracking for {selected_remote}.")

    fetch_refs = [f"+refs/heads/{target}:refs/remotes/{selected_remote}/{target}"] if target else []
    depth = _depth_flags(repo_dir, heads[target]) if target else []
    # Without a target a shallow clone downloads nothing: it lists the server's branches and fetches the chosen one.
    if target or not _is_shallow(repo_dir):
      output = git("fetch", "--prune", "--no-recurse-submodules", *depth, selected_remote, *fetch_refs, timeout=180.0)
      if output:
        messages.append(output)
    if target:
      upstream = f"{selected_remote}/{target}"
      fetched_head = git("rev-parse", "--verify", f"refs/remotes/{upstream}")
      if fetched_head != heads[target]:
        raise GitConfigError(f"Remote branch {upstream} changed or was excluded from fetch; retry after checking its fetch configuration.")
      actual_upstream = git("rev-parse", "--abbrev-ref", "--symbolic-full-name", "@{upstream}", allowed=(0, 128))
      if configured_remote != selected_remote or merge_refs != [f"refs/heads/{target}"] or actual_upstream != upstream:
        if len(merge_refs) > 1:
          git("config", "--local", "--replace-all", f"branch.{branch}.merge", f"refs/heads/{target}")
        git("branch", f"--set-upstream-to={upstream}", branch)
        messages.append(f"Upstream repaired: {branch} -> {upstream}")
      else:
        messages.append(f"Upstream verified: {branch} -> {upstream}")
    messages.append("Git configuration verified.")
    return 0, "\n".join(messages)
  except (GitConfigError, OSError, subprocess.TimeoutExpired) as exc:
    messages.append(f"Git configuration repair failed: {exc}")
    return 1, "\n".join(messages)


def prepare_git_pull(repo_dir: str) -> tuple[int, str, str]:
  """Under repo_lock, fetch the selected branch and pin its single commit.

  Callers apply this object ID (pull_args), never FETCH_HEAD: unrelated fetches can rewrite
  FETCH_HEAD between Git commands, even when the selected branch is correct.
  """
  rc, output = repair_git_config(repo_dir)
  if rc:
    return rc, output, ""
  try:
    proc = subprocess.run(
      ["git", "rev-parse", "--verify", "@{upstream}^{commit}"], cwd=repo_dir,
      capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=15, **child_lock_kwargs(),
    )
    if proc.returncode:
      return proc.returncode, output + "\n" + proc.stderr.strip(), ""
    return 0, output, proc.stdout.strip()
  except (OSError, subprocess.TimeoutExpired) as exc:
    return 1, output + "\n" + str(exc), ""


def _git(repo_dir: str, *args: str) -> str:
  try:
    proc = subprocess.run(
      ["git", *args], cwd=repo_dir, capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=30,
      **child_lock_kwargs(),
    )
  except (OSError, subprocess.TimeoutExpired) as exc:
    raise GitConfigError(str(exc)) from exc
  if proc.returncode:
    raise GitConfigError((proc.stdout + proc.stderr).strip() or f"git {args[0]} failed ({proc.returncode})")
  return proc.stdout.strip()


def _is_shallow(repo_dir: str) -> bool:
  return _git(repo_dir, "rev-parse", "--is-shallow-repository") == "true"


def _depth_flags(repo_dir: str, sha: str) -> list[str]:
  """Fetch flags for branch tip `sha`. A shallow clone gets a version it does not have yet alone: without depth, a tip
  that merged another line brings that line's whole history (12-25: 603 MB for 9 new commits), and tags their own trees.
  """
  # "Here" means a ref points at it: a killed fetch can leave the commit without its files.
  if not _is_shallow(repo_dir) or sha in _git(repo_dir, "for-each-ref", "--format=%(objectname)").split():
    return []
  return ["--no-tags", "--depth=1"]


def pull_args(repo_dir: str, target: str) -> list[str]:
  """Arguments after `git` that move the checked-out branch onto prepare_git_pull's `target`.

  A target fetched alone shares no history with HEAD, so `merge --ff-only` refuses it. Then the server's history decides:
  when it leads from HEAD to the target the branch moves onto it; local changes stay or stop it as in a merge. With a
  commit made on this device the merge still refuses, so it is never dropped.
  """
  try:
    if _is_shallow(repo_dir):
      ahead, behind = _git(repo_dir, "rev-list", "--left-right", "--count", f"HEAD...{target}").split()
      branch = _git(repo_dir, "symbolic-ref", "--short", "HEAD")
      remote = _git(repo_dir, "config", f"branch.{branch}.remote")
      if ahead != "0" and behind != "0" and _in_server_history(repo_dir, remote, _git(repo_dir, "rev-parse", "HEAD"), target):
        return ["switch", "-C", branch, target]
  except GitConfigError:
    pass
  return ["merge", "--ff-only", target]


# The answer never changes for two commits, and a stopped automatic update asks again every 5 minutes, or every 30 s on
# the startup failure screen.
@functools.cache
def _in_server_history(repo_dir: str, remote: str, head: str, target: str) -> bool:
  """Whether the server's `target` was built on `head`.

  Asking whether the server has `head` is not enough: GitHub keeps a commit whose branch was deleted. Only the list of
  commits is downloaded, into a repository of its own: `--filter` would turn this one into a partial clone.
  """
  url = _git(repo_dir, "remote", "get-url", remote)
  # A week before both, because a commit can be dated before its parent (13 h on 12-06).
  since = min(map(int, _git(repo_dir, "log", "--no-walk", "--format=%ct", head, target).split())) - 7 * 86400
  with tempfile.TemporaryDirectory() as history:
    _git(history, "init", "-q", "--bare")
    # The commits since then are 56 KB (12-26). They miss `head` when the server merged a line older than that: Git cuts
    # such a merge off from all its parents. So only the whole list, 1 MB, can say no.
    for limit in (f"--shallow-since={since}", "--depth=2147483647"):
      _git(history, "fetch", "-q", "--no-tags", "--filter=tree:0", limit, url, target)
      if head in _git(history, "rev-list", target).split():
        return True
  return False


def log_command(repo_dir: str, count: int) -> list[str]:
  """`git log` for choosing a version. An update on a shallow clone cuts HEAD off from the version before it, so the list
  also starts from every version this branch has had here: its reflog names them and their files are still here.
  """
  command = ["git", "log", "--oneline", f"-{count}"]
  try:
    if _is_shallow(repo_dir):
      command += ["HEAD", *_git(repo_dir, "log", "-g", "--format=%H", _git(repo_dir, "symbolic-ref", "HEAD")).split()]
  except GitConfigError:
    pass  # not on a branch
  return command


def _remote_heads(repo_dir: str, remote: str, *patterns: str) -> dict[str, str]:
  heads = {}
  for line in _git(repo_dir, "ls-remote", "--heads", remote, *patterns).splitlines():
    sha, ref = line.split("\t", 1)
    heads[ref.removeprefix("refs/heads/")] = sha
  return heads


def official_reset_branches(repo_dir: str, url: str) -> dict:
  """Preview the official server without repairing or writing the local checkout."""
  try:
    branches = sorted(_remote_heads(repo_dir, url))
  except (GitConfigError, ValueError) as exc:
    return {"ok": False, "error": str(exc)}
  return {"ok": True, "branches": branches, "summary_key": "git_result_reset_repo_fetch_done", "summary_vars": {"count": len(branches)}}


def fetch_all_commands(repo_dir: str, command: list[str]) -> Iterator[list[str]]:
  """Yield the git command(s) replacing `command`, a fetch of every branch of `--all` or the named remotes.

  Full clone: `command` unchanged. Shallow clone: nothing is downloaded, so that
  leaving a branch never waits for its new version; only stale remote-tracking
  refs are dropped. Listing uses shallow_remote_refs, a checkout fetches its one
  branch with fetch_branch_commands and an update its own. A generator so
  callers run the git queries off the event loop and stop at the first failure.
  Raises GitConfigError when Git cannot be queried.
  """
  # Why: 12-08 a depth-1 device timed out (180 s) even with foreign heads at --depth=1: their tips were 210 MB.
  if not _is_shallow(repo_dir):
    yield command
    return
  for remote in _git(repo_dir, "remote").split() if "--all" in command else [arg for arg in command[2:] if not arg.startswith("-")]:
    yield ["git", "remote", "prune", remote]


def sync_commands(repo_dir: str) -> Iterator[list[str]]:
  """Both dispatchers stop on failure. Never start cleanup until every remote step succeeds."""
  if not _git(repo_dir, "remote"):
    raise GitConfigError("No remote configured. Local branches kept.")
  yield from fetch_all_commands(repo_dir, ["git", "fetch", "--all", "--prune"])
  current = _git(repo_dir, "symbolic-ref", "--quiet", "HEAD")
  refs = _git(repo_dir, "for-each-ref", "--format=%(refname)", "refs/heads").splitlines()
  if current not in refs:
    raise GitConfigError("Current branch not found. Local branches kept.")
  # Use exact ref names, not the decorated, potentially quoted output of git branch.
  others = [ref.removeprefix("refs/heads/") for ref in refs if ref != current]
  if others:
    yield ["git", "branch", "-D", "--", *others]


def shallow_remote_refs(repo_dir: str) -> tuple[int, str] | None:
  """Shallow clone: (rc, output) listing every head of every remote from ls-remote, formatted like
  `for-each-ref --format=%(refname:short) refs/remotes` ("origin/<name>"), so the branch list downloads nothing.
  None on a full clone (its refs/remotes are complete after fetch-all)."""
  try:
    if not _is_shallow(repo_dir):
      return None
    return 0, "\n".join(f"{remote}/{name}" for remote in _git(repo_dir, "remote").split() for name in _remote_heads(repo_dir, remote))
  except GitConfigError as exc:
    return 1, str(exc)


def fetch_branch_commands(repo_dir: str, remote: str, name: str, *, refresh: bool = False) -> Iterator[list[str]]:
  """Shallow clone: yield what `git switch -c <name> --track <remote>/<name>` needs, since fetch_all_commands
  no longer brings foreign branches. Nothing on a full clone, when a local <name> exists (switch uses it; refresh=True,
  for the repo reset that forces <remote>/<name>, fetches anyway) or when the remote lacks the branch, and no fetch when
  <remote>/<name> is already current. Raises GitConfigError when Git cannot be queried.
  """
  if not _is_shallow(repo_dir):
    return
  local = f"refs/heads/{name}"
  tracking = f"refs/remotes/{remote}/{name}"
  refs = dict(line.split(" ", 1) for line in _git(repo_dir, "for-each-ref", "--format=%(refname) %(objectname)", local, tracking).splitlines())
  if local in refs and not refresh:
    return
  sha = _remote_heads(repo_dir, remote, local).get(name)
  if not sha:
    return
  # The installer's clone follows its own branch only, and `--track` refuses any other.
  yield ["git", "config", "--replace-all", f"remote.{remote}.fetch", f"+refs/heads/*:refs/remotes/{remote}/*", r"^\+refs/heads/"]
  if refs.get(tracking) != sha:
    # A branch that is new here is 265 MB, 221 s at 1.2 MB/s: the callers wait 15 min, and below 1 kB/s for 2 min Git gives up itself.
    yield ["git", "-c", "http.lowSpeedLimit=1000", "-c", "http.lowSpeedTime=120", "fetch", *_depth_flags(repo_dir, sha), remote, f"+{local}:{tracking}"]


def main() -> int:
  """Recovery terminal entry point; caller holds the repository lock."""
  import os

  rc, output, target = prepare_git_pull(os.getcwd())
  print(output, flush=True)
  if rc:
    return rc
  for args in (["reset", "--hard"], pull_args(os.getcwd(), target)):
    rc = subprocess.call(["git", *args], **child_lock_kwargs())
    if rc:
      return rc
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
