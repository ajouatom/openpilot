"""Repair migrated checkout configuration without changing the selected model."""
from __future__ import annotations

import subprocess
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
    output = git("fetch", "--prune", "--no-recurse-submodules", selected_remote, *fetch_refs, timeout=180.0)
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

  Callers merge this object ID, never FETCH_HEAD: unrelated fetches can rewrite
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


def _git(repo_dir: str, *args: str, stdin: str | None = None) -> str:
  try:
    proc = subprocess.run(
      ["git", *args], cwd=repo_dir, input=stdin, capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=30,
      **child_lock_kwargs(),
    )
  except (OSError, subprocess.TimeoutExpired) as exc:
    raise GitConfigError(str(exc)) from exc
  if proc.returncode:
    raise GitConfigError((proc.stdout + proc.stderr).strip() or f"git {args[0]} failed ({proc.returncode})")
  return proc.stdout.strip()


def _is_shallow(repo_dir: str) -> bool:
  return _git(repo_dir, "rev-parse", "--is-shallow-repository") == "true"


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

  Full clone: `command` unchanged. Shallow clone: nothing foreign is downloaded.
  Only the upstreams of all local branches are fetched, without depth so each
  stays connected to its branch (`merge --ff-only` keeps working, also after
  switching away and back); with --prune, `git remote prune` then drops stale
  remote-tracking refs without a download. Listing uses shallow_remote_refs and
  a checkout fetches its one branch with fetch_branch_commands. A generator so
  callers run the git queries off the event loop and stop at the first failure.
  Raises GitConfigError when Git cannot be queried.
  """
  # Why: 12-08 a depth-1 device timed out (180 s) even with foreign heads at --depth=1: their tips were 210 MB.
  if not _is_shallow(repo_dir):
    yield command
    return
  flags = [arg for arg in command[2:] if arg.startswith("-") and arg != "--all"]
  remotes = _git(repo_dir, "remote").split() if "--all" in command else [arg for arg in command[2:] if not arg.startswith("-")]
  # All local branches, not only HEAD's: review 12-08 reproduced a branch left by a checkout whose upstream came at
  # depth 1 meanwhile, so switching back failed `merge --ff-only` (unrelated histories).
  tracked: dict[str, list[str]] = {remote: [] for remote in remotes}
  for line in _git(repo_dir, "for-each-ref", "--format=%(upstream:remotename)\t%(upstream:remoteref)", "refs/heads").splitlines():
    remote, _, ref = line.partition("\t")
    name = ref.removeprefix("refs/heads/")
    if ref.startswith("refs/heads/") and remote in tracked and name not in tracked[remote]:
      tracked[remote].append(name)
  for remote, names in tracked.items():
    heads = _remote_heads(repo_dir, remote) if names else {}
    names = [name for name in names if name in heads]  # a deleted upstream is skipped (prune drops its ref)
    if names:
      yield ["git", "fetch", *flags, remote, *(f"+refs/heads/{name}:refs/remotes/{remote}/{name}" for name in names)]
    if "--prune" in flags:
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
  checked_out = {line.removeprefix("branch ") for line in _git(repo_dir, "worktree", "list", "--porcelain").splitlines() if line.startswith("branch ")}
  others = [ref.removeprefix("refs/heads/") for ref in refs if ref != current and ref not in checked_out]
  for name in others:
    # Keep locally unique tips reachable even if the remote has been rewritten.
    tip = _git(repo_dir, "rev-parse", "--verify", f"refs/heads/{name}")
    if not _git(repo_dir, "for-each-ref", "--count=1", "--format=%(refname)", "--contains", tip, "refs/remotes"):
      yield ["git", "update-ref", f"refs/carrot/sync/{tip}/{name}", tip]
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
  """Shallow clone: yield the fetch `git switch -c <name> --track <remote>/<name>` needs, since fetch_all_commands
  no longer brings foreign branches. Nothing on a full clone, when a local <name> exists (switch uses it; refresh=True,
  for the repo reset that forces <remote>/<name>, fetches anyway), when
  <remote>/<name> is already current or when the remote lacks the branch. Raises GitConfigError when Git cannot be queried.
  """
  if not _is_shallow(repo_dir):
    return
  local = f"refs/heads/{name}"
  tracking = f"refs/remotes/{remote}/{name}"
  refs = dict(line.split(" ", 1) for line in _git(repo_dir, "for-each-ref", "--format=%(refname) %(objectname)", local, tracking).splitlines())
  if local in refs and not refresh:
    return
  sha = _remote_heads(repo_dir, remote, local).get(name)
  if not sha or refs.get(tracking) == sha:
    return
  # A depth-1 fetch marks its tip shallow even when the commit is already complete here, cutting that history.
  present = not _git(repo_dir, "cat-file", "--batch-check", stdin=f"{sha}\n").endswith(" missing")
  # shortcut: a depth-1 tip that a tracked branch later fast-forwards onto stays shallow and blocks --ff-only until a repo reset; upgrade if seen.
  yield ["git", "fetch", *([] if present else ["--depth=1"]), remote, f"+{local}:{tracking}"]


def main() -> int:
  """Recovery terminal entry point; caller holds the repository lock."""
  import os

  rc, output, target = prepare_git_pull(os.getcwd())
  print(output, flush=True)
  if rc:
    return rc
  # Never discard tracked changes to discover a divergent history afterwards.
  for left, right in (("HEAD", target), (target, "HEAD")):
    rc = subprocess.call(["git", "merge-base", "--is-ancestor", left, right], **child_lock_kwargs())
    if rc == 0:
      break
    if rc != 1:
      return rc
  else:
    print("Diverged. Select a recovery branch explicitly.", flush=True)
    return 1
  for args in (["reset", "--hard"], ["merge", "--ff-only", target]):
    rc = subprocess.call(["git", *args], **child_lock_kwargs())
    if rc:
      return rc
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
