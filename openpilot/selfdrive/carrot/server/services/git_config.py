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


def fetch_all_commands(repo_dir: str, command: list[str]) -> Iterator[list[str]]:
  """Yield the fetch(es) replacing `command`, a fetch of every branch of `--all` or the named remotes.

  Full clone: `command` unchanged. Shallow clone: the upstream of every local
  branch is fetched first and without depth so it stays connected to that
  branch (`merge --ff-only` keeps working, also after switching away and back);
  every other head of every remote with --depth=1.
  A depth-1 fetch marks its tips shallow even when they are already complete
  locally, which cuts the tracked history (e.g. a branch at the tracked tip's
  commit), so heads present after the tracked fetch are fetched without depth
  too. That check needs the tracked fetch done, hence a generator: advance it
  only after the previous command succeeded. Raises GitConfigError when Git
  cannot be queried.
  """
  # Why: 12-08 a depth-1 device timed out (180 s) on every fetch --all and left 5.95 GiB of tmp_pack_*: each new branch dragged its whole history.
  def git(*args: str, allowed: tuple[int, ...] = (0,), stdin: str | None = None) -> str:
    try:
      proc = subprocess.run(
        ["git", *args], cwd=repo_dir, input=stdin, capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=30,
        **child_lock_kwargs(),
      )
    except (OSError, subprocess.TimeoutExpired) as exc:
      raise GitConfigError(str(exc)) from exc
    if proc.returncode not in allowed:
      raise GitConfigError((proc.stdout + proc.stderr).strip() or f"git {args[0]} failed ({proc.returncode})")
    return proc.stdout.strip()

  if git("rev-parse", "--is-shallow-repository") != "true":
    yield command
    return
  flags = [arg for arg in command[2:] if arg.startswith("-") and arg != "--all"]
  remotes = git("remote").split() if "--all" in command else [arg for arg in command[2:] if not arg.startswith("-")]
  heads: dict[str, dict[str, str]] = {remote: {} for remote in remotes}
  for remote in remotes:
    for line in git("ls-remote", "--heads", remote).splitlines():
      sha, ref = line.split("\t", 1)
      heads[remote][ref.removeprefix("refs/heads/")] = sha
  # All local branches, not only HEAD's: review 12-08 reproduced a branch left by a checkout whose upstream came at
  # depth 1 meanwhile, so switching back failed `merge --ff-only` (unrelated histories).
  tracked: dict[str, list[str]] = {remote: [] for remote in remotes}
  for line in git("for-each-ref", "--format=%(upstream:remotename)\t%(upstream:remoteref)", "refs/heads").splitlines():
    remote, _, ref = line.partition("\t")
    name = ref.removeprefix("refs/heads/")
    if ref.startswith("refs/heads/") and name in heads.get(remote, {}) and name not in tracked[remote]:
      tracked[remote].append(name)  # no/local upstream or a deleted one is skipped (the wildcard --prune drops it)
  for remote, names in tracked.items():
    if names:
      yield ["git", "fetch", *flags, remote, *(f"+refs/heads/{name}:refs/remotes/{remote}/{name}" for name in names)]
  for remote, remote_heads in heads.items():
    own = tracked[remote]
    others = [name for name in remote_heads if name not in own]
    found = git("cat-file", "--batch-check", stdin="".join(f"{remote_heads[name]}\n" for name in others)).splitlines() if others else []
    keep = own + [name for name, line in zip(others, found, strict=True) if not line.endswith(" missing")]
    # shortcut: a depth-1 tip later fast-forwarded into the tracked branch stays shallow and blocks --ff-only until a reset; upgrade if seen.
    depth = ["--depth=1"] if len(keep) < len(remote_heads) else []  # --depth with nothing left to fetch exits 1
    yield ["git", "fetch", *flags, *depth, remote, f"+refs/heads/*:refs/remotes/{remote}/*", *(f"^refs/heads/{name}" for name in keep)]
    if keep:
      yield ["git", "fetch", *flags, remote, *(f"+refs/heads/{name}:refs/remotes/{remote}/{name}" for name in keep)]


def main() -> int:
  """Recovery terminal entry point; caller holds the repository lock."""
  import os

  rc, output, target = prepare_git_pull(os.getcwd())
  print(output, flush=True)
  if rc:
    return rc
  for args in (["reset", "--hard"], ["merge", "--ff-only", target]):
    rc = subprocess.call(["git", *args], **child_lock_kwargs())
    if rc:
      return rc
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
