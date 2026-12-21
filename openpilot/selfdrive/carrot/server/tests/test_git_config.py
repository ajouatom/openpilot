import asyncio
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import types

import pytest

from openpilot.selfdrive.carrot.server.services.git_config import prepare_git_pull, repair_git_config


def git(repo, *args, check=True):
  proc = subprocess.run(["git", "-C", str(repo), *args], capture_output=True, text=True, encoding="utf-8", errors="replace")
  if check:
    assert proc.returncode == 0, proc.stdout + proc.stderr
  return proc.stdout.strip() if check else proc


@pytest.fixture(autouse=True)
def isolated_git(monkeypatch):
  monkeypatch.setenv("GIT_CONFIG_GLOBAL", os.devnull)
  monkeypatch.setenv("GIT_CONFIG_NOSYSTEM", "1")
  monkeypatch.setenv("GIT_TERMINAL_PROMPT", "0")


def checkout(tmp_path, branch="carrot-wip"):
  seed, remote, device = (tmp_path / name for name in ("seed", "origin.git", "device"))
  seed.mkdir()
  git(seed, "init", "-b", branch)
  git(seed, "config", "user.name", "Git repair test")
  git(seed, "config", "user.email", "test@example.invalid")
  (seed / "version.txt").write_text("old\n")
  git(seed, "add", "version.txt")
  git(seed, "commit", "-qm", "initial")
  git(tmp_path, "clone", "--bare", str(seed), str(remote))
  git(tmp_path, "clone", "--depth=1", "--branch", branch, remote.as_uri(), str(device))
  (seed / "version.txt").write_text("new\n")
  git(seed, "commit", "-qam", "update")
  git(seed, "push", str(remote), branch)
  return seed, remote, device


@pytest.mark.parametrize("branch", ["carrot-wip", "carrot-cinque-terre", "carrot-bmr_v6"])
def test_migrated_fetch_and_upstream_repaired_without_switching_model(tmp_path, branch):
  _, remote, device = checkout(tmp_path, branch)
  old_spec = "+refs/heads/release-tizi-staging:refs/remotes/origin/release-tizi-staging"
  git(device, "config", "--replace-all", "remote.origin.fetch", old_spec)
  git(device, "config", f"branch.{branch}.merge", "refs/heads/release-tizi-staging")
  before = git(device, "rev-parse", "HEAD")
  failed = git(device, "pull", "--ff-only", check=False)
  assert failed.returncode != 0
  assert "couldn't find remote ref refs/heads/release-tizi-staging" in failed.stderr

  rc, output = repair_git_config(str(device))

  assert rc == 0, output
  assert "Removed obsolete fetch ref" in output
  assert f"Upstream repaired: {branch} -> origin/{branch}" in output
  assert git(device, "branch", "--show-current") == branch
  assert git(device, "rev-parse", "HEAD") == before
  assert git(device, "remote", "get-url", "origin") == remote.as_uri()
  git(device, "pull", "--ff-only")
  assert git(device, "rev-parse", "HEAD") == git(remote, "rev-parse", f"refs/heads/{branch}")


def test_removes_duplicate_stale_refs_but_preserves_custom_mappings_and_changes(tmp_path):
  _, _, device = checkout(tmp_path)
  old_spec = "+refs/heads/deleted:refs/remotes/origin/deleted"
  for spec in [old_spec, old_spec, "+refs/tags/*:refs/tags/*", "^refs/heads/private/*"]:
    git(device, "config", "--add", "remote.origin.fetch", spec)
  (device / "version.txt").write_text("local staged change\n")
  git(device, "add", "version.txt")
  (device / "untracked.txt").write_text("keep me\n")
  status = git(device, "status", "--porcelain")
  index = git(device, "write-tree")
  head = git(device, "rev-parse", "HEAD")

  rc, output = repair_git_config(str(device))

  assert rc == 0, output
  specs = git(device, "config", "--get-all", "remote.origin.fetch").splitlines()
  assert old_spec not in specs
  assert "+refs/tags/*:refs/tags/*" in specs
  assert "^refs/heads/private/*" in specs
  assert git(device, "status", "--porcelain") == status
  assert git(device, "write-tree") == index
  assert git(device, "rev-parse", "HEAD") == head


def test_valid_differently_named_upstream_and_non_origin_remote_are_preserved(tmp_path):
  _, _, device = checkout(tmp_path)
  git(device, "remote", "rename", "origin", "my-fork")
  git(device, "branch", "-m", "my-local-branch")
  rc, output = repair_git_config(str(device))
  assert rc == 0, output
  assert git(device, "rev-parse", "--abbrev-ref", "@{upstream}") == "my-fork/carrot-wip"
  assert git(device, "branch", "--show-current") == "my-local-branch"
  assert git(device, "config", "--get-all", "remote.my-fork.fetch") == "+refs/heads/carrot-wip:refs/remotes/my-fork/carrot-wip"
  before = (device / ".git/config").read_bytes()
  rc, output = repair_git_config(str(device))
  assert rc == 0, output
  assert (device / ".git/config").read_bytes() == before


def test_missing_upstream_reconnected_by_exact_current_branch_name(tmp_path):
  _, _, device = checkout(tmp_path)
  git(device, "branch", "--unset-upstream")
  rc, output = repair_git_config(str(device))
  assert rc == 0, output
  assert git(device, "rev-parse", "--abbrev-ref", "@{upstream}") == "origin/carrot-wip"


def test_missing_remote_branch_does_not_guess_a_model_or_modify_config(tmp_path):
  _, _, device = checkout(tmp_path)
  git(device, "branch", "-m", "carrot-missing-model")
  git(device, "config", "branch.carrot-missing-model.merge", "refs/heads/deleted")
  before = (device / ".git/config").read_bytes()
  rc, output = repair_git_config(str(device))
  assert rc != 0
  assert "No valid upstream or matching remote branch" in output
  assert (device / ".git/config").read_bytes() == before
  assert git(device, "branch", "--show-current") == "carrot-missing-model"


def test_unreachable_remote_preserves_config_and_worktree(tmp_path):
  _, _, device = checkout(tmp_path)
  git(device, "remote", "set-url", "origin", str(tmp_path / "missing.git"))
  before = (device / ".git/config").read_bytes()
  (device / "version.txt").write_text("keep local change\n")
  rc, output = repair_git_config(str(device))
  assert rc != 0
  assert "Git configuration repair failed" in output
  assert (device / ".git/config").read_bytes() == before
  assert (device / "version.txt").read_text() == "keep local change\n"


def test_remote_change_can_repair_fetch_before_user_selects_a_new_branch(tmp_path):
  _, _, device = checkout(tmp_path)
  git(device, "branch", "-m", "release-tizi-staging")
  git(device, "config", "--replace-all", "remote.origin.fetch",
      "+refs/heads/release-tizi-staging:refs/remotes/origin/release-tizi-staging")
  rc, output = repair_git_config(str(device), remote="origin", repair_upstream=False)
  assert rc == 0, output
  assert git(device, "branch", "--show-current") == "release-tizi-staging"
  git(device, "fetch", "origin")
  assert git(device, "rev-parse", "--verify", "refs/remotes/origin/carrot-wip")


def test_detached_head_remains_detached(tmp_path):
  _, _, device = checkout(tmp_path)
  git(device, "checkout", "--detach")
  head = git(device, "rev-parse", "HEAD")
  rc, output = repair_git_config(str(device))
  assert rc == 0, output
  assert git(device, "branch", "--show-current") == ""
  assert git(device, "rev-parse", "HEAD") == head


def test_fetch_failure_does_not_reconnect_upstream(tmp_path, monkeypatch):
  _, _, device = checkout(tmp_path)
  git(device, "config", "branch.carrot-wip.merge", "refs/heads/deleted")
  real_run = subprocess.run

  def fail_fetch(argv, **kwargs):
    if argv[:2] == ["git", "fetch"]:
      return subprocess.CompletedProcess(argv, 1, "", "fetch failed")
    return real_run(argv, **kwargs)

  monkeypatch.setattr(subprocess, "run", fail_fetch)
  rc, output = repair_git_config(str(device))
  assert rc != 0
  assert "fetch failed" in output
  assert git(device, "config", "branch.carrot-wip.merge") == "refs/heads/deleted"


@pytest.fixture
def web_dispatcher(tmp_path, monkeypatch):
  """Load the real tool dispatcher without starting vehicle-only feature imports."""
  from openpilot.common import repo_update
  monkeypatch.setattr(repo_update, "LOCK_PATH", str(tmp_path / "repo.lock"))
  _, _, device = checkout(tmp_path)
  server_dir = Path(__file__).parents[1]
  base = "openpilot.selfdrive.carrot.server.features"
  for name, directory in [(base, server_dir / "features"), (base + ".tools", server_dir / "features/tools")]:
    package = types.ModuleType(name)
    package.__path__ = [str(directory)]
    monkeypatch.setitem(sys.modules, name, package)
  hardware = types.ModuleType("openpilot.system.hardware")
  hardware.HARDWARE = types.SimpleNamespace(get_device_type=lambda: "tici")
  monkeypatch.setitem(sys.modules, hardware.__name__, hardware)
  loaded = {}
  for name in ("jobs", "actions", "dispatcher"):
    module_name = f"{base}.tools.{name}"
    spec = importlib.util.spec_from_file_location(module_name, server_dir / f"features/tools/{name}.py")
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, module_name, module)
    spec.loader.exec_module(module)
    loaded[name] = module
  dispatcher = loaded["dispatcher"]
  monkeypatch.setattr(dispatcher.jobs, "persist_changed", lambda: None)
  monkeypatch.setattr(dispatcher, "write_git_pull_time", lambda: None)
  monkeypatch.setattr(dispatcher, "clear_recovered_git_ref_error", lambda: None)
  real_run = subprocess.run
  commands = []

  def run(argv, **kwargs):
    if kwargs.get("cwd") == "/data/openpilot":
      kwargs["cwd"] = str(device)
      commands.append(argv)
    return real_run(argv, **kwargs)

  async def capture(argv, *, cwd, **kwargs):
    result = run(argv, cwd=cwd, timeout=kwargs["timeout"], capture_output=True, text=True)
    return result.returncode, result.stdout + result.stderr

  async def stream(job, argv, *, cwd, **kwargs):
    rc, out = await capture(argv, cwd=cwd, **kwargs)
    dispatcher.jobs.append(job, out)
    return rc

  monkeypatch.setattr(subprocess, "run", run)
  monkeypatch.setattr(dispatcher.jobs, "capture_exec", capture)
  monkeypatch.setattr(dispatcher.jobs, "stream_exec", stream)
  return dispatcher, device, commands


def dispatch(dispatcher, api, action, **payload):
  if api == "job":
    job = {"id": "git-repair-test", "action": action, "payload": payload}
    asyncio.run(dispatcher.run_tool_job(job))
    return job["result"]
  response = asyncio.run(dispatcher.dispatch_sync(None, {"action": action, **payload}))
  return json.loads(response.text)


@pytest.mark.parametrize("api", ["job", "sync"])
def test_manual_pull_recovers_orphaned_index_lock(web_dispatcher, api, monkeypatch):
  from openpilot.common import repo_update
  dispatcher, device, _ = web_dispatcher
  lock = device / ".git/index.lock"
  lock.write_bytes(b"interrupted Git operation")
  monkeypatch.setattr(repo_update, "STALE_INDEX_SECONDS", -1)
  monkeypatch.setattr(repo_update, "git_process_running", lambda: False)
  result = dispatch(dispatcher, api, "git_pull")
  assert result["ok"], result
  assert not lock.exists()


@pytest.mark.parametrize("api", ["job", "sync"])
def test_manual_git_waits_while_build_owns_checkout(web_dispatcher, api):
  from openpilot.common.repo_update import repo_lock
  dispatcher, _, commands = web_dispatcher
  with repo_lock():
    result = dispatch(dispatcher, api, "git_pull")
  assert not result["ok"]
  assert result["error_code"] == "GIT_BUSY"
  assert commands == []


@pytest.mark.parametrize("api", ["job", "sync"])
@pytest.mark.parametrize("mode", ["hard", "mixed", "soft"])
def test_web_reset_repairs_migration_before_requested_reset(web_dispatcher, api, mode):
  dispatcher, device, commands = web_dispatcher
  git(device, "config", "--replace-all", "remote.origin.fetch",
      "+refs/heads/release-tizi-staging:refs/remotes/origin/release-tizi-staging")
  git(device, "config", "branch.carrot-wip.merge", "refs/heads/release-tizi-staging")
  (device / "version.txt").write_text("user change\n")

  result = dispatch(dispatcher, api, "git_reset", mode=mode, target="HEAD")

  assert result["ok"], result
  assert git(device, "rev-parse", "--abbrev-ref", "@{upstream}") == "origin/carrot-wip"
  fetch = ["git", "fetch", "--prune", "--no-recurse-submodules", "origin", "+refs/heads/carrot-wip:refs/remotes/origin/carrot-wip"]
  assert commands.index(fetch) < commands.index(["git", "reset", f"--{mode}", "HEAD"])
  assert (device / "version.txt").read_text() == ("old\n" if mode == "hard" else "user change\n")


@pytest.mark.parametrize("api", ["job", "sync"])
def test_web_pull_repairs_config_and_updates_current_branch(web_dispatcher, api):
  dispatcher, device, _ = web_dispatcher
  git(device, "config", "--replace-all", "remote.origin.fetch",
      "+refs/heads/release-tizi-staging:refs/remotes/origin/release-tizi-staging")
  result = dispatch(dispatcher, api, "git_pull")
  assert result["ok"], result
  assert (device / "version.txt").read_text() == "new\n"
  assert git(device, "branch", "--show-current") == "carrot-wip"


@pytest.mark.parametrize("api", ["job", "sync"])
@pytest.mark.parametrize("action", ["git_reset", "git_pull"])
def test_web_repair_failure_does_not_reset_or_pull(web_dispatcher, api, action):
  dispatcher, device, commands = web_dispatcher
  git(device, "remote", "set-url", "origin", str(device / "missing.git"))
  (device / "version.txt").write_text("keep my changes\n")
  result = dispatch(dispatcher, api, action, mode="hard", target="HEAD")
  assert not result["ok"], result
  assert not any(cmd[:2] in (["git", "reset"], ["git", "pull"]) for cmd in commands)
  assert (device / "version.txt").read_text() == "keep my changes\n"


@pytest.mark.parametrize("api", ["job", "sync"])
@pytest.mark.parametrize("action", ["git_remote_set", "git_remote_add"])
def test_web_remote_change_removes_inherited_fetch_ref(web_dispatcher, api, action):
  dispatcher, device, _ = web_dispatcher
  url = git(device, "remote", "get-url", "origin")
  git(device, "config", "--replace-all", "remote.origin.fetch",
      "+refs/heads/release-tizi-staging:refs/remotes/origin/release-tizi-staging")
  result = dispatch(dispatcher, api, action, name="origin", url=url)
  assert result["ok"], result
  git(device, "fetch", "origin")


@pytest.mark.parametrize("api", ["job", "sync"])
def test_reset_repo_uses_configured_origin(web_dispatcher, api, monkeypatch):
  dispatcher, device, _ = web_dispatcher
  monkeypatch.setenv("GIT_ALLOW_PROTOCOL", "file")
  origin = git(device, "remote", "get-url", "origin")
  git(device, "remote", "add", "backup", str(device.parent / "backup.git"))
  git(device, "config", "remote.origin.pushurl", str(device.parent / "push.git"))
  before = git(device, "remote", "-v")
  git(device.parent / "seed", "push", origin, "HEAD:refs/heads/bin9208/carrot-rust-dev")

  result = dispatch(dispatcher, api, "git_reset_repo_fetch")

  assert result["ok"], result
  assert "bin9208/carrot-rust-dev" in result["branches"]
  assert git(device, "remote", "-v") == before


@pytest.mark.parametrize("api", ["job", "sync"])
def test_reset_repo_without_origin_keeps_existing_remotes(web_dispatcher, api, monkeypatch):
  dispatcher, device, _ = web_dispatcher
  monkeypatch.setenv("GIT_ALLOW_PROTOCOL", "file")
  git(device, "remote", "rename", "origin", "backup")
  before = git(device, "remote", "-v")

  result = dispatch(dispatcher, api, "git_reset_repo_fetch")

  assert not result["ok"], result
  assert git(device, "remote", "-v") == before


def add_other_model(device):
  seed = device.parent / "seed"
  remote = device.parent / "origin.git"
  git(seed, "checkout", "-b", "carrot-other", "HEAD~1")
  (seed / "other-model.txt").write_text("other model only\n")
  git(seed, "add", "other-model.txt")
  git(seed, "commit", "-qm", "other model")
  git(seed, "push", str(remote), "carrot-other")
  git(device, "config", "--replace-all", "remote.origin.fetch", "+refs/heads/*:refs/remotes/origin/*")
  return git(seed, "rev-parse", "carrot-wip")


@pytest.mark.parametrize("api", ["job", "sync"])
@pytest.mark.parametrize("duplicate_tracking", [False, True])
def test_pull_applies_only_selected_model_despite_multiple_fetch_heads(web_dispatcher, monkeypatch, api, duplicate_tracking):
  dispatcher, device, commands = web_dispatcher
  expected = add_other_model(device)
  if duplicate_tracking:
    git(device, "config", "--add", "branch.carrot-wip.merge", "refs/heads/carrot-other")
    failed = git(device, "pull", "--ff-only", check=False)
    assert failed.returncode != 0
    assert "Cannot fast-forward to multiple branches" in failed.stderr

  def prepare(repo):
    result = prepare_git_pull(repo)
    # Reproduce an unrelated fetch changing FETCH_HEAD after target selection.
    git(device, "fetch", "origin", "carrot-wip", "carrot-other")
    assert len((device / ".git/FETCH_HEAD").read_text().splitlines()) == 2
    return result

  monkeypatch.setattr(dispatcher, "prepare_git_pull", prepare)
  result = dispatch(dispatcher, api, "git_pull")
  assert result["ok"], result
  assert git(device, "rev-parse", "HEAD") == expected
  assert git(device, "branch", "--show-current") == "carrot-wip"
  assert git(device, "config", "--get-all", "branch.carrot-wip.merge") == "refs/heads/carrot-wip"
  assert not (device / "other-model.txt").exists()
  assert ["git", "--no-replace-objects", "merge", "--ff-only", "--no-autostash", "--", expected] in commands


def test_ambiguous_tracking_without_exact_branch_does_not_guess_model(tmp_path):
  _, _, device = checkout(tmp_path)
  add_other_model(device)
  git(device, "branch", "-m", "unknown-model")
  git(device, "config", "--add", "branch.unknown-model.merge", "refs/heads/carrot-other")
  config = (device / ".git/config").read_bytes()
  before = git(device, "rev-parse", "HEAD")
  rc, output, target = prepare_git_pull(str(device))
  assert rc != 0 and not target, output
  assert (device / ".git/config").read_bytes() == config
  assert git(device, "rev-parse", "HEAD") == before


def test_auto_update_repairs_tracking_and_ignores_unrelated_fetch(web_dispatcher, monkeypatch):
  from openpilot.selfdrive.carrot.server.services import auto_update, git_status

  _, device, commands = web_dispatcher
  expected = add_other_model(device)
  git(device, "config", "--add", "branch.carrot-wip.merge", "refs/heads/carrot-other")
  events = []

  async def run_git(args, timeout=10):  # noqa: ASYNC109 -- matches the production Git adapter
    proc = await asyncio.to_thread(subprocess.run, ["git", *args], cwd="/data/openpilot", capture_output=True, text=True, timeout=timeout)
    return proc.returncode, (proc.stdout + proc.stderr).strip()

  async def notify(head):
    pass

  def prepare(repo):
    result = prepare_git_pull(repo)
    git(device, "fetch", "origin", "carrot-wip", "carrot-other")
    return result

  monkeypatch.setattr(git_status, "_git", run_git)
  monkeypatch.setattr(auto_update, "_git", run_git)
  monkeypatch.setattr(auto_update, "get_git_status", git_status._read_status)
  monkeypatch.setattr(auto_update, "prepare_git_pull", prepare)
  monkeypatch.setattr(auto_update, "read_auto_update_state", dict)
  monkeypatch.setattr(auto_update, "write_auto_update_event", lambda status, **fields: events.append(status) or {"status": status})
  monkeypatch.setattr(auto_update, "_set_auto_update_alert", lambda *args: None)
  monkeypatch.setattr(auto_update, "write_git_pull_time", lambda: None)
  monkeypatch.setattr(auto_update, "_notify_cwp", notify)
  monkeypatch.setattr(auto_update, "_last_pull_at", float("-inf"))
  assert asyncio.run(auto_update._attempt_update(types.SimpleNamespace(ready=lambda: True))) == (True, True, expected)
  assert events == ["pulling", "updated"]
  assert git(device, "rev-parse", "HEAD") == expected
  assert not (device / "other-model.txt").exists()
  assert ["git", "--no-replace-objects", "merge", "--ff-only", "--no-autostash", "--", expected] in commands


def test_recovery_pull_uses_same_selected_branch_repair(tmp_path, monkeypatch):
  from openpilot.selfdrive.carrot.server.services import git_config
  _, _, device = checkout(tmp_path)
  expected = add_other_model(device)
  git(device, "config", "--add", "branch.carrot-wip.merge", "refs/heads/carrot-other")
  monkeypatch.chdir(device)
  assert git_config.main() == 0
  assert git(device, "rev-parse", "HEAD") == expected
  assert not (device / "other-model.txt").exists()


def test_duplicate_tracking_preserves_valid_renamed_branch_and_remote(tmp_path):
  _, _, device = checkout(tmp_path)
  git(device, "branch", "-m", "my-local-branch")
  git(device, "remote", "rename", "origin", "my-fork")
  git(device, "config", "--add", "branch.my-local-branch.merge", "refs/heads/carrot-wip")
  rc, output, target = prepare_git_pull(str(device))
  assert rc == 0, output
  assert target == git(device, "rev-parse", "refs/remotes/my-fork/carrot-wip")
  assert git(device, "config", "--get-all", "branch.my-local-branch.merge") == "refs/heads/carrot-wip"
  assert git(device, "branch", "--show-current") == "my-local-branch"


def test_duplicate_tracking_is_not_repaired_before_successful_fetch(tmp_path, monkeypatch):
  _, _, device = checkout(tmp_path)
  add_other_model(device)
  git(device, "config", "--add", "branch.carrot-wip.merge", "refs/heads/carrot-other")
  before = (device / ".git/config").read_bytes()
  original = subprocess.run

  def fail_fetch(args, **kwargs):
    if args[:2] == ["git", "fetch"]:
      return subprocess.CompletedProcess(args, 1, "", "offline")
    return original(args, **kwargs)

  monkeypatch.setattr(subprocess, "run", fail_fetch)
  rc, output, target = prepare_git_pull(str(device))
  assert rc != 0 and not target, output
  assert (device / ".git/config").read_bytes() == before


@pytest.mark.parametrize("api", ["job", "sync"])
def test_pull_refuses_divergence_without_merging_other_history(web_dispatcher, api):
  dispatcher, device, _ = web_dispatcher
  git(device, "config", "user.name", "Local change")
  git(device, "config", "user.email", "test@example.invalid")
  (device / "local.txt").write_text("local commit\n")
  git(device, "add", "local.txt")
  git(device, "commit", "-qm", "local commit")
  before = git(device, "rev-parse", "HEAD")
  result = dispatch(dispatcher, api, "git_pull")
  assert not result["ok"], result
  assert git(device, "rev-parse", "HEAD") == before


def test_shallow_pull_deepens_only_tracked_fork_and_device_helper_fast_forwards(tmp_path):
  seed, remote, device = checkout(tmp_path)
  git(device, "remote", "rename", "origin", "tuna")
  git(device, "branch", "-m", "my-local-branch")
  git(device, "config", "remote.tuna.fetch", "+refs/heads/*:refs/remotes/tuna/*")
  before = git(device, "rev-parse", "HEAD")
  git(seed, "branch", "unrelated", before)
  git(seed, "switch", "unrelated")
  git(seed, "commit", "--allow-empty", "-qm", "unrelated")
  unrelated = git(seed, "rev-parse", "HEAD")
  git(seed, "push", str(remote), "unrelated")
  git(seed, "switch", "-c", "merged-side", before)
  git(seed, "commit", "--allow-empty", "-qm", "old side history")
  old_side = git(seed, "rev-parse", "HEAD")
  for n in range(25):
    git(seed, "commit", "--allow-empty", "-qm", f"side commit {n}")
  git(seed, "switch", "carrot-wip")
  for n in range(5):
    git(seed, "commit", "--allow-empty", "-qm", f"remote {n}")
  git(seed, "merge", "--no-ff", "--no-edit", "merged-side")
  git(seed, "push", str(remote), "carrot-wip")
  config = (device / ".git/config").read_bytes()
  (device / "local.txt").write_text("keep me\n")

  rc, output, target = prepare_git_pull(str(device))

  assert rc == 0, output
  assert target == git(remote, "rev-parse", "carrot-wip")
  assert git(device, "--no-replace-objects", "merge-base", "--is-ancestor", before, target) == ""
  assert git(device, "rev-parse", "HEAD") == before
  assert git(device, "cat-file", "-e", unrelated, check=False).returncode != 0
  assert git(device, "cat-file", "-e", old_side, check=False).returncode != 0
  assert (device / ".git/config").read_bytes() == config
  helper = Path(__file__).resolve().parents[5] / "rust/tools/device_stage_update.sh"
  result = subprocess.run(["bash", "-s", "--", "--stage-update", "--root", str(device), "--target", target, "--ff-only"],
                          input=helper.read_text(), capture_output=True, text=True)
  assert result.returncode == 0, result.stdout + result.stderr
  assert git(device, "rev-parse", "HEAD") == target
  assert git(device, "rev-parse", "--abbrev-ref", "@{upstream}") == "tuna/carrot-wip"
  assert (device / "local.txt").read_text() == "keep me\n"


def test_shallow_pull_rejects_rewritten_tip_even_if_remote_has_old_head(tmp_path):
  seed, remote, device = checkout(tmp_path)
  before = git(device, "rev-parse", "HEAD")
  original_tracking = git(device, "rev-parse", "@{upstream}")
  git(seed, "push", str(remote), "carrot-wip:refs/heads/retains-old-head")
  tree = git(remote, "rev-parse", "HEAD^{tree}")
  replacement = git(remote, "-c", "user.name=Git repair test", "-c", "user.email=test@example.invalid",
                    "commit-tree", tree, "-m", "rewritten branch")
  git(remote, "update-ref", "refs/heads/carrot-wip", replacement)
  git(device, "branch", "local-work")
  (device / "version.txt").write_text("keep local edit\n")

  rc, output, target = prepare_git_pull(str(device))

  assert rc != 0 and not target, output
  assert "Cannot fast-forward" in output
  assert git(device, "rev-parse", "HEAD") == before
  assert git(device, "rev-parse", "local-work") == before
  assert git(device, "rev-parse", "@{upstream}") == original_tracking
  assert (device / "version.txt").read_text() == "keep local edit\n"


def test_shallow_pull_stops_at_the_history_limit_across_retries(tmp_path):
  seed, remote, device = checkout(tmp_path)
  head = git(device, "rev-parse", "HEAD")
  for n in range(70):
    git(seed, "commit", "--allow-empty", "-qm", f"commit {n}")
  git(seed, "push", str(remote), "carrot-wip")
  tip = git(remote, "rev-parse", "carrot-wip")

  for _ in range(2):
    rc, output, target = prepare_git_pull(str(device))
    assert rc != 0 and not target, output
    assert "shallow history limit" in output
    assert git(device, "rev-list", "--first-parent", "--count", tip) == "65"
    assert git(device, "rev-parse", "HEAD") == head


def test_shallow_status_reads_tracking_tip_without_downloading_it(tmp_path, monkeypatch):
  from openpilot.selfdrive.carrot.server.services import git_status

  _, remote, device = checkout(tmp_path)
  git(device, "remote", "rename", "origin", "tuna")
  monkeypatch.setattr(git_status, "REPO_DIR", str(device))
  tip = git(remote, "rev-parse", "carrot-wip")
  before = git(device, "rev-parse", "HEAD")

  status = asyncio.run(git_status._read_status())

  assert status["state"] == "ok"
  assert status["upstream"] == "tuna/carrot-wip"
  assert status["head"] == before and status["target_head"] == tip
  assert status["behind"] == 1
  assert git(device, "rev-parse", "@{upstream}") == before
  assert git(device, "cat-file", "-e", tip, check=False).returncode != 0


@pytest.mark.parametrize("api", ["job", "sync", "auto", "recovery", "device"])
def test_pull_preserves_conflicting_index_and_worktree(web_dispatcher, api, monkeypatch):
  from openpilot.selfdrive.carrot.server.services import auto_update, git_config

  dispatcher, device, commands = web_dispatcher
  before = git(device, "rev-parse", "HEAD")
  git(device, "config", "merge.autoStash", "true")
  (device / "version.txt").write_text("staged edit\n")
  git(device, "add", "version.txt")
  (device / "version.txt").write_text("unstaged edit\n")
  (device / "private.txt").write_text("local file\n")

  if api in ("job", "sync"):
    assert not dispatch(dispatcher, api, "git_pull")["ok"]
  elif api == "recovery":
    monkeypatch.chdir(device)
    assert git_config.main() != 0
  else:
    rc, output, target = prepare_git_pull(str(device))
    assert rc == 0, output
    if api == "auto":
      monkeypatch.setattr(auto_update, "REPO_DIR", str(device))
      monkeypatch.setattr(auto_update, "read_auto_update_state", dict)
      monkeypatch.setattr(auto_update, "write_auto_update_event", lambda status, **fields: {"status": status})
      errors = []
      monkeypatch.setattr(auto_update, "_record_error", lambda code, *args, **kwargs: errors.append(code))
      assert asyncio.run(auto_update._run_git_pull(target)) == (False, False, "")
      assert errors == ["pull_failed"]
    else:
      helper = Path(__file__).resolve().parents[5] / "rust/tools/device_stage_update.sh"
      result = subprocess.run(["bash", str(helper), "--root", str(device), "--target", target, "--ff-only"], capture_output=True)
      assert result.returncode != 0

  assert not any(cmd[:2] == ["git", "reset"] for cmd in commands)
  assert git(device, "rev-parse", "HEAD") == before
  assert git(device, "show", ":version.txt") == "staged edit"
  assert (device / "version.txt").read_text() == "unstaged edit\n"
  assert (device / "private.txt").read_text() == "local file\n"
  assert git(device, "stash", "list") == ""


def test_device_checkout_honors_explicit_local_ref(tmp_path):
  _, remote, device = checkout(tmp_path)
  before = git(device, "rev-parse", "HEAD")
  git(device, "branch", "local-work")
  git(device, "fetch", remote.as_uri(), "refs/heads/carrot-wip:refs/remotes/origin/local-work")
  helper = Path(__file__).resolve().parents[5] / "rust/tools/device_stage_update.sh"
  subprocess.run(["bash", str(helper), "--root", str(device), "--target", "refs/heads/local-work", "--branch", "local-work"], check=True)
  assert git(device, "branch", "--show-current") == "local-work"
  assert git(device, "rev-parse", "HEAD") == before
