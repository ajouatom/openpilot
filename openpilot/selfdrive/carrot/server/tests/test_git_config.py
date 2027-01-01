import asyncio
import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import types

import pytest

from openpilot.selfdrive.carrot.server.services.git_config import (
  fetch_all_commands, fetch_branch_commands, prepare_git_pull, pull_args, repair_git_config, shallow_remote_refs,
)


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
  git(remote, "config", "uploadpack.allowFilter", "true")  # as GitHub
  git(tmp_path, "clone", "--depth=1", "--branch", branch, remote.as_uri(), str(device))
  (seed / "version.txt").write_text("new\n")
  git(seed, "commit", "-qam", "update")
  git(seed, "push", str(remote), branch)
  return seed, remote, device


def update(device):
  """What every updater does: fetch and pin the target, then apply it."""
  rc, output, target = prepare_git_pull(str(device))
  assert rc == 0, output
  git(device, *pull_args(str(device), target))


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
  update(device)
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


@pytest.mark.parametrize('api', ['job', 'sync'])
@pytest.mark.parametrize('action', ['reboot', 'reset_calib', 'rebuild_all'])
def test_web_reboots_use_chime_helper(web_dispatcher, monkeypatch, api, action):
  dispatcher, _, _ = web_dispatcher
  calls = []
  real_popen = subprocess.Popen

  def popen(argv, **kwargs):
    if argv[0] == 'bash':
      calls.append(('command', argv))
      return None
    return real_popen(argv, **kwargs)

  monkeypatch.setattr(dispatcher, 'spawn_reboot', lambda **kw: calls.append(('reboot', kw)))
  monkeypatch.setattr(dispatcher, 'request_full_rebuild', lambda: calls.append(('request', None)))
  monkeypatch.setattr(dispatcher.subprocess, 'Popen', popen)
  monkeypatch.setattr(dispatcher.os, 'remove', lambda path: None)

  async def no_sleep(delay):
    pass

  monkeypatch.setattr(dispatcher.asyncio, 'sleep', no_sleep)
  result = dispatch(dispatcher, api, action)
  assert result['ok']
  delay = {'delay': 1.0} if action in ('reset_calib', 'rebuild_all') and api == 'sync' else {}
  # Rebuild All never runs SCons from the web server; it leaves a request for
  # the launcher and reboots.
  assert calls == ([('request', None)] if action == 'rebuild_all' else []) + [('reboot', delay)]


@pytest.mark.parametrize('api', ['job', 'sync'])
def test_rebuild_all_does_not_reboot_without_request(web_dispatcher, monkeypatch, api):
  dispatcher, _, _ = web_dispatcher
  calls = []

  def fail():
    raise OSError('read-only file system')

  monkeypatch.setattr(dispatcher, 'spawn_reboot', lambda **kw: calls.append(('reboot', kw)))
  monkeypatch.setattr(dispatcher, 'request_full_rebuild', fail)
  result = dispatch(dispatcher, api, 'rebuild_all')
  assert not result['ok'] and 'read-only file system' in result['error']
  assert calls == []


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
  fetch = ["git", "fetch", "--prune", "--no-recurse-submodules", "--no-tags", "--depth=1", "origin",
           "+refs/heads/carrot-wip:refs/remotes/origin/carrot-wip"]
  assert commands.index(fetch) < commands.index(["git", "reset", f"--{mode}", "HEAD"])
  assert (device / "version.txt").read_text() == ("old\n" if mode == "hard" else "user change\n")


@pytest.mark.parametrize("api", ["job", "sync"])
@pytest.mark.parametrize("clone", ["shallow", "full"])
def test_web_pull_repairs_config_and_updates_current_branch(web_dispatcher, monkeypatch, api, clone):
  dispatcher, device, _ = web_dispatcher
  if clone == "full":
    git(device, "fetch", "-q", "--unshallow")
  pull_times = []
  monkeypatch.setattr(dispatcher, "write_git_pull_time", lambda: pull_times.append(1))
  git(device, "config", "--replace-all", "remote.origin.fetch",
      "+refs/heads/release-tizi-staging:refs/remotes/origin/release-tizi-staging")
  result = dispatch(dispatcher, api, "git_pull")
  assert result["ok"], result
  assert (device / "version.txt").read_text() == "new\n"
  assert git(device, "branch", "--show-current") == "carrot-wip"
  assert result["update_summary"]["commit_count"] == 1
  # didGitPullUpdate in the web's tools/runtime.js reads this before it asks for a reboot.
  assert result["out"].count("1 file changed") == 1
  result = dispatch(dispatcher, api, "git_pull")  # nothing new
  assert result["ok"] and "changed" not in result["out"], result
  assert pull_times == [1]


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
  objects = git(device, "count-objects", "-v")
  result = dispatch(dispatcher, api, action, name="origin", url=url)
  assert result["ok"], result
  assert git(device, "count-objects", "-v") == objects  # not every branch: the list asks the server
  git(device, "fetch", "origin")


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
  assert any(argv[1] in ("merge", "switch") and argv[-1] == expected for argv in commands)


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
  assert any(argv[1] in ("merge", "switch") and argv[-1] == expected for argv in commands)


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
@pytest.mark.parametrize("server_has_it", [False, True])
def test_pull_refuses_divergence_without_merging_other_history(web_dispatcher, api, server_has_it):
  dispatcher, device, _ = web_dispatcher
  git(device, "config", "user.name", "Local change")
  git(device, "config", "user.email", "test@example.invalid")
  (device / "local.txt").write_text("local commit\n")
  git(device, "add", "local.txt")
  git(device, "commit", "-qm", "local commit")
  if server_has_it:  # GitHub keeps the commits of a deleted branch
    git(device, "push", "-q", "origin", "HEAD:refs/heads/backup")
    git(device, "push", "-q", "origin", "--delete", "backup")
  (device / "version.txt").write_text("keep")
  git(device, "add", "version.txt")
  (device / "version.txt").write_text("also keep")
  index = git(device, "write-tree")
  before = git(device, "rev-parse", "HEAD")
  result = dispatch(dispatcher, api, "git_pull")
  assert not result["ok"], result
  assert git(device, "rev-parse", "HEAD") == before
  assert git(device, "write-tree") == index
  assert (device / "version.txt").read_text() == "also keep"


FETCH_ALL = ["git", "fetch", "--all", "--prune"]


def shallow_layout(device):
  """Depth-1 device on carrot-wip; upstream then merges a feature and a long line, and adds branches on/ahead of the new tip."""
  seed, remote = device.parent / "seed", device.parent / "origin.git"

  def commit(name):
    (seed / f"{name}.txt").write_text(f"{name}\n")
    git(seed, "add", f"{name}.txt")
    git(seed, "commit", "-qm", name)

  git(seed, "checkout", "-q", "-b", "long-line", "HEAD~1")
  for i in range(30):
    commit(f"long{i}")
  git(seed, "checkout", "-q", "-b", "feature", "carrot-wip")
  commit("feature")
  git(seed, "checkout", "-q", "carrot-wip")
  git(seed, "merge", "-q", "--no-ff", "-m", "merge feature", "feature")
  # As dev merges carrot-wip: fetched without depth, the new tip brings all of long-line.
  git(seed, "merge", "-q", "--no-ff", "-m", "merge long-line", "long-line")
  git(seed, "branch", "same-as-tip")
  git(seed, "branch", "mid", "HEAD~1")
  git(seed, "checkout", "-q", "-b", "ahead")
  commit("ahead")
  git(seed, "checkout", "-q", "carrot-wip")
  git(seed, "tag", "prebuilt")
  git(seed, "push", "-q", str(remote), "--all")
  git(seed, "push", "-q", str(remote), "--tags")
  fork = device.parent / "fork.git"
  git(device.parent, "clone", "-q", "--bare", str(remote), str(fork))
  git(device, "remote", "add", "fork", fork.as_uri())
  return seed, {"origin": remote, "fork": fork}, device


def run_steps(device, steps):
  for argv in steps:
    proc = subprocess.run(argv, cwd=device, capture_output=True, text=True, timeout=60)
    assert proc.returncode == 0, (argv, proc.stdout + proc.stderr)


def has_ref(device, ref):
  return git(device, "rev-parse", "--verify", "--quiet", ref, check=False).returncode == 0


def missing_objects(device, seed, *branches):
  shas = "".join(git(seed, "rev-parse", branch) + "\n" for branch in branches)
  proc = subprocess.run(["git", "cat-file", "--batch-check"], cwd=device, input=shas, capture_output=True, text=True)
  return all(line.endswith(" missing") for line in proc.stdout.splitlines())


def push_commit(seed, remote, name):
  (seed / f"{name}.txt").write_text(f"{name}\n")
  git(seed, "add", f"{name}.txt")
  git(seed, "commit", "-qm", name)
  git(seed, "push", "-q", str(remote), "carrot-wip")


FOREIGN = ("long-line", "feature", "same-as-tip", "mid", "ahead")


def test_fetch_all_commands_keep_full_clone_command(tmp_path):
  _, remote, _ = checkout(tmp_path)
  full = tmp_path / "full"
  git(tmp_path, "clone", "-q", remote.as_uri(), str(full))
  for command in (FETCH_ALL, ["git", "fetch", "origin", "--prune", "--force"]):
    assert list(fetch_all_commands(str(full), command)) == [command]
  assert list(fetch_branch_commands(str(full), "origin", "never-fetched")) == []
  assert shallow_remote_refs(str(full)) is None


@pytest.mark.parametrize("upstream", ["origin", "fork", "detached"])
def test_fetch_all_commands_shallow_clone_downloads_nothing_and_update_one_version(tmp_path, upstream):
  # 12-08 device: even depth-1 tips of the old foreign branches were 210 MB and timed out; none may be downloaded.
  _, _, device = checkout(tmp_path)
  seed, remotes, _ = shallow_layout(device)
  git(device, "remote", "set-branches", "origin", "*")  # as after the first update or branch change
  head = git(device, "rev-parse", "HEAD")
  for name in remotes:
    git(device, "update-ref", f"refs/remotes/{name}/gone", head)
  if upstream == "detached":
    git(device, "checkout", "-q", "--detach")
  else:
    git(device, "config", "branch.carrot-wip.remote", upstream)
  objects = git(device, "count-objects", "-v")

  run_steps(device, fetch_all_commands(str(device), FETCH_ALL))

  for name in remotes:
    assert not has_ref(device, f"refs/remotes/{name}/gone")
    assert not any(has_ref(device, f"refs/remotes/{name}/{foreign}") for foreign in FOREIGN)
  assert git(device, "count-objects", "-v") == objects
  assert git(device, "rev-parse", "HEAD") == head
  if upstream == "detached":
    return
  for name in ("next", "after-next"):
    update(device)
    assert git(device, "rev-parse", "HEAD") == git(seed, "rev-parse", "carrot-wip")
    assert missing_objects(device, seed, "long-line", "feature", "ahead")
    assert git(device, "tag") == ""  # each tag would bring its own files
    push_commit(seed, remotes[upstream], name)


@pytest.mark.parametrize("api", ["job", "sync"])
def test_web_branch_list_on_shallow_clone_lists_ls_remote_without_download(web_dispatcher, api):
  dispatcher, device, commands = web_dispatcher
  seed, remotes, _ = shallow_layout(device)
  result = dispatch(dispatcher, api, "git_branch_list")
  assert result["ok"], result
  assert FETCH_ALL not in commands
  advertised = {f"{name}/{line.split(chr(9))[1].removeprefix('refs/heads/')}"
                for name in remotes for line in git(device, "ls-remote", "--heads", name).splitlines()}
  assert len(advertised) == 12
  assert set(result["branches"]) == advertised | {"carrot-wip"}
  assert not has_ref(device, "refs/remotes/origin/long-line") and not has_ref(device, "refs/remotes/fork/ahead")
  result = dispatch(dispatcher, api, "git_pull")
  assert result["ok"], result
  assert git(device, "rev-parse", "HEAD") == git(seed, "rev-parse", "carrot-wip")
  assert missing_objects(device, seed, "long-line", "ahead")


@pytest.mark.parametrize("api", ["job", "sync"])
@pytest.mark.parametrize("branch", ["ahead", "same-as-tip"])
def test_web_checkout_never_fetched_branch_on_shallow_clone(web_dispatcher, api, branch):
  dispatcher, device, commands = web_dispatcher
  seed, remotes, _ = shallow_layout(device)
  result = dispatch(dispatcher, api, "git_checkout", branch=f"origin/{branch}", kind="remote", remote="origin", name=branch)
  assert result["ok"], result
  # A slow line gets its time (265 MB for a branch that is new here); a dead one ends after 2 min.
  assert [cmd[1:5] for cmd in commands if "fetch" in cmd] in ([], [["-c", "http.lowSpeedLimit=1000", "-c", "http.lowSpeedTime=120"]]), commands
  assert git(device, "branch", "--show-current") == branch
  assert git(device, "rev-parse", "HEAD") == git(seed, "rev-parse", branch)
  assert git(device, "rev-parse", "--abbrev-ref", "@{upstream}") == f"origin/{branch}"
  assert git(device, "rev-list", "--count", "HEAD") == "1"
  assert missing_objects(device, seed, "long-line")

  push_commit(seed, remotes["origin"], "while-away")
  result = dispatch(dispatcher, api, "git_checkout", branch="carrot-wip", kind="local", name="carrot-wip")
  assert result["ok"], result
  result = dispatch(dispatcher, api, "git_pull")
  assert result["ok"], result
  assert git(device, "rev-parse", "HEAD") == git(seed, "rev-parse", "carrot-wip")


@pytest.mark.parametrize("api", ["job", "sync"])
def test_web_repo_fetch_on_shallow_clone_downloads_nothing_and_pull_restores_upstream(web_dispatcher, api):
  dispatcher, device, _ = web_dispatcher
  seed, remotes, _ = shallow_layout(device)
  git(device, "config", f"url.{remotes['origin'].as_uri()}.insteadOf", "https://github.com/ajouatom/openpilot.git")
  git(device, "update-ref", "-d", "refs/remotes/origin/carrot-wip")
  git(device, "update-ref", "refs/remotes/origin/gone", "HEAD")
  objects = git(device, "count-objects", "-v")
  result = dispatch(dispatcher, api, "git_reset_repo_fetch")
  assert result["ok"], result
  assert not has_ref(device, "refs/remotes/origin/gone") and not has_ref(device, "refs/remotes/origin/long-line")
  assert git(device, "count-objects", "-v") == objects
  result = dispatch(dispatcher, api, "git_pull")
  assert result["ok"], result
  assert git(device, "rev-parse", "HEAD") == git(seed, "rev-parse", "carrot-wip")
  assert git(device, "rev-parse", "refs/remotes/origin/carrot-wip") == git(seed, "rev-parse", "carrot-wip")
  assert missing_objects(device, seed, "long-line", "ahead")


def test_fetch_all_commands_switch_away_and_back_keeps_pull_working(tmp_path):
  # Review 12-08: on X, a fetch-all took origin/carrot-wip at depth 1 and the left-behind carrot-wip could no longer ff.
  seed, remote, device = checkout(tmp_path)
  git(device, "config", "--replace-all", "remote.origin.fetch", "+refs/heads/*:refs/remotes/origin/*")
  git(seed, "checkout", "-q", "-b", "X")
  (seed / "x.txt").write_text("x\n")
  git(seed, "add", "x.txt")
  git(seed, "commit", "-qm", "x")
  git(seed, "push", "-q", str(remote), "X")
  git(seed, "checkout", "-q", "carrot-wip")

  run_steps(device, fetch_all_commands(str(device), FETCH_ALL))
  assert not has_ref(device, "refs/remotes/origin/X")
  update(device)
  run_steps(device, fetch_branch_commands(str(device), "origin", "X"))
  git(device, "switch", "-q", "-c", "X", "--track", "origin/X")
  (seed / "version.txt").write_text("newer\n")
  git(seed, "commit", "-qam", "upstream moves while the device is on X")
  git(seed, "push", "-q", str(remote), "carrot-wip")
  run_steps(device, fetch_all_commands(str(device), FETCH_ALL))
  git(device, "switch", "-q", "carrot-wip")
  update(device)
  assert git(device, "rev-parse", "HEAD") == git(seed, "rev-parse", "carrot-wip")


@pytest.mark.parametrize("api", ["job", "sync"])
def test_web_repo_reset_on_shallow_clone_lists_server_branches_and_uses_current_tips(web_dispatcher, api):
  # Review 12-08: the reset list came from `git branch -r` (only fetched refs) and a stale foreign ref reset to an old commit.
  dispatcher, device, _ = web_dispatcher
  seed, remotes, _ = shallow_layout(device)
  git(device, "config", f"url.{remotes['origin'].as_uri()}.insteadOf", "https://github.com/ajouatom/openpilot.git")
  result = dispatch(dispatcher, api, "git_reset_repo_fetch")
  assert result["ok"], result
  server = {line.split("\t")[1].removeprefix("refs/heads/") for line in git(device, "ls-remote", "--heads", "origin").splitlines()}
  assert set(result["branches"]) == server
  git(device, "update-ref", "refs/remotes/origin/mid", git(device, "rev-parse", "HEAD"))  # left over, older than the server's mid
  for branch in ("ahead", "mid"):
    result = dispatch(dispatcher, api, "git_reset_repo_checkout", branch=branch)
    assert result["ok"], result
    assert git(device, "rev-parse", "HEAD") == git(seed, "rev-parse", branch)


@pytest.mark.parametrize("api", ["job", "sync"])
def test_pull_same_commit_preserves_existing_cleanup_policy(web_dispatcher, api):
  dispatcher, device, commands = web_dispatcher
  assert dispatch(dispatcher, api, "git_pull")["ok"]
  commands.clear()
  (device / "version.txt").write_text("keep")
  assert dispatch(dispatcher, api, "git_pull")["ok"]
  assert (device / "version.txt").read_text() == ("new\n" if api == "job" else "keep")
  assert (["git", "reset", "--hard"] in commands) == (api == "job")


@pytest.mark.parametrize("api", ["job", "sync"])
@pytest.mark.parametrize("offline", [False, True])
def test_sync_cleans_other_branches_only_after_fetch(web_dispatcher, api, offline):
  dispatcher, device, commands = web_dispatcher
  git(device, "branch", "previous")
  if offline:
    git(device, "remote", "set-url", "origin", str(device / "missing.git"))
  refs = git(device, "show-ref", "--heads")
  result = dispatch(dispatcher, api, "git_sync")
  assert result["ok"] == (not offline), result
  if offline:
    assert git(device, "show-ref", "--heads") == refs
  else:
    assert git(device, "branch", "--format=%(refname:short)") == "carrot-wip"
    assert commands.index(["git", "remote", "prune", "origin"]) < commands.index(["git", "branch", "-D", "--", "previous"])
  assert (device / "version.txt").read_text() == "old\n"


@pytest.mark.parametrize("api", ["job", "sync"])
def test_explicit_local_restore_only_accepts_head(web_dispatcher, api):
  dispatcher, device, commands = web_dispatcher
  git(device, "remote", "set-url", "origin", str(device / "missing.git"))
  (device / "version.txt").write_text("changes")
  assert not dispatch(dispatcher, api, "git_reset", mode="local", target="HEAD~1")["ok"]
  assert (device / "version.txt").read_text() == "changes"
  head = git(device, "rev-parse", "HEAD")
  assert dispatch(dispatcher, api, "git_reset", mode="local", target="HEAD")["ok"]
  assert git(device, "rev-parse", "HEAD") == head
  assert (device / "version.txt").read_text() == "old\n"
  assert not any(cmd[:2] in (["git", "ls-remote"], ["git", "fetch"]) for cmd in commands)


@pytest.mark.parametrize("api", ["job", "sync"])
@pytest.mark.parametrize("offline", [False, True])
def test_reset_preview_only_reads_official_heads(web_dispatcher, api, offline):
  dispatcher, device, commands = web_dispatcher
  url = (device / "missing.git").as_uri() if offline else git(device, "remote", "get-url", "origin")
  git(device, "config", f"url.{url}.insteadOf", dispatcher.RESET_REMOTE)
  git(device, "remote", "add", "second", "unused")
  lock = device / ".git/config.lock"
  lock.write_bytes(b"keep")
  before = (device / ".git/config").read_bytes()
  result = dispatch(dispatcher, api, "git_reset_repo_preview")
  assert result["ok"] == (not offline), result
  if not offline:
    assert result["branches"] == ["carrot-wip"]
  assert commands == [["git", "ls-remote", "--heads", dispatcher.RESET_REMOTE]]
  assert lock.read_bytes() == b"keep"
  assert (device / ".git/config").read_bytes() == before


@pytest.mark.parametrize("api", ["job", "sync"])
def test_reset_full_clone_list_failure_is_not_success(web_dispatcher, api, monkeypatch):
  dispatcher, device, _ = web_dispatcher
  git(device, "fetch", "--unshallow")
  url = git(device, "remote", "get-url", "origin")
  git(device, "config", f"url.{url}.insteadOf", dispatcher.RESET_REMOTE)
  original = subprocess.run

  def fail_list(argv, **kwargs):
    if argv == ["git", "branch", "-r"]:
      return subprocess.CompletedProcess(argv, 1, "", "list failed")
    return original(argv, **kwargs)

  monkeypatch.setattr(subprocess, "run", fail_list)
  if api == "job":
    capture = dispatcher.jobs.capture_exec

    async def fail_capture(argv, **kwargs):
      if argv == ["git", "branch", "-r"]:
        return 1, "list failed"
      return await capture(argv, **kwargs)

    monkeypatch.setattr(dispatcher.jobs, "capture_exec", fail_capture)
  result = dispatch(dispatcher, api, "git_reset_repo_fetch")
  assert not result["ok"] and "list failed" in result["out"], result


@pytest.mark.parametrize("api", ["job", "sync"])
@pytest.mark.parametrize("force", [False, True])
def test_sync_then_switch_lands_on_remote_tip(tmp_path, web_dispatcher, api, force):
  dispatcher, device, _ = web_dispatcher
  seed, remote = tmp_path / "seed", tmp_path / "origin.git"
  git(device, "remote", "set-branches", "origin", "*")
  git(seed, "switch", "-qc", "other")
  (seed / "other.txt").write_text("one")
  git(seed, "add", "other.txt")
  git(seed, "commit", "-qm", "first")
  git(seed, "push", "-q", str(remote), "other")
  other = {"kind": "remote", "remote": "origin", "name": "other", "branch": "origin/other"}
  assert dispatch(dispatcher, api, "git_checkout", **other)["ok"]
  assert dispatch(dispatcher, api, "git_checkout", kind="local", name="carrot-wip", branch="carrot-wip")["ok"]
  (seed / "other.txt").write_text("two")
  git(seed, "commit", "-qam", "second", *(["--amend"] if force else []))
  git(seed, "push", "-q", str(remote), "+other" if force else "other")
  assert dispatch(dispatcher, api, "git_sync")["ok"]
  assert dispatch(dispatcher, api, "git_checkout", **other)["ok"]
  assert git(device, "rev-parse", "HEAD") == git(seed, "rev-parse", "other")


@pytest.mark.parametrize("api", ["job", "sync"])
def test_pull_with_local_commit_ahead_is_up_to_date(web_dispatcher, api):
  dispatcher, device, _ = web_dispatcher
  assert dispatch(dispatcher, api, "git_pull")["ok"]
  git(device, "config", "user.name", "Test")
  git(device, "config", "user.email", "test@example.invalid")
  git(device, "commit", "--allow-empty", "-qm", "local")
  before = git(device, "rev-parse", "HEAD")
  assert dispatch(dispatcher, api, "git_pull")["ok"]
  assert git(device, "rev-parse", "HEAD") == before


def test_pull_job_clears_conflict_at_same_commit(web_dispatcher):
  dispatcher, device, _ = web_dispatcher
  git(device, "fetch", "-q", "--unshallow")  # a merge needs the common history
  git(device, "config", "user.name", "Test")
  git(device, "config", "user.email", "test@example.invalid")
  git(device, "switch", "-qc", "other")
  (device / "version.txt").write_text("other")
  git(device, "commit", "-qam", "conflicting edit")
  git(device, "switch", "-q", "carrot-wip")
  assert dispatch(dispatcher, "job", "git_pull")["ok"]
  assert git(device, "merge", "other", check=False).returncode == 1
  assert git(device, "status", "--porcelain") == "UU version.txt"
  assert dispatch(dispatcher, "job", "git_pull")["ok"]
  assert not git(device, "status", "--porcelain")
  assert (device / "version.txt").read_text() == "new\n"


@pytest.mark.parametrize("api", ["job", "sync"])
@pytest.mark.parametrize("state", ["no_remote", "detached", "second_remote_failed"])
def test_sync_requires_remote_and_current_branch(web_dispatcher, api, state):
  dispatcher, device, _ = web_dispatcher
  git(device, "branch", "previous")
  if state == "no_remote":
    git(device, "remote", "remove", "origin")
  elif state == "detached":
    git(device, "switch", "--detach")
  else:
    git(device, "remote", "add", "second", str(device / "missing.git"))
  refs = git(device, "show-ref", "--heads")
  assert not dispatch(dispatcher, api, "git_sync")["ok"]
  assert git(device, "show-ref", "--heads") == refs


def test_pull_job_stops_on_ancestry_query_error(web_dispatcher, monkeypatch):
  dispatcher, device, commands = web_dispatcher
  git(device, "fetch", "-q", "--unshallow")  # on a shallow clone the server's history answers instead
  capture = dispatcher.jobs.capture_exec
  calls = []

  async def fail_query(argv, **kwargs):
    if argv[:2] == ["git", "merge-base"]:
      calls.append(argv)
      return 128, "history unavailable"
    return await capture(argv, **kwargs)

  monkeypatch.setattr(dispatcher.jobs, "capture_exec", fail_query)
  (device / "version.txt").write_text("keep")
  result = dispatch(dispatcher, "job", "git_pull")
  assert not result["ok"] and "history unavailable" in result["out"]
  assert len(calls) == 1 and ["git", "reset", "--hard"] not in commands
  assert (device / "version.txt").read_text() == "keep"


def read_status(device, monkeypatch):
  from openpilot.selfdrive.carrot.server.services import git_status
  monkeypatch.setattr(git_status, "REPO_DIR", str(device))
  return asyncio.run(git_status._read_status())


def test_status_check_on_shallow_clone_asks_without_a_download(tmp_path, monkeypatch):
  # 12-25: a new version that had merged carrot-wip was 603 MB here; cut at 25 s, every 60 s check started it over.
  _, _, device = checkout(tmp_path)
  seed, remotes, _ = shallow_layout(device)
  objects = git(device, "count-objects", "-v")
  status = read_status(device, monkeypatch)
  assert (status["state"], status["behind"], status["target_head"]) == ("ok", 1, git(seed, "rev-parse", "carrot-wip"))
  assert git(device, "count-objects", "-v") == objects
  update(device)
  status = read_status(device, monkeypatch)
  assert (status["state"], status["behind"], status["ahead"]) == ("ok", 0, 0)
  git(remotes["origin"], "update-ref", "-d", "refs/heads/carrot-wip")
  status = read_status(device, monkeypatch)
  assert status["state"] == "fetch_error" and "couldn't find remote ref" in status["error"]


@pytest.mark.parametrize("check, state", [("answered", "ok"), ("no connection", "fetch_error"), ("branch not on the server", "error"), ("detached", "error")])
def test_status_check_marks_the_checkout_even_when_it_fails(tmp_path, monkeypatch, check, state):
  _, _, device = checkout(tmp_path)
  if check == "no connection":
    git(device, "remote", "set-url", "origin", str(tmp_path / "gone.git"))
  elif check == "branch not on the server":
    git(device, "switch", "-q", "-c", "mine")
  elif check == "detached":
    git(device, "checkout", "-q", "--detach")
  started = device / ".overlay_init"
  started.touch()
  assert read_status(device, monkeypatch)["state"] == state
  # Without a newer file launch_chffrplus.sh installs the system updater's copy, over commits and edits made here too.
  assert subprocess.run(["find", str(device / ".git"), "-newer", str(started)], capture_output=True, text=True).stdout


def test_status_check_on_full_clone_still_fetches_and_counts(tmp_path, monkeypatch):
  seed, remote, _ = checkout(tmp_path)
  full = tmp_path / "full"
  git(tmp_path, "clone", "-q", remote.as_uri(), str(full))
  for name in ("one", "two", "three"):
    push_commit(seed, remote, name)
  status = read_status(full, monkeypatch)
  assert (status["state"], status["behind"], status["ahead"]) == ("ok", 3, 0)
  assert git(full, "rev-parse", "origin/carrot-wip") == status["target_head"] == git(seed, "rev-parse", "carrot-wip")


@pytest.mark.parametrize("edit", ["untouched by the update", "changed by the update"])
def test_pull_on_shallow_clone_keeps_uncommitted_changes_or_stops(web_dispatcher, edit):
  # The sync API never resets first.
  dispatcher, device, _ = web_dispatcher
  before = git(device, "rev-parse", "HEAD")
  mine = device / ("mine.txt" if edit == "untouched by the update" else "version.txt")
  mine.write_text("mine\n")
  git(device, "add", mine.name)
  result = dispatch(dispatcher, "sync", "git_pull")
  assert result["ok"] == (mine.name == "mine.txt"), result
  assert (git(device, "rev-parse", "HEAD") != before) == result["ok"]
  assert mine.read_text() == "mine\n"


def test_pull_on_shallow_clone_never_drops_a_commit_with_a_local_upstream(tmp_path):
  # This repository has its own commits, so asking it instead of a server would call every one of them safe.
  _, _, device = checkout(tmp_path)
  git(device, "switch", "-q", "-c", "mine", "--track", "carrot-wip")
  git(device, "-c", "user.name=t", "-c", "user.email=t@example.invalid", "commit", "-q", "--allow-empty", "-m", "mine")
  git(device, "fetch", "-q", "--depth=1", "origin", "+carrot-wip:carrot-wip")
  target = git(device, "rev-parse", "carrot-wip")
  assert pull_args(str(device), target) == ["merge", "--ff-only", target]


def test_pull_on_shallow_clone_follows_the_server_branch_only_forward(tmp_path, monkeypatch):
  seed, remote, device = checkout(tmp_path)
  # Dated ten days before the version here, as after a wrong PC clock: still an update.
  monkeypatch.setenv("GIT_COMMITTER_DATE", f"{int(git(device, 'log', '-1', '--format=%ct')) - 10 * 86400} +0000")
  push_commit(seed, remote, "next")
  update(device)
  assert git(device, "rev-parse", "HEAD") == git(seed, "rev-parse", "carrot-wip")
  assert git(device, "config", "--get-regexp", "partialclone", check=False).returncode == 1
  # The server's branch was moved back: not an update.
  git(seed, "push", "-q", "--force", str(remote), "carrot-wip~1:carrot-wip")
  rc, output, target = prepare_git_pull(str(device))
  assert rc == 0 and target == git(seed, "rev-parse", "carrot-wip~1"), output
  assert pull_args(str(device), target) == ["merge", "--ff-only", target]


@pytest.mark.parametrize("days_older, own_commit, lists", [(3, False, 1), (12, False, 2), (12, True, 2)])
def test_pull_on_shallow_clone_after_the_server_merged_an_older_line(tmp_path, monkeypatch, days_older, own_commit, lists):
  # Asked by date, Git cuts a merge off from all its parents when one is too old, and the version here is not listed.
  from openpilot.selfdrive.carrot.server.services import git_config
  seed, remote, device = checkout(tmp_path)
  files = git(seed, "rev-parse", "HEAD^{tree}")
  monkeypatch.setenv("GIT_COMMITTER_DATE", f"{int(git(device, 'log', '-1', '--format=%ct')) - days_older * 86400} +0000")
  line = git(seed, "commit-tree", "-m", "older line", files)
  monkeypatch.delenv("GIT_COMMITTER_DATE")
  merge = git(seed, "commit-tree", "-m", "merge it", "-p", "HEAD", "-p", line, files)
  git(seed, "push", "-q", str(remote), f"{merge}:refs/heads/carrot-wip")
  if own_commit:
    git(device, "-c", "user.name=t", "-c", "user.email=t@example.invalid", "commit", "-q", "--allow-empty", "-m", "mine")
  asked, real = [], git_config._git

  def counted(repo, *args):
    if args[0] == "fetch":
      asked.append(args)
    return real(repo, *args)

  monkeypatch.setattr(git_config, "_git", counted)
  rc, output, target = prepare_git_pull(str(device))
  assert rc == 0 and target == merge, output
  expected = ["merge", "--ff-only", merge] if own_commit else ["switch", "-C", "carrot-wip", merge]
  assert [pull_args(str(device), merge) for _ in range(2)] == [expected] * 2
  assert len(asked) == lists  # the second list is 1 MB, and a stopped automatic update keeps asking


@pytest.mark.parametrize("api", ["job", "sync"])
def test_web_log_on_shallow_clone_still_offers_the_version_before_an_update(web_dispatcher, api):
  dispatcher, device, _ = web_dispatcher
  old = git(device, "rev-parse", "HEAD")
  assert dispatch(dispatcher, api, "git_pull")["ok"]
  new = git(device, "rev-parse", "HEAD")
  listed = dispatch(dispatcher, api, "git_log")["commits"]
  assert {git(device, "rev-parse", commit["hash"]) for commit in listed} == {old, new}
  assert dispatch(dispatcher, api, "git_reset", target=old)["ok"]
  assert git(device, "rev-parse", "HEAD") == old


def test_commit_left_by_a_killed_fetch_is_not_taken_for_its_version(tmp_path):
  # A small pack is unpacked object by object, so a killed fetch can leave the commit without its files.
  _, _, device = checkout(tmp_path)
  seed, _, _ = shallow_layout(device)
  commit = subprocess.run(["git", "-C", str(seed), "cat-file", "commit", "carrot-wip"], capture_output=True, check=True).stdout
  subprocess.run(["git", "-C", str(device), "hash-object", "-t", "commit", "-w", "--stdin"], input=commit, capture_output=True, check=True)
  update(device)
  assert git(device, "rev-parse", "HEAD") == git(seed, "rev-parse", "carrot-wip")
  assert missing_objects(device, seed, "long-line")


def test_cluster_status_on_shallow_clone_asks_without_a_download(tmp_path, monkeypatch):
  monkeypatch.syspath_prepend(str(Path(__file__).parents[2] / "cluster"))
  from cluster_git_status import GitBranchStatusProvider
  _, _, device = checkout(tmp_path)
  shallow_layout(device)
  objects = git(device, "count-objects", "-v")
  provider = GitBranchStatusProvider(device)
  assert provider._read_status().state == "pull"
  assert git(device, "count-objects", "-v") == objects
  update(device)
  assert provider._read_status().state == "ok"


@pytest.mark.parametrize("clone", ["shallow", "full"])
def test_recovery_page_changes_branch_with_one_version_on_shallow_clone(tmp_path, monkeypatch, clone):
  from openpilot.selfdrive.carrot.recovery import server as recovery
  _, remote, device = checkout(tmp_path)
  if clone == "full":
    git(tmp_path, "clone", "-q", remote.as_uri(), str(tmp_path / "full"))
  seed, _, _ = shallow_layout(device)
  device = device if clone == "shallow" else tmp_path / "full"
  (device / "openpilot").mkdir()
  (device / "openpilot/common").symlink_to(Path(recovery.REPO_ROOT) / "common")
  monkeypatch.setattr(recovery, "REPO_ROOT", device / "openpilot")
  monkeypatch.setenv("CARROT_REPO_LOCK_PATH", str(tmp_path / "recovery.lock"))
  objects, old = git(device, "count-objects", "-v"), git(device, "rev-parse", "HEAD")
  git(device, "update-ref", "refs/remotes/origin/ahead/deleted", old)  # blocks origin/ahead until it is pruned

  def run(action, **payload):
    subprocess.run(recovery._git_action(action, payload)["command"], shell=True, cwd=device, check=True, capture_output=True)
    return git(device, "rev-parse", "HEAD")

  listed = {b["name"] for b in recovery._git_action("git_branches", {})["branches"] if b["kind"] == "remote"}
  assert listed - {"origin"} == {f"origin/{name}" for name in ("carrot-wip", *FOREIGN)}
  assert (git(device, "count-objects", "-v") == objects) == (clone == "shallow")
  assert run("git_checkout", branch="origin/ahead") == git(seed, "rev-parse", "ahead")
  assert run("git_checkout", branch="carrot-wip") == old
  assert run("git_checkout", branch="origin/carrot-wip") == run("git_sync") == git(seed, "rev-parse", "carrot-wip")
  assert any(old.startswith(commit["hash"]) for commit in recovery._git_log_output()["commits"])
  assert git(device, "for-each-ref", "--format=%(refname:short)", "refs/heads") == "carrot-wip"
  if clone == "shallow":
    assert missing_objects(device, seed, "long-line", "feature")


def test_system_updater_downloads_one_version_once_on_shallow_clone(tmp_path, monkeypatch):
  _, _, device = checkout(tmp_path)
  seed, _, _ = shallow_layout(device)
  monkeypatch.setenv("UPDATER_STAGING_ROOT", str(tmp_path / "staging"))
  monkeypatch.setattr(os, "sync", lambda: None)
  quiet = types.SimpleNamespace(**dict.fromkeys(("put", "put_bool", "info", "event", "exception"), lambda *args, **kwargs: None))
  stubs = {
    "psutil": {}, "openpilot.common.basedir": {"BASEDIR": str(device)}, "openpilot.common.params": {"Params": lambda: quiet},
    "openpilot.common.swaglog": {"cloudlog": quiet},
    "openpilot.selfdrive.selfdrived.alertmanager": {"set_offroad_alert": None},
    "openpilot.system.hardware": {"AGNOS": False, "HARDWARE": None}, "openpilot.system.version": {"get_build_metadata": None},
  }
  for name, attributes in stubs.items():
    module = types.ModuleType(name)
    vars(module).update(attributes)
    monkeypatch.setitem(sys.modules, name, module)
  spec = importlib.util.spec_from_file_location("updated_under_test", Path(__file__).parents[4] / "system/updated/updated.py")
  updated = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(updated)
  run, downloaded = updated.run, []

  def run_without_root(cmd, cwd=None):
    if cmd[:2] == ["sudo", "mount"]:  # a copy instead of the overlay
      shutil.copytree(device, updated.OVERLAY_MERGED, symlinks=True, dirs_exist_ok=True)
    if cmd[:2] in (["sudo", "mount"], ["sudo", "chmod"]):
      return ""
    objects = git(cwd, "count-objects", "-v") if "origin" in cmd else ""
    output = run(cmd[1:] if cmd[0] == "sudo" else cmd, cwd)
    if cmd[:2] == ["git", "fetch"] and "origin" in cmd:
      downloaded.append(git(cwd, "count-objects", "-v") != objects)
    return output

  monkeypatch.setattr(updated, "run", run_without_root)
  refs = git(device, "for-each-ref")
  for _ in range(2):  # the web check writes the checkout's .git every minute, so each round starts from a new overlay
    updated.init_overlay()
    updated.Updater.fetch_update(types.SimpleNamespace(params=quiet, target_branch="carrot-wip"))
    assert git(updated.FINALIZED, "rev-parse", "HEAD") == git(seed, "rev-parse", "carrot-wip")
  assert downloaded == [True, False]
  assert missing_objects(updated.FINALIZED, seed, "long-line")
  assert git(device, "for-each-ref") == refs  # with the new version in here a typed `git pull` would refuse to merge it
