"""Startup recovery must fetch only its selected model and preserve local work."""
import os
import subprocess

import pytest

from openpilot.common import repo_update, startup_recovery
from openpilot.selfdrive.carrot.server.services.git_config import prepare_git_pull


def git(repo, *args):
  proc = subprocess.run(["git", "-C", str(repo), *args], capture_output=True, text=True, encoding="utf-8", errors="replace")
  assert proc.returncode == 0, proc.stdout + proc.stderr
  return proc.stdout.strip()


@pytest.fixture(autouse=True)
def isolated_git(tmp_path, monkeypatch):
  for key in ("GIT_DIR", "GIT_WORK_TREE", "GIT_INDEX_FILE", "GIT_COMMON_DIR"):
    monkeypatch.delenv(key, raising=False)
  monkeypatch.setenv("GIT_ALLOW_PROTOCOL", "file")
  monkeypatch.setenv("GIT_CONFIG_GLOBAL", os.devnull)
  monkeypatch.setenv("GIT_CONFIG_NOSYSTEM", "1")
  monkeypatch.setenv("GIT_TERMINAL_PROMPT", "0")
  monkeypatch.setattr(repo_update, "LOCK_PATH", str(tmp_path / "repo.lock"))
  with repo_update.repo_lock():
    yield


def checkout(tmp_path, branch="carrot-wip"):
  remote, device = tmp_path / "remote", tmp_path / "device"
  remote.mkdir()
  git(remote, "init", "-b", branch)
  git(remote, "config", "user.name", "Git repair test")
  git(remote, "config", "user.email", "test@example.invalid")
  (remote / "version.txt").write_text("old\n")
  git(remote, "add", "version.txt")
  git(remote, "commit", "-qm", "initial")
  git(tmp_path, "clone", "--depth=1", "--branch", branch, remote.as_uri(), str(device))
  (remote / "version.txt").write_text("new\n")
  git(remote, "commit", "-qam", "update")
  return remote, device


def add_other_model(device):
  remote = device.parent / "remote"
  git(remote, "checkout", "-b", "carrot-other", "HEAD~1")
  (remote / "other-model.txt").write_text("other model only\n")
  git(remote, "add", "other-model.txt")
  git(remote, "commit", "-qm", "other model")
  git(device, "config", "--replace-all", "remote.origin.fetch", "+refs/heads/*:refs/remotes/origin/*")
  return git(remote, "rev-parse", "carrot-wip")


@pytest.mark.parametrize("branch", ["carrot-wip", "carrot-cinque-terre", "carrot-bmr_v6"])
def test_migrated_fetch_and_upstream_repaired_without_switching_model(tmp_path, branch):
  remote, device = checkout(tmp_path, branch)
  old_spec = "+refs/heads/release-tizi-staging:refs/remotes/origin/release-tizi-staging"
  git(device, "config", "--replace-all", "remote.origin.fetch", old_spec)
  git(device, "config", f"branch.{branch}.merge", "refs/heads/release-tizi-staging")
  before = git(device, "rev-parse", "HEAD")

  rc, output, target = prepare_git_pull(str(device))

  assert rc == 0 and target, output
  assert "Removed obsolete fetch ref" in output
  assert f"Upstream repaired: {branch} -> origin/{branch}" in output
  assert git(device, "branch", "--show-current") == branch
  assert git(device, "rev-parse", "HEAD") == before
  assert git(device, "remote", "get-url", "origin") == remote.as_uri()
  assert target == git(remote, "rev-parse", f"refs/heads/{branch}")
  git(device, "merge", "--ff-only", target)
  assert git(device, "rev-parse", "HEAD") == target


def test_removes_duplicate_stale_refs_but_preserves_custom_mappings_and_changes(tmp_path):
  _, device = checkout(tmp_path)
  old_spec = "+refs/heads/deleted:refs/remotes/origin/deleted"
  for spec in [old_spec, old_spec, "+refs/tags/*:refs/tags/*", "^refs/heads/private/*"]:
    git(device, "config", "--add", "remote.origin.fetch", spec)
  (device / "version.txt").write_text("local staged change\n")
  git(device, "add", "version.txt")
  (device / "untracked.txt").write_text("keep me\n")
  status = git(device, "status", "--porcelain")
  index = git(device, "write-tree")
  head = git(device, "rev-parse", "HEAD")

  rc, output, target = prepare_git_pull(str(device))

  assert rc == 0 and target, output
  specs = git(device, "config", "--get-all", "remote.origin.fetch").splitlines()
  assert old_spec not in specs
  assert "+refs/tags/*:refs/tags/*" in specs
  assert "^refs/heads/private/*" in specs
  assert git(device, "status", "--porcelain") == status
  assert git(device, "write-tree") == index
  assert git(device, "rev-parse", "HEAD") == head


def test_valid_differently_named_upstream_and_non_origin_remote_are_preserved(tmp_path):
  _, device = checkout(tmp_path)
  git(device, "remote", "rename", "origin", "my-fork")
  git(device, "branch", "-m", "my-local-branch")
  rc, output, target = prepare_git_pull(str(device))
  assert rc == 0 and target, output
  assert git(device, "rev-parse", "--abbrev-ref", "@{upstream}") == "my-fork/carrot-wip"
  assert git(device, "branch", "--show-current") == "my-local-branch"
  before = (device / ".git/config").read_bytes()
  rc, output, target = prepare_git_pull(str(device))
  assert rc == 0 and target, output
  assert (device / ".git/config").read_bytes() == before


def test_missing_upstream_reconnected_by_exact_current_branch_name(tmp_path):
  _, device = checkout(tmp_path)
  git(device, "branch", "--unset-upstream")
  rc, output, target = prepare_git_pull(str(device))
  assert rc == 0 and target, output
  assert git(device, "rev-parse", "--abbrev-ref", "@{upstream}") == "origin/carrot-wip"


def test_missing_remote_branch_does_not_guess_a_model_or_modify_config(tmp_path):
  _, device = checkout(tmp_path)
  git(device, "branch", "-m", "carrot-missing-model")
  git(device, "config", "branch.carrot-missing-model.merge", "refs/heads/deleted")
  before = (device / ".git/config").read_bytes()
  rc, output, target = prepare_git_pull(str(device))
  assert rc != 0 and not target, output
  assert "No valid upstream or matching remote branch" in output
  assert (device / ".git/config").read_bytes() == before
  assert git(device, "branch", "--show-current") == "carrot-missing-model"


def test_unreachable_remote_preserves_config_and_worktree(tmp_path):
  _, device = checkout(tmp_path)
  git(device, "remote", "set-url", "origin", str(tmp_path / "missing.git"))
  before = (device / ".git/config").read_bytes()
  (device / "version.txt").write_text("keep local change\n")
  rc, output, target = prepare_git_pull(str(device))
  assert rc != 0 and not target, output
  assert "Git configuration repair failed" in output
  assert (device / ".git/config").read_bytes() == before
  assert (device / "version.txt").read_text() == "keep local change\n"


def test_detached_head_remains_detached(tmp_path):
  _, device = checkout(tmp_path)
  git(device, "checkout", "--detach")
  head = git(device, "rev-parse", "HEAD")
  rc, output, target = prepare_git_pull(str(device))
  assert rc != 0 and not target, output
  assert git(device, "branch", "--show-current") == ""
  assert git(device, "rev-parse", "HEAD") == head


def test_fetch_failure_does_not_reconnect_upstream(tmp_path, monkeypatch):
  _, device = checkout(tmp_path)
  git(device, "config", "branch.carrot-wip.merge", "refs/heads/deleted")
  real_run = subprocess.run

  def fail_fetch(argv, **kwargs):
    if argv[:2] == ["git", "fetch"]:
      return subprocess.CompletedProcess(argv, 1, "", "fetch failed")
    return real_run(argv, **kwargs)

  monkeypatch.setattr(subprocess, "run", fail_fetch)
  rc, output, target = prepare_git_pull(str(device))
  assert rc != 0 and not target, output
  assert "fetch failed" in output
  assert git(device, "config", "branch.carrot-wip.merge") == "refs/heads/deleted"


@pytest.mark.parametrize("duplicate_tracking", [False, True])
def test_startup_merges_pinned_model_despite_later_fetch(tmp_path, monkeypatch, duplicate_tracking):
  _, device = checkout(tmp_path)
  expected = add_other_model(device)
  if duplicate_tracking:
    git(device, "config", "--add", "branch.carrot-wip.merge", "refs/heads/carrot-other")

  def prepare(repo):
    result = prepare_git_pull(repo)
    # An unrelated fetch can replace FETCH_HEAD after the target was selected.
    git(device, "fetch", "origin", "carrot-other")
    assert git(device, "rev-parse", "FETCH_HEAD") != expected
    return result

  monkeypatch.setattr(startup_recovery, "prepare_git_pull", prepare)
  assert startup_recovery.pull_current_branch(device) == (expected, True)
  assert git(device, "rev-parse", "HEAD") == expected
  assert git(device, "branch", "--show-current") == "carrot-wip"
  assert git(device, "config", "--get-all", "branch.carrot-wip.merge") == "refs/heads/carrot-wip"
  assert not (device / "other-model.txt").exists()


def test_ambiguous_tracking_without_exact_branch_does_not_guess_model(tmp_path):
  _, device = checkout(tmp_path)
  add_other_model(device)
  git(device, "branch", "-m", "unknown-model")
  git(device, "config", "--add", "branch.unknown-model.merge", "refs/heads/carrot-other")
  config = (device / ".git/config").read_bytes()
  before = git(device, "rev-parse", "HEAD")
  rc, output, target = prepare_git_pull(str(device))
  assert rc != 0 and not target, output
  assert (device / ".git/config").read_bytes() == config
  assert git(device, "rev-parse", "HEAD") == before


def test_duplicate_tracking_preserves_valid_renamed_branch_and_remote(tmp_path):
  _, device = checkout(tmp_path)
  git(device, "branch", "-m", "my-local-branch")
  git(device, "remote", "rename", "origin", "my-fork")
  git(device, "config", "--add", "branch.my-local-branch.merge", "refs/heads/carrot-wip")
  rc, output, target = prepare_git_pull(str(device))
  assert rc == 0 and target, output
  assert target == git(device, "rev-parse", "refs/remotes/my-fork/carrot-wip")
  assert git(device, "config", "--get-all", "branch.my-local-branch.merge") == "refs/heads/carrot-wip"
  assert git(device, "branch", "--show-current") == "my-local-branch"


def test_duplicate_tracking_is_not_repaired_before_successful_fetch(tmp_path, monkeypatch):
  _, device = checkout(tmp_path)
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
