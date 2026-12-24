import subprocess
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cluster"))
from cluster_git_status import TIMED_OUT, GitBranchStatusProvider


def git(repo, *args):
  return subprocess.run(["git", "-C", str(repo), *args], check=True, capture_output=True, text=True).stdout.strip()


@pytest.fixture
def checkouts(tmp_path):
  remote, author, device = (tmp_path / name for name in ("remote", "author", "device"))
  subprocess.run(["git", "init", "-q", "--bare", "-b", "main", str(remote)], check=True)
  subprocess.run(["git", "clone", "-q", str(remote), str(author)], check=True, capture_output=True)
  git(author, "config", "user.name", "Status test")
  git(author, "config", "user.email", "status@example.invalid")
  git(author, "commit", "-q", "--allow-empty", "-m", "first")
  git(author, "push", "-q", "origin", "HEAD:main", "HEAD:main-other")
  subprocess.run(["git", "clone", "-q", str(remote), str(device)], check=True)
  return remote, author, device


def test_status_never_writes_to_the_installed_checkout(checkouts):
  remote, author, device = checkouts
  provider = GitBranchStatusProvider(device, refresh_interval_s=60)
  assert provider._read_status().state == "ok"

  git(author, "commit", "-q", "--allow-empty", "-m", "second")
  git(author, "push", "-q", "origin", "HEAD:main")
  before = {path: path.stat().st_mtime_ns for path in (device / ".git").rglob("*")}
  status = provider._read_status()
  assert (status.state, status.detail) == ("pull", "git pull 가능")
  assert {path: path.stat().st_mtime_ns for path in (device / ".git").rglob("*")} == before

  # The commits are here once an update downloaded them.
  git(device, "fetch", "-q")
  assert provider._read_status().detail == "git pull 가능 +1"
  git(device, "merge", "-q", "--ff-only", "origin/main")
  assert provider._read_status().state == "ok"

  git(remote, "update-ref", "-d", "refs/heads/main")
  assert provider._read_status().state == "missing"


def test_slow_git_is_not_reported_as_an_update(checkouts, monkeypatch):
  provider = GitBranchStatusProvider(checkouts[2])
  run = provider._git

  def slow(*args, timeout_s):
    if args[0] == "rev-list":
      return subprocess.CompletedProcess(args, TIMED_OUT, "", "")
    return run(*args, timeout_s=timeout_s)

  monkeypatch.setattr(provider, "_git", slow)
  assert provider._read_status().state == "unknown"
