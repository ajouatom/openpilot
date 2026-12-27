import subprocess

import pytest

from openpilot.selfdrive.carrot.recovery import server, tools


def git(repo, *args):
  return subprocess.check_output(["git", "-c", "user.name=Test", "-c", "user.email=test@example.invalid",
                                  *args], cwd=repo, text=True).strip()


@pytest.mark.parametrize("branch", ("carrot-wip", "dev/test"))
def test_recovery_pins_official_and_updates_after_checkout(tmp_path, monkeypatch, branch):
  data = tmp_path / "data"
  device = data / "openpilot"
  remote = tmp_path / "fork"
  remote.mkdir()
  data.mkdir()
  git(remote, "init", "-qb", "topic")
  git(remote, "commit", "--allow-empty", "-qm", "base")
  for name in ("carrot-wip", "dev/test"):
    git(remote, "branch", name)
  git(data, "clone", "-q", "--depth=1", "--single-branch", remote.as_uri(), "openpilot")
  monkeypatch.setattr(tools, "OFFICIAL", remote.as_uri())
  initial = tools.preview(device)
  assert [row["name"] for row in initial["branches"]] == ["topic", "carrot-wip", "dev/test"]
  old = git(device, "rev-parse", "HEAD")
  git(remote, "switch", branch)
  (remote / "test.txt").write_text(branch)
  git(remote, "add", "test.txt")
  git(remote, "commit", "-qm", "next")
  tip = git(remote, "rev-parse", "HEAD")
  git(device, "remote", "set-url", "origin", "broken")
  marker = data / "safe_staging/finalized/.overlay_consistent"
  marker.parent.mkdir(parents=True)
  marker.touch()
  (data / "params/d").mkdir(parents=True)
  (device / "untracked").write_text("keep")
  for invalid, revision in [("missing", old), (branch, old)]:
    with pytest.raises(tools.config.GitConfigError):
      tools.run(device, data, "recover", invalid, revision)
    assert git(device, "remote", "get-url", "origin") == "broken"
    assert git(device, "rev-parse", "HEAD") == old and marker.exists()
  tools.run(device, data, "recover", branch, tip)
  assert git(device, "rev-parse", "HEAD") == git(device, "rev-parse", "@{upstream}") == tip
  assert git(device, "branch", "--show-current") == branch
  assert (data / "params/d/UpdaterTargetBranch").read_text() == branch and not marker.exists()
  assert (device / "untracked").read_text() == "keep"
  assert server._git_action("git_reset_repo", {"branch": branch, "tip": tip})["ok"]
  assert not server._git_action("git_reset_repo", {"branch": "../topic", "tip": tip})["ok"]
  assert not server._git_action("git_reset_repo", {"branch": branch})["ok"]


def test_model_choice_and_recovery_commands(tmp_path, monkeypatch):
  monkeypatch.setenv("CARROT_BIG_MODEL_DIR", str(tmp_path))
  assert tools.models("scarab")["selected"] == "scarab"
  assert tools.models()["current"] == "cd210"
  assert tools.models("cd210")["selected"] == "cd210"
  assert not server._git_action("git_select_model", {"model": "bogus"})["ok"]
  assert "repo_update.py" in server._git_action("git_sync", {})["command"]
  assert "reset --hard HEAD" in server._git_action("git_reset", {})["command"]


def test_sync_keeps_active_worktrees_and_local_tips(tmp_path):
  remote = tmp_path / "remote"
  remote.mkdir()
  git(remote, "init", "-qb", "main")
  git(remote, "commit", "--allow-empty", "-qm", "base")
  git(tmp_path, "clone", "-q", str(remote), "repo")
  repo = tmp_path / "repo"
  git(repo, "worktree", "add", "-qb", "active", str(tmp_path / "other"))
  git(repo, "switch", "-qc", "draft")
  git(repo, "commit", "--allow-empty", "-qm", "unique")
  tip = git(repo, "rev-parse", "HEAD")
  git(repo, "switch", "-q", "main")
  git(repo, "remote", "set-url", "origin", "missing")
  with pytest.raises(subprocess.CalledProcessError):
    tools.run(repo, tmp_path, "sync")
  assert git(repo, "rev-parse", "draft") == tip
  git(repo, "remote", "set-url", "origin", str(remote))
  tools.run(repo, tmp_path, "sync")
  assert git(repo, "branch", "--format=%(refname:short)") == "active\nmain"
  assert git(repo, "rev-parse", f"refs/carrot/sync/{tip}/draft") == tip


def test_divergent_pull_keeps_tracked_edits(tmp_path, monkeypatch):
  remote = tmp_path / "remote"
  remote.mkdir()
  git(remote, "init", "-qb", "main")
  (remote / "file").write_text("base")
  git(remote, "add", "file")
  git(remote, "commit", "-qm", "base")
  git(tmp_path, "clone", "-q", str(remote), "repo")
  repo = tmp_path / "repo"
  for root in (repo, remote):
    git(root, "commit", "--allow-empty", "-qm", root.name)
  (repo / "file").write_text("draft")
  before = git(repo, "rev-parse", "HEAD")
  monkeypatch.chdir(repo)
  assert tools.config.main() != 0
  assert git(repo, "rev-parse", "HEAD") == before
  assert (repo / "file").read_text() == "draft"


def test_switch_updates_target_only_on_success(tmp_path):
  git(tmp_path, "init", "-qb", "main")
  git(tmp_path, "commit", "--allow-empty", "-qm", "base")
  git(tmp_path, "branch", "next")
  target = tmp_path / "params/d/UpdaterTargetBranch"
  target.parent.mkdir(parents=True)
  target.write_text("main")
  with pytest.raises(subprocess.CalledProcessError):
    tools.run(tmp_path, tmp_path, "switch", "missing")
  assert target.read_text() == "main"
  tools.run(tmp_path, tmp_path, "switch", "next")
  assert target.read_text() == "next"


@pytest.mark.parametrize("requested", ["scarab", "cd210"])
@pytest.mark.parametrize("contents", [None, "{", '{"selected":"k-model"}'])
def test_model_requires_exact_readback(tmp_path, monkeypatch, requested, contents):
  from openpilot.common import big_model_catalog as catalog

  monkeypatch.setenv("CARROT_BIG_MODEL_DIR", str(tmp_path))
  monkeypatch.setattr(catalog, "select_internal", lambda key: None)
  if contents is not None:
    (tmp_path / "internal-selection.json").write_text(contents)
  with pytest.raises(ValueError, match="saved model"):
    tools.models(requested)
