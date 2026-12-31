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
  models = data / "media/0/carrot/models"
  models.mkdir(parents=True)
  for name in ("selection", "internal-selection", "jetson-library", "boot-selection", "parallax-jetson"):
    (models / f"{name}.json").write_text(name)
  before = {p: p.read_bytes() for p in models.iterdir()}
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
  assert before == {p: p.read_bytes() for p in models.iterdir()}
  assert server._git_action("git_reset_repo", {"branch": branch, "tip": tip})["ok"]
  assert not server._git_action("git_reset_repo", {"branch": "../topic", "tip": tip})["ok"]
  assert not server._git_action("git_reset_repo", {"branch": branch})["ok"]


def test_recovery_commands():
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


@pytest.mark.parametrize("failure", ["other-remote", "changed", "cannot-save"])
def test_sync_is_all_or_nothing(tmp_path, monkeypatch, failure):
  git(tmp_path, "init", "-qb", "main")
  git(tmp_path, "commit", "--allow-empty", "-qm", "base")
  git(tmp_path, "branch", "local")
  git(tmp_path, "branch", "second")
  git(tmp_path, "commit", "--allow-empty", "-qm", "next")
  git(tmp_path, "remote", "add", "origin", str(tmp_path))
  if failure == "other-remote":
    git(tmp_path, "remote", "add", "offline", "missing")
  original = tools.config._git

  def intercept(repo, *args, **kwargs):
    if args[0] == "update-ref":
      if failure == "changed":
        git(repo, "branch", "-f", "local", "HEAD")
      if failure == "cannot-save":
        raise tools.config.GitConfigError("cannot save")
    return original(repo, *args, **kwargs)

  monkeypatch.setattr(tools.config, "_git", intercept)
  with pytest.raises((tools.config.GitConfigError, subprocess.CalledProcessError)):
    tools.run(tmp_path, tmp_path, "sync")
  assert git(tmp_path, "branch", "--format=%(refname:short)") == "local\nmain\nsecond"


def test_switch_reports_partial_failure(tmp_path):
  git(tmp_path, "init", "-qb", "main")
  git(tmp_path, "commit", "--allow-empty", "-qm", "base")
  git(tmp_path, "branch", "next")
  with pytest.raises(tools.config.GitConfigError, match="Checkout completed"):
    tools.run(tmp_path, tmp_path, "switch", "next")
  assert git(tmp_path, "branch", "--show-current") == "next"


def test_external_preference_warning_is_read_only(tmp_path, capsys):
  selection = tmp_path / "media/0/carrot/models/selection.json"
  selection.parent.mkdir(parents=True)
  selection.write_text('{"selected":"springbock-noo-v8"}')
  path = tmp_path / "openpilot/selfdrive/modeld/model_catalog/catalog.json"
  path.parent.mkdir(parents=True)
  for text in ("{", "{}", '{"springbock-noo-v8":{"retired":true}}'):
    path.write_text(text)
    tools.check_model(tmp_path, tmp_path)
    assert "Selection unchanged" in capsys.readouterr().out
  path.write_text('{"springbock-noo-v8":{}}')
  tools.check_model(tmp_path, tmp_path)
  assert capsys.readouterr().out == ""
  assert selection.read_text() == '{"selected":"springbock-noo-v8"}'


def test_partial_tracking_failure_reports_previous_config(tmp_path, monkeypatch):
  remote = tmp_path / "source"
  remote.mkdir()
  git(remote, "init", "-qb", "main")
  git(remote, "commit", "--allow-empty", "-qm", "base")
  git(tmp_path, "clone", "-q", str(remote), "repo")
  repo = tmp_path / "repo"
  tip = git(repo, "rev-parse", "HEAD")
  monkeypatch.setattr(tools, "OFFICIAL", remote.as_uri())
  previous = (repo / ".git/config").read_bytes()
  run = subprocess.run

  def fail(command, *args, **kwargs):
    if command[:3] == ["git", "config", "--local"]:
      raise subprocess.CalledProcessError(1, command)
    return run(command, *args, **kwargs)

  monkeypatch.setattr(subprocess, "run", fail)
  with pytest.raises(tools.config.GitConfigError, match="Previous Git config"):
    tools.run(repo, tmp_path, "recover", "main", tip)
  backup, = (repo / ".git").glob("carrot-origin-*")
  assert backup.read_bytes() == previous and not backup.stat().st_mode & 0o077
