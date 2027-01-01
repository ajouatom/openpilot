import json

import pytest

from openpilot.common import big_model_catalog as catalog
from openpilot.selfdrive.carrot.recovery import internal, server


@pytest.mark.parametrize("external", ["n16", "md-v3", "flip-flop", "light-speed", "light-speed-2", "springbock", "springbock-noo-v8"])
def test_independent_of_jetson(tmp_path, monkeypatch, external):
  monkeypatch.setenv("CARROT_BIG_MODEL_DIR", str(tmp_path))
  monkeypatch.setattr(catalog, "DIRECTORY", tmp_path / "missing")
  boot = {"boot": catalog.boot_id(), "internal": "cd210", "selected": external, "parallax": {"test": True}}
  for name, value in [("boot-selection", boot), ("selection", {"selected": external}), ("parallax-jetson", boot["parallax"])]:
    (tmp_path / f"{name}.json").write_text(json.dumps(value))
  (tmp_path / "jetson-library.json").write_text("{")
  saved = {path: path.read_bytes() for path in tmp_path.iterdir()}
  assert internal.selection("scarab", "cd210")["current"] == "cd210"
  with pytest.raises(ValueError, match="stale"):
    internal.selection("k-model", "cd210")
  assert internal.selection()["selected"] == "scarab"
  assert all(path.read_bytes() == value for path, value in saved.items())
  assert not server._git_action("git_select_model", {"model": "n16"})["ok"]
  with pytest.raises(ValueError):
    internal.selection(external, "scarab")
  assert "repo_update.py" in server._git_action("git_select_model", {"model": "cd210", "expected": "scarab"})["command"]


@pytest.mark.parametrize("contents", [None, "{", '{"selected":"k-model"}'])
def test_default_requires_real_readback(tmp_path, monkeypatch, contents):
  monkeypatch.setenv("CARROT_BIG_MODEL_DIR", str(tmp_path))
  monkeypatch.setattr(catalog, "atomic_json", lambda *args: None)
  if contents is not None:
    (tmp_path / "internal-selection.json").write_text(contents)
  assert internal.selection()["current"] is None
  with pytest.raises(ValueError, match="saved model"):
    internal.selection("cd210", internal.selection()["selected"])
