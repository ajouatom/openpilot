"""Camera/UI placement contract without importing device drivers or the GUI."""
import ast
from pathlib import Path
import re
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[3]


def load_function(path, name, scope):
  tree = ast.parse((ROOT / path).read_text(encoding="utf-8"))
  function = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == name)
  exec(compile(ast.Module(body=[function], type_ignores=[]), path, "exec"), scope)
  return scope[name]


def test_camera_irqs_follow_camerad_across_power_save():
  source = (ROOT / "openpilot/system/camerad/main.cc").read_text(encoding="utf-8")
  cores = re.findall(r"util::set_core_affinity\(\{(\d+)\}\)", source)
  assert cores == ["6"]
  camera_core = int(cores[0])
  calls, writes = [], []
  set_power_save = load_function("openpilot/system/hardware/tici/hardware.py", "set_power_save", {
    "affine_irq": lambda core, action: calls.append((core, action)),
    "sudo_write": lambda value, path: writes.append((value, path)),
  })
  hardware = SimpleNamespace(amplifier=None)
  # Exercise real power-save code, including offline/online transitions, with
  # sysfs writes mocked. Camera work must stay off non-isolated core5.
  for powersave in (False, True, False):
    calls.clear()
    writes.clear()
    set_power_save(hardware, powersave)
    assert calls == [(7, "kgsl-3d0")] + [
      (camera_core, action) for action in
      ("a5", "cci", "cpas_camnoc", "cpas-cdm", "csid", "ife", "csid-lite", "ife-lite")
    ]
    for core in range(4, 8):
      assert ("0" if powersave else "1", f"/sys/devices/system/cpu/cpu{core}/online") in writes


@pytest.mark.parametrize("big_ui", [False, True])
@pytest.mark.parametrize("device_type", ['tici', 'tizi', 'mici'])
def test_ui_updates_onroad_policy_even_without_a_render(big_ui, device_type):
  calls, events = [], []
  states = iter([True, False, True])
  ui_state = SimpleNamespace(started=False)
  ui_state.update = lambda: setattr(ui_state, "started", next(states))
  def scheduler(core, *, enabled, include_little, extra_onroad_cores):
    assert core == 6 and enabled
    assert include_little == (device_type in ('tici', 'tizi'))
    assert extra_onroad_cores == ((7,) if device_type in ('tici', 'tizi') else ())
    return SimpleNamespace(update=lambda onroad, **kw: calls.append(onroad))
  run = load_function("openpilot/selfdrive/ui/ui.py", "run", {
    "TICI": True, "BIG_UI": big_ui, "DisplayScheduler": scheduler,
    "HARDWARE": SimpleNamespace(get_device_type=lambda: device_type),
    "gc": SimpleNamespace(disable=lambda: events.append("gc_disabled")),
    "set_core_affinity": lambda cores: events.append(tuple(cores)),
    "ensure_ui_sched_other": lambda: events.append("sched_other"),
    "gui_app": SimpleNamespace(init_window=lambda _: None, render=lambda: iter([True, False, True])),
    "ui_state": ui_state, "MainLayout": lambda: None, "MiciMainLayout": lambda: None,
    "ImpactDashcamPrompt": lambda: SimpleNamespace(render=lambda: None),
  })
  run(None)  # no native renderer
  assert events == ["gc_disabled", (0,), "sched_other"]
  assert calls == [False, True, False, True]


def test_camera_isolated_from_card_and_planner_without_priority_changes():
  # Group radar and planning work on CPU 4. Keep selfdrived with controlsd
  # and camerad on CPU 6, preserving CPU 7 for model/driver-monitoring work.
  placements = {
    "openpilot/selfdrive/car/card.py": (5, "Priority.CTRL_HIGH"),
    "openpilot/selfdrive/controls/controlsd.py": (6, "Priority.CTRL_HIGH"),
    "openpilot/selfdrive/selfdrived/selfdrived.py": (6, "Priority.CTRL_HIGH"),
    "openpilot/selfdrive/controls/plannerd.py": (4, "Priority.CTRL_LOW"),
    "openpilot/selfdrive/carrot/radar/radarcan.py": (4, "Priority.CTRL_LOW"),
    "openpilot/selfdrive/carrot/radar/radard_dpath.py": (4, "Priority.CTRL_LOW"),
    "openpilot/selfdrive/modeld/modeld.py": (7, "54"),
  }
  for path, (core, priority) in placements.items():
    tree = ast.parse((ROOT / path).read_text(encoding="utf-8"))
    calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and
             isinstance(n.func, ast.Name) and n.func.id == "config_realtime_process"]
    assert len(calls) == 1, path
    assert ast.literal_eval(calls[0].args[0]) == core, path
    assert ast.unparse(calls[0].args[1]) == priority, path


def test_encoder_and_display_irqs_avoid_pandad_and_card_cpus():
  encoderd_src = (ROOT / "openpilot/system/loggerd/encoderd.cc").read_text(encoding="utf-8")
  assert "util::set_core_affinity({carrot_vision_mode ? 0 : 1})" in encoderd_src
  hw_src = (ROOT / "openpilot/system/hardware/tici/hardware.py").read_text(encoding="utf-8")
  assert 'affine_irq(2, "fts_ts")' in hw_src
  assert 'affine_irq(2, "msm_drm")' in hw_src
