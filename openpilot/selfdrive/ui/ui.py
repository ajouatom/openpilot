#!/usr/bin/env python3
import gc

from openpilot.system.hardware import HARDWARE, TICI
from openpilot.common.realtime import set_core_affinity
from openpilot.common.display_scheduling import DisplayScheduler
from openpilot.selfdrive.ui.carrot_ui_sched import ensure_ui_sched_other
from openpilot.selfdrive.ui.renderer_select import native_requested


def import_ui():
  global BIG_UI, gui_app, MainLayout, MiciMainLayout, ui_state, ImpactDashcamPrompt
  from openpilot.system.ui.lib.application import gui_app
  from openpilot.selfdrive.ui.layouts.main import MainLayout
  from openpilot.selfdrive.ui.mici.layouts.main import MiciMainLayout
  from openpilot.selfdrive.ui.ui_state import ui_state
  from openpilot.selfdrive.ui.impact_dashcam import ImpactDashcamPrompt
  BIG_UI = gui_app.big_ui()


# manager 는 이 모듈을 미리 import 한 뒤 fork 한다. 네이티브를 켰으면 렌더러를 고르기 전에 구독이 생기지 않게 미룬다.
if not native_requested():
  import_ui()


def main():
  from openpilot.selfdrive.ui.renderer_select import load_native
  native = load_native()
  try:
    run(native)
  except Exception as e:
    if native:
      native.record_exception(e)
    raise


def run(native):
  if 'ui_state' not in globals():
    import_ui()

  # C3/C3X can use core7 as well as little cores and core6.
  # C4 retains core6; all onroad UI workers remain SCHED_OTHER/nice19.
  c3 = TICI and HARDWARE.get_device_type() in ('tici', 'tizi')
  scheduler = DisplayScheduler(6, enabled=TICI, include_little=c3, extra_onroad_cores=(7,) if c3 else ())
  # GC는 계속 끈다 — 기존 config_realtime_process가 하던 GC pause(프레임
  # 히치) 방지는 유지해야 한다.
  gc.disable()
  # Offroad power-save offlines cores4..7; bootstrap on always-online core0.
  set_core_affinity([0])
  # SCHED_OTHER 계약 명시 적용 + readback 검증 (실패는 fail-stop)
  ensure_ui_sched_other()
  scheduler.update(False, force=True)

  gui_app.init_window("UI")
  if BIG_UI:
    layout = MainLayout()
  else:
    layout = MiciMainLayout()
  impact_prompt = ImpactDashcamPrompt()

  for rendered in native.frames(layout) if native else gui_app.render():
    ui_state.update()
    scheduler.update(ui_state.started)
    if rendered:
      impact_prompt.render()


if __name__ == "__main__":
  main()
