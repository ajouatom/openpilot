#!/usr/bin/env python3
import gc

from openpilot.system.hardware import HARDWARE, TICI
from openpilot.common.realtime import set_core_affinity
from openpilot.common.display_scheduling import DisplayScheduler
from openpilot.selfdrive.ui.carrot_ui_sched import ensure_ui_sched_other
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.layouts.main import MainLayout
from openpilot.selfdrive.ui.mici.layouts.main import MiciMainLayout
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.impact_dashcam import ImpactDashcamPrompt

BIG_UI = gui_app.big_ui()


def main():
  # C3/C3X can use core7 as well as little cores and core6.
  # C4 moves to core7 unless an eGPU or Jetson uses it (loop below); all onroad UI workers remain SCHED_OTHER/nice19.
  c3 = TICI and HARDWARE.get_device_type() in ('tici', 'tizi')
  c4 = TICI and not c3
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
    MainLayout()
  else:
    MiciMainLayout()
  impact_prompt = ImpactDashcamPrompt()

  for rendered in gui_app.render():
    ui_state.update()
    if c4:
      # C4 core6 also runs camerad/controlsd/selfdrived (79-89% busy, UI 17 Hz engaged; 12-12/13 rlogs) while core7
      # runs only modeld and DM at real-time priority (23%), so a nice-19 UI takes just their idle time there.
      # eGPU's precompiled_worker spins on core7 and Jetson HUD children live there: those keep the UI on core6.
      scheduler.core = 6 if (ui_state.usbgpu_present or ui_state.usbgpu_active or ui_state.jetlink_badge) else 7
    scheduler.update(ui_state.started)
    if rendered:
      impact_prompt.render()


if __name__ == "__main__":
  main()
