"""네이티브 모드에서 기존 AugmentedRoadView 자리를 채운다. 도로는 네이티브가 그리므로 카메라도 구독도 없다."""
import pyray as rl

from openpilot.cereal import log
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, TextAlignment, TextAlignmentVertical, gui_app
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import gui_text_box


class NativeRoadView(Widget):
  current: 'NativeRoadView | None' = None

  def __init__(self, bookmark_callback=None):
    super().__init__()
    NativeRoadView.current = self
    self.bookmark_callback = bookmark_callback
    self._shown = False
    self._last_x: float | None = None
    self._settled = False  # C4 의 좌우 스크롤이 이 화면에서 멈춰 있다

  def showing(self) -> bool:
    return self._shown if gui_app.big_ui() else self._settled

  def show_event(self) -> None:
    super().show_event()
    self._shown = True

  def hide_event(self) -> None:
    super().hide_event()
    self._shown = False

  def set_cluster_hud_connected(self, connected: bool, show_camera: bool = False) -> None:
    pass  # 네이티브가 ClusterHudConnected 를 직접 읽는다

  def is_swiping_left(self) -> bool:
    return False

  def tap(self) -> None:
    """네이티브가 받은 탭. C3 의 사이드바는 네이티브가 그리므로 C4 만 홈으로 간다."""
    if gui_app.big_ui():
      return
    self._last_x = None
    self._settled = False  # 스크롤이 끝날 때까지 네이티브로 돌아가지 않는다
    if self._click_callback:
      self._click_callback()

  def _render(self, rect: rl.Rectangle) -> None:
    still = self._last_x is not None and abs(rect.x - self._last_x) < 0.5
    self._settled = still and abs(rect.x) < rect.width / 2 and not gui_app.last_mouse_event.left_down
    self._last_x = rect.x
    rl.draw_rectangle_rec(rect, rl.BLACK)
    if not ui_state.started:
      gui_text_box(rect, self._offroad_text(), 54, alignment=TextAlignment.CENTER,
                   alignment_vertical=TextAlignmentVertical.MIDDLE, font_weight=FontWeight.DISPLAY)

  @staticmethod
  def _offroad_text() -> str:
    if ui_state.panda_type == log.PandaState.PandaType.unknown:
      return 'system booting'
    if ui_state.ignition:
      return "openpilot can't start\ncheck alerts"
    return 'start the car to\nuse openpilot'
