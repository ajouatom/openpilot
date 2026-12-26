"""raylib 과 네이티브 온로드가 화면(DRM)과 터치를 번갈아 쓰게 한다. 기기에서만 확인되는 일은 여기 모은다.

raylib(comma 6.0.0.1.post103)은 켤 때 받은 DRM fd 로 페이지만 넘긴다. 모드를 다시 잡지 않으므로 네이티브가 화면을
돌려줄 때 raylib 의 버퍼와 기본 평면을 되돌려 놓아야 한다(carrot_onroad.h 의 yield_display).
"""
import ctypes
import os
import socket

from openpilot.common.swaglog import cloudlog
from openpilot.system.hardware import PC

DRM_SOCKET = '/tmp/drmfd.sock'
_magic: socket.socket | None = None  # raylib 처럼 연결을 끊지 않는다


def _receive_drm_fd() -> tuple[socket.socket, int]:
  magic = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
  try:
    magic.settimeout(2)
    magic.connect(DRM_SOCKET)
    _, fds, _, _ = socket.recv_fds(magic, 1, 1)
    if not fds:
      raise OSError('magic sent no DRM fd')
    os.set_inheritable(fds[0], False)
    return magic, fds[0]
  except OSError:
    magic.close()
    raise


def open_drm() -> int:
  """raylib 과 네이티브가 함께 쓸 DRM fd. raylib 이 창을 열기 전에 부른다. PC 는 -1."""
  global _magic
  if PC:
    return -1
  if 'DRM_FD' not in os.environ:
    _magic, fd = _receive_drm_fd()
    os.environ['DRM_FD'] = str(fd)
  return int(os.environ['DRM_FD'])


def pause_raylib(frames) -> None:
  """그리다 만 프레임을 화면에 내보내고 raylib 을 프레임 경계에 세운다. frames 는 gui_app.render()."""
  from openpilot.system.ui.lib.application import gui_app
  gui_app.set_should_render(False)
  next(frames, None)
  if not PC:
    gui_app._mouse.stop()
  gui_app.mouse_events.clear()


def resume_raylib() -> None:
  import pyray as rl
  from openpilot.selfdrive.ui.ui_state import device
  from openpilot.system.ui.lib.application import MouseEvent, MousePos, MouseState, gui_app
  if not PC:
    # 그동안 raylib 의 입력 fd 에 쌓인 터치를 버린다. 남겨 두면 설정 화면이 눌린다.
    for _ in range(2):
      rl.poll_input_events()
    gui_app._mouse = MouseState(gui_app._scale)
    gui_app._mouse.start()
  gui_app.mouse_events.clear()
  # 넘겨줄 때 누르던 손가락을 떼는 것은 보지 못했다. 남겨 두면 계속 누르는 것으로 보여 C4 가 도로로 돌아가지 못한다.
  gui_app._last_mouse_event = MouseEvent(MousePos(0, 0), 0, False, False, False, 0.0)
  gui_app.set_should_render(device.awake)


class _PlaneResources(ctypes.Structure):
  _fields_ = [('count_planes', ctypes.c_uint32), ('planes', ctypes.POINTER(ctypes.c_uint32))]


class _Resources(ctypes.Structure):
  _fields_ = [('count_fbs', ctypes.c_int), ('fbs', ctypes.POINTER(ctypes.c_uint32)),
              ('count_crtcs', ctypes.c_int), ('crtcs', ctypes.POINTER(ctypes.c_uint32))]


def reset_lost_display() -> None:
  """네이티브가 화면을 돌려주지 못하고 죽은 뒤, 기존 UI 가 창을 열기 전에 화면을 비운다.

  DRM 파일은 magic 이 계속 열고 있어서 프로세스가 죽어도 평면이 그대로 남고, raylib 은 켜져 있는 CRTC 의 모드를 다시
  잡지 않는다. 모두 꺼 두면 raylib 이 첫 프레임에서 모드부터 잡는다.
  """
  if PC:
    return
  try:
    magic, fd = _receive_drm_fd()
    try:
      _turn_off(ctypes.CDLL('libdrm.so.2', use_errno=True), fd)
    finally:
      os.close(fd)
      magic.close()
  except (OSError, AttributeError, ValueError) as e:
    cloudlog.warning(f'onroad renderer: could not reset the display: {e}')


def _turn_off(drm: ctypes.CDLL, fd: int) -> None:
  drm.drmModeGetPlaneResources.restype = ctypes.POINTER(_PlaneResources)
  drm.drmModeGetResources.restype = ctypes.POINTER(_Resources)
  resources = drm.drmModeGetResources(fd)
  if not resources:
    raise OSError(ctypes.get_errno(), 'drmModeGetResources failed')
  planes = drm.drmModeGetPlaneResources(fd)
  if planes:
    for i in range(planes.contents.count_planes):
      drm.drmModeSetPlane(fd, planes.contents.planes[i], 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
  result = drm.drmModeSetCrtc(fd, resources.contents.crtcs[0], 0, 0, 0, None, 0, None)
  cloudlog.warning(f'onroad renderer: reset the display after a crash ({result})')
