"""네이티브 온로드의 화면 녹화. 압축과 파일은 따로 뜬 프로세스가 맡고, 녹화하는 동안에만 있다.

네이티브가 화면에 내보낸 그림을 소켓으로 이어진 녹화 프로세스에 넘기고, 그 프로세스가 하드웨어 압축기로 1분짜리 mp4 를
적는다. 소켓이 닫히면 파일을 마무리하고 스스로 끝난다. 파일 이름과 폴더는 기존 녹화(gui_app)와 같다.

이 파일은 녹화 프로세스로도 실행된다. 빨리 뜨도록 표준 라이브러리만 쓴다.
"""
import ctypes
import os
import socket
import subprocess
import sys
from pathlib import Path

FOLDER = '/data/media/0/videos'
LITTLE_CORES = {0, 1, 2, 3}


class Recorder:
  """gui_app 의 녹화 함수들을 대신한다. 20 Hz 로 불리므로 기다리지 않는다."""

  def __init__(self, library: Path, device: int, connect):
    self._command = [sys.executable, '-I', '-S', os.path.abspath(__file__), str(library), str(device), FOLDER]
    self._connect = connect  # 소켓의 fd 를 네이티브에 넘긴다. -1 은 끝
    self._process: subprocess.Popen | None = None
    self._closing: list[subprocess.Popen] = []  # 파일을 마무리하는 중
    self._broken = False

  def start_recording(self) -> None:
    # 저절로 끝났으면 껐다 켤 때까지 다시 띄우지 않는다. 그사이 화면 쪽이 ScreenRecord 를 끔으로 되돌린다.
    if self.is_recording() or self._broken:
      return
    try:
      near, far = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    except OSError as e:
      self._give_up(f'cannot start: {e}')
      return
    with near, far:
      try:
        self._process = subprocess.Popen([*self._command, str(far.fileno())], pass_fds=[far.fileno()],
                                         stdin=subprocess.DEVNULL, stderr=subprocess.PIPE)
      except OSError as e:
        self._give_up(f'cannot start: {e}')
        return
      result = self._connect(near.fileno())
    if result != 0:
      # 이어지지 않은 프로세스는 소켓이 닫힌 것을 보고 스스로 끝난다.
      self._closing.append(self._process)
      self._process = None
      self._give_up(f'record failed ({result})')

  def stop_recording(self) -> None:
    self._broken = False
    if self._process is not None:
      self._connect(-1)
      self._closing.append(self._process)
      self._process = None

  def toggle_recording(self) -> None:
    if self.is_recording():
      self.stop_recording()
    else:
      self.start_recording()

  def is_recording(self) -> bool:
    self._closing = [process for process in self._closing if not _ended(process)]
    if self._process is not None and _ended(self._process):
      self._process = None
      self._connect(-1)
      self._give_up('ended by itself')
    return self._process is not None

  def _give_up(self, reason: str) -> None:
    from openpilot.common.swaglog import cloudlog
    self._broken = True
    cloudlog.error(f'screen recorder: {reason}')


def _ended(process: subprocess.Popen) -> bool:
  code = process.poll()
  if code is None:
    return False
  from openpilot.common.swaglog import cloudlog
  with process.stderr:
    # 끝난 뒤라 바로 읽힌다.
    said = process.stderr.read().decode(errors='replace').strip()
  cloudlog.info(f'screen recorder: exit {code}: {said}')
  return True


def main(library: str, device: str, folder: str, fd: str) -> int:
  # 주행에 쓰이는 코어와 시간을 뺏지 않는다. 그리는 스레드도 nice 19 로 작은 코어에서 돌아, 남는 시간에만 돌게 해야 비켜 준다.
  os.sched_setscheduler(0, os.SCHED_IDLE, os.sched_param(0))
  os.setpriority(os.PRIO_PROCESS, 0, 19)
  os.sched_setaffinity(0, LITTLE_CORES & set(range(os.cpu_count() or 1)))
  ctypes.CDLL(None).prctl(15, b'screen-recorder', 0, 0, 0)  # PR_SET_NAME
  run = ctypes.CDLL(library).carrot_onroad_recorder
  run.argtypes, run.restype = [ctypes.c_int32, ctypes.c_uint32, ctypes.c_char_p], ctypes.c_int32
  return -run(int(fd), int(device), os.fsencode(folder))


if __name__ == '__main__':
  sys.exit(main(*sys.argv[1:]))
