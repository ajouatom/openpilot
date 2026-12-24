"""A recording lasts as long as the drive, however many pictures were skipped."""
import ast
from pathlib import Path
import queue
import shutil
import subprocess
import threading
import time

import pytest

from openpilot.system.ui.lib import raw_video

WIDTH, HEIGHT, FPS = 64, 32, 20


@pytest.mark.skipif(shutil.which('ffmpeg') is None, reason='needs ffmpeg')
def test_pictures_are_shown_at_the_time_they_were_drawn(tmp_path):
  source = (Path(__file__).parents[1] / 'application.py').read_text(encoding='utf8')
  cls = next(n for n in ast.parse(source).body if isinstance(n, ast.ClassDef) and n.name == 'GuiApplication')
  names = ('_init_ffmpeg', 'close_ffmpeg', '_ffmpeg_writer_thread')
  cls.body = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in names]
  scope = {'Path': Path, 'queue': queue, 'raw_video': raw_video, 'subprocess': subprocess, 'threading': threading}
  exec(compile(ast.Module(body=[cls], type_ignores=[]), 'application.py', 'exec'), scope)
  app = scope['GuiApplication']()
  app.__dict__.update(_ffmpeg_proc=None, _ffmpeg_queue=None, _ffmpeg_thread=None, _ffmpeg_stop_event=None, _target_fps=FPS, _width=WIDTH, _height=HEIGHT)

  output = tmp_path / 'screen.mp4'
  app._init_ffmpeg(output)
  # Two regular pictures, a slow second, and an encoder that was busy for two.
  drawn = {0: 40, 150: 70, 1150: 100, 1300: 130, 3300: 160, 3450: 190}
  for milliseconds, shade in drawn.items():
    pixels = bytes((shade, shade, shade, 255)) * (WIDTH * HEIGHT)
    app._ffmpeg_queue.put(raw_video.picture(milliseconds, len(pixels)) + pixels, timeout=10)
  while not app._ffmpeg_queue.empty():
    time.sleep(0.01)
  time.sleep(0.2)  # Closing drops a picture that is still queued.
  app.close_ffmpeg()

  decoded = subprocess.run(['ffmpeg', '-v', 'error', '-i', output, '-r', str(FPS), '-f', 'rawvideo', '-pix_fmt', 'rgba', 'pipe:1'],
                           check=True, capture_output=True, timeout=30).stdout
  size = WIDTH * HEIGHT * 4
  shades = [decoded[i + size // 2] for i in range(0, len(decoded), size)]
  assert len(shades) == pytest.approx(3.5 * FPS, abs=2)
  for milliseconds, shade in drawn.items():
    assert shades[milliseconds * FPS // 1000] == pytest.approx(shade, abs=4)
