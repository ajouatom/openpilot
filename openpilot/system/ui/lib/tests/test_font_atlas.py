"""raylib 의 load_font 과 견준다. 창 없이 GLES 로 그리는 raylib 이 있어야 해서 리눅스에서만 돈다."""
import importlib.util
import os
import subprocess
import sys
from pathlib import Path

import pytest

FONT = Path(__file__).resolve().parents[5] / 'openpilot/selfdrive/assets/fonts/Pretendard-Medium.fnt'

COMPARE = '''
import sys
from pathlib import Path
import numpy as np
import pyray as rl
from openpilot.system.ui.lib import font_atlas

rl.init_window(800, 400, "")
path = Path(sys.argv[1])
fonts = rl.load_font(path.as_posix()), font_atlas.load(path)
old, new = fonts
assert (old.baseSize, old.glyphCount, old.glyphPadding) == (new.baseSize, new.glyphCount, new.glyphPadding)
assert new.texture.height < old.texture.height and new.texture.format == rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_GRAYSCALE
for i in range(old.glyphCount):
  a, b = old.glyphs[i], new.glyphs[i]
  assert (a.value, a.offsetX, a.offsetY, a.advanceX) == (b.value, b.offsetX, b.offsetY, b.advanceX)
  a, b = old.recs[i], new.recs[i]
  assert (a.x, a.y, a.width, a.height) == (b.x, b.y, b.width, b.height)

def draw(font):
  rl.gen_texture_mipmaps(font.texture)
  rl.set_texture_filter(font.texture, rl.TextureFilter.TEXTURE_FILTER_TRILINEAR)
  target = rl.load_render_texture(800, 400)
  rl.begin_texture_mode(target)
  rl.clear_background(rl.Color(30, 60, 90, 255))
  for y, size in ((5, 18), (40, 40), (110, 90), (220, 170)):
    rl.draw_text_ex(font, "Carrot 12.7 km/h @|_", rl.Vector2(7, y), size, 1, rl.Color(255, 140, 0, 200))
  rl.end_texture_mode()
  image = rl.load_image_from_texture(target.texture)
  return np.frombuffer(rl.ffi.buffer(image.data, 800 * 400 * 4), np.uint8).astype(int)

old, new = map(draw, fonts)
assert len(np.unique(old)) > 100
assert np.abs(old - new).max() <= 2, np.abs(old - new).max()
for font in fonts:
  rl.unload_font(font)
print("same")
'''


def test_draws_the_same_text_as_raylib():
  raylib = importlib.util.find_spec('raylib')
  if raylib is None or not list(Path(raylib.origin).parent.glob('_raylib_cffi_headless*')):
    pytest.skip('no headless raylib')
  result = subprocess.run([sys.executable, '-c', COMPARE, str(FONT)], capture_output=True, text=True, timeout=60,
                          env=os.environ | {'RAYLIB_BACKEND': 'headless'})
  assert result.returncode == 0 and result.stdout.endswith('same\n'), result.stdout[-2000:] + result.stderr[-2000:]
