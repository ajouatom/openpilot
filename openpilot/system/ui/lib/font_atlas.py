"""fonts/process.py 가 만든 글꼴(.fnt, .png)을 raylib 의 load_font 보다 적은 메모리로 읽는다.

글자 모양이 든 그림은 회색과 알파 두 값으로 되어 있는데 회색은 늘 255 이고, 높이는 2의 제곱이라 아래쪽이 비어 있다.
쓰는 줄의 알파만 올리고, 꺼내 쓸 때 색을 흰색으로 채우게 한다. load_font 가 글자마다 따로 만드는 그림 사본은 화면에
그릴 때 쓰지 않으므로 만들지 않는다.
"""
import ctypes
import re
from pathlib import Path

import numpy as np
import pyray as rl

ROWS = 256  # 밉맵 여덟 단계까지 줄 수가 나누어떨어져 원래 그림과 같은 값이 된다
GL_TEXTURE_2D, GL_ONE, GL_RED = 0x0DE1, 1, 0x1903
SWIZZLE = {0x8E42: GL_ONE, 0x8E43: GL_ONE, 0x8E44: GL_ONE, 0x8E45: GL_RED}  # R, G, B, A 가 읽을 값

_HEAD = re.compile(r'^common lineHeight=(\d+) .*?scaleW=(\d+) scaleH=(\d+) pages=1 ', re.MULTILINE)
_PAGE = re.compile(r'^page id=0 file="([^"/]+)"', re.MULTILINE)
_COUNT = re.compile(r'^chars count=(\d+)', re.MULTILINE)
_CHAR = re.compile(r'^char id=(-?\d+)\s+x=(\d+)\s+y=(\d+)\s+width=(\d+)\s+height=(\d+)\s+xoffset=(-?\d+)\s+yoffset=(-?\d+)\s+xadvance=(-?\d+)\s+page=0\s',
                   re.MULTILINE)


def load(path: Path) -> 'rl.Font | None':
  """못 읽는 모양이면 None. 그때는 rl.load_font 로 읽는다."""
  text = path.read_text(encoding='utf-8')
  head, page, count = _HEAD.search(text), _PAGE.search(text), _COUNT.search(text)
  chars = np.array(_CHAR.findall(text), dtype=np.int32).reshape(-1, 8)
  if not (head and page and count) or len(chars) != int(count[1]) or len(chars) == 0:
    return None
  size, width, height = map(int, head.groups())
  bottom = int((chars[:, 2] + chars[:, 4]).max())
  rows = min(height, -(-(bottom + 1) // ROWS) * ROWS)

  texture = _upload(path.with_name(page[1]), width, height, rows)
  if texture is None:
    return None
  return rl.Font(size, len(chars), 0, texture, *_glyphs(chars))


def _glyphs(chars: np.ndarray):
  # rl.unload_font 이 raylib 의 할당기로 놓으므로 같은 것으로 잡는다. 0 으로 채워져 오므로 글자 그림은 비어 있다.
  n = len(chars)
  rects = rl.ffi.cast('Rectangle *', rl.mem_alloc(n * rl.ffi.sizeof('Rectangle')))
  glyphs = rl.ffi.cast('GlyphInfo *', rl.mem_alloc(n * rl.ffi.sizeof('GlyphInfo')))
  np.frombuffer(rl.ffi.buffer(rects, n * rl.ffi.sizeof('Rectangle')), np.float32).reshape(n, 4)[:] = chars[:, 1:5]
  # GlyphInfo 는 value, offsetX, offsetY, advanceX 로 시작한다
  fields = np.frombuffer(rl.ffi.buffer(glyphs, n * rl.ffi.sizeof('GlyphInfo')), np.int32).reshape(n, -1)
  fields[:, 0], fields[:, 1:4] = chars[:, 0], chars[:, 5:8]
  return rects, glyphs


def _upload(png: Path, width: int, height: int, rows: int) -> 'rl.Texture | None':
  image = rl.load_image(png.as_posix())
  try:
    if (image.width, image.height, image.format) != (width, height, rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_GRAY_ALPHA):
      return None
    pixels = np.frombuffer(rl.ffi.buffer(image.data, width * rows * 2), np.uint8)
    alpha = pixels[1::2].copy()
    texture = _texture(alpha, width, rows, rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_GRAYSCALE)
    if texture.id and not _read_as_alpha(texture.id):
      rl.unload_texture(texture)
      texture = _texture(pixels, width, rows, rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_GRAY_ALPHA)
    return texture if texture.id else None
  finally:
    rl.unload_image(image)


def _texture(pixels: np.ndarray, width: int, height: int, pixel_format: int) -> rl.Texture:
  return rl.load_texture_from_image(rl.Image(rl.ffi.cast('void *', rl.ffi.from_buffer(pixels)), width, height, 1, pixel_format))


def _read_as_alpha(texture: int) -> bool:
  """한 값짜리 그림을 (흰색, 그 값)으로 읽게 한다. raylib 에는 없는 설정이라 GL 을 바로 부른다."""
  signature = ctypes.CFUNCTYPE(None, ctypes.c_uint, ctypes.c_uint, ctypes.c_int)
  read = ctypes.CFUNCTYPE(None, ctypes.c_uint, ctypes.c_uint, ctypes.POINTER(ctypes.c_int))
  addresses = [int(rl.ffi.cast('uintptr_t', rl.rl_get_proc_address(name))) for name in ('glTexParameteri', 'glGetTexParameteriv')]
  if not all(addresses):
    return False
  put, get = signature(addresses[0]), read(addresses[1])
  rl.rl_enable_texture(texture)
  try:
    for name, value in SWIZZLE.items():
      put(GL_TEXTURE_2D, name, value)
    seen = {}
    for name in SWIZZLE:
      got = ctypes.c_int(-1)
      get(GL_TEXTURE_2D, name, ctypes.byref(got))
      seen[name] = got.value
    return seen == SWIZZLE
  finally:
    rl.rl_disable_texture()
