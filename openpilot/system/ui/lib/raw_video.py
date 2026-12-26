"""Uncompressed pictures with their own times, as a Matroska stream for ffmpeg.

ffmpeg's rawvideo input knows only a fixed rate. The shipped build has no filter
that could set times later, but it reads Matroska.
"""


def _element(ident: str, data: bytes) -> bytes:
  return bytes.fromhex(ident) + _size(len(data)) + data


def _size(length: int) -> bytes:
  return (1 << 56 | length).to_bytes(8, 'big')


def _uint(value: int) -> bytes:
  return value.to_bytes(8, 'big')


UNKNOWN = b'\x01' + b'\xff' * 7


def header(width: int, height: int, fps: float) -> bytes:
  """The start of an endless RGBA stream. Times are in milliseconds; fps is their usual grid."""
  video = _element('b0', _uint(width)) + _element('ba', _uint(height)) + _element('2eb524', b'RGBA')
  track = (_element('d7', _uint(1)) + _element('73c5', _uint(1)) + _element('83', _uint(1)) +
           _element('23e383', _uint(round(1e9 / fps))) + _element('86', b'V_UNCOMPRESSED') + _element('e0', video))
  return (_element('1a45dfa3', _element('4282', b'matroska')) + bytes.fromhex('18538067') + UNKNOWN +
          _element('1549a966', _element('2ad7b1', _uint(1_000_000))) + _element('1654ae6b', _element('ae', track)))


def picture(milliseconds: int, size: int) -> bytes:
  """What goes before the bytes of one picture."""
  time = _element('e7', _uint(milliseconds))
  block = bytes.fromhex('81000080')  # Track 1, at the cluster's time, a key picture.
  length = len(block) + size
  return (bytes.fromhex('1f43b675') + _size(len(time) + 9 + length) + time +
          b'\xa3' + _size(length) + block)
