"""Opt-in JetLink research stream v1. Negotiated supplement, never part of the driving inputs."""
import struct
import zlib
import numpy as np

CAPABILITY = 'carrot_px425_lab_views_1'
HEADER = struct.Struct('<4sIBI')
SHAPES = ((2, 80, 80), (80, 304), (80, 384))
MAX_PACKET = HEADER.size + sum(int(np.prod(shape)) for shape in SHAPES)


def encode(frame, strips, wide, windows):
  images = (strips, wide, windows)
  flags = 0
  pieces = []
  for i, (image, shape) in enumerate(zip(images, SHAPES)):
    if image is not None:
      if image.dtype != np.uint8 or image.shape != shape:
        raise ValueError('invalid view')
      flags |= 1 << i
      pieces.append(image.tobytes())
  if flags & 2 and not flags & 1:
    raise ValueError('wide requires historical strips')
  body = b''.join(pieces)
  return HEADER.pack(b'PXV1', frame, flags, zlib.crc32(struct.pack('<IB', frame, flags) + body)) + body


def decode(frame, packet):
  if not HEADER.size <= len(packet) <= MAX_PACKET:
    raise ValueError('view size')
  magic, fid, flags, crc = HEADER.unpack_from(packet)
  if magic != b'PXV1' or fid != frame or flags not in (0, 1, 3, 4, 5, 7):
    raise ValueError('view header')
  if crc != zlib.crc32(struct.pack('<IB', fid, flags) + bytes(packet[HEADER.size:])):
    raise ValueError('view checksum')
  at = HEADER.size
  images = []
  for i, shape in enumerate(SHAPES):
    image = None
    if flags & (1 << i):
      image = np.frombuffer(packet, np.uint8, int(np.prod(shape)), at).reshape(shape).copy()
      at += image.size
    images.append(image)
  if at != len(packet):
    raise ValueError('trailing view data')
  return tuple(images)



_LENGTH = struct.Struct('<I')


def suffix(source, packed, spec):
  # Source is non-blocking, owns a separate camera consumer, and may return None.
  from jetlink import parallax_wire as px
  packet = b''
  try:
    m = np.frombuffer(packed, '<f4', px.HEADER, spec.packed_nbytes)
    if hasattr(source, 'take'):
      parked = source.take(not m.any())
      if len(parked) <= MAX_PACKET + 28:
        return parked + _LENGTH.pack(len(parked))
    elif m.any():
      fid = int(m[4]) << 16 | int(m[5])
      item = source(fid-1) if fid > 0 else None
      if item is not None and HEADER.size <= len(item) <= MAX_PACKET and HEADER.unpack_from(item)[1] == fid-1:
        packet = bytes(item)
  except Exception:
    pass
  return packet + _LENGTH.pack(len(packet))


def split(wire):
  # Protocol 2, only after explicit two-way negotiation.
  if len(wire) < _LENGTH.size:
    raise ValueError('missing view envelope')
  size, = _LENGTH.unpack_from(wire, len(wire)-_LENGTH.size)
  if size > MAX_PACKET + 28 or size + _LENGTH.size > len(wire):
    raise ValueError('bad view envelope')
  end = len(wire) - _LENGTH.size
  return wire[:end-size], wire[end-size:end]
