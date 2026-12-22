"""Road-camera coordinates for the signal tracker and display."""

REFERENCE_SIZE = (1344, 760)
C3_SIZE = (1928, 1208)

# Road intrinsics from common/transformations/camera.py. Scale both axes
# by the focal ratio and round to complete NV12 chroma pairs. Keep the
# narrower field of view unpadded so the scene histogram sees real pixels.
C3_VIEW = tuple(2 * round(n * 1141.5 / 2648 / 2) for n in C3_SIZE)


def c3_camera_box(box):
  """Map a complete detection back to the native road image."""
  w, h = C3_VIEW
  a, b, c, d = box
  if not (0 <= a < c <= w and 0 <= b < d <= h):
    return None
  sx, sy = C3_SIZE[0] / w, C3_SIZE[1] / h
  return [round(a*sx), round(b*sy), round(c*sx), round(d*sy)]
