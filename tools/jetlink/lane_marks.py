"""Image-space evidence for the HUD observer only. No actuator, CAN or inference interfaces."""

import collections
import numpy as np
import cv2

X = np.arange(5, 51, 2.5)


def maplane(im, r):
  y, z, w, e, own_width = r[11:].reshape(5, -1)
  x = np.arange(30, 4.99, -0.1)[:, None]
  off = np.arange(-3.5, 5, 0.04)[None, :]
  a, b, c = r[8:11]
  f = 1141.5
  # Road frame is forward-right-down. Use the recorded lane surface elevation.
  xx = x
  yy = np.interp(x, X, y) + off
  zz = np.interp(x, X, z)
  cy, sy = np.cos(c), np.sin(c)
  cp, sp = np.cos(b), np.sin(b)
  cr, sr = np.cos(a), np.sin(a)
  z2 = sr * yy + cr * zz
  y2 = cr * yy - sr * zz
  x2 = cp * xx + sp * z2
  den = cy * x2 - sy * y2
  u = 263 + f * 526 / 1344 * (sy * x2 + cy * y2) / den
  v = 10 + f * 330 / 760 * (-sp * xx + cp * z2) / den
  return cv2.remap(im, u.astype('f'), v.astype('f'), cv2.INTER_LINEAR)


def longest(v):
  d = np.diff(np.r_[0, np.asarray(v, dtype=int), 0])
  s = np.where(d == 1)[0]
  e = np.where(d == -1)[0]
  return int(max(e - s, default=0)), int(((e - s) >= 9).sum())


def chevrons(u):
  # In a narrow gore, each arm can be shorter than a Hough segment.
  # Seek a train of transverse ridges with a similar period in adjacent strips.
  corr = []
  for x in (95, 100, 105, 110, 115, 120, 125, 130):
    y = u[62:227, x : x + 5].mean(axis=1)
    top = cv2.morphologyEx(y[:, None], cv2.MORPH_OPEN, np.ones((19, 1), np.uint8)).ravel()
    peaks = np.where((y >= cv2.dilate(y[:, None], np.ones((9, 1), np.uint8)).ravel()) & (y - top >= 5))[0]
    if len(peaks) < 4:
      continue
    peaks = peaks[np.r_[True, np.diff(peaks) > 2]]
    if len(peaks) < 4:
      continue
    for train in np.lib.stride_tricks.sliding_window_view(peaks, 4):
      pitch = np.diff(train)
      if pitch.min() >= 9 and pitch.max() <= 35 and np.std(pitch) / np.mean(pitch) < 0.20:
        if any(x - px == 5 and np.max(abs(train - seq)) <= 5 for px, seq in corr):
          return True
        corr.append((x, train))
  return False


def marks(ip):
  # Grid 10 rows/m forward, 25 columns/m lateral. Check lane around zero offset.
  u = cv2.GaussianBlur(ip, (3, 3), 0.72).astype('f')

  def box(im, x, y):
    return cv2.blur(im, (x, y))

  bright = u - cv2.morphologyEx(u, cv2.MORPH_OPEN, np.ones((1, 14), np.uint8))
  threshold = max(3.0, float(np.percentile(bright[45:233, 45:129], 99)) * 0.23)
  lines = box(bright, 3, 5) > threshold
  stripe = lines[65:240, 80:96].any(axis=1)
  closed = cv2.morphologyEx(stripe.astype('uint8')[:, None], cv2.MORPH_CLOSE, np.ones((6, 1), np.uint8)).ravel()
  span, dashes = longest(closed)
  twin = (
    (
      (lines[65:240, 81:94, None] & lines[65:240, None, 88:104])
      & ((np.arange(88, 104)[None, :] - np.arange(81, 94)[:, None]) >= 7)
    )
    .any(axis=(1, 2))
    .mean()
  )
  # Repeated non-longitudinal slashes inside the candidate lane.
  roi = lines[70:228, 99:166]
  segments = cv2.HoughLinesP(roi.astype('uint8'), 1, np.pi / 90, 12, minLineLength=14, maxLineGap=3)
  slash = []
  if segments is not None:
    for x, y, X1, Y1 in segments.reshape(-1, 4):
      if abs(X1 - x) > 12 and 0.14 < abs((Y1 - y) / (X1 - x)) < 1.45:
        slash.append((int((y + Y1) // 2), int(np.sign(Y1 - y))))
  hatch = chevrons(u) or any(len({y // 12 for y, s in slash if s == direction}) >= 3 for direction in [-1, 1])
  # Zebra stripes recur across both lanes at one depth. A stop bar is transverse.
  count = 0
  prof = box(u, 3, 10)[14:240:6, 9:166]
  brightbar = prof - cv2.morphologyEx(prof, cv2.MORPH_OPEN, np.ones((1, 19), np.uint8))
  # Non-maximum suppression per row. Ignore narrow pinpoints.
  peaks = (prof >= cv2.dilate(prof, np.ones((1, 15), np.uint8))) & (
    cv2.blur(brightbar, (4, 1)) >= max(5, threshold * 1.3)
  )
  for row in np.where(peaks.sum(axis=1) >= 4)[0]:
    pts = np.flatnonzero(peaks[row])
    pts = pts[np.r_[True, np.diff(pts) > 2]]
    if len(pts) < 4:
      continue
    gaps = np.lib.stride_tricks.sliding_window_view(np.diff(pts), 3)
    if np.any((gaps.min(1) >= 13) & (gaps.max(1) <= 28) & (gaps.std(1) < 4.5)):
      count = max(count, len(pts))
  transverse = u - cv2.morphologyEx(u, cv2.MORPH_OPEN, np.ones((14, 1), np.uint8))
  bar = (box(transverse, 5, 2)[20:230, 30:139] > max(5, threshold)).mean(axis=1).max()
  return [span, dashes, float(closed.mean()), float(twin), hatch, count, round(float(bar), 3)]


def continuous(width, edge, own):
  # Do not infer usable pavement beyond the predicted edge. 5..35 m at 2.5 m spacing.
  w, e, own_width = [a[:13] for a in (width, edge, own)]
  return bool(
    all(len(v) == 13 and np.isfinite(v).all() for v in (w, e, own_width))
    and min(w) >= 2.5
    and max(w) < 5
    and min(e) >= 2.5
    and np.ptp(w) < 0.85
    and np.ptp(e) < 1.6
    and min(own_width) >= 2.3
    and max(own_width) < 4.8
    and np.ptp(own_width) < 0.85
  )


cv2.ocl.setUseOpenCL(False)


def vision(im, r):
  y, z, w, e, own_width = r[11:].reshape(5, -1)
  if im.shape != (151, 526) or not np.isfinite(r[4:]).all():
    raise ValueError('invalid input')
  return [continuous(w, e, own_width), *marks(maplane(im, r))]


class Window:
  def __init__(self):
    self.rows = collections.deque(maxlen=8)
    self.last = None
    self.stop = -1

  def add(self, r, v):
    f, t = r[:2]
    if self.last is not None:
      df = f - self.last[0]
      dt = t - self.last[1]
      if df not in (1, 2, 3) or not 0.02 <= dt < 0.18 or abs(dt - 0.05 * df) > 0.035:
        self.rows.clear()
    self.last = (f, t)
    stable, span, pieces, cov, twin, hatch, zebra, bar = v
    solid = span >= 95 or cov >= 0.80 or twin >= 0.32
    dash = pieces >= 2 and 0.16 <= cov <= 0.75 and not solid
    cross = zebra >= 4 or bar >= 0.55
    w = r[11:].reshape(5, -1)[2, :13].min()
    opening = r[6] < 0.4 or w > 4.5 or bool(self.rows and abs(self.rows[-1][5] - w) > 1.0)
    self.rows.append((solid, dash, hatch, cross, opening, w))
    a = list(self.rows)
    if cross or sum(x[3] for x in a) >= 2 or sum(x[4] for x in a[-6:]) >= 3:
      self.stop = t + 1
    blocked = solid or sum(x[0] for x in a[-6:]) >= 2 or sum(x[2] for x in a[-6:]) >= 2
    clear = len(a) >= 6 and stable and r[6] > 0.5 and sum(x[1] for x in a[-5:]) >= 3 and not blocked and t > self.stop
    return [int(x) for x in (stable, solid, hatch, cross, blocked, t <= self.stop, clear)]
